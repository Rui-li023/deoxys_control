// Copyright 2022 Yifeng Zhu

#include <atomic>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/gripper_state.h>
#include <yaml-cpp/yaml.h>

#include <spdlog/spdlog.h>

#include "utils/log_utils.h"
#include "utils/robot_utils.h"
#include "utils/zmq_utils.h"

#include "franka_controller.pb.h"
#include "franka_robot_state.pb.h"

int main(int argc, char **argv) {

  // Load cofigs
  YAML::Node config = YAML::LoadFile(argv[1]);

  double pub_rate = 40.;
  if (config["GRIPPER"]["PUB_RATE"]) {
    pub_rate = config["GRIPPER"]["PUB_RATE"].as<double>();
  }

  const std::string robot_ip = config["ROBOT"]["IP"].as<std::string>();

  // Subscribing gripper command
  const std::string subscriber_ip = config["PC"]["IP"].as<std::string>();
  const std::string sub_port =
      config["NUC"]["GRIPPER_SUB_PORT"].as<std::string>();

  // Publishing gripper command
  const std::string pub_port =
      config["NUC"]["GRIPPER_PUB_PORT"].as<std::string>();

  zmq_utils::ZMQPublisher zmq_pub(pub_port);
  zmq_utils::ZMQSubscriber zmq_sub(subscriber_ip, sub_port);

  // Initialize robot
  log_utils::initialize_logger(
      config["GRIPPER_LOGGER"]["CONSOLE"]["LOGGER_NAME"].as<std::string>(),
      config["GRIPPER_LOGGER"]["CONSOLE"]["LEVEL"].as<std::string>(),
      config["GRIPPER_LOGGER"]["CONSOLE"]["USE"].as<bool>(),
      config["GRIPPER_LOGGER"]["FILE"]["LOGGER_NAME"].as<std::string>(),
      config["GRIPPER_LOGGER"]["FILE"]["LEVEL"].as<std::string>(),
      config["GRIPPER_LOGGER"]["FILE"]["USE"].as<bool>());

  try {
    franka::Gripper gripper(robot_ip);

    std::atomic_bool running{true};
    std::atomic_bool executing{false};
    // 命令槽只有一个：执行期间到达的消息会覆盖它，但执行完毕时 executing 被
    // 无条件清零，于是那些更新的目标留在槽里没人执行 —— 要等操作员再动一下，
    // 或等上层 1.6 秒的重发兜底。松手停住时最后一段行程因此最坏迟 2.2 秒。
    // 用一个单调序号记录"槽被写过几次"，执行完毕时对比即可知道是否还有新目标。
    std::atomic<uint64_t> cmd_seq{0};

    robot_utils::FrankaGripperStateUtils gripper_state_utils;
    struct {
      std::mutex mutex;
      franka::GripperState state;
    } gripper_state{};

    struct {
      std::mutex mutex;
      FrankaGripperControlMessage control_msg;
    } gripper_cmd{};

    auto gripper_logger = log_utils::get_logger(
        config["GRIPPER_LOGGER"]["CONSOLE"]["LOGGER_NAME"].as<std::string>());

    // Log information about current gripper control frequency
    gripper_logger->info("Gripper state publisher: {0}Hz", pub_rate);
    // Initialize gripper subscribing / publishing thread,
    std::thread gripper_pub_thread([&]() {
      franka::GripperState current_gripper_state;
      // readOnce() is a libfranka network call. An exception escaping a
      // std::thread body has no handler and calls std::terminate outright --
      // the node aborted with SIGABRT and the only trace was a bare
      // "terminate called after throwing an instance of
      // 'franka::NetworkException'". The process-level try/catch at the bottom
      // of main() never saw it, because it is on the main thread.
      //
      // A single dropped UDP datagram must not end the session, so transient
      // failures are retried; a persistent one stops the loop cleanly and lets
      // main() shut down through its normal path instead of aborting.
      int consecutive_failures = 0;
      constexpr int kMaxConsecutiveFailures = 20;
      while (running) {
        try {
        if (gripper_state.mutex.try_lock()) {
          gripper_state.state = gripper.readOnce();
          current_gripper_state = gripper_state.state;
          gripper_state.mutex.unlock();
        }
        consecutive_failures = 0;
        } catch (const franka::Exception &e) {
          gripper_state.mutex.unlock();
          if (++consecutive_failures >= kMaxConsecutiveFailures) {
            gripper_logger->error(
                "gripper read failed {0} times in a row, stopping cleanly: {1}",
                consecutive_failures, e.what());
            running = false;
            break;
          }
          gripper_logger->warn("transient gripper read error ({0}/{1}): {2}",
                               consecutive_failures, kMaxConsecutiveFailures,
                               e.what());
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
          continue;
        }

        FrankaGripperStateMessage gripper_state_msg;
        gripper_state_utils.LoadGripperStateToMsg(current_gripper_state,
                                                  gripper_state_msg);
        std::string serialized_gripper_state_msg;
        gripper_state_msg.SerializeToString(&serialized_gripper_state_msg);
        zmq_pub.send(serialized_gripper_state_msg);
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(1. / pub_rate * 1000)));
      }
    });

    // A gripper command subscribing thread, and send gripper stop command if
    // received the stop command
    std::thread gripper_sub_thread([&]() {
      bool new_control_msg = false;
      // Same reasoning as the publisher thread: nothing above this catches an
      // exception raised here, so without it the process aborts.
      try {
      while (running) {
        std::string msg;
        msg = zmq_sub.recv(false);
        FrankaGripperControlMessage control_msg;
        if (control_msg.ParseFromString(msg)) {
          new_control_msg = true;
          if (gripper_cmd.mutex.try_lock()) {
            gripper_cmd.control_msg = control_msg;
            gripper_cmd.mutex.unlock();
            cmd_seq.fetch_add(1);
          }
        }
        // Everything below must be gated on an actual message. It was not:
        // `executing = true` ran every 1 ms whether or not recv() returned
        // anything, so the main loop re-issued the LAST command forever. The
        // author's own `new_control_msg` flag names the missing condition and
        // was set but never read.
        //
        // Cost of the bug: gripper-interface sat at 98.6% CPU while idle
        // (nice 19, so it also lost every scheduling fight it entered), and it
        // kept the gripper's TCP command channel permanently busy re-issuing a
        // move nobody asked for.
        //
        // It is NOT the cause of the ~640 ms dead time between a command and
        // the fingers moving: that was re-measured after this fix and is
        // unchanged at 620-660 ms, flat across 5/18/32/50 mm moves. The dead
        // time lives downstream, in libfranka/the Hand's firmware, and no
        // change on this side will move it.
        if (!new_control_msg) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
          continue;
        }
        new_control_msg = false;

        auto gripper_control = control_msg.control_msg();
        FrankaGripperStopMessage stop_msg;
        if (gripper_control.UnpackTo(&stop_msg)) {
          gripper.stop();
        }

        // Decide if terminate or not
        if (control_msg.termination()) {
          running = false;
        } else {
          executing = true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      } catch (const std::exception &e) {
        gripper_logger->error("gripper command thread stopped: {0}", e.what());
        running = false;
      }
    });

    gripper.homing();
    gripper_logger->info("Gripper homing complete");
    bool has_grasped = false;
    // Main loop
    while (running) {
      if (!executing) {
        // Was a bare spin: with nothing to execute this loop burned a core.
        std::this_thread::sleep_for(std::chrono::microseconds(200));
        continue;
      }
      {
        FrankaGripperStopMessage homing_msg;
        FrankaGripperMoveMessage move_msg;
        FrankaGripperGraspMessage grasp_msg;
        FrankaGripperStopMessage stop_msg;

        FrankaGripperControlMessage last_control_msg;
        uint64_t seq_at_read = 0;
        if (gripper_cmd.mutex.try_lock()) {
          last_control_msg = gripper_cmd.control_msg;
          seq_at_read = cmd_seq.load();
          gripper_cmd.mutex.unlock();
        } else {
          // Retry next tick rather than spinning on a held mutex.
          std::this_thread::sleep_for(std::chrono::microseconds(200));
          continue;
        }

        auto gripper_control = last_control_msg.control_msg();
        if (gripper_control.UnpackTo(&homing_msg)) {
          gripper.homing();
          has_grasped = false;
        } else if (gripper_control.UnpackTo(&move_msg)) {
          gripper.move(move_msg.width(), move_msg.speed());
          has_grasped = false;
        } else if (gripper_control.UnpackTo(&grasp_msg)) {
          if (has_grasped) {
            // Leaving `executing` set here spun forever: nothing else clears
            // it, so the loop re-entered this branch every iteration.
            executing = false;
            continue;
          }
          double epsilon_inner, epsilon_outer;
          if (grasp_msg.epsilon_inner() == 0. &&
              grasp_msg.epsilon_outer() == 0.) {
            // if not defined, we will keep epsilon high so that it won't get
            // stuck
            epsilon_inner = 0.08;
            epsilon_outer = 0.08;
          } else {
            epsilon_inner = grasp_msg.epsilon_inner();
            epsilon_outer = grasp_msg.epsilon_outer();
          }

          double force;
          if (grasp_msg.force() == 0.) {
            force = 2.0;
          } else {
            force = grasp_msg.force();
          }
          has_grasped = gripper.grasp(grasp_msg.width(), grasp_msg.speed(),
                                      force, epsilon_inner, epsilon_outer);

          gripper_logger->info("Grasped? {0}", has_grasped);
        } else if (gripper_control.UnpackTo(&stop_msg)) {
          gripper.stop();
          has_grasped = false;
        } else {
          gripper_logger->warn("Unpack failed");
        }
        // 只有在执行期间没有更新目标到达时才真正歇下来。
        // 否则立刻带着槽里最新的目标再跑一轮，省掉上层那 1.6 秒兜底。
        executing = (cmd_seq.load() != seq_at_read);
      }
    }
    gripper_sub_thread.join();
    gripper_pub_thread.join();

  } catch (franka::Exception const &e) {
    auto gripper_logger = log_utils::get_logger(
        config["GRIPPER_LOGGER"]["CONSOLE"]["LOGGER_NAME"].as<std::string>());
    gripper_logger->error(e.what());
    return -1;
  }

  return 0;
}
