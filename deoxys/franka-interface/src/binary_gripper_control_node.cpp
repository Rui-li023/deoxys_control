// Copyright 2024
// Multi-preset gripper control node for Robotiq 2F-85 (Modbus RTU)

#include <algorithm>
#include <atomic>
#include <cmath>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <yaml-cpp/yaml.h>
#include <spdlog/spdlog.h>

#include "utils/log_utils.h"
#include "utils/zmq_utils.h"
#include "utils/robotiq_gripper.h"

#include "franka_controller.pb.h"
#include "franka_robot_state.pb.h"

int main(int argc, char **argv) {

  // Load configs
  YAML::Node config = YAML::LoadFile(argv[1]);

  double pub_rate = 40.;
  if (config["GRIPPER"]["PUB_RATE"]) {
    pub_rate = config["GRIPPER"]["PUB_RATE"].as<double>();
  }

  // Robotiq serial port configuration
  std::string serial_port = "/dev/ttyUSB0";
  int baud_rate = 115200;
  int slave_address = 0x09;
  
  if (config["ROBOTIQ"]["SERIAL_PORT"]) {
    serial_port = config["ROBOTIQ"]["SERIAL_PORT"].as<std::string>();
  }
  if (config["ROBOTIQ"]["BAUD_RATE"]) {
    baud_rate = config["ROBOTIQ"]["BAUD_RATE"].as<int>();
  }
  if (config["ROBOTIQ"]["SLAVE_ADDRESS"]) {
    slave_address = config["ROBOTIQ"]["SLAVE_ADDRESS"].as<int>();
  }

  // Subscribing gripper command
  const std::string subscriber_ip = config["PC"]["IP"].as<std::string>();
  const std::string sub_port =
      config["NUC"]["GRIPPER_SUB_PORT"].as<std::string>();

  // Publishing gripper state
  const std::string pub_port =
      config["NUC"]["GRIPPER_PUB_PORT"].as<std::string>();

  // Gripper parameters (position in 0-255)
  uint8_t open_position = 0;      // 0 = fully open (85mm)
  uint8_t close_position = 255;   // 255 = fully closed (0mm)
  uint8_t gripper_speed = 255;    // Default speed: max
  uint8_t gripper_force = 128;    // Default force: medium
  int num_presets = 5;
  
  if (config["GRIPPER"]["OPEN_POSITION"]) {
    open_position = config["GRIPPER"]["OPEN_POSITION"].as<int>();
  }
  if (config["GRIPPER"]["CLOSE_POSITION"]) {
    close_position = config["GRIPPER"]["CLOSE_POSITION"].as<int>();
  }
  if (config["GRIPPER"]["SPEED"]) {
    gripper_speed = config["GRIPPER"]["SPEED"].as<int>();
  }
  if (config["GRIPPER"]["FORCE"]) {
    gripper_force = config["GRIPPER"]["FORCE"].as<int>();
  }
  if (config["GRIPPER"]["NUM_PRESETS"]) {
    num_presets = config["GRIPPER"]["NUM_PRESETS"].as<int>();
    if (num_presets < 2) num_presets = 2;
  }

  // Build preset positions evenly distributed between open and close
  std::vector<uint8_t> presets(num_presets);
  for (int i = 0; i < num_presets; i++) {
    presets[i] = static_cast<uint8_t>(
        open_position + static_cast<double>(close_position - open_position) * i / (num_presets - 1)
    );
  }

  // Map a width (meters) to the nearest preset index
  auto widthToPreset = [&](double width_m) -> int {
    uint8_t target_pos = static_cast<uint8_t>(
        255 * (1.0 - std::min(std::max(width_m, 0.0) / 0.085, 1.0))
    );
    int nearest = 0;
    int min_dist = 256;
    for (int i = 0; i < num_presets; i++) {
      int dist = std::abs(static_cast<int>(target_pos) - static_cast<int>(presets[i]));
      if (dist < min_dist) {
        min_dist = dist;
        nearest = i;
      }
    }
    return nearest;
  };

  zmq_utils::ZMQPublisher zmq_pub(pub_port);
  zmq_utils::ZMQSubscriber zmq_sub(subscriber_ip, sub_port);

  // Initialize logger
  log_utils::initialize_logger(
      config["GRIPPER_LOGGER"]["CONSOLE"]["LOGGER_NAME"].as<std::string>(),
      config["GRIPPER_LOGGER"]["CONSOLE"]["LEVEL"].as<std::string>(),
      config["GRIPPER_LOGGER"]["CONSOLE"]["USE"].as<bool>(),
      config["GRIPPER_LOGGER"]["FILE"]["LOGGER_NAME"].as<std::string>(),
      config["GRIPPER_LOGGER"]["FILE"]["LEVEL"].as<std::string>(),
      config["GRIPPER_LOGGER"]["FILE"]["USE"].as<bool>());

  try {
    // Initialize Robotiq gripper
    robotiq::Robotiq2F85 gripper(serial_port, baud_rate, slave_address);

    std::atomic_bool running{true};
    std::atomic_bool executing{false};
    std::atomic_int last_command{-1};

    struct {
      std::mutex mutex;
      robotiq::Robotiq2F85::GripperState state;
    } gripper_state{};

    struct {
      std::mutex mutex;
      FrankaGripperControlMessage control_msg;
    } gripper_cmd{};

    auto gripper_logger = log_utils::get_logger(
        config["GRIPPER_LOGGER"]["CONSOLE"]["LOGGER_NAME"].as<std::string>());

    // Log information about current gripper control
    gripper_logger->info("=== Robotiq 2F-85 Multi-Preset Gripper Controller ===");
    gripper_logger->info("Serial port: {0}, Baud: {1}, Slave: {2}", 
                        serial_port, baud_rate, slave_address);
    gripper_logger->info("State publisher rate: {0}Hz", pub_rate);
    gripper_logger->info("Open position: {0}, Close position: {1}", 
                        (int)open_position, (int)close_position);
    gripper_logger->info("Speed: {0}, Force: {1}", 
                        (int)gripper_speed, (int)gripper_force);
    gripper_logger->info("--- {0} preset levels ---", num_presets);
    for (int i = 0; i < num_presets; i++) {
      double width_mm = 85.0 * (1.0 - presets[i] / 255.0);
      gripper_logger->info("  Level {0}: pos={1}, ~{2:.1f}mm", i, (int)presets[i], width_mm);
    }
    
    // State publishing thread
    std::thread gripper_pub_thread([&]() {
      robotiq::Robotiq2F85::GripperState current_gripper_state;
      bool last_connection_status = true;
      while (running) {
        if (gripper_state.mutex.try_lock()) {
          gripper_state.state = gripper.readState();
          current_gripper_state = gripper_state.state;
          gripper_state.mutex.unlock();
        }

        // Monitor connection status changes
        bool current_connection_status = gripper.isConnected();
        if (current_connection_status != last_connection_status) {
          if (current_connection_status) {
            gripper_logger->info("Gripper connection restored");
          } else {
            gripper_logger->warn("Gripper connection lost, attempting to reconnect...");
          }
          last_connection_status = current_connection_status;
        }

        // Pack into FrankaGripperStateMessage for compatibility
        FrankaGripperStateMessage gripper_state_msg;
        gripper_state_msg.set_width(current_gripper_state.width_meters);
        gripper_state_msg.set_max_width(0.085);  // Robotiq 2F-85 max width
        gripper_state_msg.set_is_grasped(current_gripper_state.object_detected);
        gripper_state_msg.set_temperature(25);  // Robotiq doesn't provide temp
        
        std::string serialized_gripper_state_msg;
        gripper_state_msg.SerializeToString(&serialized_gripper_state_msg);
        zmq_pub.send(serialized_gripper_state_msg);
        
        std::this_thread::sleep_for(
            std::chrono::milliseconds(static_cast<int>(1. / pub_rate * 1000)));
      }
    });

    // Command subscribing thread
    std::thread gripper_sub_thread([&]() {
      while (running) {
        std::string msg;
        msg = zmq_sub.recv(false);
        FrankaGripperControlMessage control_msg;
        if (control_msg.ParseFromString(msg)) {
          if (gripper_cmd.mutex.try_lock()) {
            gripper_cmd.control_msg = control_msg;
            gripper_cmd.mutex.unlock();
          }
        }
        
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
    });

    // Activate gripper on startup
    gripper_logger->info("Activating Robotiq gripper...");
    if (gripper.activate()) {
      gripper_logger->info("Gripper activation complete");
    } else {
      gripper_logger->error("Gripper activation failed!");
      running = false;
    }
    
    // Main control loop — preset-based switching
    while (running) {
      if (executing) {
        FrankaGripperMoveMessage move_msg;
        FrankaGripperGraspMessage grasp_msg;
        FrankaGripperStopMessage stop_msg;

        FrankaGripperControlMessage last_control_msg;
        if (gripper_cmd.mutex.try_lock()) {
          last_control_msg = gripper_cmd.control_msg;
          gripper_cmd.mutex.unlock();
        } else {
          continue;
        }

        auto gripper_control = last_control_msg.control_msg();
        
        if (gripper_control.UnpackTo(&move_msg)) {
          double target_width = move_msg.width();
          int preset_idx = widthToPreset(target_width);

          if (preset_idx != last_command) {
            gripper_logger->info("Move to preset level {0} (pos={1}, width={2}m)",
                                preset_idx, (int)presets[preset_idx], target_width);
            gripper.moveTo(presets[preset_idx], gripper_speed, gripper_force);
            last_command = preset_idx;
          }
        } 
        else if (gripper_control.UnpackTo(&grasp_msg)) {
          double width = grasp_msg.width();
          int preset_idx = (width > 0.001) ? widthToPreset(width) : (num_presets - 1);

          if (preset_idx != last_command) {
            gripper_logger->info("Grasp to preset level {0} (pos={1}, width={2}m)",
                                preset_idx, (int)presets[preset_idx], width);

            uint8_t force = gripper_force;
            if (grasp_msg.force() > 0) {
              force = static_cast<uint8_t>(std::min(grasp_msg.force() / 235.0 * 255.0, 255.0));
            }

            gripper.moveTo(presets[preset_idx], gripper_speed, force);
            last_command = preset_idx;

            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            auto state = gripper.readState();
            gripper_logger->info("Grasp status: object_detected={0}, position={1}", 
                               state.object_detected, state.position);
          }
        } 
        else if (gripper_control.UnpackTo(&stop_msg)) {
          gripper_logger->info("Stop command received");
          gripper.stop();
          last_command = -1;
        } 
        else {
          gripper_logger->warn("Failed to unpack gripper control message");
        }
        
        executing = false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    
    gripper_logger->info("Shutting down gripper controller...");
    gripper_sub_thread.join();
    gripper_pub_thread.join();

  } catch (std::exception const &e) {
    auto gripper_logger = log_utils::get_logger(
        config["GRIPPER_LOGGER"]["CONSOLE"]["LOGGER_NAME"].as<std::string>());
    gripper_logger->error("Exception: {0}", e.what());
    return -1;
  }

  return 0;
}
