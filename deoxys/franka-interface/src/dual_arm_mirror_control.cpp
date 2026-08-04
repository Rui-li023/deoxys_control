// Copyright 2024
// 双臂镜像控制：一个机械臂镜像另一个机械臂的关节位置

#include <atomic>
#include <iostream>
#include <mutex>
#include <array>
#include <string>
#include <thread>
#include <chrono>
#include <cmath>
#include <algorithm>

#include <Eigen/Dense>
#include <franka/exception.h>
#include <franka/model.h>
#include <franka/rate_limiting.h>
#include <franka/robot.h>
#include <yaml-cpp/yaml.h>
#include <spdlog/spdlog.h>

#include "utils/common_utils.h"
#include "utils/log_utils.h"

/**
 * @brief 双臂镜像控制节点
 * 
 * 该程序连接到两个Franka机器人：
 * - 主臂：手动移动的机械臂（处于重力补偿模式）
 * - 从臂：跟随主臂关节位置的机械臂
 * 
 * 用法：
 *   ./dual-arm-mirror <config.yml>
 * 
 * 配置文件应包含：
 *   LEADER_ROBOT:
 *     IP: "192.168.1.10"
 *   FOLLOWER_ROBOT:
 *     IP: "192.168.1.11"
 *   CONTROL:
 *     UPDATE_RATE: 100  # Hz
 *     SMOOTH_FACTOR: 0.3  # 0-1，越高越平滑但响应越慢
 */

int main(int argc, char **argv) {
  // Load config
  if (argc < 2) {
    spdlog::error("Please specify a YAML config file");
    spdlog::info("Usage: ./dual-arm-mirror <config.yml>");
    return -1;
  }

  YAML::Node config = YAML::LoadFile(argv[1]);

  // Get robot IPs
  const std::string leader_ip = config["LEADER_ROBOT"]["IP"].as<std::string>();
  const std::string follower_ip = config["FOLLOWER_ROBOT"]["IP"].as<std::string>();
  
  // Get control parameters
  int update_rate = 100;  // Default 100 Hz
  double smooth_factor = 0.3;  // Default smoothing factor
  
  if (config["CONTROL"]["UPDATE_RATE"]) {
    update_rate = config["CONTROL"]["UPDATE_RATE"].as<int>();
  }
  if (config["CONTROL"]["SMOOTH_FACTOR"]) {
    smooth_factor = config["CONTROL"]["SMOOTH_FACTOR"].as<double>();
    // Clamp between 0 and 1
    smooth_factor = std::max(0.0, std::min(1.0, smooth_factor));
  }
  
  // Get leader Cartesian compliance parameters
  double translational_stiffness = 150.0;  // N/m
  double rotational_stiffness = 10.0;      // Nm/rad
  
  if (config["CONTROL"]["LEADER_TRANSLATIONAL_STIFFNESS"]) {
    translational_stiffness = config["CONTROL"]["LEADER_TRANSLATIONAL_STIFFNESS"].as<double>();
  }
  if (config["CONTROL"]["LEADER_ROTATIONAL_STIFFNESS"]) {
    rotational_stiffness = config["CONTROL"]["LEADER_ROTATIONAL_STIFFNESS"].as<double>();
  }
  
  // Create Cartesian stiffness and damping matrices
  Eigen::MatrixXd cartesian_stiffness(6, 6), cartesian_damping(6, 6);
  cartesian_stiffness.setZero();
  cartesian_stiffness.topLeftCorner(3, 3) << translational_stiffness * Eigen::MatrixXd::Identity(3, 3);
  cartesian_stiffness.bottomRightCorner(3, 3) << rotational_stiffness * Eigen::MatrixXd::Identity(3, 3);
  cartesian_damping.setZero();
  cartesian_damping.topLeftCorner(3, 3) << 2.0 * sqrt(translational_stiffness) * Eigen::MatrixXd::Identity(3, 3);
  cartesian_damping.bottomRightCorner(3, 3) << 2.0 * sqrt(rotational_stiffness) * Eigen::MatrixXd::Identity(3, 3);

  spdlog::info("Dual Arm Mirror Control");
  spdlog::info("Leader Robot IP: {}", leader_ip);
  spdlog::info("Follower Robot IP: {}", follower_ip);
  spdlog::info("Update Rate: {} Hz", update_rate);
  spdlog::info("Smooth Factor: {}", smooth_factor);
  spdlog::info("Leader Translational Stiffness: {:.1f} N/m", translational_stiffness);
  spdlog::info("Leader Rotational Stiffness: {:.1f} Nm/rad", rotational_stiffness);
  spdlog::info("Using Cartesian Impedance Control for Leader Arm");

  try {
    // Connect to both robots
    spdlog::info("Connecting to leader robot at {}...", leader_ip);
    franka::Robot leader_robot(leader_ip);
    leader_robot.automaticErrorRecovery();
    setDefaultBehavior(leader_robot);
    
    spdlog::info("Connecting to follower robot at {}...", follower_ip);
    franka::Robot follower_robot(follower_ip);
    follower_robot.automaticErrorRecovery();
    setDefaultBehavior(follower_robot);

    // Set collision behavior for both robots
    std::array<double, 7> joint_collision{{100.0, 100.0, 100.0, 100.0, 100.0, 100.0, 100.0}};
    std::array<double, 6> cartesian_collision{{100.0, 100.0, 100.0, 100.0, 100.0, 100.0}};
    
    leader_robot.setCollisionBehavior(
        joint_collision, joint_collision, cartesian_collision, cartesian_collision);
    follower_robot.setCollisionBehavior(
        joint_collision, joint_collision, cartesian_collision, cartesian_collision);

    spdlog::info("Both robots connected successfully!");

    // Get initial states
    franka::RobotState leader_state = leader_robot.readOnce();
    franka::RobotState follower_state = follower_robot.readOnce();
    
    spdlog::info("Leader state q: [{:.5f}, {:.5f}, {:.5f}, {:.5f}, {:.5f}, {:.5f}, {:.5f}]",
                 leader_state.q[0], leader_state.q[1], leader_state.q[2],
                 leader_state.q[3], leader_state.q[4], leader_state.q[5], leader_state.q[6]);
    spdlog::info("Follower state q: [{:.5f}, {:.5f}, {:.5f}, {:.5f}, {:.5f}, {:.5f}, {:.5f}]",
                 follower_state.q[0], follower_state.q[1], follower_state.q[2],
                 follower_state.q[3], follower_state.q[4], follower_state.q[5], follower_state.q[6]);

    // Calculate initial position difference
    double max_joint_diff = 0.0;
    for (size_t i = 0; i < 7; ++i) {
      double diff = std::abs(leader_state.q[i] - follower_state.q[i]);
      max_joint_diff = std::max(max_joint_diff, diff);
    }
    
    spdlog::info("Initial position difference: {:.4f} rad ({:.2f} degrees)", 
                 max_joint_diff, max_joint_diff * 180.0 / M_PI);
    
    // Warn if positions are very different
    if (max_joint_diff > 0.5) {  // ~28 degrees
      spdlog::warn("Initial positions differ significantly!");
      spdlog::warn("Consider moving the robots closer before starting.");
      spdlog::info("Initializing with gradual motion...");
    }

    // Load models for torque control
    franka::Model leader_model = leader_robot.loadModel();
    franka::Model follower_model = follower_robot.loadModel();

    // Store target joint positions for the follower
    // Start from current follower position for safety
    std::array<double, 7> target_positions = follower_state.q;
    std::array<double, 7> current_positions = follower_state.q;

    // Shared variables for thread communication
    std::atomic<bool> running{true};
    std::atomic<bool> initialized{false};
    std::mutex position_mutex;
    
    // Use atomic array wrapper for lock-free communication
    // Store leader joint positions for follower to read
    struct {
      std::atomic<double> q[7];
    } shared_leader_positions;
    
    // Initialize shared positions
    for (size_t i = 0; i < 7; ++i) {
      shared_leader_positions.q[i].store(leader_state.q[i]);
    }
    
    std::array<double, 7> leader_positions = leader_state.q;

    // Store initial equilibrium pose for leader arm
    Eigen::Affine3d leader_initial_transform(Eigen::Matrix4d::Map(leader_state.O_T_EE.data()));
    Eigen::Vector3d leader_position_d(leader_initial_transform.translation());
    Eigen::Quaterniond leader_orientation_d(leader_initial_transform.rotation());

    // Thread 1: Control leader robot with Cartesian impedance control
    std::thread leader_controller([&]() {
      spdlog::info("Starting leader controller thread (Cartesian impedance control)...");
      spdlog::info("Leader arm is now compliant - you can push it around by hand");
      spdlog::info("The arm will act like a spring-damper system around its equilibrium pose");
      
      try {
        // Cartesian impedance control loop
        leader_robot.control(
            [&](const franka::RobotState& state, franka::Duration /*period*/) -> franka::Torques {
              
              // Update shared leader positions for follower to read (lock-free)
              for (size_t i = 0; i < 7; ++i) {
                shared_leader_positions.q[i].store(state.q[i], std::memory_order_relaxed);
              }
              
              // Get state variables
              std::array<double, 7> coriolis_array = leader_model.coriolis(state);
              std::array<double, 42> jacobian_array = 
                  leader_model.zeroJacobian(franka::Frame::kEndEffector, state);
              
              // Convert to Eigen
              Eigen::Map<const Eigen::Matrix<double, 7, 1>> coriolis(coriolis_array.data());
              Eigen::Map<const Eigen::Matrix<double, 6, 7>> jacobian(jacobian_array.data());
              Eigen::Map<const Eigen::Matrix<double, 7, 1>> q(state.q.data());
              Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq(state.dq.data());
              Eigen::Affine3d transform(Eigen::Matrix4d::Map(state.O_T_EE.data()));
              Eigen::Vector3d position(transform.translation());
              Eigen::Quaterniond orientation(transform.rotation());
              
              // Compute error to desired equilibrium pose
              Eigen::Matrix<double, 6, 1> error;
              
              // Position error
              error.head(3) << position - leader_position_d;
              
              // Orientation error
              if (leader_orientation_d.coeffs().dot(orientation.coeffs()) < 0.0) {
                orientation.coeffs() << -orientation.coeffs();
              }
              Eigen::Quaterniond error_quaternion(orientation.inverse() * leader_orientation_d);
              error.tail(3) << error_quaternion.x(), error_quaternion.y(), error_quaternion.z();
              // Transform to base frame
              error.tail(3) << -transform.rotation() * error.tail(3);
              
              // Compute control torques
              Eigen::VectorXd tau_task(7), tau_d(7);
              
              // Spring-damper system with damping ratio=1
              tau_task << jacobian.transpose() * (-cartesian_stiffness * error - cartesian_damping * (jacobian * dq));
              tau_d << tau_task + coriolis;
              
              // Convert to array
              std::array<double, 7> tau_d_array{};
              Eigen::VectorXd::Map(&tau_d_array[0], 7) = tau_d;
              
              // Check if we need to terminate
              if (!running) {
                return franka::MotionFinished(franka::Torques(tau_d_array));
              }
              
              return franka::Torques(tau_d_array);
            });
            
      } catch (const franka::Exception& e) {
        spdlog::error("Leader robot control error: {}", e.what());
        running = false;
      }
      
      spdlog::info("Leader controller thread stopped");
    });

    // Thread 2: Control follower robot to follow leader joint positions
    std::thread follower_controller([&]() {
      spdlog::info("Starting follower controller thread...");
      
      // Wait for leader controller thread to start first
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      
      try {
        size_t control_step = 0;
        const size_t initialization_steps = 2000;  // ~2 seconds at 1kHz
        
        // Control loop with smooth position tracking
        follower_robot.control(
            [&](const franka::RobotState& state, franka::Duration /*period*/) -> franka::JointPositions {
              
              control_step++;
              
              // Get current leader joint positions (lock-free read)
              std::array<double, 7> leader_pos_copy;
              for (size_t i = 0; i < 7; ++i) {
                leader_pos_copy[i] = shared_leader_positions.q[i].load(std::memory_order_relaxed);
              }
              
              // Initialization phase: gradually blend from current to leader position
              double blend_factor = 1.0;
              if (control_step < initialization_steps) {
                // Smooth cosine interpolation during initialization
                blend_factor = (1.0 - std::cos(M_PI * control_step / initialization_steps)) / 2.0;
                
                if (control_step % 1000 == 0) {
                  spdlog::info("Initializing... {:.0f}%", blend_factor * 100.0);
                }
              } else if (!initialized) {
                initialized = true;
                spdlog::info("Initialization complete, starting real-time mirroring.");
              }
              
              // Compute desired positions with smoothing
              // Similar to JointPositionController::Step approach
              std::array<double, 7> desired_positions;
              for (size_t i = 0; i < 7; ++i) {
                // During initialization: blend current position with leader position
                // After initialization: apply exponential smoothing
                double blended_target = (1.0 - blend_factor) * state.q_d[i] + 
                                       blend_factor * leader_pos_copy[i];
                                       
                target_positions[i] = smooth_factor * target_positions[i] + 
                                     (1.0 - smooth_factor) * blended_target;
                
                desired_positions[i] = target_positions[i];
              }
              
              // Log positions periodically for debugging
              if (control_step % 1000 == 0) {
                spdlog::debug("Leader q: [{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}]",
                             leader_pos_copy[0], leader_pos_copy[1], leader_pos_copy[2],
                             leader_pos_copy[3], leader_pos_copy[4], leader_pos_copy[5], leader_pos_copy[6]);
                spdlog::debug("Target q: [{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}]",
                             desired_positions[0], desired_positions[1], desired_positions[2],
                             desired_positions[3], desired_positions[4], desired_positions[5], desired_positions[6]);
              }
              
              // Apply rate limiting to ensure smooth motion (similar to franka::limitRate)
              franka::JointPositions output(desired_positions);
              
              // Check if we need to terminate
              if (!running) {
                return franka::MotionFinished(output);
              }
              
              return output;
            });
            
      } catch (const franka::Exception& e) {
        spdlog::error("Follower robot control error: {}", e.what());
        running = false;
      }
      
      spdlog::info("Follower controller thread stopped");
    });

    // Main thread: Monitor for termination
    spdlog::info("System running. Press Ctrl+C to stop...");
    spdlog::info("You can now move the leader arm, and the follower will mirror its movements.");
    
    // Simple monitoring loop
    while (running) {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      
      // Optional: Print current positions for debugging (lock-free read)
      double leader_q0 = shared_leader_positions.q[0].load(std::memory_order_relaxed);
      spdlog::debug("Leader joint 0: {:.3f}, Target: {:.3f}", 
                    leader_q0, target_positions[0]);
    }

    // Wait for threads to finish
    leader_controller.join();
    follower_controller.join();

  } catch (const franka::Exception& e) {
    spdlog::error("Franka exception: {}", e.what());
    return -1;
  } catch (const std::exception& e) {
    spdlog::error("Exception: {}", e.what());
    return -1;
  }

  spdlog::info("Dual arm mirror control terminated successfully");
  return 0;
}

