#pragma once

/// @file robot_state.hpp
/// @brief Per-tick sensor snapshot (per-motor + IMU) populated from a Unitree LowState message.

#include <array>
#include "unitree_hg/msg/low_state.hpp"

constexpr int G1_NUM_MOTOR = 29; ///< Total number of actuated joints on the G1.

/// @brief Feedback from a single motor for one control tick.
struct MotorState {
    float q{0.f};       ///< Position (rad).
    float dq{0.f};      ///< Velocity (rad/s).
    float ddq{0.f};     ///< Acceleration (rad/s²).
    float tau_est{0.f}; ///< Estimated output torque (N·m).
};

/// @brief IMU data from the pelvis-mounted sensor.
struct IMUState {
    float rpy[3]{};           ///< Roll, pitch, yaw (rad).
    float quaternion[4]{};    ///< Body orientation as [w, x, y, z].
    float gyroscope[3]{};     ///< Angular velocity in body frame (rad/s).
    float accelerometer[3]{}; ///< Linear acceleration in body frame (m/s²).
};

/// @brief Aggregated sensor snapshot for one control tick.
struct RobotState {
    std::array<MotorState, G1_NUM_MOTOR> motor; ///< Per-joint feedback (indexed by G1JointIndex).
    IMUState imu;                                ///< Pelvis IMU feedback.
    int mode_machine{0};                         ///< Hardware mode-machine state echoed from LowState.

    /// @brief Populate all fields from a Unitree LowState ROS2 message.
    /// @param msg Incoming low-state message from the robot or simulator.
    void update(const unitree_hg::msg::LowState::SharedPtr& msg);
};
