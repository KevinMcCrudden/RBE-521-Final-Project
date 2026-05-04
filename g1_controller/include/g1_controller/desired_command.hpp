#pragma once

/// @file desired_command.hpp
/// @brief Operator-side velocity and mode command struct for the gait controller.

/// @brief Operator velocity and mode command forwarded to the gait controller each tick.
struct DesiredCommand {
    float vx{0.f}; ///< Forward velocity (m/s).
    float vy{0.f}; ///< Lateral velocity (m/s).
    float wz{0.f}; ///< Yaw rate (rad/s).

    /// @brief High-level controller mode.
    enum class Mode { IDLE, STAND, WALK } mode{Mode::IDLE};
};
