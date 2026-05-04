#pragma once

/// @file joint_commands.hpp
/// @brief LowCmd packing helper: converts JointTargets into a CRC-validated Unitree LowCmd.

#include "g1_controller/gait_controller.hpp"
#include "unitree_hg/msg/low_cmd.hpp"

/// @brief Pack joint targets into a Unitree LowCmd and fill the required CRC field.
/// @param targets Desired position, velocity, stiffness, damping, and feedforward torque for every motor.
/// @param mode_machine Hardware mode-machine state to echo back in the command.
/// @return Ready-to-publish LowCmd with all fields and CRC populated.
unitree_hg::msg::LowCmd build_low_cmd(const JointTargets& targets, int mode_machine);
