/*****************************************************************
 Copyright (c) 2020, Unitree Robotics.Co.Ltd. All rights reserved.
******************************************************************/

#ifndef _MOTOR_CRC_H_
#define _MOTOR_CRC_H_

#include <stdint.h>
#include <array>
#include "rclcpp/rclcpp.hpp"
#include "unitree_hg/msg/low_cmd.hpp"
#include "unitree_hg/msg/motor_cmd.hpp"

/// @brief Raw motor command layout used for CRC computation.
typedef struct {
    uint8_t  mode;        ///< Desired working mode.
    float    q;           ///< Desired angle (rad).
    float    dq;          ///< Desired velocity (rad/s).
    float    tau;         ///< Desired output torque (N·m).
    float    Kp;          ///< Position stiffness (N·m/rad).
    float    Kd;          ///< Velocity damping (N·m/(rad/s)).
    uint32_t reserve = 0; ///< Reserved padding.
} MotorCmd;

/// @brief Raw low-command layout used for CRC computation.
typedef struct {
    uint8_t                  modePr;       ///< PR/AB mode selector.
    uint8_t                  modeMachine;  ///< Hardware mode-machine state.
    std::array<MotorCmd, 35> motorCmd;     ///< Per-motor commands (35 slots for all G1 joints).
    std::array<uint32_t, 4>  reserve;      ///< Reserved padding.
    uint32_t                 crc;          ///< CRC32 checksum.
} LowCmd;

/// @brief Compute CRC32 over @p len 32-bit words starting at @p ptr.
uint32_t crc32_core(uint32_t* ptr, uint32_t len);

/// @brief Fill the @c crc field of @p msg using the Unitree CRC32 algorithm.
void get_crc(unitree_hg::msg::LowCmd& msg);

#endif
