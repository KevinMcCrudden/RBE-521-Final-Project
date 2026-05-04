/// @file joint_commands.cpp
/// @brief Pack JointTargets into a Unitree LowCmd and apply the required CRC32.
#include "g1_controller/joint_commands.hpp"
#include "common/motor_crc_hg.h"

unitree_hg::msg::LowCmd build_low_cmd(const JointTargets& targets, int mode_machine) {
    unitree_hg::msg::LowCmd cmd;

    cmd.mode_pr      = targets.mode_pr;
    cmd.mode_machine = static_cast<uint8_t>(mode_machine);

    for (int i = 0; i < G1_NUM_MOTOR; ++i) {
        cmd.motor_cmd[i].mode = 1;
        cmd.motor_cmd[i].q    = targets.motor[i].q;
        cmd.motor_cmd[i].dq   = targets.motor[i].dq;
        cmd.motor_cmd[i].kp   = targets.motor[i].kp;
        cmd.motor_cmd[i].kd   = targets.motor[i].kd;
        cmd.motor_cmd[i].tau  = targets.motor[i].tau;
    }

    get_crc(cmd);
    return cmd;
}
