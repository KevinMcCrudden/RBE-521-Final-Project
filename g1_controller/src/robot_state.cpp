/// @file robot_state.cpp
/// @brief Implementation of RobotState::update — copies a LowState ROS message into the local snapshot.
#include "g1_controller/robot_state.hpp"

void RobotState::update(const unitree_hg::msg::LowState::SharedPtr& msg) {
    mode_machine = static_cast<int>(msg->mode_machine);

    for (int i = 0; i < G1_NUM_MOTOR; ++i) {
        motor[i].q       = msg->motor_state[i].q;
        motor[i].dq      = msg->motor_state[i].dq;
        motor[i].ddq     = msg->motor_state[i].ddq;
        motor[i].tau_est = msg->motor_state[i].tau_est;
    }

    for (int i = 0; i < 3; ++i) {
        imu.rpy[i]           = msg->imu_state.rpy[i];
        imu.gyroscope[i]     = msg->imu_state.gyroscope[i];
        imu.accelerometer[i] = msg->imu_state.accelerometer[i];
    }
    for (int i = 0; i < 4; ++i) {
        imu.quaternion[i] = msg->imu_state.quaternion[i];
    }
}
