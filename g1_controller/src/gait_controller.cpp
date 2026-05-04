/// @file gait_controller.cpp
/// @brief State-machine implementation of the three-stage G1 gait controller.
///
/// @details Stage-3 standing balance is a thin orchestration around three
///   helper modules: PosIK (Newton inverse kinematics for qm_des), the
///   gravity_comp namespace (analytical Jh^T·F feedforward), and
///   Stage3Diagnostics (1 Hz status logging). The QP solve and joint-PD
///   torque assembly happen inline; everything else is delegated.
#include "g1_controller/gait_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include "g1_controller/gravity_comp.hpp"

GaitController::GaitController(const ControllerGains&          gains,
                               const std::string&              urdf_path,
                               const WholeBodyQP::Gains&       qp_gains,
                               const Stage3Behavior&           behavior,
                               const Stage3Diagnostics::Flags& debug_flags)
    : gains_(gains),
      behavior_(behavior),
      robot_dyn_(urdf_path),
      wbc_gains_(qp_gains),
      posik_(robot_dyn_),
      diag_(debug_flags) {}

double GaitController::clamp(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

RobotDynamics::VecNQ GaitController::build_pin_q(const RobotState& state) const {
    RobotDynamics::VecNQ q;
    q[0] = 0.0;
    q[1] = 0.0;
    q[2] = pelvis_z_;
    Eigen::Quaterniond quat(state.imu.quaternion[0],
                            state.imu.quaternion[1],
                            state.imu.quaternion[2],
                            state.imu.quaternion[3]);
    if (quat.norm() < 1e-6)
        quat = Eigen::Quaterniond::Identity();
    else
        quat.normalize();
    q[3] = quat.x();
    q[4] = quat.y();
    q[5] = quat.z();
    q[6] = quat.w();
    for (int i = 0; i < 12; ++i)
        q[7 + i] = static_cast<double>(state.motor[i].q);
    return q;
}

RobotDynamics::VecNV GaitController::build_pin_dq(const RobotState& state) const {
    RobotDynamics::VecNV dq;
    dq[0] = 0.0;
    dq[1] = 0.0;
    dq[2] = 0.0;
    dq[3] = static_cast<double>(state.imu.gyroscope[0]);
    dq[4] = static_cast<double>(state.imu.gyroscope[1]);
    dq[5] = static_cast<double>(state.imu.gyroscope[2]);
    for (int i = 0; i < 12; ++i)
        dq[6 + i] = static_cast<double>(state.motor[i].dq);
    return dq;
}

void GaitController::initialise_stand_pose() {
    LegJoints guess_L{0.f,  0.022f, 0.f, 0.01f, 0.f, 0.f};
    LegJoints guess_R{0.f, -0.022f, 0.f, 0.01f, 0.f, 0.f};

    LegJoints jL = kin_L_.solve_ik(Vec3(0.f,  STAND_Y_HALF, STAND_Z), 0.f, guess_L, 0.05f, 50);
    LegJoints jR = kin_R_.solve_ik(Vec3(0.f, -STAND_Y_HALF, STAND_Z), 0.f, guess_R, 0.05f, 50);
    kin_L_.level_foot(jL);
    kin_R_.level_foot(jR);

    stand_q_[LEFT_HIP_PITCH]    = jL.hip_pitch;
    stand_q_[LEFT_HIP_ROLL]     = jL.hip_roll;
    stand_q_[LEFT_HIP_YAW]      = jL.hip_yaw;
    stand_q_[LEFT_KNEE]         = jL.knee;
    stand_q_[LEFT_ANKLE_PITCH]  = jL.ankle_pitch;
    stand_q_[LEFT_ANKLE_ROLL]   = jL.ankle_roll;
    stand_q_[RIGHT_HIP_PITCH]   = jR.hip_pitch;
    stand_q_[RIGHT_HIP_ROLL]    = jR.hip_roll;
    stand_q_[RIGHT_HIP_YAW]     = jR.hip_yaw;
    stand_q_[RIGHT_KNEE]        = jR.knee;
    stand_q_[RIGHT_ANKLE_PITCH] = jR.ankle_pitch;
    stand_q_[RIGHT_ANKLE_ROLL]  = jR.ankle_roll;

    std::printf("[GaitController] IK stand pose (leg joints 0–11):\n");
    std::printf("  L: hp=%+.3f hr=%+.3f hy=%+.3f kn=%+.3f ap=%+.3f ar=%+.3f\n",
                jL.hip_pitch, jL.hip_roll, jL.hip_yaw,
                jL.knee, jL.ankle_pitch, jL.ankle_roll);
    std::printf("  R: hp=%+.3f hr=%+.3f hy=%+.3f kn=%+.3f ap=%+.3f ar=%+.3f\n",
                jR.hip_pitch, jR.hip_roll, jR.hip_yaw,
                jR.knee, jR.ankle_pitch, jR.ankle_roll);

    initialised_ = true;
}

void GaitController::stage1_blend_to_zero(JointTargets&     targets,
                                          const RobotState& state) const {
    const double ratio = clamp(time_ / kZeroDuration, 0.0, 1.0);
    for (int i = 0; i < G1_NUM_MOTOR; ++i)
        targets.motor[i].q = static_cast<float>((1.0 - ratio) * state.motor[i].q);
}

void GaitController::stage2_ramp_to_stand(JointTargets& targets) const {
    const double ratio = clamp((time_ - kZeroDuration) / kStandDuration, 0.0, 1.0);

    for (int i = 0; i < 12; ++i) {
        targets.motor[i].q  = static_cast<float>(ratio * stand_q_[i]);
        targets.motor[i].dq = static_cast<float>(stand_q_[i] / kStandDuration);
    }
    targets.motor[LEFT_SHOULDER_PITCH] .q  = static_cast<float>(ratio *  0.20f);
    targets.motor[LEFT_SHOULDER_ROLL]  .q  = static_cast<float>(ratio *  0.35f);
    targets.motor[LEFT_ELBOW]          .q  = static_cast<float>(ratio *  1.00f);
    targets.motor[RIGHT_SHOULDER_PITCH].q  = static_cast<float>(ratio *  0.20f);
    targets.motor[RIGHT_SHOULDER_ROLL] .q  = static_cast<float>(ratio * -0.35f);
    targets.motor[RIGHT_ELBOW]         .q  = static_cast<float>(ratio *  1.00f);
    targets.motor[LEFT_SHOULDER_PITCH] .dq = static_cast<float>( 0.20f / kStandDuration);
    targets.motor[LEFT_SHOULDER_ROLL]  .dq = static_cast<float>( 0.35f / kStandDuration);
    targets.motor[LEFT_ELBOW]          .dq = static_cast<float>( 1.00f / kStandDuration);
    targets.motor[RIGHT_SHOULDER_PITCH].dq = static_cast<float>( 0.20f / kStandDuration);
    targets.motor[RIGHT_SHOULDER_ROLL] .dq = static_cast<float>(-0.35f / kStandDuration);
    targets.motor[RIGHT_ELBOW]         .dq = static_cast<float>( 1.00f / kStandDuration);

    LegJoints jL_cmd, jR_cmd;
    jL_cmd = {targets.motor[LEFT_HIP_PITCH]  .q, targets.motor[LEFT_HIP_ROLL]  .q,
              targets.motor[LEFT_HIP_YAW]    .q, targets.motor[LEFT_KNEE]      .q,
              targets.motor[LEFT_ANKLE_PITCH] .q, targets.motor[LEFT_ANKLE_ROLL].q};
    jR_cmd = {targets.motor[RIGHT_HIP_PITCH]  .q, targets.motor[RIGHT_HIP_ROLL]  .q,
              targets.motor[RIGHT_HIP_YAW]    .q, targets.motor[RIGHT_KNEE]      .q,
              targets.motor[RIGHT_ANKLE_PITCH] .q, targets.motor[RIGHT_ANKLE_ROLL].q};

    const Vec6 gcL = kin_L_.gravity_torques(jL_cmd);
    const Vec6 gcR = kin_R_.gravity_torques(jR_cmd);
    targets.motor[LEFT_HIP_PITCH]    .tau = gcL[0];
    targets.motor[LEFT_HIP_ROLL]     .tau = gcL[1];
    targets.motor[LEFT_HIP_YAW]      .tau = gcL[2];
    targets.motor[LEFT_KNEE]         .tau = gcL[3];
    targets.motor[LEFT_ANKLE_PITCH]  .tau = gcL[4];
    targets.motor[LEFT_ANKLE_ROLL]   .tau = gcL[5];
    targets.motor[RIGHT_HIP_PITCH]   .tau = gcR[0];
    targets.motor[RIGHT_HIP_ROLL]    .tau = gcR[1];
    targets.motor[RIGHT_HIP_YAW]     .tau = gcR[2];
    targets.motor[RIGHT_KNEE]        .tau = gcR[3];
    targets.motor[RIGHT_ANKLE_PITCH] .tau = gcR[4];
    targets.motor[RIGHT_ANKLE_ROLL]  .tau = gcR[5];
}

void GaitController::stage3_balance(JointTargets&     targets,
                                    const RobotState& state,
                                    double            dt) {
    const auto q_pin  = build_pin_q(state);
    const auto dq_pin = build_pin_dq(state);
    robot_dyn_.update(q_pin, dq_pin);

    const auto JL_full = robot_dyn_.frameJacobian(robot_dyn_.frameId("left_ankle_roll_link"));
    const auto JR_full = robot_dyn_.frameJacobian(robot_dyn_.frameId("right_ankle_roll_link"));
    Eigen::Matrix<double, 6, 18> Jh_lin;
    Jh_lin.topRows(3)    = JL_full.topRows(3);
    Jh_lin.bottomRows(3) = JR_full.topRows(3);

    if (!wbc_initialised_) {
        const Eigen::Vector3d com_init = robot_dyn_.comPosition();
        const Eigen::Vector3d foot_L   = robot_dyn_.framePosition(robot_dyn_.frameId("left_ankle_roll_link"));
        const Eigen::Vector3d foot_R   = robot_dyn_.framePosition(robot_dyn_.frameId("right_ankle_roll_link"));
        com_des_ = com_init - 0.5 * (foot_L + foot_R);
        com_des_.x() = 0.0;
        com_des_.y() = 0.0;
        std::printf("[GaitController] QP init: com_des(rel mid-foot)=[%.3f, %.3f, %.3f]\n",
                    com_des_.x(), com_des_.y(), com_des_.z());

        std::array<double, 12> stand_q_d;
        for (int i = 0; i < 12; ++i) {
            stand_q_d[i]   = static_cast<double>(stand_q_[i]);
            qm_des_[i]     = stand_q_d[i];
            qmdot_des_[i]  = 0.0;
        }
        posik_.reset(stand_q_d);
        stage3_start_time_ = time_;
        wbc_initialised_ = true;
    }

    Eigen::Matrix<double, 12, 1> q_stand_eig;
    for (int i = 0; i < 12; ++i)
        q_stand_eig[i] = static_cast<double>(stand_q_[i]);

    const Eigen::Matrix<double, 12, 1> u_qp =
        wbc_.solve(robot_dyn_, q_pin, dq_pin, wbc_gains_, com_des_,
                   0.0, 0.0, q_stand_eig);

    PosIK::Result ik;
    if (behavior_.use_pos_ik) {
        if (!behavior_.use_warm_start_ik) {
            std::array<double, 12> stand_q_d;
            for (int i = 0; i < 12; ++i)
                stand_q_d[i] = static_cast<double>(stand_q_[i]);
            posik_.reset(stand_q_d);
        }

        Eigen::Matrix<double, 6, 1> yd;
        yd << com_des_.x(), com_des_.y(), com_des_.z(), 0.0, 0.0, 0.0;

        ik = posik_.solve(q_pin, yd, gains_.ik_step_max);
        robot_dyn_.update(q_pin, dq_pin);

        qm_des_    = ik.qm_des;
        qmdot_des_ = ik.qmdot_des;
    } else {
        for (int i = 0; i < 12; ++i) {
            qm_des_[i]    = static_cast<double>(stand_q_[i]);
            qmdot_des_[i] = 0.0;
        }
    }

    const float kJointKP[6] = {
        gains_.stage3_kp_hip_pitch, gains_.stage3_kp_hip_roll,
        gains_.stage3_kp_hip_yaw,   gains_.stage3_kp_knee,
        gains_.stage3_kp_ankle_pitch, gains_.stage3_kp_ankle_roll,
    };
    const float kJointKD[6] = {
        gains_.stage3_kd_hip_pitch, gains_.stage3_kd_hip_roll,
        gains_.stage3_kd_hip_yaw,   gains_.stage3_kd_knee,
        gains_.stage3_kd_ankle_pitch, gains_.stage3_kd_ankle_roll,
    };

    const double pitch_imu = static_cast<double>(state.imu.rpy[1]);
    const double roll_imu  = static_cast<double>(state.imu.rpy[0]);

    const Eigen::Matrix<double, 6, 1> F =
        gravity_comp::assumed_contact_force(robot_dyn_.totalMass(), pitch_imu, roll_imu);
    const Eigen::Matrix<double, 12, 1> u_grav_analytical =
        gravity_comp::analytical_u_legs(robot_dyn_, Jh_lin, F);

    Eigen::Matrix<double, 12, 1> u_gcomp =
        behavior_.apply_qp_u ? u_qp : u_grav_analytical;

    if (behavior_.apply_ankle_balance_pd) {
        const double dpitch = static_cast<double>(state.imu.gyroscope[1]);
        const double droll  = static_cast<double>(state.imu.gyroscope[0]);
        const double tau_pitch_corr = gains_.balance_kp * pitch_imu + gains_.balance_kd * dpitch;
        const double tau_roll_corr  = gains_.balance_kp * roll_imu  + gains_.balance_kd * droll;
        u_gcomp[4]  += tau_pitch_corr;
        u_gcomp[10] += tau_pitch_corr;
        u_gcomp[5]  += tau_roll_corr;
        u_gcomp[11] += tau_roll_corr;
    }

    constexpr double kStage3BlendDuration = 2.0;
    const double blend = std::min(1.0,
        std::max(0.0, (time_ - stage3_start_time_) / kStage3BlendDuration));
    const float blend_f = static_cast<float>(blend);
    const float one_minus_blend = 1.0f - blend_f;

    for (int i = 0; i < 12; ++i) {
        const int joint_in_leg = i % 6;
        targets.motor[i].kp  = one_minus_blend * gains_.leg_kp + blend_f * kJointKP[joint_in_leg];
        targets.motor[i].kd  = one_minus_blend * gains_.leg_kd + blend_f * kJointKD[joint_in_leg];
        targets.motor[i].q   = one_minus_blend * stand_q_[i] + blend_f * static_cast<float>(qm_des_[i]);
        targets.motor[i].dq  = blend_f * static_cast<float>(qmdot_des_[i]);
        targets.motor[i].tau = blend_f * static_cast<float>(u_gcomp[i]);
    }

    targets.motor[LEFT_SHOULDER_PITCH] .q =  0.20f;
    targets.motor[LEFT_SHOULDER_ROLL]  .q =  0.35f;
    targets.motor[LEFT_ELBOW]          .q =  1.00f;
    targets.motor[RIGHT_SHOULDER_PITCH].q =  0.20f;
    targets.motor[RIGHT_SHOULDER_ROLL] .q = -0.35f;
    targets.motor[RIGHT_ELBOW]         .q =  1.00f;

    Stage3Frame frame;
    frame.t                 = time_;
    frame.pitch             = pitch_imu;
    frame.roll              = roll_imu;
    frame.com               = robot_dyn_.comPosition();
    frame.F                 = F;
    frame.base_resid        = gravity_comp::base_residual(robot_dyn_, Jh_lin, F);
    frame.gravity_full      = robot_dyn_.gravity();
    frame.u_qp              = u_qp;
    frame.u_grav_analytical = u_grav_analytical;
    frame.u_gcomp           = u_gcomp;
    frame.Fz_target_each    = 0.5 * robot_dyn_.totalMass() * 9.81;

    double posik_max_step = 0.0, posik_max_drift = 0.0;
    for (int i = 0; i < 12; ++i) {
        posik_max_step  = std::max(posik_max_step,
                                   std::abs(qm_des_[i] - q_pin[7 + i]));
        posik_max_drift = std::max(posik_max_drift,
                                   std::abs(qm_des_[i] - static_cast<double>(stand_q_[i])));
    }
    frame.posik_max_step  = posik_max_step;
    frame.posik_max_drift = posik_max_drift;
    frame.pitch_err       = std::asin(2.0 * (q_pin[6] * q_pin[4] - q_pin[5] * q_pin[3]));
    frame.posik_iter      = ik.iterations;
    frame.posik_err_norm  = ik.err_norm;

    frame.ankle_pd_on = behavior_.apply_ankle_balance_pd;
    frame.qp_u_on     = behavior_.apply_qp_u;
    frame.posik_on    = behavior_.use_pos_ik;
    frame.qp_debug    = &wbc_.debug();
    frame.qp_solve_ok = wbc_.lastSolveOk();

    diag_.update(dt, frame);
}

JointTargets GaitController::step(const RobotState&     state,
                                  double                dt,
                                  const DesiredCommand& cmd) {
    (void)cmd;

    if (!initialised_)
        initialise_stand_pose();

    time_ += dt;

    JointTargets targets;
    targets.mode_pr = 0;
    for (int i = 0; i < G1_NUM_MOTOR; ++i) {
        targets.motor[i].kp  = (i < 12) ? gains_.leg_kp : gains_.arm_kp;
        targets.motor[i].kd  = (i < 12) ? gains_.leg_kd : gains_.arm_kd;
        targets.motor[i].q   = 0.f;
        targets.motor[i].dq  = 0.f;
        targets.motor[i].tau = 0.f;
    }

    if (time_ < kZeroDuration) {
        stage1_blend_to_zero(targets, state);
    } else if (time_ < kZeroDuration + kStandDuration) {
        stage2_ramp_to_stand(targets);
    } else {
        stage3_balance(targets, state, dt);
    }

    return targets;
}
