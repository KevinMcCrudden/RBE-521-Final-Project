#pragma once

/// @file gait_controller.hpp
/// @brief GaitController state machine and supporting structs for the G1
///   29-DOF joint layout. The controller dispatches to Stage 1/2 ramps and
///   the Stage 3 standing balance loop (QPIK via PosIK + joint PD + QP
///   gravity-comp feedforward).

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <Eigen/Dense>

#include "g1_controller/robot_state.hpp"
#include "g1_controller/desired_command.hpp"
#include "g1_controller/kinematics.hpp"
#include "g1_controller/robot_dynamics.hpp"
#include "g1_controller/whole_body_qp.hpp"
#include "g1_controller/posik.hpp"
#include "g1_controller/stage3_diagnostics.hpp"

/// @brief Motor index enumeration for the G1 29-DOF joint layout.
/// @details Indices 0-11 are the leg joints (used by the standing controller).
///   12-28 are upper-body joints. The Pinocchio reduced model in RobotDynamics
///   locks 13-14 (waist roll/pitch) and the wrists at fixed values.
enum G1JointIndex {
    LEFT_HIP_PITCH       = 0,
    LEFT_HIP_ROLL        = 1,
    LEFT_HIP_YAW         = 2,
    LEFT_KNEE            = 3,
    LEFT_ANKLE_PITCH     = 4,
    LEFT_ANKLE_ROLL      = 5,
    RIGHT_HIP_PITCH      = 6,
    RIGHT_HIP_ROLL       = 7,
    RIGHT_HIP_YAW        = 8,
    RIGHT_KNEE           = 9,
    RIGHT_ANKLE_PITCH    = 10,
    RIGHT_ANKLE_ROLL     = 11,
    WAIST_YAW            = 12,
    WAIST_ROLL           = 13,
    WAIST_PITCH          = 14,
    LEFT_SHOULDER_PITCH  = 15,
    LEFT_SHOULDER_ROLL   = 16,
    LEFT_SHOULDER_YAW    = 17,
    LEFT_ELBOW           = 18,
    LEFT_WRIST_ROLL      = 19,
    LEFT_WRIST_PITCH     = 20,
    LEFT_WRIST_YAW       = 21,
    RIGHT_SHOULDER_PITCH = 22,
    RIGHT_SHOULDER_ROLL  = 23,
    RIGHT_SHOULDER_YAW   = 24,
    RIGHT_ELBOW          = 25,
    RIGHT_WRIST_ROLL     = 26,
    RIGHT_WRIST_PITCH    = 27,
    RIGHT_WRIST_YAW      = 28
};

/// @brief Desired state for one motor sent to the hardware each tick.
/// @details Total motor torque: @f$ \tau = k_p(q_d - q) + k_d(\dot{q}_d - \dot{q}) + \tau_{ff} @f$.
struct MotorTarget {
    float q{0.f};   ///< Desired position (rad).
    float dq{0.f};  ///< Desired velocity (rad/s).
    float kp{0.f};  ///< Position stiffness (N·m/rad).
    float kd{0.f};  ///< Velocity damping (N·m/(rad/s)).
    float tau{0.f}; ///< Feedforward torque (N·m).
};

/// @brief Desired targets for all 29 motors plus the PR/AB mode selector.
struct JointTargets {
    std::array<MotorTarget, G1_NUM_MOTOR> motor; ///< Per-motor targets indexed by G1JointIndex.
    uint8_t mode_pr{0}; ///< Hardware mode selector: 0 = PR (position-rate), 1 = AB.
};

/// @brief PD gain set passed to GaitController at construction.
/// @details Stage 1-2 use the leg/arm gains; Stage 3 uses the per-joint
///   `stage3_*` fields and the IK / analytical-balance parameters.
struct ControllerGains {
    float leg_kp{100.f};     ///< Leg position stiffness for Stages 1-2 (N·m/rad).
    float leg_kd{1.f};       ///< Leg velocity damping for Stages 1-2 (N·m/(rad/s)).
    float arm_kp{50.f};      ///< Arm position stiffness (N·m/rad).
    float arm_kd{1.f};       ///< Arm velocity damping (N·m/(rad/s)).
    float qp_kp{30.f};       ///< Legacy field; not currently applied.
    float qp_kd{3.f};        ///< Legacy field; not currently applied.
    float qp_tau_rate{10.f}; ///< Max feedforward torque change per tick (N·m); legacy.

    /// @name Stage 3 per-joint PD gains
    /// Indexed by leg joint type. Both legs use the same gain for each type.
    /// @{
    float stage3_kp_hip_pitch{500.f};   ///< Stage-3 hip pitch stiffness (N·m/rad).
    float stage3_kp_hip_roll{500.f};    ///< Stage-3 hip roll stiffness.
    float stage3_kp_hip_yaw{375.f};     ///< Stage-3 hip yaw stiffness.
    float stage3_kp_knee{375.f};        ///< Stage-3 knee stiffness.
    float stage3_kp_ankle_pitch{375.f}; ///< Stage-3 ankle pitch stiffness.
    float stage3_kp_ankle_roll{375.f};  ///< Stage-3 ankle roll stiffness.
    float stage3_kd_hip_pitch{8.f};     ///< Stage-3 hip pitch damping (N·m/(rad/s)).
    float stage3_kd_hip_roll{8.f};      ///< Stage-3 hip roll damping.
    float stage3_kd_hip_yaw{8.f};       ///< Stage-3 hip yaw damping.
    float stage3_kd_knee{8.f};          ///< Stage-3 knee damping.
    float stage3_kd_ankle_pitch{8.f};   ///< Stage-3 ankle pitch damping.
    float stage3_kd_ankle_roll{8.f};    ///< Stage-3 ankle roll damping.
    /// @}

    /// @name Stage 3 IK and analytical-balance parameters
    /// @{
    double ik_step_max{0.3};  ///< Per-tick |deltaq_legs| clip for the IK Newton step (rad).
    double balance_kp{250.0}; ///< Analytical ankle PD pitch/roll stiffness (N·m/rad).
    double balance_kd{15.0};  ///< Analytical ankle PD pitch/roll damping (N·m/(rad/s)).
    /// @}
};

/// @brief Stage-3 runtime behavior toggles, loaded from `config/debug.yaml`.
struct Stage3Behavior {
    bool use_pos_ik{true};              ///< Drive qm_des from PosIK; otherwise hold stand_q.
    bool apply_qp_u{true};              ///< Apply QP feedforward as the gravity-comp source.
    bool apply_ankle_balance_pd{false}; ///< Add analytical ankle PD on top (legacy safety net).
    bool use_warm_start_ik{false};      ///< Warm-start Newton IK from prev qm_des; else re-anchor at stand_q each tick.
};

/// @brief ROS-free control logic called at 500 Hz by the ROS node.
///
/// @details Implements a three-stage state machine:
///   - **Stage 1** (0-3 s): Blend joint positions from current pose -> zero.
///   - **Stage 2** (3-6 s): Interpolate zero -> IK stand pose with PoE per-leg gravity comp.
///   - **Stage 3** (6 s+): RoMoCo-style QPIK. PosIK Newton solve produces qm_des
///     each tick; joint PD around qm_des plus QP gravity-comp feedforward
///     drive the motors. Optional analytical ankle PD safety net.
class GaitController {
public:
    /// @param gains       Per-stage PD gains and IK / balance parameters.
    /// @param urdf_path   Absolute path to the full 29-DOF URDF (loaded by Pinocchio).
    /// @param qp_gains    QP tracking/constraint parameters.
    /// @param behavior    Stage 3 runtime flags from `debug.yaml`.
    /// @param debug_flags Stage 3 logging flags from `debug.yaml`.
    GaitController(const ControllerGains&            gains,
                   const std::string&                urdf_path,
                   const WholeBodyQP::Gains&         qp_gains    = {},
                   const Stage3Behavior&             behavior    = {},
                   const Stage3Diagnostics::Flags&   debug_flags = {});

    /// @brief Advance one control tick and return targets for all 29 motors.
    /// @param state Current sensor snapshot from the lowstate subscriber.
    /// @param dt    Elapsed time since the last tick (s).
    /// @param cmd   Operator velocity and mode command (reserved for walking).
    JointTargets step(const RobotState&     state,
                      double                dt,
                      const DesiredCommand& cmd = DesiredCommand{});

private:
    /// @brief One-time initialisation: solve the IK stand pose for both legs.
    void initialise_stand_pose();

    /// @brief Stage 1 (0-3 s): blend each motor from the encoder pose to zero.
    void stage1_blend_to_zero(JointTargets& targets, const RobotState& state) const;

    /// @brief Stage 2 (3-6 s): ramp legs to stand_q with PoE per-leg gravity comp.
    void stage2_ramp_to_stand(JointTargets& targets) const;

    /// @brief Stage 3 (6 s+): standing balance via PosIK + joint PD + QP gravity comp.
    void stage3_balance(JointTargets& targets, const RobotState& state, double dt);

    /// @brief Build the Pinocchio configuration vector from encoder and IMU data.
    RobotDynamics::VecNQ build_pin_q(const RobotState& state) const;

    /// @brief Build the Pinocchio velocity vector from encoder and gyro data.
    RobotDynamics::VecNV build_pin_dq(const RobotState& state) const;

    /// @brief Saturate @p v to [@p lo, @p hi].
    static double clamp(double v, double lo, double hi);

    ControllerGains   gains_;     ///< Per-stage PD gains and IK/balance parameters.
    Stage3Behavior    behavior_;  ///< Stage 3 runtime toggles.
    double            time_{0.0}; ///< Cumulative seconds since controller start.

    static constexpr double kZeroDuration  = 3.0; ///< Stage 1 duration (s).
    static constexpr double kStandDuration = 3.0; ///< Stage 2 duration (s).

    bool                  initialised_{false};   ///< True once IK stand pose has been computed.
    std::array<float, 12> stand_q_{};            ///< IK stand pose for leg joints 0-11 (rad).
    LegKinematics         kin_L_{true};          ///< Left-leg PoE kinematics for Stage 2.
    LegKinematics         kin_R_{false};         ///< Right-leg PoE kinematics for Stage 2.

    RobotDynamics         robot_dyn_;            ///< Pinocchio reduced-model wrapper.
    WholeBodyQP           wbc_;                  ///< Clarabel QP for gravity-comp feedforward.
    WholeBodyQP::Gains    wbc_gains_;            ///< QP tracking/constraint parameters.
    PosIK                 posik_;                ///< Newton IK driving qm_des each tick.
    Stage3Diagnostics     diag_;                 ///< Stage 3 1 Hz status logger.

    bool              wbc_initialised_{false};   ///< True once Stage-3 setpoints latched.
    double            stage3_start_time_{0.0};   ///< Wall time (s, controller-relative) when Stage 3 first ran. Used for the gain/FF blend ramp.
    Eigen::Vector3d   com_des_{0.0, 0.0, 0.0};   ///< COM desired position (rel. mid-foot, world axes).
    double            pelvis_z_{0.78};           ///< Nominal pelvis height for the Pinocchio q vector (m).

    std::array<double, 12> qm_des_{};            ///< Latest desired leg pose from PosIK (rad).
    std::array<double, 12> qmdot_des_{};         ///< Latest desired leg velocity (rad/s).
};
