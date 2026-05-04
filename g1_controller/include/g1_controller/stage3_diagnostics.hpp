#pragma once

/// @file stage3_diagnostics.hpp
/// @brief Stage-3 1 Hz diagnostic logger with per-block flags.

#include <Eigen/Dense>
#include "g1_controller/robot_dynamics.hpp"
#include "g1_controller/whole_body_qp.hpp"

/// @brief Per-tick frame data used by the diagnostic prints.
///
/// @details The Stage-3 controller fills this struct each tick and passes it
///   to Stage3Diagnostics::update(); the logger then emits each enabled
///   block when the interval timer expires.
struct Stage3Frame {
    double                            t{0.0};                  ///< Cumulative seconds since controller start.
    double                            pitch{0.0};              ///< Body pitch from IMU (rad).
    double                            roll{0.0};               ///< Body roll from IMU (rad).
    Eigen::Vector3d                   com{Eigen::Vector3d::Zero()}; ///< COM in world frame (m).

    Eigen::Matrix<double, 6, 1>       F{Eigen::Matrix<double, 6, 1>::Zero()};          ///< Assumed per-foot contact force (world frame).
    Eigen::Matrix<double, 6, 1>       base_resid{Eigen::Matrix<double, 6, 1>::Zero()}; ///< EOM bias residual on base rows.
    RobotDynamics::VecNV              gravity_full{RobotDynamics::VecNV::Zero()};      ///< Pinocchio g(q) (NV = 18).
    Eigen::Matrix<double, 12, 1>      u_qp{Eigen::Matrix<double, 12, 1>::Zero()};      ///< QP feedforward torques.
    Eigen::Matrix<double, 12, 1>      u_grav_analytical{Eigen::Matrix<double, 12, 1>::Zero()}; ///< Analytical reference.
    Eigen::Matrix<double, 12, 1>      u_gcomp{Eigen::Matrix<double, 12, 1>::Zero()};   ///< Final commanded leg torques.

    double                            Fz_target_each{0.0};     ///< Nominal Fz per foot = m·g/2 (N).

    double                            posik_max_step{0.0};     ///< max |qm_des - q_pin.legs| (rad).
    double                            posik_max_drift{0.0};    ///< max |qm_des - stand_q| (rad).
    double                            pitch_err{0.0};          ///< IMU pitch (rad) — convergence proxy.
    int                               posik_iter{0};           ///< Newton iterations consumed.
    double                            posik_err_norm{0.0};     ///< ‖yd - ya‖ at IK exit.

    bool                              ankle_pd_on{false};      ///< Mode line: analytical ankle PD active.
    bool                              qp_u_on{true};           ///< Mode line: QP u applied as feedforward.
    bool                              posik_on{true};          ///< Mode line: PosIK driving qm_des.

    const WholeBodyQP::DebugInfo*     qp_debug{nullptr};       ///< Pointer to the QP's last-solve debug info.
    bool                              qp_solve_ok{false};      ///< QP solve status.
};

/// @brief Stage-3 status logger. Throttles to a configurable interval and
///   gates each block (gcomp / qp / b0 / posik / mode) by an independent
///   on/off flag, all loaded from `config/debug.yaml`.
class Stage3Diagnostics {
public:
    /// @brief Per-block enable flags + interval.
    struct Flags {
        bool   gcomp{true};      ///< [gcomp] block: contact force, base resid, g(q), u_gc.
        bool   qp{true};         ///< [QP] block: pitch/roll/COM, GRF, QP u, ddq, EOM.
        bool   b0{true};         ///< [B0] block: u_qp vs u_grav, Fz imbalance.
        bool   posik{true};      ///< [PosIK] block: |qm-q|, |qm-stand|, iter, ‖err‖.
        bool   mode{true};       ///< Mode line: which Stage-3 paths are active.
        double interval_s{1.0};  ///< Print period (s); 0 disables all output.
    };

    explicit Stage3Diagnostics(const Flags& flags);

    /// @brief Advance the timer and print enabled blocks if the interval elapsed.
    /// @param dt    Tick period (s).
    /// @param frame Per-tick controller state to log.
    void update(double dt, const Stage3Frame& frame);

private:
    Flags  flags_;
    double timer_{0.0};
};
