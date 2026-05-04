#pragma once

/// @file whole_body_qp.hpp
/// @brief Clarabel-based whole-body QP for the G1. Currently informational only —
///   the standing controller uses analytical gravity comp + ankle PD instead.
///   Kept here for the upcoming walking work (Option B fallback).

#include <Eigen/Dense>
#include <clarabel.hpp>
#include "g1_controller/robot_dynamics.hpp"

/// @brief Whole-body QP for double-support standing balance.
///
/// @details Currently NOT applied to motors — the standing controller uses
///   analytical gravity comp + ankle PD instead (see GaitController). The QP
///   is computed each tick for diagnostics only and kept here for the upcoming
///   walking work (Option B fallback path described in CLAUDE.md).
///
///   Decision variables: x = [ddq(NV=18), u(NU=12), FL(3), FR(3)] — total 36.
///
///   Cost: @f$ \tfrac12 \| J_{ya} \ddot{q} + b_y - \ddot{y}^* \|^2_W + \tfrac12 \lambda \| u \|^2 @f$
///
///   Equality constraints (24 rows):
///     - Equations of motion:        D·ddq - B·u - JL_lin^T·FL - JR_lin^T·FR = -H
///     - Left-foot  no-slip (3-DOF): JL_lin·ddq = -biasL_lin
///     - Right-foot no-slip (3-DOF): JR_lin·ddq = -biasR_lin
///
///   Inequality constraints (34 rows):
///     - Friction pyramid per foot (5 rows each): Fz >= Fz_lb, |Fx| <= mu*Fz, |Fy| <= mu*Fz
///     - Torque limits (24 rows):  -tau_max <= u <= tau_max
///
///   Solved via Clarabel interior-point QP solver.
class WholeBodyQP {
public:
    static constexpr int NVAR  = 36; ///< Total decision variables: 18 ddq + 12 u + 3 FL + 3 FR.
    static constexpr int NEQ   = 24; ///< Equality constraints: 18 EOM + 3 JL_lin + 3 JR_lin.
    static constexpr int NINEQ = 34; ///< Inequality constraints: 5*2 friction cone + 12*2 torque limits.

    /// @brief PD tracking gains, weights, and constraint parameters for the QP.
    /// @details Loaded from `config/qp_gains.yaml` at launch (no rebuild required).
    struct Gains {
        double kp_com_x{20.0};       ///< COM x proportional gain (m -> rad/s^2).
        double kd_com_x{8.0};        ///< COM x derivative gain.
        double kp_com_y{20.0};       ///< COM y proportional gain.
        double kd_com_y{8.0};        ///< COM y derivative gain.
        double kp_com_z{20.0};       ///< COM z proportional gain.
        double kd_com_z{8.0};        ///< COM z derivative gain.
        double kp_pitch{50.0};       ///< Pelvis pitch proportional gain (rad -> rad/s^2).
        double kd_pitch{7.0};        ///< Pelvis pitch derivative gain.
        double kp_roll{50.0};        ///< Pelvis roll proportional gain.
        double kd_roll{7.0};         ///< Pelvis roll derivative gain.
        double w_com_x{10.0};        ///< COM x tracking weight in W.
        double w_com_y{10.0};        ///< COM y tracking weight.
        double w_com_z{0.2};         ///< COM z weight (low: z estimate is noisy without base sensors).
        double w_pitch{100.0};       ///< Pelvis pitch tracking weight.
        double w_roll{100.0};        ///< Pelvis roll tracking weight.
        double lambda{1e-4};         ///< Torque regularisation coefficient.
        double lambda_ddq{1e-4};     ///< Joint acceleration regularisation (keeps Hessian PD).
        double lambda_fric{1e-3};    ///< Horizontal GRF cost regularisation.
        double lambda_Fz{1e-4};      ///< Vertical GRF cost regularisation.
        double mu{1.0};              ///< Friction coefficient for pyramid cone constraints.
        double Fz_lb{50.0};          ///< Minimum vertical contact force per foot (N).
        double tau_max_hip{88.0};    ///< Hip pitch/roll torque limit (N·m).
        double tau_max_hip_yaw{0.0}; ///< Hip yaw torque limit (separate to prevent leg crossing).
        double tau_max_knee{139.0};  ///< Knee torque limit (N·m).
        double tau_max_ankle{50.0};  ///< Ankle pitch/roll torque limit (N·m).
    };

    WholeBodyQP();

    /// @brief Solve the QP and return the per-joint feedforward torques.
    /// @param dyn       Pinocchio model (must already be updated to current state).
    /// @param q         Generalised configuration (NQ = 19).
    /// @param dq        Generalised velocity (NV = 18).
    /// @param gains     Tracking and constraint parameters.
    /// @param com_des   Desired COM position (relative to mid-foot, world axes).
    /// @param pitch_des Desired pelvis pitch (rad).
    /// @param roll_des  Desired pelvis roll (rad).
    /// @param q_stand   Reference leg-joint posture (12 elements). Adds a soft PD-style
    ///                  posture cost to suppress anti-symmetric null-space drift.
    /// @return Leg-joint torques (12). Returns zero on solver failure.
    Eigen::Matrix<double, 12, 1> solve(
        const RobotDynamics& dyn,
        const RobotDynamics::VecNQ& q,
        const RobotDynamics::VecNV& dq,
        const Gains& gains,
        const Eigen::Vector3d& com_des,
        double pitch_des = 0.0,
        double roll_des  = 0.0,
        const Eigen::Matrix<double, 12, 1>& q_stand =
            Eigen::Matrix<double, 12, 1>::Zero());

    /// @brief Whether the most recent solve() call returned a feasible solution.
    bool lastSolveOk() const { return last_ok_; }

    /// @brief Diagnostic snapshot from the most recent solve(); printed at 1 Hz.
    struct DebugInfo {
        double u_raw_max{0.0};       ///< Largest |u| in the QP solution (N·m).
        double FL_z{0.0};            ///< Left foot vertical GRF from QP (N).
        double FR_z{0.0};            ///< Right foot vertical GRF from QP (N).
        double FL_x{0.0};            ///< Left foot fore-aft GRF (N, world axes).
        double FL_y{0.0};            ///< Left foot lateral GRF (N).
        double FR_x{0.0};            ///< Right foot fore-aft GRF (N).
        double FR_y{0.0};            ///< Right foot lateral GRF (N).
        double Fz_nom{0.0};          ///< Nominal Fz = m·g/2 per foot (N).
        double solve_time_ms{0.0};   ///< Clarabel wall-clock solve time (ms).
        Eigen::Matrix<double, 12, 1> u{Eigen::Matrix<double, 12, 1>::Zero()};        ///< Per-joint torques (N·m).
        Eigen::Matrix<double, 18, 1> ddq{Eigen::Matrix<double, 18, 1>::Zero()};      ///< Full QP joint accel solution (free-flyer + 12 legs); legs at .segment<12>(6).
        Eigen::Matrix<double, 6, 1>  H_base{Eigen::Matrix<double, 6, 1>::Zero()};    ///< EOM bias (gravity+Coriolis) on floating base rows.
        Eigen::Matrix<double, 3, 1>  biasL{Eigen::Matrix<double, 3, 1>::Zero()};     ///< Left-foot dJ/dt·dq term (m/s^2).
        Eigen::Matrix<double, 3, 1>  biasR{Eigen::Matrix<double, 3, 1>::Zero()};     ///< Right-foot dJ/dt·dq term (m/s^2).
        double ddq_pitch{0.0};       ///< Achieved base pitch acceleration ddq[4] (rad/s^2).
        double ddq_z{0.0};           ///< Achieved base z acceleration ddq[2] (m/s^2).
        double ddy_des_pitch{0.0};   ///< Desired pitch acceleration from PD law (rad/s^2).
    };
    /// @brief Read-only access to the latest solve diagnostics.
    const DebugInfo& debug() const { return debug_; }

private:
    bool                              last_ok_{false};   ///< Status of the most recent solve.
    DebugInfo                         debug_{};          ///< Latest diagnostic snapshot.
    Eigen::Matrix<double, 12, 1>      prev_u_{Eigen::Matrix<double, 12, 1>::Zero()}; ///< Previous-tick u (currently unused).

    pinocchio::FrameIndex id_L_{0};               ///< Cached frame id for left ankle roll link.
    pinocchio::FrameIndex id_R_{0};               ///< Cached frame id for right ankle roll link.
    bool frames_cached_{false};                   ///< True once frame ids resolved on first solve.
    bool fz_nom_printed_{false};                  ///< Latch for one-shot mass/Fz log line.
    bool first_solve_dumped_{false};              ///< Latch for one-shot diagnostic dump on first solve.

    clarabel::DefaultSettings<double> settings_;  ///< Clarabel solver settings (verbose=false).
    const char* last_status_str_{"Unsolved"};     ///< Stringified Clarabel status from last solve.
    int fail_count_{0};                           ///< Consecutive solve failures (rate-limits failure prints).

    /// @brief Solve min 1/2 x^T G x + g^T x  s.t.  Aeq x = beq, Aineq x <= bineq via Clarabel.
    /// @param G,g,Aeq,beq,Aineq,bineq Standard QP matrices (G must be PSD).
    /// @param[out] x             Decision-variable solution.
    /// @param[out] solve_time_ms Clarabel wall-clock solve time (ms).
    /// @return True on success, false otherwise.
    bool clarabelSolve(const Eigen::MatrixXd& G,
                       const Eigen::VectorXd& g,
                       const Eigen::MatrixXd& Aeq,
                       const Eigen::VectorXd& beq,
                       const Eigen::MatrixXd& Aineq,
                       const Eigen::VectorXd& bineq,
                       Eigen::VectorXd&       x,
                       double&                solve_time_ms);
};
