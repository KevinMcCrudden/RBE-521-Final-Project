#pragma once

/// @file posik.hpp
/// @brief RoMoCo-style position-level Newton inverse kinematics for the G1.

#include <array>
#include <Eigen/Dense>
#include <pinocchio/multibody/fwd.hpp>
#include "g1_controller/robot_dynamics.hpp"

/// @brief Warm-started Newton IK that drives outputs ya(q) → yd subject to
///   rigid 6-DOF contact at both feet.
///
/// @details Each tick:
///   - Initialises qfull at (real base from q_pin) + (warm-started leg pose).
///   - Iterates Newton steps that solve the 18×18 system
///     `[Jh; Jya] · v = [0; yd - ya]` until ‖yd - ya‖ < tol or max_iter.
///   - Pinocchio FK is updated at the iterated qfull during the loop.
///     Caller is responsible for restoring Pinocchio state after solve()
///     by calling `dyn.update(q_pin, dq_pin)`.
///
/// Outputs y are `[com_relmid_xyz; pitch; roll; yaw]`.
///
/// Warm-start: the converged leg pose is cached as the next tick's anchor.
/// Use `reset(stand_q)` to seed the cache before the first call.
class PosIK {
public:
    /// @brief Solver result.
    struct Result {
        std::array<double, 12> qm_des{};      ///< Desired leg joint positions (rad).
        std::array<double, 12> qmdot_des{};   ///< Desired leg joint velocities (rad/s).
        int    iterations{0};                 ///< Newton iterations consumed.
        double err_norm{0.0};                 ///< L2 norm of (yd - ya) at exit.
    };

    /// @param dyn Pinocchio wrapper (borrowed; mutated by solve()).
    explicit PosIK(RobotDynamics& dyn);

    /// @brief Seed the warm-start cache with the stand pose.
    /// @param stand_q_legs Leg joint angles for the IK stand pose.
    void reset(const std::array<double, 12>& stand_q_legs);

    /// @brief Iterate Newton steps until output convergence.
    /// @param q_pin    Current encoder-derived configuration (NQ = 19).
    /// @param yd       Desired outputs [com_relmid_xyz; pitch; roll; yaw].
    /// @param step_max Per-tick clip on |qm_des[i] - q_pin.legs[i]| (rad).
    /// @param max_iter Maximum Newton iterations.
    /// @param tol      Convergence tolerance on ‖yd - ya‖.
    Result solve(const RobotDynamics::VecNQ&        q_pin,
                 const Eigen::Matrix<double, 6, 1>& yd,
                 double                             step_max,
                 int                                max_iter = 5,
                 double                             tol      = 1e-3);

private:
    RobotDynamics&         dyn_;                     ///< Pinocchio wrapper (borrowed).
    pinocchio::FrameIndex  left_ankle_id_{0};        ///< Cached frame id for left ankle.
    pinocchio::FrameIndex  right_ankle_id_{0};       ///< Cached frame id for right ankle.
    std::array<double, 12> warm_start_legs_{};       ///< Anchor for the next solve's Newton init.
    bool                   initialized_{false};      ///< True once reset() has been called.
};
