#pragma once

/// @file gravity_comp.hpp
/// @brief Stateless analytical gravity-compensation helpers for Stage 3.

#include <Eigen/Dense>
#include "g1_controller/robot_dynamics.hpp"

/// @brief Helpers that compute the per-leg gravity-compensation feedforward
///   from `g(q)` and an assumed double-support contact-force split, plus the
///   diagnostic base-row residual of the EOM bias.
namespace gravity_comp {

/// @brief Assumed contact force per foot in world frame for static balance.
///
/// @details Splits body weight evenly between the feet and adds horizontal
///   components that cancel the gravity moment about the foot contact point.
///   Returned vector is `[Fx_L, Fy_L, Fz_L, Fx_R, Fy_R, Fz_R]`.
///
/// @param mass  Total robot mass (kg).
/// @param pitch Body pitch (rad).
/// @param roll  Body roll (rad).
Eigen::Matrix<double, 6, 1> assumed_contact_force(double mass,
                                                  double pitch,
                                                  double roll);

/// @brief Per-joint gravity-comp torque: `g(q)_legs - (Jh^T · F)_legs`.
///
/// @param dyn    Pinocchio wrapper (must be updated to current state).
/// @param Jh_lin Stacked 6×NV linear contact Jacobian `[JL_lin; JR_lin]`.
/// @param F      Per-foot contact forces from `assumed_contact_force()`.
Eigen::Matrix<double, 12, 1> analytical_u_legs(
    const RobotDynamics&                dyn,
    const Eigen::Matrix<double, 6, 18>& Jh_lin,
    const Eigen::Matrix<double, 6, 1>&  F);

/// @brief Diagnostic residual of the EOM bias on the base rows.
///
/// @details `H_base - Jh_base^T · F`. Should be small in steady standing.
///   Non-zero pitch row reflects the moment we cannot apply through 3-DOF
///   translational contact alone.
Eigen::Matrix<double, 6, 1> base_residual(
    const RobotDynamics&                dyn,
    const Eigen::Matrix<double, 6, 18>& Jh_lin,
    const Eigen::Matrix<double, 6, 1>&  F);

}  // namespace gravity_comp
