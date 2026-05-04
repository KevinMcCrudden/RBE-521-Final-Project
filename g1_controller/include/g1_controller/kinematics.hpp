#pragma once

/// @file kinematics.hpp
/// @brief Per-leg Product-of-Exponentials kinematics (FK, DLS IK, body Jacobian,
///   per-leg gravity comp) and a whole-body COM helper used by Stages 1-2.

#include <Eigen/Dense>
#include <array>
#include <cmath>

using Vec3 = Eigen::Vector3f;                  ///< 3-D position or vector (float).
using Mat3 = Eigen::Matrix3f;                  ///< 3×3 rotation matrix (float).
using SE3  = Eigen::Matrix4f;                  ///< 4×4 homogeneous transform (float).
using Vec6 = Eigen::Matrix<float, 6, 1>;       ///< 6-D wrench or screw (float).
using Jac3 = Eigen::Matrix<float, 3, 6>;       ///< 3×6 position Jacobian (float).

static constexpr float HIP_LATERAL_HALF = 0.0645f; ///< Half hip-to-hip lateral distance (m).
static constexpr float STAND_Z          = -0.630f;  ///< Foot z in hip-pitch frame for the light-crouch stand pose (m).
static constexpr float STAND_Y_HALF     =  0.065f;  ///< Foot y half-width for the stand pose (m).

/// @brief Six revolute joint angles for one G1 leg.
struct LegJoints {
    float hip_pitch{0.f};   ///< Hip pitch (rad).
    float hip_roll{0.f};    ///< Hip roll (rad).
    float hip_yaw{0.f};     ///< Hip yaw (rad).
    float knee{0.f};        ///< Knee flexion (rad).
    float ankle_pitch{0.f}; ///< Ankle pitch (rad).
    float ankle_roll{0.f};  ///< Ankle roll (rad).
};

/// @brief Product-of-Exponentials FK, DLS IK, Jacobians, and per-leg gravity compensation for one G1 leg.
/// @details Used by Stages 1-2 to compute the IK stand pose and per-leg gravity torques.
///   The Stage-3 standing controller uses Pinocchio's full-body g(q) instead, since
///   gravity_torques() here only accounts for the leg's own 6-link mass and ignores
///   the upper body that the leg has to support.
class LegKinematics {
public:
    /// @param left @c true for the left leg, @c false for the right.
    explicit LegKinematics(bool left);

    /// @brief Foot position in the hip-pitch frame.
    Vec3 fk(const LegJoints& q) const;

    /// @brief Full SE3 foot pose in the hip-pitch frame.
    SE3 fk_se3(const LegJoints& q) const;

    /// @brief 3×6 analytic position Jacobian in the hip-pitch frame.
    Jac3 jacobian(const LegJoints& q) const;

    /// @brief Damped-least-squares IK; warm-start @p q_init for 1–2 iteration convergence at 500 Hz.
    /// @param p_des Desired foot position in hip-pitch frame (m).
    /// @param yaw_des Fixed hip-yaw angle (rad).
    /// @param q_init Initial joint guess.
    /// @param lambda DLS damping coefficient.
    /// @param max_iter Maximum Newton iterations.
    /// @param tol Positional convergence tolerance (m).
    LegJoints solve_ik(const Vec3&      p_des,
                       float            yaw_des,
                       const LegJoints& q_init   = LegJoints{},
                       float            lambda   = 0.05f,
                       int              max_iter = 20,
                       float            tol      = 1e-4f) const;

    /// @brief Static gravity-compensation torques for the given configuration (N·m).
    Vec6 gravity_torques(const LegJoints& q) const;

    /// @brief COM Jacobian of this leg, scaled by @p total_mass.
    /// @param total_mass Total robot mass used to normalise the result (kg).
    Jac3 com_jacobian(const LegJoints& q, float total_mass) const;

    /// @brief Adjust ankle_pitch so the sole is parallel to the ground plane.
    void level_foot(LegJoints& q) const;

private:
    bool left_; ///< @c true for the left leg.
};

/// @brief Whole-body COM in the pelvis frame using both legs and the lumped upper body.
/// @param jL Left-leg joint angles.
/// @param jR Right-leg joint angles.
Vec3 compute_com(const LegJoints& jL, const LegJoints& jR);
