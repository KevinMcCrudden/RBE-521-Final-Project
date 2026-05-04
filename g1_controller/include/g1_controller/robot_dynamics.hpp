#pragma once

/// @file robot_dynamics.hpp
/// @brief Pinocchio reduced-model wrapper for the G1: full-body URDF with the
///   17 upper-body joints locked into a rigid sub-tree of the pelvis.

#include <string>
#include <Eigen/Dense>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

/// @brief Pinocchio wrapper for the G1 with a floating base.
/// @details Loads the full 29-DOF URDF and locks the 17 upper-body joints
///   (waist, shoulders, elbows, wrists) at the standing arm pose via
///   `pinocchio::buildReducedModel`. The locked sub-tree is rigidly attached
///   to the pelvis, so its mass and inertia are preserved (total ~35.12 kg)
///   while the exposed model has only 12 leg joints + free-flyer.
///
///   Dimension convention (after reduction):
///     - nv = 18: [vx, vy, vz, wx, wy, wz (base in body frame), 6 left-leg qdots, 6 right-leg qdots]
///     - nq = 19: [x, y, z, qx, qy, qz, qw (base), 12 leg joint angles]
class RobotDynamics {
public:
    static constexpr int NV = 18; ///< Velocity dimension (floating base + 12 leg joints).
    static constexpr int NQ = 19; ///< Configuration dimension (floating base + 12 leg joints).
    static constexpr int NU = 12; ///< Number of actuated leg joints.

    using VecNV = Eigen::Matrix<double, NV, 1>; ///< Generalised velocity vector.
    using VecNQ = Eigen::Matrix<double, NQ, 1>; ///< Generalised configuration vector.
    using MatNN = Eigen::Matrix<double, NV, NV>; ///< NV×NV matrix (e.g. mass matrix).

    /// @param urdf_path Absolute path to the full 29-DOF URDF.  Upper-body joints
    ///                  (waist, arms, head) are locked at the standing arm pose
    ///                  via Pinocchio buildReducedModel — their mass is preserved
    ///                  as a rigid sub-tree of the pelvis, but the resulting model
    ///                  exposes only the 12 leg joints + free-flyer (NV=18, NQ=19).
    explicit RobotDynamics(const std::string& urdf_path);

    /// @brief Run FK, CRBA, and RNEA for the current state; must be called before any accessor.
    /// @param q Generalised configuration (nq = 19).
    /// @param dq Generalised velocity (nv = 18).
    void update(const VecNQ& q, const VecNV& dq);

    /// @brief Mass matrix D (nv × nv), updated by the last call to update().
    const MatNN& D() const { return D_; }

    /// @brief Nonlinear effects H = C(q,dq)dq + g(q) (nv × 1), updated by the last call to update().
    const VecNV& H() const { return H_; }

    /// @brief Generalised gravity term g(q) only (no Coriolis).  For static balance / gravity comp.
    const VecNV& gravity() const { return G_; }

    /// @brief 6×NV frame Jacobian in LOCAL_WORLD_ALIGNED for the given frame.
    /// @param id Frame index obtained from frameId().
    Eigen::Matrix<double, 6, NV> frameJacobian(pinocchio::FrameIndex id) const;

    /// @brief Jdot·dq bias term (6×1) for the rigid contact constraint.
    /// @param id Frame index obtained from frameId().
    Eigen::Matrix<double, 6, 1> frameJacobianBias(pinocchio::FrameIndex id) const;

    /// @brief COM position in the world frame (m).
    Eigen::Vector3d comPosition() const;

    /// @brief 3×NV COM Jacobian in the world frame.
    Eigen::Matrix<double, 3, NV> comJacobian() const;

    /// @brief COM velocity in the world frame (m/s).
    Eigen::Vector3d comVelocity() const;

    /// @brief Origin of frame @p id in the world frame (m).
    Eigen::Vector3d framePosition(pinocchio::FrameIndex id) const;

    /// @brief Rotation matrix of frame @p id in the world frame.
    Eigen::Matrix3d frameRotation(pinocchio::FrameIndex id) const;

    /// @brief Look up a frame index by name; throws if the frame does not exist.
    pinocchio::FrameIndex frameId(const std::string& name) const;

    /// @brief Total mass of the model (kg), summed over all links.
    double totalMass() const;

    /// @brief Read-only access to the underlying Pinocchio model.
    const pinocchio::Model& model() const { return model_; }

private:
    pinocchio::Model        model_;  ///< Pinocchio kinematic/dynamic model.
    mutable pinocchio::Data data_;   ///< Pinocchio data (mutable: Pinocchio getters require Data&).

    MatNN D_; ///< Cached mass matrix.
    VecNV H_; ///< Cached nonlinear effects vector (Coriolis + gravity).
    VecNV G_; ///< Cached gravity-only term (no Coriolis), for static gravity comp.
};
