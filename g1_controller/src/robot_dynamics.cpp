/// @file robot_dynamics.cpp
/// @brief Pinocchio reduced-model wrapper. Loads the full 29-DOF URDF, locks the
///   17 upper-body joints at their stand pose, and exposes M, H, g(q), Jacobians,
///   COM, and frame placements at NV=18, NQ=19.
#include "g1_controller/robot_dynamics.hpp"

#include <cstdio>
#include <vector>
#include <string>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/compute-all-terms.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/multibody/joint/joint-free-flyer.hpp>

RobotDynamics::RobotDynamics(const std::string& urdf_path) {
    pinocchio::Model full_model;
    pinocchio::urdf::buildModel(urdf_path, pinocchio::JointModelFreeFlyer(), full_model);

    const std::vector<std::string> upper_joint_names = {
        "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
        "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
        "left_shoulder_yaw_joint",  "left_elbow_joint",
        "left_wrist_roll_joint",    "left_wrist_pitch_joint",
        "left_wrist_yaw_joint",
        "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
        "right_shoulder_yaw_joint",   "right_elbow_joint",
        "right_wrist_roll_joint",     "right_wrist_pitch_joint",
        "right_wrist_yaw_joint",
    };

    std::vector<pinocchio::JointIndex> joints_to_lock;
    for (const auto& name : upper_joint_names) {
        if (full_model.existJointName(name))
            joints_to_lock.push_back(full_model.getJointId(name));
    }

    Eigen::VectorXd q_ref = pinocchio::neutral(full_model);
    auto setJoint = [&](const std::string& name, double value) {
        if (!full_model.existJointName(name)) return;
        const auto jid = full_model.getJointId(name);
        const auto idx_q = full_model.joints[jid].idx_q();
        q_ref[idx_q] = value;
    };
    setJoint("left_shoulder_pitch_joint",   0.20);
    setJoint("left_shoulder_roll_joint",    0.35);
    setJoint("left_elbow_joint",            1.00);
    setJoint("right_shoulder_pitch_joint",  0.20);
    setJoint("right_shoulder_roll_joint",  -0.35);
    setJoint("right_elbow_joint",           1.00);

    pinocchio::buildReducedModel(full_model, joints_to_lock, q_ref, model_);
    data_ = pinocchio::Data(model_);

    printf("[RobotDynamics] reduced model from 29-DOF URDF: nv=%d nq=%d nframes=%d  total_mass=%.2f kg\n",
           model_.nv, model_.nq, static_cast<int>(model_.frames.size()), totalMass());
    printf("[RobotDynamics] locked %zu upper-body joints\n", joints_to_lock.size());
    if (model_.nv != NV || model_.nq != NQ) {
        printf("[RobotDynamics] WARNING: expected nv=%d nq=%d, got nv=%d nq=%d\n",
               NV, NQ, model_.nv, model_.nq);
    }
    printf("[RobotDynamics] Joints (reduced):\n");
    for (int i = 1; i < static_cast<int>(model_.joints.size()); ++i)
        printf("  [%d] %s  (idx_q=%d idx_v=%d)\n",
               i, model_.names[i].c_str(),
               model_.joints[i].idx_q(), model_.joints[i].idx_v());
}

void RobotDynamics::update(const VecNQ& q, const VecNV& dq) {
    const Eigen::VectorXd zero_acc = Eigen::VectorXd::Zero(model_.nv);

    pinocchio::forwardKinematics(model_, data_, q, dq, zero_acc);
    pinocchio::updateFramePlacements(model_, data_);

    pinocchio::crba(model_, data_, q);
    data_.M.triangularView<Eigen::StrictlyLower>() =
        data_.M.transpose().triangularView<Eigen::StrictlyLower>();
    D_ = data_.M;

    H_ = pinocchio::rnea(model_, data_, q, dq, zero_acc);

    pinocchio::computeGeneralizedGravity(model_, data_, q);
    G_ = data_.g;

    pinocchio::computeJointJacobiansTimeVariation(model_, data_, q, dq);
    pinocchio::updateFramePlacements(model_, data_);

    pinocchio::jacobianCenterOfMass(model_, data_, q, false);
}

Eigen::Matrix<double, 6, RobotDynamics::NV>
RobotDynamics::frameJacobian(pinocchio::FrameIndex id) const {
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, model_.nv);
    pinocchio::getFrameJacobian(model_, data_, id,
                                pinocchio::LOCAL_WORLD_ALIGNED, J);
    return J;
}

Eigen::Matrix<double, 6, 1>
RobotDynamics::frameJacobianBias(pinocchio::FrameIndex id) const {
    return pinocchio::getFrameClassicalAcceleration(
               model_, data_, id, pinocchio::LOCAL_WORLD_ALIGNED).toVector();
}

Eigen::Vector3d RobotDynamics::comPosition() const {
    return data_.com[0];
}

Eigen::Matrix<double, 3, RobotDynamics::NV> RobotDynamics::comJacobian() const {
    return data_.Jcom;
}

Eigen::Vector3d RobotDynamics::comVelocity() const {
    return data_.vcom[0];
}

Eigen::Vector3d RobotDynamics::framePosition(pinocchio::FrameIndex id) const {
    return data_.oMf[id].translation();
}

Eigen::Matrix3d RobotDynamics::frameRotation(pinocchio::FrameIndex id) const {
    return data_.oMf[id].rotation();
}

pinocchio::FrameIndex RobotDynamics::frameId(const std::string& name) const {
    return model_.getFrameId(name);
}

double RobotDynamics::totalMass() const {
    double m = 0.0;
    for (const auto& inertia : model_.inertias)
        m += inertia.mass();
    return m;
}
