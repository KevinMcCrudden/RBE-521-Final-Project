/// @file posik.cpp
/// @brief Implementation of the warm-started Newton inverse kinematics.

#include "g1_controller/posik.hpp"

#include <cmath>
#include <pinocchio/algorithm/joint-configuration.hpp>

PosIK::PosIK(RobotDynamics& dyn)
    : dyn_(dyn),
      left_ankle_id_(dyn.frameId("left_ankle_roll_link")),
      right_ankle_id_(dyn.frameId("right_ankle_roll_link")) {}

void PosIK::reset(const std::array<double, 12>& stand_q_legs) {
    warm_start_legs_ = stand_q_legs;
    initialized_ = true;
}

PosIK::Result PosIK::solve(const RobotDynamics::VecNQ&        q_pin,
                           const Eigen::Matrix<double, 6, 1>& yd,
                           double                             step_max,
                           int                                max_iter,
                           double                             tol) {
    Result result;
    if (!initialized_) {
        for (int i = 0; i < 12; ++i)
            warm_start_legs_[i] = q_pin[7 + i];
        initialized_ = true;
    }

    const RobotDynamics::VecNV dq_zero = RobotDynamics::VecNV::Zero();

    RobotDynamics::VecNQ qfull;
    qfull.head<7>() = q_pin.head<7>();
    for (int i = 0; i < 12; ++i)
        qfull[7 + i] = warm_start_legs_[i];

    Eigen::Matrix<double, 6, 1> err = Eigen::Matrix<double, 6, 1>::Zero();
    int iter = 0;

    for (iter = 0; iter < max_iter; ++iter) {
        dyn_.update(qfull, dq_zero);

        const Eigen::Vector3d com_w  = dyn_.comPosition();
        const Eigen::Vector3d fL     = dyn_.framePosition(left_ankle_id_);
        const Eigen::Vector3d fR     = dyn_.framePosition(right_ankle_id_);
        const Eigen::Vector3d com_rm = com_w - 0.5 * (fL + fR);

        const double qx = qfull[3], qy = qfull[4], qz = qfull[5], qw = qfull[6];
        const double pitch = std::asin (2.0 * (qw * qy - qz * qx));
        const double roll  = std::atan2(2.0 * (qw * qx + qy * qz),
                                        1.0 - 2.0 * (qx * qx + qy * qy));
        const double yaw   = std::atan2(2.0 * (qw * qz + qx * qy),
                                        1.0 - 2.0 * (qy * qy + qz * qz));

        Eigen::Matrix<double, 6, 1> ya;
        ya << com_rm.x(), com_rm.y(), com_rm.z(), pitch, roll, yaw;

        err = yd - ya;
        if (err.norm() < tol)
            break;

        const Eigen::Matrix<double, 3, 18> Jcom = dyn_.comJacobian();
        const Eigen::Matrix<double, 6, 18> JL   = dyn_.frameJacobian(left_ankle_id_);
        const Eigen::Matrix<double, 6, 18> JR   = dyn_.frameJacobian(right_ankle_id_);

        Eigen::Matrix<double, 6, 18> Jya = Eigen::Matrix<double, 6, 18>::Zero();
        Jya.topRows(3) = Jcom - 0.5 * (JL.topRows(3) + JR.topRows(3));
        Jya(3, 4) = 1.0;
        Jya(4, 3) = 1.0;
        Jya(5, 5) = 1.0;

        Eigen::Matrix<double, 12, 18> Jh;
        Jh.topRows<6>()    = JL;
        Jh.bottomRows<6>() = JR;

        Eigen::Matrix<double, 18, 18> A;
        A.topRows<12>()   = Jh;
        A.bottomRows<6>() = Jya;

        Eigen::Matrix<double, 18, 1> b;
        b.head<12>().setZero();
        b.tail<6>() = err;

        const Eigen::Matrix<double, 18, 1> v = A.colPivHouseholderQr().solve(b);

        RobotDynamics::VecNQ qfull_next;
        pinocchio::integrate(dyn_.model(), qfull, v, qfull_next);
        qfull = qfull_next;
    }

    result.iterations = iter;
    result.err_norm   = err.norm();

    for (int i = 0; i < 12; ++i) {
        double dq_i = qfull[7 + i] - q_pin[7 + i];
        if      (dq_i >  step_max) dq_i =  step_max;
        else if (dq_i < -step_max) dq_i = -step_max;
        result.qm_des[i]    = q_pin[7 + i] + dq_i;
        result.qmdot_des[i] = 0.0;
        warm_start_legs_[i] = qfull[7 + i];
    }

    return result;
}
