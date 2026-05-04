/// @file gravity_comp.cpp
/// @brief Implementation of the static gravity-compensation helpers.

#include "g1_controller/gravity_comp.hpp"

#include <cmath>

namespace gravity_comp {

Eigen::Matrix<double, 6, 1> assumed_contact_force(double mass,
                                                  double pitch,
                                                  double roll) {
    const double mg      = mass * 9.81;
    const double Fz_each =  0.5 * mg;
    const double Fx_each =  0.5 * mg * std::sin(pitch);
    const double Fy_each = -0.5 * mg * std::sin(roll);
    Eigen::Matrix<double, 6, 1> F;
    F << Fx_each, Fy_each, Fz_each, Fx_each, Fy_each, Fz_each;
    return F;
}

Eigen::Matrix<double, 12, 1> analytical_u_legs(
    const RobotDynamics&                dyn,
    const Eigen::Matrix<double, 6, 18>& Jh_lin,
    const Eigen::Matrix<double, 6, 1>&  F) {
    const Eigen::Matrix<double, 18, 1> JhT_F = Jh_lin.transpose() * F;
    return dyn.gravity().segment<12>(6) - JhT_F.segment<12>(6);
}

Eigen::Matrix<double, 6, 1> base_residual(
    const RobotDynamics&                dyn,
    const Eigen::Matrix<double, 6, 18>& Jh_lin,
    const Eigen::Matrix<double, 6, 1>&  F) {
    const Eigen::Matrix<double, 6, 6> Jh_base_lin = Jh_lin.leftCols(6);
    return dyn.gravity().head<6>() - Jh_base_lin.transpose() * F;
}

}  // namespace gravity_comp
