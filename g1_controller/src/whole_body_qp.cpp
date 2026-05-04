/// @file whole_body_qp.cpp
/// @brief Clarabel-based whole-body QP solve for the G1 standing/walking controller.
///
/// @details Decision-variable layout: x = [ddq(18) | u(12) | FL(3) | FR(3)]
///   - ddq: indices 0..17  (joint accelerations, free-flyer + 12 leg joints)
///   - u:   indices 18..29 (12 leg-joint feedforward torques)
///   - FL:  indices 30..32 (left  foot ground reaction force, world-axis-aligned)
///   - FR:  indices 33..35 (right foot ground reaction force, world-axis-aligned)
///
///   Contact uses only the LINEAR (translational) rows of the LWA frame Jacobian.
///   In Pinocchio's `LOCAL_WORLD_ALIGNED` convention, `Motion::toVector() = [linear; angular]`,
///   so `topRows<3>()` gives the linear part. (See README and CLAUDE.md gotcha.)
#include "g1_controller/whole_body_qp.hpp"

#include <cstdio>
#include <cmath>
#include <vector>

static constexpr int NV   = RobotDynamics::NV;  ///< 18 - velocity dimension (free-flyer + 12 legs).
static constexpr int NU   = RobotDynamics::NU;  ///< 12 - actuated leg joints.
static constexpr int NF   = 3;                  ///< Contact force DOF per foot (translational only).
static constexpr int NY   = 6;                  ///< Tracked outputs: COM(3) + roll + pitch + yaw.
static constexpr int NVAR = WholeBodyQP::NVAR;  ///< 36 - total decision variables.
static constexpr int NEQ  = WholeBodyQP::NEQ;   ///< 24 - equality constraints.
static constexpr int NINEQ = WholeBodyQP::NINEQ; ///< 34 - inequality constraints.

static constexpr int IDX_OMEGAX = 3; ///< Index of base angular x velocity in dq.
static constexpr int IDX_OMEGAY = 4; ///< Index of base angular y velocity in dq.
static constexpr int IDX_OMEGAZ = 5; ///< Index of base angular z velocity in dq.

static constexpr int NF_CONE = 5; ///< Friction pyramid rows per foot.

WholeBodyQP::WholeBodyQP() {
    settings_ = clarabel::DefaultSettings<double>::default_settings();
    settings_.verbose = false;
}

bool WholeBodyQP::clarabelSolve(const Eigen::MatrixXd& G,
                                 const Eigen::VectorXd& g,
                                 const Eigen::MatrixXd& Aeq,
                                 const Eigen::VectorXd& beq,
                                 const Eigen::MatrixXd& Aineq,
                                 const Eigen::VectorXd& bineq,
                                 Eigen::VectorXd&       x,
                                 double&                solve_time_ms)
{
    const int n     = static_cast<int>(g.size());
    const int meq   = static_cast<int>(beq.size());
    const int mineq = static_cast<int>(bineq.size());

    Eigen::MatrixXd G_triu = Eigen::MatrixXd::Zero(n, n);
    for (int j = 0; j < n; ++j)
        for (int i = 0; i <= j; ++i)
            G_triu(i, j) = G(i, j);
    Eigen::SparseMatrix<double> P = G_triu.sparseView();
    P.makeCompressed();

    Eigen::MatrixXd A_combined(meq + mineq, n);
    A_combined.topRows(meq)      = Aeq;
    A_combined.bottomRows(mineq) = Aineq;

    Eigen::VectorXd b_combined(meq + mineq);
    b_combined.head(meq)   = beq;
    b_combined.tail(mineq) = bineq;

    Eigen::SparseMatrix<double> A = A_combined.sparseView();
    A.makeCompressed();

    Eigen::VectorXd q = g;

    std::vector<clarabel::SupportedConeT<double>> cones;
    cones.emplace_back(clarabel::ZeroConeT<double>(meq));
    cones.emplace_back(clarabel::NonnegativeConeT<double>(mineq));

    clarabel::DefaultSolver<double> solver(P, q, A, b_combined, cones, settings_);
    solver.solve();

    auto solution = solver.solution();
    solve_time_ms = solution.solve_time * 1e3;

    const bool ok = (solution.status == clarabel::SolverStatus::Solved ||
                     solution.status == clarabel::SolverStatus::AlmostSolved);
    if (ok) {
        x = solution.x;
    } else {
        const char* status_str = "Unknown";
        switch (solution.status) {
            case clarabel::SolverStatus::PrimalInfeasible:       status_str = "PrimalInfeasible"; break;
            case clarabel::SolverStatus::DualInfeasible:         status_str = "DualInfeasible";   break;
            case clarabel::SolverStatus::AlmostPrimalInfeasible: status_str = "AlmostPrimalInfeasible"; break;
            case clarabel::SolverStatus::AlmostDualInfeasible:   status_str = "AlmostDualInfeasible"; break;
            case clarabel::SolverStatus::MaxIterations:          status_str = "MaxIterations";    break;
            case clarabel::SolverStatus::NumericalError:         status_str = "NumericalError";   break;
            case clarabel::SolverStatus::InsufficientProgress:   status_str = "InsufficientProgress"; break;
            case clarabel::SolverStatus::Unsolved:               status_str = "Unsolved";         break;
            default: break;
        }
        last_status_str_ = status_str;
    }
    return ok;
}

Eigen::Matrix<double, 12, 1>
WholeBodyQP::solve(const RobotDynamics&        dyn,
                   const RobotDynamics::VecNQ& q,
                   const RobotDynamics::VecNV& dq,
                   const Gains&                gains,
                   const Eigen::Vector3d&      com_des,
                   double                      pitch_des,
                   double                      roll_des,
                   const Eigen::Matrix<double, 12, 1>& q_stand)
{
    last_ok_ = false;

    if (!frames_cached_) {
        id_L_ = dyn.frameId("left_ankle_roll_link");
        id_R_ = dyn.frameId("right_ankle_roll_link");
        frames_cached_ = true;
        printf("[WholeBodyQP] left_ankle_roll frame id=%zu  right=%zu\n", id_L_, id_R_);
    }

    const auto& D = dyn.D();
    const auto& H = dyn.H();

    Eigen::Matrix<double, NV, NU> B = Eigen::Matrix<double, NV, NU>::Zero();
    B.bottomRows(NU).setIdentity();

    const Eigen::Matrix<double, 6, NV> JL_full    = dyn.frameJacobian(id_L_);
    const Eigen::Matrix<double, 6, NV> JR_full    = dyn.frameJacobian(id_R_);
    const Eigen::Matrix<double, 6, 1>  biasL_full = dyn.frameJacobianBias(id_L_);
    const Eigen::Matrix<double, 6, 1>  biasR_full = dyn.frameJacobianBias(id_R_);

    if (!first_solve_dumped_) {
        first_solve_dumped_ = true;
        const Eigen::Matrix<double, 3, NV> Jcom = dyn.comJacobian();
        printf("\n========== WBQP first-solve dump ==========\n");
        printf("dq.norm() = %.4f   dq.head<6>() = [%+.3f %+.3f %+.3f %+.3f %+.3f %+.3f]\n",
               dq.norm(), dq[0], dq[1], dq[2], dq[3], dq[4], dq[5]);
        printf("dq.tail<12>() (legs) =\n  L:[%+.3f %+.3f %+.3f %+.3f %+.3f %+.3f]\n"
               "  R:[%+.3f %+.3f %+.3f %+.3f %+.3f %+.3f]\n",
               dq[6], dq[7], dq[8], dq[9], dq[10], dq[11],
               dq[12], dq[13], dq[14], dq[15], dq[16], dq[17]);
        printf("H_base = [%+.2f %+.2f %+.2f %+.2f %+.2f %+.2f]   (z should ≈ +%.0f gravity)\n",
               H[0], H[1], H[2], H[3], H[4], H[5], dyn.totalMass() * 9.81);
        printf("comJacobian base cols (rows = COM x/y/z, cols = base 0..5):\n");
        for (int r = 0; r < 3; ++r) {
            printf("  row %d: [%+.3f %+.3f %+.3f %+.3f %+.3f %+.3f]\n", r,
                   Jcom(r,0), Jcom(r,1), Jcom(r,2), Jcom(r,3), Jcom(r,4), Jcom(r,5));
        }
        printf("comJacobian leg cols sum (rows 0..2):\n");
        for (int r = 0; r < 3; ++r) {
            double sL = 0.0, sR = 0.0;
            for (int c = 6;  c < 12; ++c) sL += std::abs(Jcom(r, c));
            for (int c = 12; c < 18; ++c) sR += std::abs(Jcom(r, c));
            printf("  row %d: |L|sum=%.3f  |R|sum=%.3f\n", r, sL, sR);
        }
        printf("biasL_full = [%+.3f %+.3f %+.3f | %+.3f %+.3f %+.3f]\n",
               biasL_full[0], biasL_full[1], biasL_full[2],
               biasL_full[3], biasL_full[4], biasL_full[5]);
        printf("biasR_full = [%+.3f %+.3f %+.3f | %+.3f %+.3f %+.3f]\n",
               biasR_full[0], biasR_full[1], biasR_full[2],
               biasR_full[3], biasR_full[4], biasR_full[5]);
        const Eigen::Matrix<double, 3, 1> dJcom_dq = Jcom * dq;
        printf("Jcom * dq (= dJya/dq for COM rows, currently hardcoded to 0):\n");
        printf("  [%+.4f %+.4f %+.4f]\n", dJcom_dq[0], dJcom_dq[1], dJcom_dq[2]);
        printf("===========================================\n\n");
    }

    const Eigen::Matrix<double, NF, NV> JL    = JL_full.topRows<NF>();
    const Eigen::Matrix<double, NF, NV> JR    = JR_full.topRows<NF>();
    const Eigen::Matrix<double, NF, 1>  biasL = biasL_full.head<NF>();
    const Eigen::Matrix<double, NF, 1>  biasR = biasR_full.head<NF>();

    Eigen::Matrix<double, NY, NV> Jya = Eigen::Matrix<double, NY, NV>::Zero();
    Jya.topRows(3)      = dyn.comJacobian() - 0.5 * (JL + JR);
    Jya(3, IDX_OMEGAY)  = 1.0;
    Jya(4, IDX_OMEGAX)  = 1.0;
    Jya(5, IDX_OMEGAZ)  = 1.0;

    const Eigen::Matrix<double, NY, 1> dJya_dq = Eigen::Matrix<double, NY, 1>::Zero();

    const Eigen::Vector3d com_world  = dyn.comPosition();
    const Eigen::Vector3d com_vel    = dyn.comVelocity();
    const Eigen::Vector3d foot_L     = dyn.framePosition(id_L_);
    const Eigen::Vector3d foot_R     = dyn.framePosition(id_R_);
    const Eigen::Vector3d com_relmid = com_world - 0.5 * (foot_L + foot_R);
    const Eigen::Vector3d com_relmid_vel = Jya.topRows(3) * dq;

    const double qx = q[3], qy = q[4], qz = q[5], qw = q[6];
    const double pitch_act = std::asin (2.0 * (qw*qy - qz*qx));
    const double roll_act  = std::atan2(2.0 * (qw*qx + qy*qz),
                                        1.0 - 2.0 * (qx*qx + qy*qy));
    const double yaw_act   = std::atan2(2.0 * (qw*qz + qx*qy),
                                        1.0 - 2.0 * (qy*qy + qz*qz));

    constexpr double kKpYaw = 2.0, kKdYaw = 0.5, kWYaw = 10.0;
    constexpr double kYawDes = 0.0;

    Eigen::Matrix<double, NY, 1> ya, dya, yd, dyd;
    ya  << com_relmid.x(), com_relmid.y(), com_relmid.z(),
           pitch_act, roll_act, yaw_act;
    dya << com_relmid_vel.x(), com_relmid_vel.y(), com_relmid_vel.z(),
           dq[IDX_OMEGAY], dq[IDX_OMEGAX], dq[IDX_OMEGAZ];
    yd  << com_des.x(), com_des.y(), com_des.z(),
           pitch_des, roll_des, kYawDes;
    dyd.setZero();

    Eigen::Matrix<double, NY, 1> ddy_des;
    ddy_des[0] = -gains.kp_com_x * (ya[0] - yd[0]) - gains.kd_com_x * (dya[0] - dyd[0]);
    ddy_des[1] = -gains.kp_com_y * (ya[1] - yd[1]) - gains.kd_com_y * (dya[1] - dyd[1]);
    ddy_des[2] = -gains.kp_com_z * (ya[2] - yd[2]) - gains.kd_com_z * (dya[2] - dyd[2]);
    ddy_des[3] = -gains.kp_pitch * (ya[3] - yd[3]) - gains.kd_pitch * (dya[3] - dyd[3]);
    ddy_des[4] = -gains.kp_roll  * (ya[4] - yd[4]) - gains.kd_roll  * (dya[4] - dyd[4]);
    ddy_des[5] = -kKpYaw         * (ya[5] - yd[5]) - kKdYaw         * (dya[5] - dyd[5]);
    debug_.ddy_des_pitch = ddy_des[3];

    const Eigen::Matrix<double, NY, 1> b_y = dJya_dq - ddy_des;

    Eigen::DiagonalMatrix<double, NY> W;
    W.diagonal() << gains.w_com_x, gains.w_com_y, gains.w_com_z,
                    gains.w_pitch, gains.w_roll, kWYaw;

    Eigen::MatrixXd G_full = Eigen::MatrixXd::Zero(NVAR, NVAR);
    Eigen::VectorXd g_full = Eigen::VectorXd::Zero(NVAR);

    G_full.topLeftCorner(NV, NV) = Jya.transpose() * W * Jya;
    g_full.head(NV)              = Jya.transpose() * W * b_y;

    G_full.block<NU, NU>(NV, NV) +=
        gains.lambda * Eigen::Matrix<double, NU, NU>::Identity();
    G_full.topLeftCorner(NV, NV) +=
        1e-4 * Eigen::Matrix<double, NV, NV>::Identity();

    const double Fz_nom = 0.5 * dyn.totalMass() * 9.81;
    if (!fz_nom_printed_) {
        printf("[WholeBodyQP] model mass=%.2f kg  Fz_nom=%.1f N per foot  Fz_lb=%.1f N  mu=%.2f\n",
               dyn.totalMass(), Fz_nom, gains.Fz_lb, gains.mu);
        fz_nom_printed_ = true;
    }
    (void)q_stand;

    Eigen::MatrixXd Aeq = Eigen::MatrixXd::Zero(NEQ, NVAR);
    Eigen::VectorXd beq = Eigen::VectorXd::Zero(NEQ);

    Aeq.block<NV, NV>(0,  0)         =  D;
    Aeq.block<NV, NU>(0,  NV)        = -B;
    Aeq.block<NV, NF>(0,  NV+NU)     = -JL.transpose();
    Aeq.block<NV, NF>(0,  NV+NU+NF)  = -JR.transpose();
    beq.segment<NV>(0)               = -H;

    Aeq.block<NF, NV>(NV,    0) = JL;
    beq.segment<NF>(NV)         = -biasL;
    Aeq.block<NF, NV>(NV+NF, 0) = JR;
    beq.segment<NF>(NV+NF)      = -biasR;

    Eigen::Matrix<double, NF_CONE, NF> cone;
    cone <<  0.,  0., -1.,
             1.,  0., -gains.mu,
            -1.,  0., -gains.mu,
             0.,  1., -gains.mu,
             0., -1., -gains.mu;

    Eigen::Matrix<double, NF_CONE, 1> b_cone;
    b_cone << -gains.Fz_lb, 0., 0., 0., 0.;

    const double lims[NU] = {
        gains.tau_max_hip,     gains.tau_max_hip,     gains.tau_max_hip_yaw,
        gains.tau_max_knee,
        gains.tau_max_ankle,   gains.tau_max_ankle,
        gains.tau_max_hip,     gains.tau_max_hip,     gains.tau_max_hip_yaw,
        gains.tau_max_knee,
        gains.tau_max_ankle,   gains.tau_max_ankle,
    };

    Eigen::MatrixXd Aineq = Eigen::MatrixXd::Zero(NINEQ, NVAR);
    Eigen::VectorXd bineq = Eigen::VectorXd::Zero(NINEQ);

    Aineq.block<NF_CONE, NF>(0,       NV+NU)    = cone;
    bineq.segment<NF_CONE>(0)                   = b_cone;
    Aineq.block<NF_CONE, NF>(NF_CONE, NV+NU+NF) = cone;
    bineq.segment<NF_CONE>(NF_CONE)             = b_cone;

    for (int i = 0; i < NU; ++i) {
        Aineq(2*NF_CONE + i,      NV+i) =  1.0;
        bineq(2*NF_CONE + i)            =  lims[i];
        Aineq(2*NF_CONE + NU + i, NV+i) = -1.0;
        bineq(2*NF_CONE + NU + i)       =  lims[i];
    }

    Eigen::VectorXd x_sol(NVAR);
    double t_ms = 0.0;
    if (!clarabelSolve(G_full, g_full, Aeq, beq, Aineq, bineq, x_sol, t_ms)) {
        ++fail_count_;
        if (fail_count_ <= 5 || fail_count_ % 500 == 0)
            printf("[WholeBodyQP] Clarabel %s — zero feedforward (fail #%d)\n",
                   last_status_str_, fail_count_);
        debug_.solve_time_ms = t_ms;
        last_ok_ = false;
        return Eigen::Matrix<double, NU, 1>::Zero();
    }
    fail_count_ = 0;

    Eigen::Matrix<double, 12, 1> u = x_sol.segment<NU>(NV);

    debug_.u_raw_max     = u.cwiseAbs().maxCoeff();
    debug_.u             = u;
    debug_.ddq           = x_sol.head<NV>();
    debug_.FL_x          = x_sol(NV + NU + 0);
    debug_.FL_y          = x_sol(NV + NU + 1);
    debug_.FL_z          = x_sol(NV + NU + 2);
    debug_.FR_x          = x_sol(NV + NU + NF + 0);
    debug_.FR_y          = x_sol(NV + NU + NF + 1);
    debug_.FR_z          = x_sol(NV + NU + NF + 2);
    debug_.Fz_nom        = Fz_nom;
    debug_.solve_time_ms = t_ms;
    debug_.H_base        = H.head<6>();
    debug_.biasL         = biasL;
    debug_.biasR         = biasR;
    debug_.ddq_pitch     = x_sol(4);
    debug_.ddq_z         = x_sol(2);
    debug_.ddy_des_pitch = ddy_des[3];

    last_ok_ = true;
    prev_u_  = u;
    return u;
}
