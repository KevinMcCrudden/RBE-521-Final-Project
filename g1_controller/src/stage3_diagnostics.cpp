/// @file stage3_diagnostics.cpp
/// @brief Implementation of the Stage-3 1 Hz diagnostic logger.

#include "g1_controller/stage3_diagnostics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

Stage3Diagnostics::Stage3Diagnostics(const Flags& flags) : flags_(flags) {}

void Stage3Diagnostics::update(double dt, const Stage3Frame& f) {
    if (flags_.interval_s <= 0.0)
        return;

    timer_ += dt;
    if (timer_ < flags_.interval_s)
        return;
    timer_ = 0.0;

    if (flags_.gcomp) {
        std::printf("[gcomp] F_L=[%+.1f,%+.1f,%+.1f]  F_R=[%+.1f,%+.1f,%+.1f]  "
                    "base_resid=[%+.1f,%+.1f,%+.1f,%+.2f,%+.2f,%+.2f]\n",
                    f.F[0], f.F[1], f.F[2], f.F[3], f.F[4], f.F[5],
                    f.base_resid[0], f.base_resid[1], f.base_resid[2],
                    f.base_resid[3], f.base_resid[4], f.base_resid[5]);
        std::printf("  g(q)_joints: hp[%+.1f,%+.1f] hr[%+.1f,%+.1f] hy[%+.1f,%+.1f] "
                    "kn[%+.1f,%+.1f] ap[%+.1f,%+.1f] ar[%+.1f,%+.1f]\n",
                    f.gravity_full[6],  f.gravity_full[12],
                    f.gravity_full[7],  f.gravity_full[13],
                    f.gravity_full[8],  f.gravity_full[14],
                    f.gravity_full[9],  f.gravity_full[15],
                    f.gravity_full[10], f.gravity_full[16],
                    f.gravity_full[11], f.gravity_full[17]);
        std::printf("  u_gc: hp[%+.1f,%+.1f] hr[%+.1f,%+.1f] hy[%+.1f,%+.1f] "
                    "kn[%+.1f,%+.1f] ap[%+.1f,%+.1f] ar[%+.1f,%+.1f]\n",
                    f.u_gcomp[0], f.u_gcomp[6], f.u_gcomp[1], f.u_gcomp[7],
                    f.u_gcomp[2], f.u_gcomp[8], f.u_gcomp[3], f.u_gcomp[9],
                    f.u_gcomp[4], f.u_gcomp[10], f.u_gcomp[5], f.u_gcomp[11]);
    }

    if (flags_.mode) {
        const bool full_qpik = !f.ankle_pd_on && f.qp_u_on && f.posik_on;
        std::printf("  mode: ankle_PD=%s  qp_u=%s  posIK=%s  -> %s\n",
                    f.ankle_pd_on ? "ON " : "OFF",
                    f.qp_u_on     ? "ON " : "OFF",
                    f.posik_on    ? "ON " : "OFF",
                    full_qpik ? "FULL QPIK" : "layered");
    }

    if (flags_.qp && f.qp_debug) {
        const auto& dbg = *f.qp_debug;
        std::printf("[QP t=%.1fs]  pitch=%+.3f  roll=%+.3f  com=[%+.3f,%+.3f,%+.3f]  "
                    "FL=[%+.1f,%+.1f,%+.1f]  FR=[%+.1f,%+.1f,%+.1f](nom=%.0f)  "
                    "u_max=%.1f  solve=%.2fms  ok=%d\n",
                    f.t, f.pitch, f.roll, f.com.x(), f.com.y(), f.com.z(),
                    dbg.FL_x, dbg.FL_y, dbg.FL_z,
                    dbg.FR_x, dbg.FR_y, dbg.FR_z, dbg.Fz_nom,
                    dbg.u_raw_max, dbg.solve_time_ms,
                    static_cast<int>(f.qp_solve_ok));
        std::printf("  u: hp[%+.1f,%+.1f] hr[%+.1f,%+.1f] hy[%+.1f,%+.1f] "
                    "kn[%+.1f,%+.1f] ap[%+.1f,%+.1f] ar[%+.1f,%+.1f]\n",
                    dbg.u[0], dbg.u[6], dbg.u[1], dbg.u[7],
                    dbg.u[2], dbg.u[8], dbg.u[3], dbg.u[9],
                    dbg.u[4], dbg.u[10], dbg.u[5], dbg.u[11]);
        std::printf("  ddy_des_pitch=%+.2f  ddq_pitch=%+.2f  ddq_z=%+.2f\n",
                    dbg.ddy_des_pitch, dbg.ddq_pitch, dbg.ddq_z);
        std::printf("  H_base=[%+.1f,%+.1f,%+.1f,%+.1f,%+.1f,%+.1f]  "
                    "biasL=[%+.3f,%+.3f,%+.3f]  biasR=[%+.3f,%+.3f,%+.3f]\n",
                    dbg.H_base[0], dbg.H_base[1], dbg.H_base[2],
                    dbg.H_base[3], dbg.H_base[4], dbg.H_base[5],
                    dbg.biasL[0], dbg.biasL[1], dbg.biasL[2],
                    dbg.biasR[0], dbg.biasR[1], dbg.biasR[2]);
    }

    if (flags_.b0 && f.qp_debug) {
        const auto& dbg = *f.qp_debug;
        const Eigen::Matrix<double, 12, 1> qp_minus_grav = dbg.u - f.u_grav_analytical;
        double max_diff = 0.0, max_u = 0.0;
        for (int i = 0; i < 12; ++i) {
            max_diff = std::max(max_diff, std::abs(qp_minus_grav[i]));
            max_u    = std::max(max_u,    std::abs(dbg.u[i]));
        }
        const double imbal_pct =
            100.0 * (dbg.FL_z - dbg.FR_z) / std::max(f.Fz_target_each, 1.0);
        std::printf("[B0] ok=%d  |u_qp|_max=%.1f  |u_qp-u_grav|_max=%.1f  "
                    "Fz_imbal=%+.1f%%  solve=%.2fms\n",
                    static_cast<int>(f.qp_solve_ok),
                    max_u, max_diff, imbal_pct, dbg.solve_time_ms);
        std::printf("  diff(u_qp - u_grav): hp[%+.1f,%+.1f] hr[%+.1f,%+.1f] "
                    "hy[%+.1f,%+.1f] kn[%+.1f,%+.1f] ap[%+.1f,%+.1f] ar[%+.1f,%+.1f]\n",
                    qp_minus_grav[0], qp_minus_grav[6],
                    qp_minus_grav[1], qp_minus_grav[7],
                    qp_minus_grav[2], qp_minus_grav[8],
                    qp_minus_grav[3], qp_minus_grav[9],
                    qp_minus_grav[4], qp_minus_grav[10],
                    qp_minus_grav[5], qp_minus_grav[11]);
        std::printf("  L-R asym(u_qp):      hp=%+.1f hr=%+.1f hy=%+.1f "
                    "kn=%+.1f ap=%+.1f ar=%+.1f\n",
                    dbg.u[0]-dbg.u[6], dbg.u[1]-dbg.u[7], dbg.u[2]-dbg.u[8],
                    dbg.u[3]-dbg.u[9], dbg.u[4]-dbg.u[10], dbg.u[5]-dbg.u[11]);
    }

    if (flags_.posik) {
        std::printf("  PosIK: |qm-q|_max=%.4f  |qm-stand|_max=%.4f rad (%.2f deg)  "
                    "pitch=%+.4f  iter=%d  ||err||=%.5f\n",
                    f.posik_max_step, f.posik_max_drift,
                    f.posik_max_drift * 180.0 / 3.14159265,
                    f.pitch_err, f.posik_iter, f.posik_err_norm);
    }
}
