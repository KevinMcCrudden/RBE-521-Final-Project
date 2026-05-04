/// @file com_query.cpp
/// @brief stdin/stdout COM harness used by pinocchio_compare.py for validation.
///
/// Build:
///   g++ -std=c++17 -O2 -I/usr/include/eigen3 -I./include \
///       src/common/com_query.cpp src/kinematics.cpp -o com_query
///
/// Input per line:  hp_L hr_L hy_L kn_L ap_L ar_L  hp_R hr_R hy_R kn_R ap_R ar_R
/// Output per line: com_x com_y com_z  (pelvis frame, metres)

#include "g1_controller/kinematics.hpp"
#include <cstdio>

int main() {
    char line[512];
    while (fgets(line, sizeof(line), stdin)) {
        float ql[6], qr[6];
        int n = sscanf(line,
            " %f %f %f %f %f %f  %f %f %f %f %f %f",
            &ql[0], &ql[1], &ql[2], &ql[3], &ql[4], &ql[5],
            &qr[0], &qr[1], &qr[2], &qr[3], &qr[4], &qr[5]);
        if (n != 12) continue;

        LegJoints jL{ql[0], ql[1], ql[2], ql[3], ql[4], ql[5]};
        LegJoints jR{qr[0], qr[1], qr[2], qr[3], qr[4], qr[5]};
        Vec3 com = compute_com(jL, jR);
        printf("%.8f %.8f %.8f\n", com.x(), com.y(), com.z());
        fflush(stdout);
    }
    return 0;
}
