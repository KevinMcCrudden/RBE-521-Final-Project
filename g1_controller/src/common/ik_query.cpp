/// @file ik_query.cpp
/// @brief stdin/stdout IK harness used by pinocchio_compare.py for validation.
///
/// Build:
///   g++ -std=c++17 -O2 -I/usr/include/eigen3 -I./include \
///       src/common/ik_query.cpp src/kinematics.cpp -o ik_query
///
/// Input per line:  L|R  x  y  z  [hp hr hy kn ap ar]
/// Output per line: hp hr hy kn ap ar residual

#include "g1_controller/kinematics.hpp"
#include <cstdio>
#include <cmath>

int main() {
    char  side;
    float x, y, z;
    float hp, hr, hy, kn, ap, ar;

    char line[256];
    while (fgets(line, sizeof(line), stdin)) {
        int n = sscanf(line, " %c %f %f %f %f %f %f %f %f %f",
                       &side, &x, &y, &z, &hp, &hr, &hy, &kn, &ap, &ar);
        if (n != 4 && n != 10) continue;

        bool      left   = (side == 'L' || side == 'l');
        LegJoints q_init{};
        if (n == 10) {
            q_init.hip_pitch = hp; q_init.hip_roll = hr; q_init.hip_yaw = hy;
            q_init.knee      = kn; q_init.ankle_pitch = ap; q_init.ankle_roll = ar;
        }

        LegKinematics kin(left);
        LegJoints result   = kin.solve_ik(Vec3(x, y, z), 0.f, q_init, 0.05f, 50);
        float     residual = (kin.fk(result) - Vec3(x, y, z)).norm();

        printf("%.8f %.8f %.8f %.8f %.8f %.8f %.8e\n",
               result.hip_pitch, result.hip_roll, result.hip_yaw,
               result.knee, result.ankle_pitch, result.ankle_roll,
               residual);
        fflush(stdout);
    }
    return 0;
}
