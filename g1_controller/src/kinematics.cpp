/// @file kinematics.cpp
/// @brief Product-of-Exponentials kinematics for one G1 leg (used by Stages 1-2).
///   FK, DLS IK, body Jacobian, per-leg gravity comp, and whole-body COM (legs + lumped upper body).
#include "g1_controller/kinematics.hpp"

namespace {

/// @brief Build a rotation matrix from ZYX Euler angles.
Mat3 rpy_to_rot(float r, float p, float y) {
    float cr = std::cos(r), sr = std::sin(r);
    float cp = std::cos(p), sp = std::sin(p);
    float cy = std::cos(y), sy = std::sin(y);
    Mat3 Rz, Ry, Rx;
    Rz << cy, -sy,  0,   sy,  cy,  0,   0,   0,  1;
    Ry << cp,   0, sp,    0,   1,  0, -sp,   0, cp;
    Rx <<  1,   0,  0,    0,  cr, -sr,   0,  sr, cr;
    return Rz * Ry * Rx;
}

/// @brief 3×3 skew-symmetric matrix of @p v.
Mat3 skew(const Vec3& v) {
    Mat3 S;
    S <<     0, -v.z(),  v.y(),
          v.z(),     0, -v.x(),
         -v.y(),  v.x(),     0;
    return S;
}

/// @brief Matrix exponential of unit screw axis S=[ω;v] through angle θ (Modern Robotics eq. 3.51).
SE3 screw_exp(const Vec6& S, float theta) {
    const Vec3  omega = S.head<3>();
    const Vec3  v     = S.tail<3>();
    const float s     = std::sin(theta);
    const float c     = std::cos(theta);
    const Mat3  K     = skew(omega);
    const Mat3  R     = Mat3::Identity() + s * K + (1.f - c) * (K * K);
    const Vec3  p     = (Mat3::Identity() - R) * omega.cross(v) + omega * omega.dot(v) * theta;
    SE3 T = SE3::Identity();
    T.topLeftCorner<3, 3>()  = R;
    T.topRightCorner<3, 1>() = p;
    return T;
}

/// @brief Space-frame screw axes and home transforms for one leg chain.
struct LegChain {
    std::array<Vec6, 6> S;      ///< Space-frame screw axes at q=0.
    std::array<SE3, 6>  T_link; ///< Home transforms: space → joint i at q=0.
    SE3 M;                       ///< ankle_roll_link home transform (end-effector).
};

/// @brief URDF joint parameters: parent-frame translation, structural RPY, and joint axis.
struct UrdfJoint { float xyz[3]; float rpy[3]; float axis[3]; };

static const UrdfJoint LEFT_URDF[6] = {
    {{  0.f,         0.f,          0.f       }, {0.f,  0.f,     0.f}, {0.f, 1.f, 0.f}},
    {{  0.f,         0.052f,      -0.030465f }, {0.f, -0.1749f, 0.f}, {1.f, 0.f, 0.f}},
    {{  0.025001f,   0.f,         -0.12412f  }, {0.f,  0.f,     0.f}, {0.f, 0.f, 1.f}},
    {{ -0.078273f,   0.0021489f,  -0.17734f  }, {0.f,  0.1749f, 0.f}, {0.f, 1.f, 0.f}},
    {{  0.f,        -9.4445e-5f,  -0.30001f  }, {0.f,  0.f,     0.f}, {0.f, 1.f, 0.f}},
    {{  0.f,         0.f,         -0.017558f }, {0.f,  0.f,     0.f}, {1.f, 0.f, 0.f}},
};

static const UrdfJoint RIGHT_URDF[6] = {
    {{  0.f,         0.f,          0.f       }, {0.f,  0.f,     0.f}, {0.f, 1.f, 0.f}},
    {{  0.f,        -0.052f,      -0.030465f }, {0.f, -0.1749f, 0.f}, {1.f, 0.f, 0.f}},
    {{  0.025001f,   0.f,         -0.12412f  }, {0.f,  0.f,     0.f}, {0.f, 0.f, 1.f}},
    {{ -0.078273f,  -0.0021489f,  -0.17734f  }, {0.f,  0.1749f, 0.f}, {0.f, 1.f, 0.f}},
    {{  0.f,         9.4445e-5f,  -0.30001f  }, {0.f,  0.f,     0.f}, {0.f, 1.f, 0.f}},
    {{  0.f,         0.f,         -0.017558f }, {0.f,  0.f,     0.f}, {1.f, 0.f, 0.f}},
};

/// @brief Construct the PoE screw chain from URDF joint parameters.
LegChain build_chain(bool left) {
    const UrdfJoint* urdf = left ? LEFT_URDF : RIGHT_URDF;
    LegChain chain;
    SE3 T_cur = SE3::Identity();
    for (int i = 0; i < 6; ++i) {
        const Vec3 p_in_parent(urdf[i].xyz[0], urdf[i].xyz[1], urdf[i].xyz[2]);
        const Mat3 R_struct    = rpy_to_rot(urdf[i].rpy[0], urdf[i].rpy[1], urdf[i].rpy[2]);
        const Vec3 axis_local(urdf[i].axis[0], urdf[i].axis[1], urdf[i].axis[2]);
        const Vec3 p_joint     = T_cur.topLeftCorner<3,3>() * p_in_parent + T_cur.topRightCorner<3,1>();
        const Vec3 omega       = T_cur.topLeftCorner<3,3>() * R_struct * axis_local;
        chain.S[i].head<3>()   = omega;
        chain.S[i].tail<3>()   = -omega.cross(p_joint);
        SE3 T_joint = SE3::Identity();
        T_joint.topLeftCorner<3,3>()  = R_struct;
        T_joint.topRightCorner<3,1>() = p_in_parent;
        T_cur = T_cur * T_joint;
        chain.T_link[i] = T_cur;
    }
    chain.M = T_cur;
    return chain;
}

/// @brief Return the cached left or right leg chain (built once on first access).
const LegChain& get_chain(bool left) {
    static LegChain L = build_chain(true);
    static LegChain R = build_chain(false);
    return left ? L : R;
}

/// @brief Per-link inertial data: mass and COM in the link frame.
struct LinkInertia { float mass; float com[3]; };

static const LinkInertia LEFT_LINK_INERTIA[6] = {
    {1.350f, { 0.002741f,  0.047791f, -0.026060f}},
    {1.520f, { 0.029812f, -0.001045f, -0.087934f}},
    {1.702f, {-0.057709f, -0.010981f, -0.150780f}},
    {1.932f, { 0.005457f,  0.003964f, -0.120740f}},
    {0.074f, {-0.007269f,  0.000000f,  0.011137f}},
    {0.608f, { 0.026505f,  0.000000f, -0.016425f}},
};

static const LinkInertia RIGHT_LINK_INERTIA[6] = {
    {1.350f, { 0.002741f, -0.047791f, -0.026060f}},
    {1.520f, { 0.029812f,  0.001045f, -0.087934f}},
    {1.702f, {-0.057709f,  0.010981f, -0.150780f}},
    {1.932f, { 0.005457f, -0.003964f, -0.120740f}},
    {0.074f, {-0.007269f,  0.000000f,  0.011137f}},
    {0.608f, { 0.026505f,  0.000000f, -0.016425f}},
};

/// @brief Lumped upper-body mass (pelvis + waist + torso + head; arms omitted, assumed symmetric).
static constexpr float UPPER_MASS = 3.813f + 0.244f + 0.047f + 8.562f + 1.036f;
static const Vec3 UPPER_COM(-0.000396f, 0.000182f, 0.143138f); ///< Upper-body COM in pelvis frame (m).

static const Vec3 P_LHP( 0.f,  0.064452f, -0.1027f); ///< Pelvis → left  hip-pitch joint offset (m).
static const Vec3 P_RHP( 0.f, -0.064452f, -0.1027f); ///< Pelvis → right hip-pitch joint offset (m).

/// @brief Pack a LegJoints struct into a plain float array.
inline void joints_to_array(const LegJoints& j, float q[6]) {
    q[0]=j.hip_pitch; q[1]=j.hip_roll; q[2]=j.hip_yaw;
    q[3]=j.knee;      q[4]=j.ankle_pitch; q[5]=j.ankle_roll;
}

/// @brief Unpack a plain float array into a LegJoints struct.
inline LegJoints array_to_joints(const float q[6]) {
    return {q[0], q[1], q[2], q[3], q[4], q[5]};
}

/// @brief Run the PoE FK pass and optionally compute the 3×6 position Jacobian in one traversal.
/// @param J_p Pointer to output Jacobian; pass @c nullptr to skip Jacobian computation.
/// @return SE3 foot pose in the hip-pitch frame.
SE3 fk_and_jacobian(const LegChain& chain, const float q[6], Jac3* J_p) {
    struct RP { Mat3 R; Vec3 p; };
    std::array<RP, 6> accum;
    SE3 T = SE3::Identity();
    for (int i = 0; i < 6; ++i) {
        accum[i] = {T.topLeftCorner<3,3>(), T.topRightCorner<3,1>()};
        T = T * screw_exp(chain.S[i], q[i]);
    }
    const SE3 T_ee = T * chain.M;
    if (J_p) {
        const Vec3 p_EE = T_ee.topRightCorner<3,1>();
        for (int i = 0; i < 6; ++i) {
            const Vec3 omega_s = accum[i].R * chain.S[i].head<3>();
            const Vec3 v_s     = accum[i].p.cross(omega_s) + accum[i].R * chain.S[i].tail<3>();
            J_p->col(i) = v_s + omega_s.cross(p_EE);
        }
    }
    return T_ee;
}

/// @brief Compute all six link COM positions in the space frame.
void fk_all_link_coms(const LegChain& chain, const float q[6],
                      const LinkInertia inertia[6], Vec3 p_coms[6])
{
    SE3 accum[7];
    accum[0] = SE3::Identity();
    for (int i = 0; i < 6; ++i)
        accum[i+1] = accum[i] * screw_exp(chain.S[i], q[i]);
    for (int i = 0; i < 6; ++i) {
        const Vec3 com_l(inertia[i].com[0], inertia[i].com[1], inertia[i].com[2]);
        p_coms[i] = accum[i+1].topLeftCorner<3,3>()
                    * (chain.T_link[i].topLeftCorner<3,3>() * com_l
                       + chain.T_link[i].topRightCorner<3,1>())
                    + accum[i+1].topRightCorner<3,1>();
    }
}

}  // namespace

LegKinematics::LegKinematics(bool left) : left_(left) {}

Vec3 LegKinematics::fk(const LegJoints& q) const {
    float qa[6]; joints_to_array(q, qa);
    return fk_and_jacobian(get_chain(left_), qa, nullptr).topRightCorner<3,1>();
}

SE3 LegKinematics::fk_se3(const LegJoints& q) const {
    float qa[6]; joints_to_array(q, qa);
    return fk_and_jacobian(get_chain(left_), qa, nullptr);
}

Jac3 LegKinematics::jacobian(const LegJoints& q) const {
    float qa[6]; joints_to_array(q, qa);
    Jac3 J;
    fk_and_jacobian(get_chain(left_), qa, &J);
    return J;
}

LegJoints LegKinematics::solve_ik(const Vec3& p_des, float yaw_des,
                                   const LegJoints& q_init, float lambda,
                                   int max_iter, float tol) const
{
    const LegChain& chain = get_chain(left_);
    const float lam2 = lambda * lambda;
    float q[6]; joints_to_array(q_init, q);
    q[2] = yaw_des;
    for (int iter = 0; iter < max_iter; ++iter) {
        Jac3 J_p;
        const Vec3 e = p_des - fk_and_jacobian(chain, q, &J_p).topRightCorner<3,1>();
        if (e.norm() < tol) break;
        const Eigen::Matrix3f A = J_p * J_p.transpose() + lam2 * Eigen::Matrix3f::Identity();
        const auto dq = J_p.transpose() * A.inverse() * e;
        for (int i = 0; i < 6; ++i) q[i] += dq[i];
    }
    return array_to_joints(q);
}

Vec6 LegKinematics::gravity_torques(const LegJoints& q) const
{
    const LegChain&    chain   = get_chain(left_);
    const LinkInertia* inertia = left_ ? LEFT_LINK_INERTIA : RIGHT_LINK_INERTIA;
    static const Vec3  g_vec(0.f, 0.f, -9.81f);

    float qa[6]; joints_to_array(q, qa);

    SE3 accum[7];
    accum[0] = SE3::Identity();
    for (int i = 0; i < 6; ++i) accum[i+1] = accum[i] * screw_exp(chain.S[i], qa[i]);

    Vec3 p_com[6];
    for (int i = 0; i < 6; ++i) {
        const Vec3 com_l(inertia[i].com[0], inertia[i].com[1], inertia[i].com[2]);
        p_com[i] = accum[i+1].topLeftCorner<3,3>()
                   * (chain.T_link[i].topLeftCorner<3,3>() * com_l + chain.T_link[i].topRightCorner<3,1>())
                   + accum[i+1].topRightCorner<3,1>();
    }

    float suffix_m[6]; Vec3 suffix_mp[6];
    suffix_m[5]  = inertia[5].mass;
    suffix_mp[5] = inertia[5].mass * p_com[5];
    for (int i = 4; i >= 0; --i) {
        suffix_m[i]  = suffix_m[i+1]  + inertia[i].mass;
        suffix_mp[i] = suffix_mp[i+1] + inertia[i].mass * p_com[i];
    }

    Vec6 tau;
    for (int i = 0; i < 6; ++i) {
        const Vec3 omega_s = accum[i].topLeftCorner<3,3>() * chain.S[i].head<3>();
        const Vec3 v_s     = accum[i].topRightCorner<3,1>().cross(omega_s)
                           + accum[i].topLeftCorner<3,3>() * chain.S[i].tail<3>();
        tau[i] = g_vec.dot(suffix_m[i] * v_s + omega_s.cross(suffix_mp[i]));
    }
    return tau;
}

Jac3 LegKinematics::com_jacobian(const LegJoints& q, float total_mass) const
{
    const LegChain&    chain   = get_chain(left_);
    const LinkInertia* inertia = left_ ? LEFT_LINK_INERTIA : RIGHT_LINK_INERTIA;

    float qa[6]; joints_to_array(q, qa);

    SE3 accum[7];
    accum[0] = SE3::Identity();
    for (int i = 0; i < 6; ++i) accum[i+1] = accum[i] * screw_exp(chain.S[i], qa[i]);

    Vec3 p_com[6];
    for (int i = 0; i < 6; ++i) {
        const Vec3 com_l(inertia[i].com[0], inertia[i].com[1], inertia[i].com[2]);
        p_com[i] = accum[i+1].topLeftCorner<3,3>()
                   * (chain.T_link[i].topLeftCorner<3,3>() * com_l + chain.T_link[i].topRightCorner<3,1>())
                   + accum[i+1].topRightCorner<3,1>();
    }

    float suffix_m[6]; Vec3 suffix_mp[6];
    suffix_m[5]  = inertia[5].mass;
    suffix_mp[5] = inertia[5].mass * p_com[5];
    for (int i = 4; i >= 0; --i) {
        suffix_m[i]  = suffix_m[i+1]  + inertia[i].mass;
        suffix_mp[i] = suffix_mp[i+1] + inertia[i].mass * p_com[i];
    }

    Jac3 J;
    for (int i = 0; i < 6; ++i) {
        const Vec3 omega_s = accum[i].topLeftCorner<3,3>() * chain.S[i].head<3>();
        const Vec3 v_s     = accum[i].topRightCorner<3,1>().cross(omega_s)
                           + accum[i].topLeftCorner<3,3>() * chain.S[i].tail<3>();
        J.col(i) = (suffix_m[i] * v_s + omega_s.cross(suffix_mp[i])) / total_mass;
    }
    return J;
}

void LegKinematics::level_foot(LegJoints& q) const
{
    const SE3   T    = fk_se3(q);
    const float tilt = std::atan2(-T(2, 0), T(2, 2));
    q.ankle_pitch -= tilt;
}

Vec3 compute_com(const LegJoints& jL, const LegJoints& jR)
{
    float qL[6], qR[6];
    joints_to_array(jL, qL);
    joints_to_array(jR, qR);

    Vec3 p_coms_L[6], p_coms_R[6];
    fk_all_link_coms(get_chain(true),  qL, LEFT_LINK_INERTIA,  p_coms_L);
    fk_all_link_coms(get_chain(false), qR, RIGHT_LINK_INERTIA, p_coms_R);

    Vec3  moment = UPPER_MASS * UPPER_COM;
    float mass   = UPPER_MASS;
    for (int i = 0; i < 6; ++i) {
        moment += LEFT_LINK_INERTIA[i].mass  * (P_LHP + p_coms_L[i]);
        moment += RIGHT_LINK_INERTIA[i].mass * (P_RHP + p_coms_R[i]);
        mass   += LEFT_LINK_INERTIA[i].mass  + RIGHT_LINK_INERTIA[i].mass;
    }
    return moment / mass;
}
