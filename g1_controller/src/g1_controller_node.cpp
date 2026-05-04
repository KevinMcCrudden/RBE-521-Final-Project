/// @file g1_controller_node.cpp
/// @brief ROS2 node entry point. Loads YAML parameters, drives GaitController at 500 Hz,
///   and bridges LowState <-> LowCmd to the simulator or hardware.
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "unitree_hg/msg/low_cmd.hpp"
#include "unitree_hg/msg/low_state.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

#include "g1_controller/desired_command.hpp"
#include "g1_controller/robot_state.hpp"
#include "g1_controller/gait_controller.hpp"
#include "g1_controller/joint_commands.hpp"

/// @brief ROS2 node that bridges hardware I/O to the ROS-free GaitController.
///
/// @details Subscribes to @c lowstate (500 Hz) and @c /cmd_vel, drives
///   GaitController::step() on a 2 ms wall timer, and publishes the resulting
///   LowCmd to @c /lowcmd.
///
///   All PD and QP gains are declared as ROS2 parameters loaded from
///   @c config/gains.yaml and @c config/qp_gains.yaml at launch — no rebuild needed.
///
///   @c /cmd_vel field mapping (reserved for future walk mode):
///     linear.x  → vx (m/s),  linear.y → vy (m/s),  angular.z → wz (rad/s)
///     linear.z  → mode: 0 = IDLE, 1 = STAND, 2 = WALK
class G1ControllerNode : public rclcpp::Node {
public:
    G1ControllerNode() : Node("g1_controller") {
        ControllerGains gains;
        gains.leg_kp = static_cast<float>(this->declare_parameter("leg_kp", 100.0));
        gains.leg_kd = static_cast<float>(this->declare_parameter("leg_kd", 1.0));
        gains.arm_kp = static_cast<float>(this->declare_parameter("arm_kp", 50.0));
        gains.arm_kd = static_cast<float>(this->declare_parameter("arm_kd", 1.0));
        gains.qp_kp       = static_cast<float>(this->declare_parameter("qp_pd_kp",       30.0));
        gains.qp_kd       = static_cast<float>(this->declare_parameter("qp_pd_kd",       3.0));
        gains.qp_tau_rate = static_cast<float>(this->declare_parameter("qp_tau_rate",    10.0));

        // Platform selector (debug.yaml): true => hardware preset, false => MuJoCo preset.
        const bool use_hw = this->declare_parameter("use_hardware_gains", true);
        const std::string suffix = use_hw ? "_hw" : "_sim";
        auto pf = [this, &suffix](const std::string& name, double dflt) {
            return static_cast<float>(this->declare_parameter(name + suffix, dflt));
        };
        gains.stage3_kp_hip_pitch   = pf("stage3_kp_hip_pitch",   use_hw ? 200.0 : 500.0);
        gains.stage3_kp_hip_roll    = pf("stage3_kp_hip_roll",    use_hw ? 200.0 : 500.0);
        gains.stage3_kp_hip_yaw     = pf("stage3_kp_hip_yaw",     use_hw ? 200.0 : 375.0);
        gains.stage3_kp_knee        = pf("stage3_kp_knee",        use_hw ? 150.0 : 375.0);
        gains.stage3_kp_ankle_pitch = pf("stage3_kp_ankle_pitch", use_hw ?  50.0 : 375.0);
        gains.stage3_kp_ankle_roll  = pf("stage3_kp_ankle_roll",  use_hw ?  50.0 : 375.0);
        gains.stage3_kd_hip_pitch   = pf("stage3_kd_hip_pitch",   use_hw ?  10.0 :   8.0);
        gains.stage3_kd_hip_roll    = pf("stage3_kd_hip_roll",    use_hw ?   5.0 :   8.0);
        gains.stage3_kd_hip_yaw     = pf("stage3_kd_hip_yaw",     use_hw ?   5.0 :   8.0);
        gains.stage3_kd_knee        = pf("stage3_kd_knee",        use_hw ?   5.0 :   8.0);
        gains.stage3_kd_ankle_pitch = pf("stage3_kd_ankle_pitch", use_hw ?   3.0 :   8.0);
        gains.stage3_kd_ankle_roll  = pf("stage3_kd_ankle_roll",  use_hw ?   2.0 :   8.0);
        RCLCPP_INFO(this->get_logger(), "Stage-3 gains: %s preset",
                    use_hw ? "HARDWARE" : "MUJOCO");
        gains.ik_step_max = this->declare_parameter("ik_step_max", 0.3);
        gains.balance_kp  = this->declare_parameter("balance_kp", 250.0);
        gains.balance_kd  = this->declare_parameter("balance_kd",  15.0);

        WholeBodyQP::Gains qp;
        qp.kp_com_x     = this->declare_parameter("qp_kp_com_x",   20.0);
        qp.kd_com_x     = this->declare_parameter("qp_kd_com_x",    8.0);
        qp.kp_com_y     = this->declare_parameter("qp_kp_com_y",   20.0);
        qp.kd_com_y     = this->declare_parameter("qp_kd_com_y",    8.0);
        qp.kp_com_z     = this->declare_parameter("qp_kp_com_z",   20.0);
        qp.kd_com_z     = this->declare_parameter("qp_kd_com_z",    8.0);
        qp.kp_pitch     = this->declare_parameter("qp_kp_pitch",   50.0);
        qp.kd_pitch     = this->declare_parameter("qp_kd_pitch",    7.0);
        qp.kp_roll      = this->declare_parameter("qp_kp_roll",    50.0);
        qp.kd_roll      = this->declare_parameter("qp_kd_roll",     7.0);
        qp.w_com_x      = this->declare_parameter("qp_w_com_x",    10.0);
        qp.w_com_y      = this->declare_parameter("qp_w_com_y",    10.0);
        qp.w_com_z      = this->declare_parameter("qp_w_com_z",     0.2);
        qp.w_pitch      = this->declare_parameter("qp_w_pitch",   100.0);
        qp.w_roll       = this->declare_parameter("qp_w_roll",    100.0);
        qp.lambda       = this->declare_parameter("qp_lambda",      1e-4);
        qp.lambda_ddq   = this->declare_parameter("qp_lambda_ddq",  1e-4);
        qp.lambda_fric  = this->declare_parameter("qp_lambda_fric", 1e-3);
        qp.lambda_Fz    = this->declare_parameter("qp_lambda_Fz",   5e-3);
        qp.tau_max_hip     = this->declare_parameter("qp_tau_max_hip",     88.0);
        qp.tau_max_hip_yaw = this->declare_parameter("qp_tau_max_hip_yaw",  0.0);
        qp.tau_max_knee    = this->declare_parameter("qp_tau_max_knee",   139.0);
        qp.tau_max_ankle   = this->declare_parameter("qp_tau_max_ankle",   50.0);
        qp.mu            = this->declare_parameter("qp_mu",            1.0);
        qp.Fz_lb         = this->declare_parameter("qp_Fz_lb",        50.0);

        Stage3Behavior behavior;
        behavior.use_pos_ik             = this->declare_parameter("use_pos_ik",             true);
        behavior.apply_qp_u             = this->declare_parameter("apply_qp_u",             true);
        behavior.apply_ankle_balance_pd = this->declare_parameter("apply_ankle_balance_pd", false);
        behavior.use_warm_start_ik      = this->declare_parameter("use_warm_start_ik",      false);

        Stage3Diagnostics::Flags debug_flags;
        debug_flags.interval_s = this->declare_parameter("debug_log_interval_s", 1.0);
        debug_flags.gcomp      = this->declare_parameter("debug_log_gcomp",      true);
        debug_flags.qp         = this->declare_parameter("debug_log_qp",         true);
        debug_flags.b0         = this->declare_parameter("debug_log_b0",         true);
        debug_flags.posik      = this->declare_parameter("debug_log_posik",      true);
        debug_flags.mode       = this->declare_parameter("debug_log_mode",       true);

        lowstate_sub_ = this->create_subscription<unitree_hg::msg::LowState>(
            "lowstate", 10,
            [this](const unitree_hg::msg::LowState::SharedPtr msg) {
                state_.update(msg);
                lowstate_received_ = true;
            });

        cmdvel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                cmd_.vx = static_cast<float>(msg->linear.x);
                cmd_.vy = static_cast<float>(msg->linear.y);
                cmd_.wz = static_cast<float>(msg->angular.z);
                int mode_int = static_cast<int>(msg->linear.z);
                if      (mode_int == 1) cmd_.mode = DesiredCommand::Mode::STAND;
                else if (mode_int == 2) cmd_.mode = DesiredCommand::Mode::WALK;
                else                   cmd_.mode = DesiredCommand::Mode::IDLE;
            });

        lowcmd_pub_ = this->create_publisher<unitree_hg::msg::LowCmd>("/lowcmd", 10);

        const std::string pkg_share =
            ament_index_cpp::get_package_share_directory("g1_controller");
        const std::string urdf_path = pkg_share + "/config_29dof/g1_29dof.urdf";
        controller_ = std::make_unique<GaitController>(
            gains, urdf_path, qp, behavior, debug_flags);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(control_dt_ * 1000)),
            [this] { control_loop(); });

        RCLCPP_INFO(this->get_logger(),
                    "G1 controller started — leg_kp=%.1f kd=%.1f  arm_kp=%.1f kd=%.1f  "
                    "stage3 hp_kp=%.0f kn_kp=%.0f ap_kp=%.0f  "
                    "QP kp_pitch=%.1f kd_pitch=%.1f lambda=%.0e",
                    gains.leg_kp, gains.leg_kd, gains.arm_kp, gains.arm_kd,
                    gains.stage3_kp_hip_pitch, gains.stage3_kp_knee, gains.stage3_kp_ankle_pitch,
                    qp.kp_pitch, qp.kd_pitch, qp.lambda);
    }

private:
    /// @brief Run one GaitController tick and publish the resulting LowCmd.
    /// @details Skips publishing until at least one /lowstate has been received,
    ///   matching the Unitree example's pattern. Sending packets with
    ///   mode_machine = 0 before the robot has identified itself can latch
    ///   the firmware into a safety state on some G1 revisions.
    void control_loop() {
        if (!lowstate_received_)
            return;
        JointTargets targets = controller_->step(state_, control_dt_, cmd_);
        auto low_cmd = build_low_cmd(targets, state_.mode_machine);
        lowcmd_pub_->publish(low_cmd);
    }

    static constexpr double control_dt_ = 0.002; ///< Control period: 2 ms = 500 Hz.

    RobotState     state_;  ///< Latest sensor snapshot, updated by the lowstate subscriber.
    DesiredCommand cmd_;    ///< Latest operator command, updated by the cmd_vel subscriber.
    bool           lowstate_received_{false}; ///< True once the first /lowstate message has arrived.
    std::unique_ptr<GaitController> controller_; ///< ROS-free gait and balance controller.

    rclcpp::Subscription<unitree_hg::msg::LowState>::SharedPtr  lowstate_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr  cmdvel_sub_;
    rclcpp::Publisher<unitree_hg::msg::LowCmd>::SharedPtr       lowcmd_pub_;
    rclcpp::TimerBase::SharedPtr                                timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<G1ControllerNode>());
    rclcpp::shutdown();
    return 0;
}
