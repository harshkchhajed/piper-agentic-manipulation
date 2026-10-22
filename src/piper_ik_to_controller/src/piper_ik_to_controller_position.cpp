#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <urdf/model.h>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <Eigen/Dense>
#include <memory>
#include <vector>
#include <string>
#include <mutex>
#include <algorithm>
#include <chrono>
#include <cmath>

#include "piper_eval_msgs/msg/piper_teleop_metric.hpp"
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include <osqp/osqp.h>
#include <osqp/cs.h>

class PositionIKControllerNode : public rclcpp::Node
{
public:
    PositionIKControllerNode(const rclcpp::NodeOptions &options) : Node("piper_ik_to_controller_position", options)
    {
        // --- Parameters ---
        // Defaults below are the effective values; config/piper_ik.yaml sets the same ones. main() uses
        // automatically_declare_parameters_from_overrides(true), so anything in the yaml/launch is already
        // declared: declare only what is missing (a second declare throws ParameterAlreadyDeclaredException).
        auto declare = [this](const std::string &name, const rclcpp::ParameterValue &value)
        {
            if (!this->has_parameter(name))
                this->declare_parameter(name, value);
        };
        declare("control_rate_hz", rclcpp::ParameterValue(30.0));
        declare("singularity_damping", rclcpp::ParameterValue(0.05));
        declare("max_joint_velocity", rclcpp::ParameterValue(3.0));
        declare("ik_iterations", rclcpp::ParameterValue(50));    // Max iterations per step
        declare("ik_tolerance", rclcpp::ParameterValue(0.005));  // Stop if error < 5 mm
        declare("joint_state_topic", rclcpp::ParameterValue(std::string("/joint_states_feedback")));
        declare("joint_command_topic", rclcpp::ParameterValue(std::string("/joint_states")));
        declare("arm_trajectory_topic", rclcpp::ParameterValue(std::string("/arm_controller/joint_trajectory")));
        // Safety: stop commanding when joint feedback is older than this (s)
        declare("feedback_timeout_s", rclcpp::ParameterValue(0.5));
        // Commands are chained from the previous command; re-anchor to measured state beyond this (rad)
        declare("resync_threshold_rad", rclcpp::ParameterValue(0.1));
        // Largest joint change allowed inside one IK iteration (rad)
        declare("ik_max_step_rad", rclcpp::ParameterValue(0.2));

        // Accept 30 as well as 30.0 from the yaml (auto-declared parameters keep the yaml's type)
        auto num = [this](const std::string &name)
        {
            auto p = this->get_parameter(name);
            return p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? static_cast<double>(p.as_int())
                                                                              : p.as_double();
        };
        control_rate_hz_ = num("control_rate_hz");
        singularity_damping_ = num("singularity_damping");
        max_joint_velocity_ = num("max_joint_velocity");
        ik_max_iter_ = this->get_parameter("ik_iterations").as_int();
        ik_tol_ = num("ik_tolerance");
        joint_state_topic_ = this->get_parameter("joint_state_topic").as_string();
        joint_command_topic_ = this->get_parameter("joint_command_topic").as_string();
        arm_trajectory_topic_ = this->get_parameter("arm_trajectory_topic").as_string();
        feedback_timeout_s_ = num("feedback_timeout_s");
        resync_threshold_ = num("resync_threshold_rad");
        ik_max_step_ = num("ik_max_step_rad");
        if (!(control_rate_hz_ > 0.0))
        {
            RCLCPP_WARN(get_logger(), "control_rate_hz must be > 0; using 30");
            control_rate_hz_ = 30.0;
        }

        if (!initializeKDLSolver())
        {
            RCLCPP_FATAL(get_logger(), "Failed to initialize KDL. Shutting down.");
            throw std::runtime_error("KDL initialization failed");
        }

        if (!initializeOSQPSolver())
        {
            RCLCPP_FATAL(get_logger(), "Failed to initialize OSQP. Shutting down.");
            throw std::runtime_error("OSQP initialization failed");
        }

        auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/target_pose", qos, std::bind(&PositionIKControllerNode::onPose, this, std::placeholders::_1));

        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            joint_state_topic_, qos, std::bind(&PositionIKControllerNode::onJointState, this, std::placeholders::_1));

        joint_command_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(joint_command_topic_, 10);
        arm_trajectory_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(arm_trajectory_topic_, 10);
        metrics_pub_ = this->create_publisher<piper_eval_msgs::msg::PiperTeleopMetric>("/piper/teleop_metrics_raw", 10);
        last_target_header_ = std::make_shared<std_msgs::msg::Header>();

        auto control_period = std::chrono::duration<double>(1.0 / control_rate_hz_);
        control_timer_ = this->create_wall_timer(control_period, std::bind(&PositionIKControllerNode::controlLoop, this));

        RCLCPP_INFO(get_logger(), "Iterative Position IK Controller (Newton-Raphson + QP Safety) Ready.");
    }

    ~PositionIKControllerNode()
    {
        if (osqp_initialized_)
        {
            osqp_cleanup(workspace_);
            if (data_.P)
                c_free(data_.P);
            if (data_.A)
                c_free(data_.A);
        }
    }

private:
    bool initializeKDLSolver()
    {
        std::string urdf_string;
        this->get_parameter_or("robot_description", urdf_string, std::string(""));
        KDL::Tree tree;
        if (!kdl_parser::treeFromString(urdf_string, tree))
            return false;
        if (!tree.getChain("base_link", "gripper_base", chain_))
            return false;

        fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
        jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
        dof_ = chain_.getNrOfJoints();

        urdf::Model model;
        if (!model.initString(urdf_string))
            return false;

        joint_names_.resize(dof_);
        q_min_.resize(dof_);
        q_max_.resize(dof_);
        unsigned int j = 0;
        for (const auto &segment : chain_.segments)
        {
            auto joint = segment.getJoint();
            if (joint.getType() != KDL::Joint::None)
            {
                joint_names_[j] = joint.getName();
                auto urdf_joint = model.getJoint(joint.getName());
                if (urdf_joint && urdf_joint->limits)
                {
                    q_min_(j) = urdf_joint->limits->lower;
                    q_max_(j) = urdf_joint->limits->upper;
                }
                j++;
            }
        }
        current_joint_positions_.resize(dof_);
        current_joint_positions_.data.setZero();
        return true;
    }

    bool initializeOSQPSolver()
    {
        P_x_.resize(dof_, 1.0);
        P_i_.resize(dof_);
        P_p_.resize(dof_ + 1);
        A_x_.resize(dof_, 1.0);
        A_i_.resize(dof_);
        A_p_.resize(dof_ + 1);

        for (unsigned int i = 0; i < dof_; ++i)
        {
            P_i_[i] = i;
            P_p_[i] = i;
            A_i_[i] = i;
            A_p_[i] = i;
        }
        P_p_[dof_] = dof_;
        A_p_[dof_] = dof_;

        q_vec_.resize(dof_);
        l_vec_.resize(dof_);
        u_vec_.resize(dof_);

        osqp_set_default_settings(&settings_);
        settings_.verbose = false;
        settings_.warm_start = true;
        settings_.polish = true;

        data_.n = dof_;
        data_.m = dof_;

        csc *P_csc = (csc *)c_malloc(sizeof(csc));
        P_csc->m = dof_;
        P_csc->n = dof_;
        P_csc->nzmax = dof_;
        P_csc->x = P_x_.data();
        P_csc->i = P_i_.data();
        P_csc->p = P_p_.data();
        P_csc->nz = -1;
        data_.P = P_csc;

        csc *A_csc = (csc *)c_malloc(sizeof(csc));
        A_csc->m = dof_;
        A_csc->n = dof_;
        A_csc->nzmax = dof_;
        A_csc->x = A_x_.data();
        A_csc->i = A_i_.data();
        A_csc->p = A_p_.data();
        A_csc->nz = -1;
        data_.A = A_csc;

        data_.q = q_vec_.data();
        data_.l = l_vec_.data();
        data_.u = u_vec_.data();

        if (osqp_setup(&workspace_, &data_, &settings_) != 0)
            return false;
        osqp_initialized_ = true;
        return true;
    }

    void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        // Accept only complete, finite arm states: a partial message would leave stale/zero joints
        KDL::JntArray q(dof_);
        for (size_t i = 0; i < dof_; ++i)
        {
            auto it = std::find(msg->name.begin(), msg->name.end(), joint_names_[i]);
            size_t idx = std::distance(msg->name.begin(), it);
            if (it == msg->name.end() || idx >= msg->position.size() || !std::isfinite(msg->position[idx]))
                return;
            q(i) = msg->position[idx];
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_joint_positions_ = q;
        last_joint_state_time_ = std::chrono::steady_clock::now();
        has_received_joint_state_ = true;
    }

    void onPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        const auto &p = msg->pose.position;
        const auto &o = msg->pose.orientation;
        double qn = std::sqrt(o.x * o.x + o.y * o.y + o.z * o.z + o.w * o.w);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(qn) || qn < 1e-3)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring invalid target pose (NaN/Inf or zero quaternion)");
            return;
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_frame_.p = KDL::Vector(p.x, p.y, p.z);
        target_frame_.M = KDL::Rotation::Quaternion(o.x / qn, o.y / qn, o.z / qn, o.w / qn);
        *last_target_header_ = msg->header;
        has_target_ = true;
    }

    void controlLoop()
    {
        if (!has_received_joint_state_ || !has_target_ || !osqp_initialized_)
            return;

        KDL::JntArray q_meas(dof_);
        KDL::Frame frame_target;
        std_msgs::msg::Header target_header;
        std::chrono::steady_clock::time_point js_time;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            q_meas = current_joint_positions_;
            frame_target = target_frame_;
            target_header = *last_target_header_;
            js_time = last_joint_state_time_;
        }

        // Watchdog: never plan from stale feedback (driver crash, CAN loss, sim paused)
        double js_age = std::chrono::duration<double>(std::chrono::steady_clock::now() - js_time).count();
        if (js_age > feedback_timeout_s_)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Joint feedback is %.2fs old (> %.2fs): holding, no commands sent", js_age, feedback_timeout_s_);
            have_cmd_ = false; // re-anchor to measured state when feedback returns
            return;
        }

        // Chain commands from the previous command (smooth, no hunting around the servo's steady-state
        // error); re-anchor to the measured state when the arm has fallen behind or been moved.
        KDL::JntArray q_curr_real = q_meas;
        if (have_cmd_)
        {
            double drift = 0.0;
            for (unsigned int i = 0; i < dof_; ++i)
                drift = std::max(drift, std::abs(q_cmd_prev_(i) - q_meas(i)));
            if (drift < resync_threshold_)
                q_curr_real = q_cmd_prev_;
        }

        // Steady clock: with use_sim_time the node clock only advances with /clock (10 Hz in Gazebo),
        // so solver time measured on it read 0 in sim
        auto t_pre_ik = std::chrono::steady_clock::now();

        // --- Newton-Raphson iterative IK (damped, step-limited, best-iterate) ---
        // Error metric used to compare iterates: metres + 0.1 m per radian
        auto pose_error = [&](const KDL::JntArray &q)
        {
            KDL::Frame f;
            fk_solver_->JntToCart(q, f);
            KDL::Twist e = KDL::diff(f, frame_target);
            return e.vel.Norm() + 0.1 * e.rot.Norm();
        };
        KDL::JntArray q_sol = q_curr_real;
        KDL::JntArray q_best = q_curr_real;
        const double err_start = pose_error(q_curr_real);
        double err_best = err_start;

        for (int iter = 0; iter < ik_max_iter_; ++iter)
        {
            KDL::Frame frame_sol;
            fk_solver_->JntToCart(q_sol, frame_sol);

            KDL::Twist error = KDL::diff(frame_sol, frame_target);

            // Check convergence (using translation magnitude)
            if (error.vel.Norm() < ik_tol_ && error.rot.Norm() < ik_tol_ * 2.0)
            {
                break;
            }

            Eigen::Matrix<double, 6, 1> err_eigen;
            err_eigen << error.vel.x(), error.vel.y(), error.vel.z(),
                error.rot.x(), error.rot.y(), error.rot.z();

            KDL::Jacobian J_kdl(dof_);
            jac_solver_->JntToJac(q_sol, J_kdl);
            Eigen::MatrixXd J = J_kdl.data;

            // Damped Least Squares for this step
            Eigen::Matrix<double, 6, 6> JJt = J * J.transpose();
            double manipulability = sqrt(std::abs(JJt.determinant()));
            // Always a little damping (unreachable targets make the undamped step explode), more near singularities
            double lambda = (manipulability < 0.01) ? singularity_damping_ : 1e-4;

            Eigen::Matrix<double, 6, 6> A = JJt + lambda * Eigen::Matrix<double, 6, 6>::Identity();
            Eigen::VectorXd delta_q = J.transpose() * A.ldlt().solve(err_eigen);
            double step = delta_q.cwiseAbs().maxCoeff();
            if (!std::isfinite(step))
                break;
            if (step > ik_max_step_)
                delta_q *= ik_max_step_ / step;

            // Apply the update to our virtual solution
            for (unsigned int i = 0; i < dof_; ++i)
            {
                q_sol(i) += delta_q(i);
                // IMPORTANT: Keep virtual solution within joint limits during iteration
                q_sol(i) = std::clamp(q_sol(i), q_min_(i), q_max_(i));
            }
            double err = pose_error(q_sol);
            if (err < err_best)
            {
                err_best = err;
                q_best = q_sol;
            }
        }
        // Unreachable / non-converged targets: use the best iterate, never one worse than where we are.
        // (Returning the last iterate made the command jump between limit corners every cycle.)
        q_sol = q_best;

        // --- 3. Safety: Enforce Velocity Limits via QP ---
        // We now have 'q_sol' (Position Goal) and 'q_curr_real' (Current State).
        // We need to calculate the velocity required to get there in ONE timestep.
        double dt = 1.0 / control_rate_hz_;
        Eigen::VectorXd q_dot_needed(dof_);

        for (unsigned int i = 0; i < dof_; ++i)
        {
            q_dot_needed(i) = (q_sol(i) - q_curr_real(i)) / dt;
        }

        // Solve QP to find the closest safe velocity to 'q_dot_needed'
        Eigen::VectorXd q_dot_safe(dof_);

        // Cost: Minimize difference from needed velocity
        for (unsigned int i = 0; i < dof_; ++i)
            q_vec_[i] = (c_float)-q_dot_needed(i);
        osqp_update_lin_cost(workspace_, q_vec_.data());

        // Constraints: Absolute Velocity limits & Joint Position Limits
        std::vector<double> lo(dof_), hi(dof_);
        for (unsigned int i = 0; i < dof_; ++i)
        {
            double v_lim = max_joint_velocity_;
            double p_min_v = (q_min_(i) - q_curr_real(i)) / dt;
            double p_max_v = (q_max_(i) - q_curr_real(i)) / dt;
            lo[i] = std::max(-v_lim, p_min_v);
            hi[i] = std::min(v_lim, p_max_v);
            if (lo[i] > hi[i])
            {
                // Joint reads outside its URDF limit by more than one step (offset / glitch):
                // hold it rather than snapping it back in a single step.
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "%s at %.3f rad is outside its limits [%.3f, %.3f]: holding it",
                                     joint_names_[i].c_str(), q_curr_real(i), q_min_(i), q_max_(i));
                lo[i] = hi[i] = 0.0;
            }
            l_vec_[i] = (c_float)lo[i];
            u_vec_[i] = (c_float)hi[i];
        }
        bool qp_ok = osqp_update_bounds(workspace_, l_vec_.data(), u_vec_.data()) == 0 &&
                     osqp_solve(workspace_) == 0 && workspace_->info->status_val == OSQP_SOLVED;
        for (unsigned int i = 0; i < dof_; ++i)
        {
            // P = I and A = I, so the QP optimum is exactly this clamp; it is also the fallback
            double v = qp_ok ? workspace_->solution->x[i] : q_dot_needed(i);
            q_dot_safe(i) = std::isfinite(v) ? std::clamp(v, lo[i], hi[i]) : 0.0;
        }

        // --- 4. Final Position Command Integration ---
        KDL::JntArray q_next(dof_);
        for (unsigned int i = 0; i < dof_; ++i)
            q_next(i) = q_curr_real(i) + q_dot_safe(i) * dt; // bounds above keep this within limits and rate

        if (!q_next.data.allFinite())
        {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Non-finite joint command suppressed");
            return;
        }
        q_cmd_prev_ = q_next;
        have_cmd_ = true;

        auto t_post_ik = std::chrono::steady_clock::now();
        sendJointCommands(q_next);

        // --- Metrics ---
        // Pose sources (bridges, dashboard) stamp with wall time, also in sim: compare with wall time
        auto t_cmd = wall_clock_.now();
        piper_eval_msgs::msg::PiperTeleopMetric metric;
        metric.header = target_header;
        metric.target_pose.position.x = frame_target.p.x();
        metric.target_pose.position.y = frame_target.p.y();
        metric.target_pose.position.z = frame_target.p.z();
        frame_target.M.GetQuaternion(metric.target_pose.orientation.x, metric.target_pose.orientation.y, metric.target_pose.orientation.z, metric.target_pose.orientation.w);
        metric.ik_solver_delay_ms = std::chrono::duration<double, std::milli>(t_post_ik - t_pre_ik).count();
        metric.e2e_latency_ms_at_control = (t_cmd - rclcpp::Time(target_header.stamp, RCL_SYSTEM_TIME)).seconds() * 1000.0;
        metrics_pub_->publish(metric);
    }

    void sendJointCommands(const KDL::JntArray &q)
    {
        auto now = this->get_clock()->now();

        // 1. Maintain sensor_msgs/JointState for backward compatibility
        sensor_msgs::msg::JointState js_msg;
        js_msg.header.stamp = now;
        js_msg.name = joint_names_;
        js_msg.position.assign(q.data.data(), q.data.data() + dof_);
        joint_command_pub_->publish(js_msg);

        // 2. Publish trajectory_msgs/JointTrajectory to arm controller
        // Zero stamp = JTC starts on receipt; a sim-time stamp can already be
        // past the 50ms horizon when /clock lags, and JTC rejects it.
        trajectory_msgs::msg::JointTrajectory traj_msg;
        traj_msg.joint_names = joint_names_;

        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions.assign(q.data.data(), q.data.data() + dof_);
        // Time from start based on control cycle (minimum 50ms)
        double dt_sec = (control_rate_hz_ > 0.0) ? (1.0 / control_rate_hz_) : 0.05;
        if (dt_sec < 0.05)
        {
            dt_sec = 0.05;
        }
        int32_t sec = static_cast<int32_t>(dt_sec);
        uint32_t nanosec = static_cast<uint32_t>((dt_sec - sec) * 1e9);
        point.time_from_start.sec = sec;
        point.time_from_start.nanosec = nanosec;

        traj_msg.points.push_back(point);
        arm_trajectory_pub_->publish(traj_msg);
    }

    // Members
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_command_pub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr arm_trajectory_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    std::mutex state_mutex_;
    bool has_received_joint_state_ = false, has_target_ = false;

    std::string joint_state_topic_;
    std::string joint_command_topic_;
    std::string arm_trajectory_topic_;
    double feedback_timeout_s_ = 0.5, resync_threshold_ = 0.1, ik_max_step_ = 0.2;
    std::chrono::steady_clock::time_point last_joint_state_time_{};
    KDL::JntArray q_cmd_prev_;
    bool have_cmd_ = false;

    rclcpp::Publisher<piper_eval_msgs::msg::PiperTeleopMetric>::SharedPtr metrics_pub_;
    rclcpp::Clock wall_clock_{RCL_SYSTEM_TIME};
    std::shared_ptr<std_msgs::msg::Header> last_target_header_;

    KDL::Chain chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
    unsigned int dof_;
    std::vector<std::string> joint_names_;
    KDL::JntArray q_min_, q_max_, current_joint_positions_;
    KDL::Frame target_frame_;

    double control_rate_hz_, singularity_damping_, max_joint_velocity_, ik_tol_;
    int ik_max_iter_;

    OSQPWorkspace *workspace_ = nullptr;
    OSQPSettings settings_;
    OSQPData data_;
    bool osqp_initialized_ = false;
    std::vector<c_float> q_vec_, l_vec_, u_vec_, P_x_, A_x_;
    std::vector<c_int> P_i_, A_i_, P_p_, A_p_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<PositionIKControllerNode>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
