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

// --- Custom Messages ---
#include "piper_eval_msgs/msg/piper_teleop_metric.hpp"

// --- OSQP Solver ---
#include <osqp/osqp.h>
#include <osqp/cs.h> // Using the standard C sparse matrix header

class VelocityIKControllerNodeV2 : public rclcpp::Node
{
public:
    VelocityIKControllerNodeV2(const rclcpp::NodeOptions &options) : Node("piper_ik_to_controller_node2", options)
    {
        // --- FIXED: Explicitly declare the robot_description so the launch file can inject the URDF ---
        this->declare_parameter<std::string>("robot_description", "");

        // --- MMC Parameters (Tuned for Realtime Performance) ---

        // Control loop rate (Hz)
        // INCREASED: 30Hz -> 100Hz to reduce discretization latency
        this->declare_parameter<double>("control_rate_hz", 100.0);

        // Position-Based Servoing Gains (v = K * error)
        // INCREASED: 2.0 -> 12.0 to reduce phase lag (lazy following)
        this->declare_parameter<double>("linear_error_gain", 12.0);
        this->declare_parameter<double>("angular_error_gain", 10.0);

        // Physical Limits
        this->declare_parameter<double>("max_joint_velocity", 3.0);
        // NEW: Cartesian Velocity Limit to prevent "impossible" QP requests on large jumps
        this->declare_parameter<double>("max_linear_velocity", 0.5);  // m/s
        this->declare_parameter<double>("max_angular_velocity", 1.5); // rad/s

        // QP Weights
        // lambda_q: Penalizes high joint velocities (Effort minimization)
        // REDUCED: 0.01 -> 0.001 to encourage faster motion
        this->declare_parameter<double>("joint_effort_weight", 0.001);

        // lambda_delta: Penalizes slack (deviation from path).
        // INCREASED: 1000.0 -> 50000.0 to force strict tracking
        this->declare_parameter<double>("slack_weight", 50000.0);

        // Maximization Gain: How strongly to push towards the "center" of joint ranges
        this->declare_parameter<double>("manipulability_gain", 0.5);

        // Fetch Parameters
        control_rate_hz_ = this->get_parameter("control_rate_hz").as_double();
        linear_error_gain_ = this->get_parameter("linear_error_gain").as_double();
        angular_error_gain_ = this->get_parameter("angular_error_gain").as_double();
        max_joint_velocity_ = this->get_parameter("max_joint_velocity").as_double();
        max_linear_velocity_ = this->get_parameter("max_linear_velocity").as_double();
        max_angular_velocity_ = this->get_parameter("max_angular_velocity").as_double();
        joint_effort_weight_ = this->get_parameter("joint_effort_weight").as_double();
        slack_weight_ = this->get_parameter("slack_weight").as_double();
        manipulability_gain_ = this->get_parameter("manipulability_gain").as_double();

        RCLCPP_INFO(get_logger(), "--- MMC Controller (Realtime Tuned) Initialized ---");
        RCLCPP_INFO(get_logger(), "Rate: %.0fHz | P-Gains: L=%.1f A=%.1f", control_rate_hz_, linear_error_gain_, angular_error_gain_);
        RCLCPP_INFO(get_logger(), "Slack Weight: %.1f (Strict Tracking)", slack_weight_);

        // 1. Initialize Kinematics (KDL)
        if (!initializeKDL())
        {
            RCLCPP_FATAL(get_logger(), "KDL initialization failed. Check robot_description.");
            throw std::runtime_error("KDL Init Failed");
        }

        // 2. Initialize Optimization (OSQP)
        if (!initializeOSQP())
        {
            RCLCPP_FATAL(get_logger(), "OSQP initialization failed.");
            throw std::runtime_error("OSQP Init Failed");
        }

        // 3. ROS Interfaces
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/target_pose", qos, std::bind(&VelocityIKControllerNodeV2::onPose, this, std::placeholders::_1));

        bool use_sim = false;
        this->get_parameter_or("use_sim_time", use_sim, false);
        std::string default_joint_topic = use_sim ? "/joint_states" : "/joint_states_feedback";
        std::string joint_states_topic = default_joint_topic;
        this->get_parameter_or("joint_states_topic", joint_states_topic, default_joint_topic);

        joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            joint_states_topic, qos, std::bind(&VelocityIKControllerNodeV2::onJointState, this, std::placeholders::_1));

        joint_command_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/arm_joint_cmd", 10);
        metrics_pub_ = this->create_publisher<piper_eval_msgs::msg::PiperTeleopMetric>("/piper/teleop_metrics_raw", 10);

        auto control_period = std::chrono::duration<double>(1.0 / control_rate_hz_);
        control_timer_ = this->create_wall_timer(control_period, std::bind(&VelocityIKControllerNodeV2::controlLoop, this));

        last_target_header_ = std::make_shared<std_msgs::msg::Header>();

        RCLCPP_INFO(get_logger(), "Controller active and waiting for data...");
    }

    ~VelocityIKControllerNodeV2()
    {
        if (osqp_initialized_)
        {
            osqp_cleanup(workspace_);
            if (data_.P)
                c_free(data_.P);
            if (data_.A)
                c_free(data_.A);
            if (data_.P->x)
                c_free(data_.P->x);
            if (data_.P->i)
                c_free(data_.P->i);
            if (data_.P->p)
                c_free(data_.P->p);
            if (data_.A->x)
                c_free(data_.A->x);
            if (data_.A->i)
                c_free(data_.A->i);
            if (data_.A->p)
                c_free(data_.A->p);
        }
    }

private:
    // --- KDL Setup ---
    bool initializeKDL()
    {
        // FIXED: Safe fetch using the declared parameter
        std::string urdf_string = this->get_parameter("robot_description").as_string();
        if (urdf_string.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "robot_description is empty! Make sure it is passed in the launch file.");
            return false;
        }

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
                if (!urdf_joint || !urdf_joint->limits)
                    return false;
                q_min_(j) = urdf_joint->limits->lower;
                q_max_(j) = urdf_joint->limits->upper;
                j++;
            }
        }
        current_joint_positions_.resize(dof_);
        current_joint_positions_.data.setZero();
        return true;
    }

    // --- OSQP Setup ---
    // Problem: Minimize 1/2 x'Px + q'x  s.t. l <= Ax <= u
    // State x = [ q_dot (size dof) | delta (size 6) ]
    bool initializeOSQP()
    {
        num_vars_ = dof_ + 6;        // Joints + Slack
        num_constraints_ = 6 + dof_; // Task Equality + Joint Limits

        // 1. Cost Matrix P (Diagonal)
        // We want to minimize: effort (q_dot^2) and slack error (delta^2)
        std::vector<c_float> P_x;
        std::vector<c_int> P_i, P_p;
        P_p.push_back(0);

        for (unsigned int i = 0; i < num_vars_; ++i)
        {
            if (i < dof_)
                P_x.push_back(joint_effort_weight_); // Weight on joints
            else
                P_x.push_back(slack_weight_); // Weight on slack

            P_i.push_back(i);
            P_p.push_back(P_x.size());
        }

        // 2. Constraint Matrix A (CSC Format)
        // Structure:
        // [ J   I ]  <- 6 rows: J*qd + delta = v_desired (Task)
        // [ I   0 ]  <- N rows: qd (Joint Limits)

        std::vector<c_float> A_x;
        std::vector<c_int> A_i, A_p;
        A_p.push_back(0);

        // Part 1: Columns for Joint Variables (0 to dof-1)
        for (unsigned int col = 0; col < dof_; ++col)
        {
            // A. Task Rows (0-5): The Jacobian Column
            for (unsigned int row = 0; row < 6; ++row)
            {
                A_x.push_back(0.0); // Placeholder, updated in loop
                A_i.push_back(row);
                // CRITICAL: Store the index of this value in the flat A_x array
                // so we can update strictly these values later without breaking the matrix.
                jacobian_csc_indices_.push_back(A_x.size() - 1);
            }

            // B. Limit Row (6 + col): Identity Matrix
            A_x.push_back(1.0);
            A_i.push_back(6 + col);

            A_p.push_back(A_x.size());
        }

        // Part 2: Columns for Slack Variables (dof to dof+5)
        for (unsigned int col = 0; col < 6; ++col)
        {
            // Task Rows: Identity Matrix (coefficient for delta)
            // Equation: J*qd + 1*delta = v
            A_x.push_back(1.0);
            A_i.push_back(col);

            // No limit rows for slack (unbounded)
            A_p.push_back(A_x.size());
        }

        // 3. Convert to OSQP Structures
        data_.n = num_vars_;
        data_.m = num_constraints_;

        // Allocate P
        csc *P_csc = (csc *)c_malloc(sizeof(csc));
        P_csc->m = num_vars_;
        P_csc->n = num_vars_;
        P_csc->nzmax = P_x.size();
        P_csc->nz = -1;
        P_csc->x = (c_float *)c_malloc(sizeof(c_float) * P_x.size());
        P_csc->i = (c_int *)c_malloc(sizeof(c_int) * P_i.size());
        P_csc->p = (c_int *)c_malloc(sizeof(c_int) * P_p.size());
        memcpy(P_csc->x, P_x.data(), sizeof(c_float) * P_x.size());
        memcpy(P_csc->i, P_i.data(), sizeof(c_int) * P_i.size());
        memcpy(P_csc->p, P_p.data(), sizeof(c_int) * P_p.size());
        data_.P = P_csc;

        // Allocate A
        csc *A_csc = (csc *)c_malloc(sizeof(csc));
        A_csc->m = num_constraints_;
        A_csc->n = num_vars_;
        A_csc->nzmax = A_x.size();
        A_csc->nz = -1;
        A_csc->x = (c_float *)c_malloc(sizeof(c_float) * A_x.size());
        A_csc->i = (c_int *)c_malloc(sizeof(c_int) * A_i.size());
        A_csc->p = (c_int *)c_malloc(sizeof(c_int) * A_p.size());
        memcpy(A_csc->x, A_x.data(), sizeof(c_float) * A_x.size());
        memcpy(A_csc->i, A_i.data(), sizeof(c_int) * A_i.size());
        memcpy(A_csc->p, A_p.data(), sizeof(c_int) * A_p.size());
        data_.A = A_csc;

        // Allocate Vectors
        q_vec_.resize(num_vars_, 0.0);
        l_vec_.resize(num_constraints_, 0.0);
        u_vec_.resize(num_constraints_, 0.0);

        data_.q = q_vec_.data();
        data_.l = l_vec_.data();
        data_.u = u_vec_.data();

        // 4. Settings
        osqp_set_default_settings(&settings_);
        settings_.verbose = false;    // Silence console output
        settings_.polish = true;      // Refine solution
        settings_.warm_start = true;  // Use previous solution as guess
        settings_.time_limit = 0.005; // 5ms timeout (hard realtime constraint)

        // 5. Setup Workspace
        int exitflag = osqp_setup(&workspace_, &data_, &settings_);
        if (exitflag != 0)
        {
            RCLCPP_ERROR(get_logger(), "OSQP Setup failed with error: %d", exitflag);
            return false;
        }

        osqp_initialized_ = true;
        return true;
    }

    // --- Metrics & Data Handling ---

    void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (size_t i = 0; i < dof_; ++i)
        {
            auto it = std::find(msg->name.begin(), msg->name.end(), joint_names_[i]);
            if (it != msg->name.end())
            {
                current_joint_positions_(i) = msg->position[std::distance(msg->name.begin(), it)];
            }
        }
        if (!has_received_joint_state_)
        {
            has_received_joint_state_ = true;
            KDL::Frame initial_frame;
            fk_solver_->JntToCart(current_joint_positions_, initial_frame);
            target_frame_ = initial_frame;
            RCLCPP_INFO(get_logger(), "Controller initialized with robot state.");
        }
    }

    void onPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_frame_.p = KDL::Vector(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
        target_frame_.M = KDL::Rotation::Quaternion(msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z, msg->pose.orientation.w);
        *last_target_header_ = msg->header;
        has_target_ = true;
    }

    // MMC Maximization Gradient
    // Computes gradient to maximize distance from joint limits (Joint Centering)
    Eigen::VectorXd calculateMaximizationGradient(const KDL::JntArray &q_current)
    {
        Eigen::VectorXd gradient(dof_);
        for (unsigned int i = 0; i < dof_; ++i)
        {
            double range = q_max_(i) - q_min_(i);
            double mid = (q_max_(i) + q_min_(i)) / 2.0;
            // Negative sign: QP minimizes cost.
            // We want to MAXIMIZE utility, so we MINIMIZE negative utility.
            gradient(i) = -1.0 * (q_current(i) - mid) / (range * range);
        }
        return gradient;
    }

    void controlLoop()
    {
        if (!has_received_joint_state_ || !has_target_ || !osqp_initialized_)
            return;

        auto t_start = this->get_clock()->now();

        // Safe Data Copy
        KDL::JntArray q_curr(dof_);
        KDL::Frame f_target;
        std_msgs::msg::Header header_cp;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            q_curr = current_joint_positions_;
            f_target = target_frame_;
            header_cp = *last_target_header_;
        }

        // 1. Forward Kinematics & Jacobian
        KDL::Frame f_curr;
        fk_solver_->JntToCart(q_curr, f_curr);

        KDL::Jacobian J_kdl(dof_);
        jac_solver_->JntToJac(q_curr, J_kdl);

        // 2. Calculate Desired Task Velocity (v)
        // Simple proportional controller on Cartesian error
        KDL::Twist twist = KDL::diff(f_curr, f_target);
        Eigen::VectorXd v_des(6);

        // Apply Gains
        v_des << twist.vel.x() * linear_error_gain_,
            twist.vel.y() * linear_error_gain_,
            twist.vel.z() * linear_error_gain_,
            twist.rot.x() * angular_error_gain_,
            twist.rot.y() * angular_error_gain_,
            twist.rot.z() * angular_error_gain_;

        // 2b. Clamp Task Velocity (Crucial for large jumps)
        // If v_des is huge, QP slack cost might be lower than joint effort cost, leading to "lazy" behavior.
        // We clamp it so the solver tries to achieve a feasible speed.
        double lin_speed = v_des.head<3>().norm();
        if (lin_speed > max_linear_velocity_)
        {
            v_des.head<3>() *= (max_linear_velocity_ / lin_speed);
        }
        double ang_speed = v_des.tail<3>().norm();
        if (ang_speed > max_angular_velocity_)
        {
            v_des.tail<3>() *= (max_angular_velocity_ / ang_speed);
        }

        // 3. QP Update: Linear Cost (q vector)
        // Add maximization term (Paper Eq. 12)
        Eigen::VectorXd util_grad = calculateMaximizationGradient(q_curr);
        for (unsigned int i = 0; i < num_vars_; ++i)
        {
            if (i < dof_)
                q_vec_[i] = manipulability_gain_ * util_grad(i);
            else
                q_vec_[i] = 0.0; // Slack variables have no linear cost bias
        }
        osqp_update_lin_cost(workspace_, q_vec_.data());

        // 4. QP Update: Constraint Matrix A (Jacobian Part Only)
        // We only update the values corresponding to J.
        // We use the stored indices to ensure we don't overwrite limit constraints.
        std::vector<c_float> A_new_vals;

        // IMPORTANT: The order here must match the initialization loop exactly!
        // Init Loop: for col { for row { ... } }
        for (unsigned int col = 0; col < dof_; ++col)
        {
            for (unsigned int row = 0; row < 6; ++row)
            {
                A_new_vals.push_back(J_kdl(row, col));
            }
        }

        // Pass the indices explicitly to update only non-zero Jacobian entries
        osqp_update_A(workspace_, A_new_vals.data(), jacobian_csc_indices_.data(), A_new_vals.size());

        // 5. QP Update: Bounds (l and u)
        double dt = 1.0 / control_rate_hz_;

        // 5a. Task Equality (J*qd + delta = v)
        // Since it's equality, l = u = v
        for (unsigned int i = 0; i < 6; ++i)
        {
            l_vec_[i] = v_des(i);
            u_vec_[i] = v_des(i);
        }

        // 5b. Joint Velocity Limits (Velocity Dampers)
        for (unsigned int i = 0; i < dof_; ++i)
        {
            double v_limit = max_joint_velocity_;

            // Distance to hard stops
            double p_min_dist = (q_curr(i) - q_min_(i));
            double p_max_dist = (q_max_(i) - q_curr(i));

            // Damper activation threshold (reduced to 5% for less "lazy" slowing)
            double range = q_max_(i) - q_min_(i);
            double damper_thresh = range * 0.05;

            double v_min_dyn = -v_limit;
            double v_max_dyn = v_limit;

            // Apply Damper
            if (p_min_dist < damper_thresh)
            {
                // If p_min_dist is negative (violation), this forces v_min_dyn to be positive
                double ratio = p_min_dist / damper_thresh;
                v_min_dyn = -v_limit * ratio; // Linear ramp down
            }
            if (p_max_dist < damper_thresh)
            {
                // If p_max_dist is negative (violation), this forces v_max_dyn to be negative
                double ratio = p_max_dist / damper_thresh;
                v_max_dyn = v_limit * ratio; // Linear ramp down
            }

            // Clamps to ensure we don't exceed physical motor limits
            v_min_dyn = std::max(v_min_dyn, -v_limit);
            v_max_dyn = std::min(v_max_dyn, v_limit);

            // Safety: Ensure lower bound <= upper bound.
            // If the robot is in a bad state, these might cross.
            if (v_min_dyn > v_max_dyn)
            {
                // Force a stop or slowly move towards valid
                double center = (v_min_dyn + v_max_dyn) / 2.0;
                v_min_dyn = center;
                v_max_dyn = center;
            }

            l_vec_[6 + i] = v_min_dyn;
            u_vec_[6 + i] = v_max_dyn;
        }

        osqp_update_bounds(workspace_, l_vec_.data(), u_vec_.data());

        // 6. Solve
        osqp_solve(workspace_);

        // 7. Extract Solution
        KDL::JntArray q_next(dof_);

        if (workspace_->info->status_val == OSQP_SOLVED ||
            workspace_->info->status_val == OSQP_SOLVED_INACCURATE)
        {
            for (unsigned int i = 0; i < dof_; ++i)
            {
                // The first 'dof_' variables in X are joint velocities
                double qd = workspace_->solution->x[i];
                q_next(i) = q_curr(i) + qd * dt;

                // Final hard clamp
                q_next(i) = std::clamp(q_next(i), q_min_(i), q_max_(i));
            }
        }
        else
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 1000,
                                 "MMC Solver failed to converge. Status: %s", workspace_->info->status);
            q_next = q_curr; // Safety: Hold Position
        }

        auto t_end = this->get_clock()->now();
        sendJointCommands(q_next);

        // Metrics Publishing
        double latency = (t_end - t_start).seconds() * 1000.0;
        piper_eval_msgs::msg::PiperTeleopMetric m;
        m.header = header_cp;
        m.ik_solver_delay_ms = latency;
        // Optionally populate target_pose metric fields here if needed
        metrics_pub_->publish(m);
    }

    void sendJointCommands(const KDL::JntArray &q)
    {
        sensor_msgs::msg::JointState js;
        js.header.stamp = this->get_clock()->now();
        js.name = joint_names_;
        js.position.assign(q.data.data(), q.data.data() + dof_);
        joint_command_pub_->publish(js);
    }

    // --- Member Variables ---

    // ROS
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_command_pub_;
    rclcpp::Publisher<piper_eval_msgs::msg::PiperTeleopMetric>::SharedPtr metrics_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    std::shared_ptr<std_msgs::msg::Header> last_target_header_;
    std::mutex state_mutex_;
    bool has_received_joint_state_ = false, has_target_ = false;

    // Robot
    KDL::Chain chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
    unsigned int dof_;
    std::vector<std::string> joint_names_;
    KDL::JntArray q_min_, q_max_, current_joint_positions_;
    KDL::Frame target_frame_;

    // Config
    double control_rate_hz_, linear_error_gain_, angular_error_gain_;
    double max_joint_velocity_, max_linear_velocity_, max_angular_velocity_;
    double joint_effort_weight_, slack_weight_, manipulability_gain_;

    // OSQP State
    OSQPWorkspace *workspace_ = nullptr;
    OSQPSettings settings_;
    OSQPData data_;
    bool osqp_initialized_ = false;
    unsigned int num_vars_, num_constraints_;
    std::vector<c_float> q_vec_, l_vec_, u_vec_;

    // Important: Stores the sparse matrix indices for Jacobian values
    // This allows us to update only the J part of matrix A efficiently
    std::vector<c_int> jacobian_csc_indices_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    
    // Auto-parameter loading is intentionally omitted to avoid the "parameter already declared" crash
    auto node = std::make_shared<VelocityIKControllerNodeV2>(options);
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
