/**
 * @file gui_bridge.cpp
 * @brief Bridge joint_state_publisher_gui slider signals to Gazebo physics controllers.
 *
 * Architecture:
 *   joint_state_publisher_gui  ──>/joint_states_gui_raw (7 joints)
 *                                         │
 *                                         ▼
 *                                     gui_bridge (this node)
 *                              ┌──────────┼──────────┐
 *                              ▼          ▼          ▼
 *                       arm trajectory  gripper cmd  /joint_states
 *                      (JointTraj)    (Float64)  (12 joints with mimic)
 *                              ▼          ▼
 *                joint_trajectory_   gripper_
 *                    controller      controller
 *                              ▼          ▼
 *                       Gazebo ign_ros2_control physics engine
 *
 * Two-phase startup: send home trajectory after 1.0s (2s duration) -> unlock tick loop after 3.0s.
 */

#include "ur5e_robotiq_gui_control/gui_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace ur5e_robotiq_gui_control
{

GuiBridge::GuiBridge()
: rclcpp::Node("gui_bridge")
{
    // ===== Default joint configuration (ur_robotiq_ prefix, matching URDF) =====
    // 6 arm joints (UR standard order) + 1 gripper joint
    arm_joints_ = {
        "ur_robotiq_shoulder_pan_joint",
        "ur_robotiq_shoulder_lift_joint",
        "ur_robotiq_elbow_joint",
        "ur_robotiq_wrist_1_joint",
        "ur_robotiq_wrist_2_joint",
        "ur_robotiq_wrist_3_joint"
    };
    gripper_joint_ = "ur_robotiq_robotiq_85_left_knuckle_joint";

    
    // UR upright pose: matches initial_positions.yaml (spawn pose = home pose → no jump)
    home_positions_ = {0.0, -1.5708, 1.5708, -1.5708, 0.0, 0.0};

    // ===== ROS2 parameters (overridable via YAML) =====
    this->declare_parameter("arm_joints", arm_joints_);
    this->declare_parameter("gripper_joint", gripper_joint_);
    this->declare_parameter("home_positions", home_positions_);
    this->declare_parameter("publish_rate_hz", publish_rate_hz_);
    this->declare_parameter("trajectory_time_sec", trajectory_time_sec_);
    this->declare_parameter("gripper_max_rad", gripper_max_rad_);

    this->get_parameter("arm_joints", arm_joints_);
    this->get_parameter("gripper_joint", gripper_joint_);
    this->get_parameter("home_positions", home_positions_);
    this->get_parameter("publish_rate_hz", publish_rate_hz_);
    this->get_parameter("trajectory_time_sec", trajectory_time_sec_);
    this->get_parameter("gripper_max_rad", gripper_max_rad_);

    // ===== Safety check: home dimensions must match arm joint count =====
    if (home_positions_.size() != arm_joints_.size())
    {
        RCLCPP_ERROR(
            this->get_logger(),
            "home_positions size (%zu) does not match arm_joints size (%zu); ignoring",
            home_positions_.size(), arm_joints_.size());
        home_positions_.assign(arm_joints_.size(), 0.0);
    }

    // ===== ROS2 communication =====
    // Subscribe to GUI slider output (remapped to /joint_states_gui_raw in launch)
    js_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states_gui_raw", 10,
        std::bind(&GuiBridge::js_callback, this, std::placeholders::_1));

    // Arm: trajectory command publisher
    arm_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/joint_trajectory_controller/joint_trajectory", 10);
    
    // Gripper: Action Client (GripperActionController only accepts action interface)
    gripper_action_client_ = rclcpp_action::create_client<control_msgs::action::GripperCommand>(
        this, "/gripper_controller/gripper_cmd");
    if (!gripper_action_client_->wait_for_action_server(std::chrono::seconds(0)))
    {
        RCLCPP_WARN(this->get_logger(), "Gripper action server not ready; goals will be queued");
    }
    

    // ===== Two-phase startup: home first, then tick =====
    // Phase 1: send home after 1.0s, 2.0s smooth execution
    home_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(HOME_DELAY_SEC)),
        [this]()
        {
            send_home();
            home_timer_->cancel();
        });

    // Phase 2: unlock tick after home completes, letting GUI sliders take over
    unlock_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(HOME_DELAY_SEC + HOME_TRAJECTORY_SEC)),
        [this]()
        {
            unlock_tick();
            unlock_timer_->cancel();
        });

    // Main control loop at publish_rate_hz
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / publish_rate_hz_));
    tick_timer_ = this->create_wall_timer(period, std::bind(&GuiBridge::tick, this));

    RCLCPP_INFO(
        this->get_logger(),
        "gui_bridge started: %zu arm joints, gripper=%s, rate=%.1f Hz, "
        "home=%.3fs, unlock=%.3fs",
        arm_joints_.size(), gripper_joint_.c_str(), publish_rate_hz_,
        HOME_DELAY_SEC, HOME_DELAY_SEC + HOME_TRAJECTORY_SEC);
}

void GuiBridge::js_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    // Cache latest slider positions (key = joint name)
    // gui_bridge runs with rclcpp::spin() using SingleThreadedExecutor by default.
    // All callbacks (js_callback + tick + timers) execute sequentially on the same thread.
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i)
    {
        latest_positions_[msg->name[i]] = msg->position[i];
    }
}

void GuiBridge::send_home()
{
    // Idempotent: send home only once even if timer re-enters
    if (home_sent_)
    {
        return;
    }

    // Single-point trajectory with 2.0s time_from_start for smooth controller motion
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = arm_joints_;
    traj.points.resize(1);
    traj.points[0].positions = home_positions_;
    traj.points[0].time_from_start = rclcpp::Duration::from_seconds(HOME_TRAJECTORY_SEC);
    arm_pub_->publish(traj);

    home_sent_ = true;
    RCLCPP_INFO(this->get_logger(), "Sent home pose to arm trajectory controller");
}

void GuiBridge::unlock_tick()
{
    // Activate tick loop: GUI sliders now drive Gazebo physics
    tick_active_ = true;
    RCLCPP_INFO(this->get_logger(), "Tick loop activated; GUI sliders now drive controllers");
}

void GuiBridge::tick()
{
    // Prerequisite: skip if home not done or no GUI state received yet
    if (!tick_active_)
    {
        return;
    }
    if (latest_positions_.empty())
    {
        return;
    }

    // Wait for GUI to provide all 6 arm joint values
    for (const auto & j : arm_joints_)
    {
        if (latest_positions_.find(j) == latest_positions_.end())
        {
            return;
        }
    }
    auto g_it = latest_positions_.find(gripper_joint_);
    if (g_it == latest_positions_.end())
    {
        return;
    }

    // Collect candidate positions (6 arm + 1 gripper)
    std::vector<double> arm_pos;
    arm_pos.reserve(arm_joints_.size());
    for (const auto & j : arm_joints_)
    {
        arm_pos.push_back(latest_positions_[j]);
    }

    // Clamp gripper command within [0, gripper_max_rad]
    double gq = std::clamp(g_it->second, 0.0, gripper_max_rad_);

    // First tick after unlock: snapshot GUI values to last_commanded, **do NOT send command**.
    // Purpose: GUI initial values are 0; sending them would pull the robot from upright pose to T-pose.
    // After snapshot, subsequent ticks detect slider changes by comparing against last_commanded.
    if (!first_tick_done_)
    {
        for (size_t i = 0; i < arm_joints_.size(); ++i)
        {
            last_commanded_positions_[arm_joints_[i]] = arm_pos[i];
        }
        last_commanded_positions_[gripper_joint_] = gq;
        first_tick_done_ = true;
        RCLCPP_INFO(
            this->get_logger(),
            "First tick: snapshot GUI initial positions (skip command, keep spawn pose)");
        
        return;
    }

    // Change detection: command if any joint value differs from last commanded
    bool changed = false;
    for (size_t i = 0; i < arm_joints_.size(); ++i)
    {
        const std::string & j = arm_joints_[i];
        auto last = last_commanded_positions_.find(j);
        if (last == last_commanded_positions_.end() || last->second != arm_pos[i])
        {
            changed = true;
            break;
        }
    }
    auto g_last = last_commanded_positions_.find(gripper_joint_);
    if (!changed && (g_last == last_commanded_positions_.end() || g_last->second != gq))
    {
        changed = true;
    }

    if (!changed)
    {
        // GUI unchanged -> keep robot at current pose
        return;
    }

    // ----- Arm: publish trajectory to joint_trajectory_controller -----
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = arm_joints_;
    traj.points.resize(1);
    traj.points[0].positions = arm_pos;
    // time_from_start: smaller = faster response, larger = smoother motion
    traj.points[0].time_from_start =
        rclcpp::Duration::from_seconds(trajectory_time_sec_);
    arm_pub_->publish(traj);

    // ----- Gripper: send position command via Action -----
    auto goal = control_msgs::action::GripperCommand::Goal();
    goal.command.position = gq;
    goal.command.max_effort = 0.1;
    auto send_goal_options = rclcpp_action::Client<control_msgs::action::GripperCommand>::SendGoalOptions();
    send_goal_options.result_callback = [this](const auto & /* result */)
    {
        gripper_goal_active_.store(false);
    };
    if (!gripper_goal_active_.load())
    {
        gripper_goal_active_.store(true);
        gripper_action_client_->async_send_goal(goal, send_goal_options);
    }

    // Update last_commanded
    for (size_t i = 0; i < arm_joints_.size(); ++i)
    {
        last_commanded_positions_[arm_joints_[i]] = arm_pos[i];
    }
    last_commanded_positions_[gripper_joint_] = gq;

}

}  // namespace ur5e_robotiq_gui_control

int main(int argc, char * argv[])
{
    // Standard ROS2 node entry point
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ur5e_robotiq_gui_control::GuiBridge>());
    rclcpp::shutdown();
    return 0;
}
