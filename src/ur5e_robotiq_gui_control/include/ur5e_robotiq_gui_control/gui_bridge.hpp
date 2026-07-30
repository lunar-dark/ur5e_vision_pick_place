#ifndef UR5E_ROBOTIQ_GUI_CONTROL__GUI_BRIDGE_HPP_
#define UR5E_ROBOTIQ_GUI_CONTROL__GUI_BRIDGE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <map>
#include <string>
#include <vector>

#include "control_msgs/action/gripper_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace ur5e_robotiq_gui_control
{

class GuiBridge : public rclcpp::Node
{
public:
    GuiBridge();

private:
    static constexpr double HOME_DELAY_SEC = 1.0;
    static constexpr double HOME_TRAJECTORY_SEC = 2.0;
    static constexpr double TICK_TRAJECTORY_SEC = 0.1;

    std::vector<std::string> arm_joints_;
    std::string gripper_joint_;
    // std::map<std::string, double> mimic_relations_;

    std::vector<double> home_positions_;
    double publish_rate_hz_{10.0};
    double trajectory_time_sec_{TICK_TRAJECTORY_SEC};
    double gripper_max_rad_{0.8};

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr arm_pub_;
    rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr gripper_action_client_;
    // rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub_;

    rclcpp::TimerBase::SharedPtr home_timer_;
    rclcpp::TimerBase::SharedPtr tick_timer_;
    rclcpp::TimerBase::SharedPtr unlock_timer_;

    std::map<std::string, double> latest_positions_;
    std::map<std::string, double> last_commanded_positions_;
    bool home_sent_{false};
    bool tick_active_{false};
    bool first_tick_done_{false};
    std::atomic<bool> gripper_goal_active_{false};

    void js_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void send_home();
    void unlock_tick();
    void tick();
};

}  // namespace ur5e_robotiq_gui_control

#endif  // UR5E_ROBOTIQ_GUI_CONTROL__GUI_BRIDGE_HPP_
