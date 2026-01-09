#ifndef CONTROL_NODE_HPP_
#define CONTROL_NODE_HPP_

#include <memory>
#include <optional>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "control_core.hpp"

class PurePursuitController : public rclcpp::Node {
public:
    PurePursuitController();

private:
    // Core Logic Loop
    void controlLoop();

    // Helper Functions
    std::optional<geometry_msgs::msg::PoseStamped> findLookaheadPoint(const geometry_msgs::msg::Point &robot_pos);
    geometry_msgs::msg::Twist computeVelocity(const geometry_msgs::msg::PoseStamped &target);
    void stopRobot();
    double computeDistance(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b);
    double extractYaw(const geometry_msgs::msg::Quaternion &q);

    // ROS 2 Subscribers and Publishers
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    // Data Storage
    nav_msgs::msg::Path::SharedPtr current_path_;
    nav_msgs::msg::Odometry::SharedPtr robot_odom_;

    // Controller Parameters
    double lookahead_distance_;
    double goal_tolerance_;
    double linear_speed_;

    // Core logic object (if needed by your architecture)
    // robot::ControlCore control_; 
};

#endif