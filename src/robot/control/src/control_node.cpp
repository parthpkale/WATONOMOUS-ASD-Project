#include <chrono>
#include <memory>
#include <vector>
#include <cmath>
#include <optional>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

using namespace std::chrono_literals;

class PurePursuitController : public rclcpp::Node {
public:
    PurePursuitController() : Node("pure_pursuit_controller") {
        // --- Parameters ---
        lookahead_distance_ = 0.6; // Meters
        linear_speed_ = 0.4;       // m/s
        goal_tolerance_ = 0.2;     // Stop distance

        // --- Subscribers & Publishers ---
        path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
            "/path", 10, [this](const nav_msgs::msg::Path::SharedPtr msg) { current_path_ = msg; });

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom/filtered", 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) { robot_odom_ = msg; });

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        // --- 10Hz Control Loop ---
        control_timer_ = this->create_wall_timer(100ms, std::bind(&PurePursuitController::controlLoop, this));
        
        RCLCPP_INFO(this->get_logger(), "Pure Pursuit Controller Initialized.");
    }

private:
    void controlLoop() {
        if (!current_path_ || !robot_odom_ || current_path_->poses.empty()) {
            return;
        }

        auto robot_pos = robot_odom_->pose.pose.position;
        auto target_pose = findLookaheadPoint(robot_pos);

        if (!target_pose) {
            stopRobot();
            return;
        }

        // Check if we reached the final waypoint of the path
        double dist_to_goal = computeDistance(robot_pos, current_path_->poses.back().pose.position);
        if (dist_to_goal < goal_tolerance_) {
            RCLCPP_INFO(this->get_logger(), "Goal reached within tolerance.");
            current_path_ = nullptr; // Clear path
            stopRobot();
            return;
        }

        auto cmd_vel = computeVelocity(*target_pose);
        cmd_vel_pub_->publish(cmd_vel);
    }

    std::optional<geometry_msgs::msg::PoseStamped> findLookaheadPoint(const geometry_msgs::msg::Point &robot_pos) {
        std::optional<geometry_msgs::msg::PoseStamped> best_point = std::nullopt;
        double min_diff = std::numeric_limits<double>::max();

        for (const auto &pose : current_path_->poses) {
            double dist = computeDistance(robot_pos, pose.pose.position);
            double diff = std::abs(dist - lookahead_distance_);
            if (diff < min_diff) {
                min_diff = diff;
                best_point = pose;
            }
        }
        return best_point;
    }

    geometry_msgs::msg::Twist computeVelocity(const geometry_msgs::msg::PoseStamped &target) {
        geometry_msgs::msg::Twist cmd;
        auto robot_pos = robot_odom_->pose.pose.position;
        double yaw = extractYaw(robot_odom_->pose.pose.orientation);

        // 1. Transform target to robot's local frame
        double dx = target.pose.position.x - robot_pos.x;
        double dy = target.pose.position.y - robot_pos.y;

        // Rotate point into robot frame (local y is lateral error)
        double local_y = -std::sin(yaw) * dx + std::cos(yaw) * dy;

        // 2. Pure Pursuit Curvature: K = 2y / L^2
        double curvature = (2.0 * local_y) / std::pow(lookahead_distance_, 2);

        // 3. Set velocities
        cmd.linear.x = linear_speed_;
        cmd.angular.z = curvature * linear_speed_; // w = v * K

        return cmd;
    }

    void stopRobot() {
        geometry_msgs::msg::Twist stop_cmd;
        cmd_vel_pub_->publish(stop_cmd);
    }

    double computeDistance(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
        return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2));
    }

    double extractYaw(const geometry_msgs::msg::Quaternion &q) {
        tf2::Quaternion quat(q.x, q.y, q.z, q.w);
        tf2::Matrix3x3 m(quat);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        return yaw;
    }

    // Members
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    nav_msgs::msg::Path::SharedPtr current_path_;
    nav_msgs::msg::Odometry::SharedPtr robot_odom_;
    double lookahead_distance_, goal_tolerance_, linear_speed_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PurePursuitController>());
    rclcpp::shutdown();
    return 0;
}