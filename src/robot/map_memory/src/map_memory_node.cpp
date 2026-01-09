#include <chrono>
#include <memory>
#include <vector>
#include <cmath>
#include <algorithm>

#include "map_memory_node.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

using namespace std::chrono_literals;

// Initializer list must include map_memory_ to satisfy the explicit constructor
MappingNode::MappingNode() 
  : Node("mapping_node"), 
    map_memory_(robot::MapMemoryCore(this->get_logger())), 
    last_x_(0.0), 
    last_y_(0.0), 
    costmap_updated_(false), 
    should_update_map_(false) 
{
    // 1. Subscriber: Local Costmap
    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/costmap", 10, std::bind(&MappingNode::costmapCallback, this, std::placeholders::_1));

    // 2. Subscriber: Filtered Odometry
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom/filtered", 10, std::bind(&MappingNode::odomCallback, this, std::placeholders::_1));

    // 3. Publisher: Global Map
    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);

    // 4. Initialize the Global Map (50m x 50m)
    global_map_.header.frame_id = "map";
    global_map_.info.resolution = 0.1; 
    global_map_.info.width = 500; 
    global_map_.info.height = 500;
    global_map_.info.origin.position.x = -25.0;
    global_map_.info.origin.position.y = -25.0;
    global_map_.info.origin.orientation.w = 1.0;
    global_map_.data.assign(global_map_.info.width * global_map_.info.height, -1); 

    // 5. Timer: 1Hz update
    timer_ = this->create_wall_timer(1000ms, std::bind(&MappingNode::updateMap, this));

    RCLCPP_INFO(this->get_logger(), "Map Memory Node started. Threshold: 1.5m");
}

void MappingNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    latest_costmap_ = *msg;
    costmap_updated_ = true;
}

void MappingNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;

    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);

    current_x_ = x;
    current_y_ = y;
    current_yaw_ = yaw;

    double distance = std::sqrt(std::pow(x - last_x_, 2) + std::pow(y - last_y_, 2));
    if (distance >= 1.5) {
        should_update_map_ = true;
        last_x_ = x;
        last_y_ = y;
    }
}

void MappingNode::updateMap() {
    if (!should_update_map_ || !costmap_updated_) return;

    int local_w = latest_costmap_.info.width;
    int local_h = latest_costmap_.info.height;
    double local_res = latest_costmap_.info.resolution;
    double local_origin_x = latest_costmap_.info.origin.position.x;
    double local_origin_y = latest_costmap_.info.origin.position.y;

    for (int y = 0; y < local_h; ++y) {
        for (int x = 0; x < local_w; ++x) {
            int8_t cost = latest_costmap_.data[y * local_w + x];
            if (cost != -1) {
                double lx = x * local_res + local_origin_x;
                double ly = y * local_res + local_origin_y;

                double gx = lx * std::cos(current_yaw_) - ly * std::sin(current_yaw_) + current_x_;
                double gy = lx * std::sin(current_yaw_) + ly * std::cos(current_yaw_) + current_y_;

                int gx_idx = (gx - global_map_.info.origin.position.x) / global_map_.info.resolution;
                int gy_idx = (gy - global_map_.info.origin.position.y) / global_map_.info.resolution;

                if (gx_idx >= 0 && gx_idx < (int)global_map_.info.width && 
                    gy_idx >= 0 && gy_idx < (int)global_map_.info.height) {
                    global_map_.data[gy_idx * global_map_.info.width + gx_idx] = cost;
                }
            }
        }
    }

    global_map_.header.stamp = this->get_clock()->now();
    map_pub_->publish(global_map_);
    should_update_map_ = false;
    costmap_updated_ = false;
}

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MappingNode>());
    rclcpp::shutdown();
    return 0;
}