#include <chrono>
#include <memory>
#include <vector>
#include <cmath>
#include <algorithm>

#include "costmap_node.hpp"

CostmapNode::CostmapNode() : Node("costmap"), costmap_(robot::CostmapCore(this->get_logger())) {
    // 1. Subscriber: Takes in sensor_msgs::msg::LaserScan from '/lidar'
    lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/lidar", 10, std::bind(&CostmapNode::laserCallback, this, std::placeholders::_1));

    // 2. Publisher: Publishes nav_msgs::msg::OccupancyGrid to '/costmap'
    costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", 10);

    RCLCPP_INFO(this->get_logger(), "Costmap Node initialized.");
}

void CostmapNode::laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    auto grid_msg = nav_msgs::msg::OccupancyGrid();
    
    double resolution = 0.1; 
    int width = 100;
    int height = 100;
    double inflation_radius = 0.6; 

    grid_msg.header = scan->header; 
    grid_msg.info.resolution = resolution;
    grid_msg.info.width = width;
    grid_msg.info.height = height;
    grid_msg.info.origin.position.x = -(width * resolution) / 2.0;
    grid_msg.info.origin.position.y = -(height * resolution) / 2.0;
    grid_msg.info.origin.orientation.w = 1.0;

    grid_msg.data.assign(width * height, 0);

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
        float range = scan->ranges[i];
        if (range >= scan->range_min && range <= scan->range_max) {
            float angle = scan->angle_min + i * scan->angle_increment;
            float x = range * std::cos(angle);
            float y = range * std::sin(angle);

            int x_grid = (x - grid_msg.info.origin.position.x) / resolution;
            int y_grid = (y - grid_msg.info.origin.position.y) / resolution;

            if (x_grid >= 0 && x_grid < width && y_grid >= 0 && y_grid < height) {
                grid_msg.data[y_grid * width + x_grid] = 100; 
            }
        }
    }

    // Inflation Logic
    std::vector<int8_t> original_data = grid_msg.data;
    int radius_in_cells = std::ceil(inflation_radius / resolution);

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            if (original_data[y * width + x] == 100) {
                for (int dy = -radius_in_cells; dy <= radius_in_cells; ++dy) {
                    for (int dx = -radius_in_cells; dx <= radius_in_cells; ++dx) {
                        int nx = x + dx;
                        int ny = y + dy;
                        if (nx >= 0 && nx < width && ny >= 0 && ny < height) {
                            double distance = std::sqrt(dx*dx + dy*dy) * resolution;
                            if (distance <= inflation_radius) {
                                int8_t cost = static_cast<int8_t>(100 * (1.0 - (distance / inflation_radius)));
                                int index = ny * width + nx;
                                grid_msg.data[index] = std::max(grid_msg.data[index], cost);
                            }
                        }
                    }
                }
            }
        }
    }
    costmap_pub_->publish(grid_msg);
}

// Main function usually goes at the bottom of the .cpp file
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CostmapNode>());
    rclcpp::shutdown();
    return 0;
}