#include <chrono>
#include <memory>
#include <vector>
#include <queue>
#include <unordered_map>
#include <cmath>
#include <algorithm>

#include "planner_node.hpp"

using namespace std::chrono_literals;

// Helper to convert world coordinates (meters) to grid indices
CellIndex worldToGrid(double wx, double wy, const nav_msgs::msg::MapMetaData &info) {
  CellIndex idx;
  idx.x = static_cast<int>((wx - info.origin.position.x) / info.resolution);
  idx.y = static_cast<int>((wy - info.origin.position.y) / info.resolution);
  return idx;
}

// Helper to convert grid indices to world coordinates (meters)
geometry_msgs::msg::PoseStamped gridToWorld(int x, int y, const nav_msgs::msg::MapMetaData &info) {
  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = x * info.resolution + info.origin.position.x;
  pose.pose.position.y = y * info.resolution + info.origin.position.y;
  pose.pose.orientation.w = 1.0;
  return pose;
}

// Fixed Constructor with Initializer List
PlannerNode::PlannerNode() 
  : Node("planner_node"), 
    planner_(robot::PlannerCore(this->get_logger())), 
    state_(State::WAITING_FOR_GOAL) 
{
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", 10, std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1));
  goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/goal_point", 10, std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1));

  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", 10);
  timer_ = this->create_wall_timer(500ms, std::bind(&PlannerNode::timerCallback, this));
}

void PlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  current_map_ = *msg;
  if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL) planPath();
}

void PlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
  goal_ = *msg;
  goal_received_ = true;
  state_ = State::WAITING_FOR_ROBOT_TO_REACH_GOAL;
  planPath();
}

void PlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  robot_pose_ = msg->pose.pose;
}

void PlannerNode::timerCallback() {
  if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL) {
    double dx = goal_.point.x - robot_pose_.position.x;
    double dy = goal_.point.y - robot_pose_.position.y;
    if (std::sqrt(dx * dx + dy * dy) < 0.3) {
      RCLCPP_INFO(this->get_logger(), "Goal reached!");
      state_ = State::WAITING_FOR_GOAL;
    } else {
      planPath(); 
    }
  }
}

void PlannerNode::planPath() {
  if (!goal_received_ || current_map_.data.empty()) return;

  CellIndex start = worldToGrid(robot_pose_.position.x, robot_pose_.position.y, current_map_.info);
  CellIndex goal_idx = worldToGrid(goal_.point.x, goal_.point.y, current_map_.info);

  std::priority_queue<AStarNode, std::vector<AStarNode>, CompareF> open_set;
  std::unordered_map<CellIndex, CellIndex, CellIndexHash> came_from;
  std::unordered_map<CellIndex, double, CellIndexHash> g_score;

  open_set.emplace(start, 0.0);
  g_score[start] = 0.0;

  bool found = false;
  while (!open_set.empty()) {
    CellIndex current = open_set.top().index;
    open_set.pop();

    if (current == goal_idx) { found = true; break; }

    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) continue;
        CellIndex neighbor(current.x + dx, current.y + dy);

        if (neighbor.x >= 0 && neighbor.x < (int)current_map_.info.width &&
            neighbor.y >= 0 && neighbor.y < (int)current_map_.info.height) {
          
          int8_t map_value = current_map_.data[neighbor.y * current_map_.info.width + neighbor.x];
          if (map_value > 50 || map_value == -1) continue;

          double move_cost = std::sqrt(dx*dx + dy*dy);
          double tentative_g = g_score[current] + move_cost;

          if (g_score.find(neighbor) == g_score.end() || tentative_g < g_score[neighbor]) {
            came_from[neighbor] = current;
            g_score[neighbor] = tentative_g;
            double h = std::sqrt(std::pow(goal_idx.x - neighbor.x, 2) + std::pow(goal_idx.y - neighbor.y, 2));
            open_set.emplace(neighbor, tentative_g + h);
          }
        }
      }
    }
  }

  if (found) {
    nav_msgs::msg::Path path;
    path.header.stamp = this->get_clock()->now();
    path.header.frame_id = "map";
    CellIndex curr = goal_idx;
    while (curr != start) {
      path.poses.push_back(gridToWorld(curr.x, curr.y, current_map_.info));
      curr = came_from[curr];
    }
    std::reverse(path.poses.begin(), path.poses.end());
    path_pub_->publish(path);
  }
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}