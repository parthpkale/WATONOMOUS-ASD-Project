cmake_minimum_required(VERSION 3.10)
project(planner)

# Set compiler to use C++ 17 standard
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Search for dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)      # Required for Map and Path
find_package(geometry_msgs REQUIRED) # Required for Goal Points and Odometry Poses

# 2. Build library
add_library(planner_lib src/planner_core.cpp)
target_include_directories(planner_lib PUBLIC include)
ament_target_dependencies(planner_lib rclcpp)

# 3. Build executable
add_executable(planner_node src/planner_node.cpp)

# Link header directory so the compiler finds planner_node.hpp
target_include_directories(planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(planner_node planner_lib)

# 4. Link ROS 2 dependencies to the executable
# This resolves the "nav_msgs/msg/occupancy_grid.hpp: No such file" error
ament_target_dependencies(planner_node 
  rclcpp 
  nav_msgs 
  geometry_msgs
)

# 5. Installation
install(TARGETS planner_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()