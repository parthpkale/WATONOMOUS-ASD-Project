cmake_minimum_required(VERSION 3.10)
project(control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Search for all required dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)      # Required for Path and Odometry
find_package(geometry_msgs REQUIRED) # Required for Twist
find_package(tf2 REQUIRED)           # Required for Quaternions
find_package(tf2_geometry_msgs REQUIRED)

# 2. Build the library
add_library(control_lib src/control_core.cpp)
target_include_directories(control_lib PUBLIC include)
ament_target_dependencies(control_lib rclcpp)

# 3. Build the Node
add_executable(control_node src/control_node.cpp)

# Link headers so the compiler finds "control_node.hpp"
target_include_directories(control_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(control_node control_lib)

# 4. Link ROS 2 Dependencies to the executable
ament_target_dependencies(control_node
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# 5. Installation
install(TARGETS control_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()