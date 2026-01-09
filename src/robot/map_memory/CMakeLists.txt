cmake_minimum_required(VERSION 3.10)
project(map_memory)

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
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 2. Build the logic library
add_library(map_memory_lib src/map_memory_core.cpp)

# This tells the library where to find headers
target_include_directories(map_memory_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(map_memory_lib 
  rclcpp 
  nav_msgs 
  tf2 
  tf2_geometry_msgs
)

# 3. Build the ROS 2 Node executable
add_executable(map_memory_node src/map_memory_node.cpp)

# --- CRITICAL FIX START ---
# This tells the executable where to find map_memory_node.hpp
target_include_directories(map_memory_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# --- CRITICAL FIX END ---

# Link the library and dependencies to the node
target_link_libraries(map_memory_node map_memory_lib)
ament_target_dependencies(map_memory_node 
  rclcpp 
  nav_msgs 
  tf2 
  tf2_geometry_msgs
)

# 4. Installation
install(TARGETS map_memory_node
  DESTINATION lib/${PROJECT_NAME})

# Copy config files if they exist
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

ament_package()