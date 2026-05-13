cmake_minimum_required(VERSION 3.8)
project(dwa_planner_stanley)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TrajectoryRequest.msg"
  "msg/DWATrajectory.msg"
  DEPENDENCIES std_msgs
)

# Create C++ directory
file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/src)

# Create include directories
include_directories(
  include
  ${rclcpp_INCLUDE_DIRS}
)

# Add C++ executable
add_executable(dwa_core_node src/dwa_core_node.cpp)
ament_target_dependencies(dwa_core_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)
rosidl_target_interfaces(dwa_core_node
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

# Install C++ executables
install(TARGETS
  dwa_core_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install Python executables
install(PROGRAMS
  scripts/dwa_stanley_node.py
  scripts/visualization_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch and config files
install(DIRECTORY
  config
  launch
  path
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
