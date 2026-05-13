cmake_minimum_required(VERSION 3.5)
project(dwa_planner_cpp)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

# DWA 플래너 라이브러리
add_library(dwa_planner SHARED
  src/dwa_planner.cpp
)

target_include_directories(dwa_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(dwa_planner
  rclcpp
  nav_msgs
  ackermann_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
)

# DWA 플래너 노드 실행 파일
add_executable(dwa_planner_node src/dwa_planner_node.cpp)
target_include_directories(dwa_planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(dwa_planner_node
  dwa_planner
)

ament_target_dependencies(
  dwa_planner_node
  rclcpp
  nav_msgs
  ackermann_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  yaml-cpp
)

# 설치 타겟
install(TARGETS dwa_planner dwa_planner_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# 헤더 파일 설치
install(DIRECTORY include/
  DESTINATION include
)

# 설정 파일 설치
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# 경로 데이터 폴더 설치
install(DIRECTORY paths
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.npy"
)

# Launch 파일 설치
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
