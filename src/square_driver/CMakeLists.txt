cmake_minimum_required(VERSION 3.8)
project(square_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# PID控制矩形路线的节点实现
add_executable(square_pid 
  src/pid/square_pid.cpp
  src/utils/pid.cpp
  src/utils/utils.cpp
)
ament_target_dependencies(square_pid
  rclcpp
  geometry_msgs
  nav_msgs
)
target_include_directories(square_pid
  PRIVATE
  include
)

# IMU/EKF控制矩形路线的节点实现
add_executable(square_imu_ekf
  src/imu_ekf/square_imu_ekf.cpp
  src/utils/pid.cpp
  src/utils/utils.cpp
)
ament_target_dependencies(square_imu_ekf
  rclcpp
  geometry_msgs
  nav_msgs
)
target_include_directories(square_imu_ekf
  PRIVATE
  include
)

# NAV2控制矩形路线的节点实现
add_executable(square_nav2
  src/nav2/square_nav2.cpp
)
ament_target_dependencies(square_nav2
  rclcpp
  nav2_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

install(TARGETS square_pid square_imu_ekf square_nav2
  DESTINATION lib/${PROJECT_NAME}
)

# 安装本功能包的launch文件
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
