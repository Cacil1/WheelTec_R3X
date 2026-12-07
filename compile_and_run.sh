#!/bin/bash

rm -rf build/ log/ install/
colcon build
source install/setup.bash

# 原始PID控制
# ros2 launch bringup gazebo.launch.py

# IMU+EKF
# ros2 launch bringup gazebo.imu_ekf.launch.py

# NAV2
ros2 launch bringup gazebo.nav2.launch.py