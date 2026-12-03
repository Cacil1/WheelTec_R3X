#!/bin/bash

# 原始PID控制
ros2 launch square_driver square_driver.launch.py

# IMU+EKF
# ros2 launch square_driver square_driver.imu_ekf.launch.py