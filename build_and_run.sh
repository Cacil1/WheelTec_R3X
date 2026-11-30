#!/bin/bash

rm -rf build/ log/ install/
colcon build
source install/setup.bash
ros2 launch bringup gazebo.launch.py