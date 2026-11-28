import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='square_driver',
            executable='square_driver',
            name='square_driver',
            output='screen',
        ),
        Node(
            package='square_driver',
            executable='odom_logger',
            name='odom_logger',
            output='screen',
        ),
    ])
