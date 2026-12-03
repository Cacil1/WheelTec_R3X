import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='square_driver',
            executable='square_pid',
            name='square_pid',
            output='screen',
        ),
        
        # Node(
        #     package='square_driver',
        #     executable='square_imu_ekf',
        #     name='square_imu_ekf',
        #     output='screen',
        # ),
    ])
