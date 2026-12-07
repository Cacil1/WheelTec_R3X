import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    my_pkg_dir = get_package_share_directory('square_driver')
    my_params_file = os.path.join(my_pkg_dir, 'config', 'nav2_params.yaml')
    my_map_file = os.path.join(my_pkg_dir, 'config', 'my_map.yaml')

    # 1) 激光雷达桥接：gz.msgs.LaserScan → sensor_msgs/msg/LaserScan
    lidar_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='lidar_bridge',
        arguments=['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # 2) 静态 TF：map -> odom（空白地图 + 真值 odom 的退化模式）
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_static',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        parameters=[{'use_sim_time': True}],
    )

    # 3) map_server：加载空白地图
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[my_params_file, {'yaml_filename': my_map_file}],
    )

    lifecycle_mgr = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'bond_timeout': 0.0},
            {'node_names': ['map_server']},
        ],
    )

    # 4) Nav2 导航栈
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    nav2_nav_launch = os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
    nav2_included = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_nav_launch),
        launch_arguments={
            'params_file': my_params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items()
    )

    # 5) 矩形客户端
    square_client = Node(
        package='square_driver',
        executable='square_nav2',
        name='square_nav2_client',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    delayed_client = TimerAction(period=10.0, actions=[square_client])

    return LaunchDescription([
        lidar_bridge,
        static_tf,
        map_server,
        lifecycle_mgr,
        nav2_included,
        delayed_client,
    ])