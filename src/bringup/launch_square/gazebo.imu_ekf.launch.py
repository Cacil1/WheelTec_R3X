#!/usr/bin/env python3
# launch/gazebo.launch.py
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.actions import TimerAction

def generate_launch_description():
    pkg_share = get_package_share_directory('description')
    urdf = os.path.join(pkg_share, 'urdf', 'r3x_imu_ekf.urdf')
    with open(urdf) as f:
        robot_description = f.read()

    # 让 Gazebo 能通过 file:// 协议加载 mesh（Gazebo 不解析 package:// URI 时的常用手段）
    mesh_dir = os.path.join(pkg_share, 'meshes')
    robot_description = robot_description.replace(
        'package://description/meshes', 'file://' + mesh_dir)

    # 1. 启动 Gazebo（-r 表示加载后立即开始仿真，否则世界是暂停的）
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'),
                         'launch', 'gz_sim.launch.py')),
        # launch_arguments={'gz_args': '-r -v 4 empty.sdf'}.items(),
        # 修改使用本地的世界文件
        launch_arguments={
            'gz_args': f'-r -v 4 {os.path.join(pkg_share, "world", "empty.world")}'
        }.items(),
    )

    # 2. robot_state_publisher：URDF + /joint_states → TF
    #    （发布 base_link 到各连杆的静态/动态TF）
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # 3. 从 /robot_description 话题 spawn 机器人到 Gazebo 世界
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'r3x', '-topic', 'robot_description',
                   '-z', '0.02'],   # 抬起2cm，避免初始穿透地面
        output='screen',
    )

    # 4. 桥接 gz-transport ↔ ROS 2
    #    [ = GZ→ROS 单向，] = ROS→GZ 单向，不写方向则双向
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
            '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # EKF融合节点
    ekf_config = os.path.join(
        get_package_share_directory('square_driver'),
        'config',
        'ekf.yaml'
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config],
    )

    # 使用TimerAction延迟启动EKF，确保odom和imu话题已有数据
    delayed_ekf = TimerAction(
        period=5.0,  # 延迟5秒
        actions=[ekf_node]
    )

    return LaunchDescription([gazebo, rsp, spawn, bridge, delayed_ekf])
