#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 通用端口与可选HTTP
    rosbridge_port = LaunchConfiguration('rosbridge_port')
    web_video_port = LaunchConfiguration('web_video_port')
    start_http = LaunchConfiguration('start_http')
    http_port = LaunchConfiguration('http_port')

    declare_rosbridge_port = DeclareLaunchArgument('rosbridge_port', default_value='9090')
    declare_web_video_port = DeclareLaunchArgument('web_video_port', default_value='8080')
    declare_start_http = DeclareLaunchArgument('start_http', default_value='true')
    declare_http_port = DeclareLaunchArgument('http_port', default_value='8000')

    # 导航相关（透传 real_robot_bringup 的参数）
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_imu = LaunchConfiguration('start_imu')
    use_madgwick = LaunchConfiguration('use_madgwick')
    can_port = LaunchConfiguration('can_port')
    lidar_frame = LaunchConfiguration('lidar_frame')
    auto_init_pose_enable = LaunchConfiguration('auto_init_pose_enable')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')
    map_yaml = LaunchConfiguration('map')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    declare_start_imu = DeclareLaunchArgument('start_imu', default_value='true')
    declare_use_madgwick = DeclareLaunchArgument('use_madgwick', default_value='true')
    declare_can_port = DeclareLaunchArgument('can_port', default_value='can2')
    declare_lidar_frame = DeclareLaunchArgument('lidar_frame', default_value='lidar_link')
    declare_auto_init_pose = DeclareLaunchArgument('auto_init_pose_enable', default_value='true')
    declare_initial_pose_x = DeclareLaunchArgument('initial_pose_x', default_value='0.0')
    declare_initial_pose_y = DeclareLaunchArgument('initial_pose_y', default_value='0.0')
    declare_initial_pose_yaw = DeclareLaunchArgument('initial_pose_yaw', default_value='0.0')
    declare_map = DeclareLaunchArgument('map', default_value='/home/sdurobot/armrobot/src/maps/new_map.yaml')

    # rosbridge
    rosbridge = Node(
        package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_websocket',
        parameters=[{'port': rosbridge_port}]
    )

    # web_video_server
    web_video_server = Node(
        package='web_video_server', executable='web_video_server', name='web_video_server',
        arguments=['--port', web_video_port]
    )

    # 静态HTTP服务：指向 newarm_web_gui 的 web 目录
    web_root = os.path.join(get_package_share_directory('newarm_web_gui'), 'web')
    http_server = ExecuteProcess(
        cmd=['python3', '-m', 'http.server', http_port],
        cwd=web_root,
        output='screen',
        condition=IfCondition(start_http)
    )

    # 导航 bringup（先启动导航与可视化数据流）
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros2_mapping'), 'launch', 'real_robot_bringup.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_yaml,
            'nav2_params': os.path.join(get_package_share_directory('ros2_mapping'), 'config', 'nav2_params_humble.yaml'),
            'ekf_params': os.path.join(get_package_share_directory('ros2_mapping'), 'config', 'ekf.yaml'),
            'start_imu': start_imu,
            'use_madgwick': use_madgwick,
            'can_port': can_port,
            'lidar_frame': lidar_frame,
            'auto_init_pose_enable': auto_init_pose_enable,
            'initial_pose_x': initial_pose_x,
            'initial_pose_y': initial_pose_y,
            'initial_pose_yaw': initial_pose_yaw,
            # 在一体化模式下，导航侧不发布模型RSP，由中央RSP统一发布整机TF
            'include_model': 'false',
            'start_rviz': 'false'
        }.items()
    )

    # 深度摄像头：前置到一体化启动
    astra_pkg = get_package_share_directory('astra_camera')
    camera_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(astra_pkg, 'launch', 'gemini.launch.xml')),
        launch_arguments={
            'camera_name': 'camera',
            'publish_tf': 'true',
            'camera_link_frame_id': 'camera_link_gemini',
            'depth_registration': 'true',
            'color_depth_synchronization': 'true'
        }.items()
    )

    # 中央 RSP：统一发布整机TF（导航 + 机械臂），保持模型一致
    # 直接使用 newarm_description/urdf/newarm.urdf.xacro（包含底盘与机械臂、相机）
    # 准备 robot_description 字符串参数（xacro -> urdf）
    robot_description_value = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([FindPackageShare('newarm_description'), 'urdf', 'newarm.urdf.xacro'])]),
        value_type=str
    )

    central_rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'use_tf_static': True},
            {'robot_description': robot_description_value}
        ]
    )

    # 机械臂一键启动服务后端（等待Web按钮调用）
    arm_starter = Node(
        package='newarm_bringup', executable='arm_stack_starter.py', name='arm_stack_starter', output='screen'
    )

    return LaunchDescription([
        declare_rosbridge_port,
        declare_web_video_port,
        declare_start_http,
        declare_http_port,
        declare_use_sim_time,
        declare_start_imu,
        declare_use_madgwick,
        declare_can_port,
        declare_lidar_frame,
        declare_auto_init_pose,
        declare_initial_pose_x,
        declare_initial_pose_y,
        declare_initial_pose_yaw,
        declare_map,
        rosbridge,
        web_video_server,
        TimerAction(period=2.0, actions=[http_server]),
        nav_launch,
        camera_launch,
        central_rsp,
        arm_starter,
    ])



