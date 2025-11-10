#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    rosbridge_port = LaunchConfiguration('rosbridge_port')
    web_video_port = LaunchConfiguration('web_video_port')
    start_http = LaunchConfiguration('start_http')
    http_port = LaunchConfiguration('http_port')
    start_nav = LaunchConfiguration('start_nav')
    # 透传 real_robot_bringup 的参数
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_imu = LaunchConfiguration('start_imu')
    use_madgwick = LaunchConfiguration('use_madgwick')
    can_port = LaunchConfiguration('can_port')
    lidar_frame = LaunchConfiguration('lidar_frame')
    auto_init_pose_enable = LaunchConfiguration('auto_init_pose_enable')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')
    # map 参数与 real_robot_bringup 保持一致（可外部覆盖）
    map_yaml = LaunchConfiguration('map')

    declare_rosbridge_port = DeclareLaunchArgument('rosbridge_port', default_value='9090')
    declare_web_video_port = DeclareLaunchArgument('web_video_port', default_value='8080')
    declare_start_http = DeclareLaunchArgument('start_http', default_value='true')
    declare_http_port = DeclareLaunchArgument('http_port', default_value='8000')
    declare_start_nav = DeclareLaunchArgument('start_nav', default_value='true')
    # 透传 real_robot_bringup 的参数（默认值与其一致）
    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    declare_start_imu = DeclareLaunchArgument('start_imu', default_value='true')
    declare_use_madgwick = DeclareLaunchArgument('use_madgwick', default_value='true')
    declare_can_port = DeclareLaunchArgument('can_port', default_value='can2')
    declare_lidar_frame = DeclareLaunchArgument('lidar_frame', default_value='lidar_link')
    declare_auto_init_pose = DeclareLaunchArgument('auto_init_pose_enable', default_value='true')
    declare_initial_pose_x = DeclareLaunchArgument('initial_pose_x', default_value='0.0')
    declare_initial_pose_y = DeclareLaunchArgument('initial_pose_y', default_value='0.0')
    declare_initial_pose_yaw = DeclareLaunchArgument('initial_pose_yaw', default_value='0.0')
    # 使用 real_robot_bringup 的默认地图路径，用户可在启动时覆盖 map:=
    declare_map = DeclareLaunchArgument(
        'map',
        default_value='/home/sdurobot/armrobot/src/maps/new_map.yaml'
    )

    rosbridge = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        parameters=[{'port': rosbridge_port}]
    )

    web_video_server = Node(
        package='web_video_server',
        executable='web_video_server',
        name='web_video_server',
        arguments=['--port', web_video_port]
    )

    # Optional: simple static web server to serve web_ui/ at http://<robot_ip>:<http_port>
    web_ui_root = os.path.join(get_package_share_directory('ros2_mapping'), 'web_ui')
    http_server = ExecuteProcess(
        cmd=['python3', '-m', 'http.server', http_port],
        cwd=web_ui_root,
        output='screen',
        condition=IfCondition(start_http)
    )

    # Optional: include navigation bringup so that /map, /goal_pose, etc. are available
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
            'initial_pose_yaw': initial_pose_yaw
        }.items(),
        condition=IfCondition(start_nav)
    )

    return LaunchDescription([
        declare_rosbridge_port,
        declare_web_video_port,
        declare_start_http,
        declare_http_port,
        declare_start_nav,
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
        http_server,
        nav_launch
    ])




