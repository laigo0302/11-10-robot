#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.conditions import IfCondition
import os


def generate_launch_description():
    bringup_use_rviz_arg = DeclareLaunchArgument(
        'bringup_use_rviz', default_value='true',
        description='Whether to run RViz in bringup'
    )
    camera_enable_arg = DeclareLaunchArgument(
        'enable_camera', default_value='true',
        description='Whether to launch astra camera'
    )
    http_port_arg = DeclareLaunchArgument(
        'http_port', default_value='8000',
        description='Static web server port'
    )

    bringup_pkg = get_package_share_directory('newarm_bringup')
    moveit_pkg = get_package_share_directory('newarm_moveit_config')
    astra_pkg = get_package_share_directory('astra_camera')
    web_pkg = get_package_share_directory('newarm_web_gui')

    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_pkg, 'launch', 'bringup.launch.py')),
        launch_arguments={'use_rviz': LaunchConfiguration('bringup_use_rviz')}.items()
    )

    move_group_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_pkg, 'launch', 'move_group.launch.py')),
        launch_arguments={'controllers': 'config/moveit_controllers_real.yaml'}.items()
    )

    camera_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(astra_pkg, 'launch', 'gemini.launch.xml')),
        launch_arguments={
            'camera_name': 'camera',
            'publish_tf': 'true',
            'camera_link_frame_id': 'camera_link_gemini',
            'depth_registration': 'true',
            'color_depth_synchronization': 'true'
        }.items(),
        condition=IfCondition(LaunchConfiguration('enable_camera'))
    )

    # gripper node include
    gripper_pkg = get_package_share_directory('newarm_gripper')
    gripper_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gripper_pkg, 'launch', 'gripper.launch.py')),
        launch_arguments={
            'port': '/dev/arm_ch341',
            'baud': '115200',
            'id': '7',
        }.items()
    )

    # rosbridge websocket server
    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(get_package_share_directory('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml')),
        launch_arguments={
            'port': '9090',
            'address': '0.0.0.0'
        }.items()
    )

    # web_video_server
    web_video = Node(
        package='web_video_server', executable='web_video_server', output='both'
    )

    # simple http server to serve static files (non-ROS process)
    web_dir = os.path.join(web_pkg, 'web')
    http_port = LaunchConfiguration('http_port')
    http_server = ExecuteProcess(
        cmd=['python3', '-m', 'http.server', http_port],
        cwd=web_dir,
        output='screen'
    )

    nodes = [
        bringup_use_rviz_arg,
        camera_enable_arg,
        http_port_arg,
        bringup_launch,
        move_group_launch,
        rosbridge,
        web_video,
        gripper_launch,
        TimerAction(period=2.0, actions=[http_server]),
        camera_launch,
    ]

    return LaunchDescription(nodes)



