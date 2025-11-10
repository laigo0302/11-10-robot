#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
import os


def generate_launch_description():
    # 1) 机械臂 bringup（内含 RViz）
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('newarm_bringup'),
                'launch',
                'bringup.launch.py'
            )
        ),
        launch_arguments={
            'use_rviz': 'true'
        }.items()
    )

    # 2) 相机启动（Gemini）
    camera = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('astra_camera'),
                'launch',
                'gemini.launch.xml'
            )
        ),
        launch_arguments={
            'camera_name': 'camera',
            'publish_tf': 'true',
            'camera_link_frame_id': 'camera_link_gemini',
            'depth_registration': 'true',
            'color_depth_synchronization': 'true'
        }.items()
    )

    # 3) 桥接：等待相机先起来，再发布静态TF（默认延迟 4s，可按需调整）
    bridge_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_link_bridge',
        output='log',
        arguments=[
            '0', '0', '0',
            '0', '-1.5708', '-1.5708',
            'camera_link_gemini', 'camera_link'
        ]
    )
    bridge_after_delay = TimerAction(period=4.0, actions=[bridge_node])

    return LaunchDescription([
        bringup,
        camera,
        bridge_after_delay,
    ])



