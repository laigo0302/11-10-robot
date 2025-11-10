#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一键启动：IMU 驱动 + Madgwick 滤波 + 实机导航."""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_imu = LaunchConfiguration('start_imu')
    use_madgwick = LaunchConfiguration('use_madgwick')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    declare_start_imu = DeclareLaunchArgument('start_imu', default_value='true')
    declare_use_madgwick = DeclareLaunchArgument('use_madgwick', default_value='true')

    # IMU 驱动
    imu_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('yesense_std_ros2'),
                'launch',
                'yesense_node.launch.py'
            )
        ),
        condition=IfCondition(start_imu)
    )

    # Madgwick 滤波（2s 延迟启动）
    madgwick_timer = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='imu_filter_madgwick',
                executable='imu_filter_madgwick_node',
                name='imu_filter_madgwick',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}, {'use_mag': False}, {'world_frame': 'enu'}],
                remappings=[('imu/data_raw', '/imu/data_raw'), ('imu/data', '/imu/data')],
                condition=IfCondition(use_madgwick)
            )
        ],
        condition=IfCondition(use_madgwick)
    )

    # 导航栈（3s 延迟启动）
    nav_launch = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('ros2_mapping'),
                        'launch',
                        'real_robot_bringup.launch.py'
                    )
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'start_imu': 'false',
                    'use_madgwick': use_madgwick
                }.items()
            )
        ]
    )

    startup_info = LogInfo(
        msg='\n'
            '========================================\n'
            '  实机导航一键启动\n'
            '========================================\n'
            '[1/3] IMU 驱动 (立即)\n'
            '[2/3] Madgwick 滤波 (2s 后)\n'
            '[3/3] 导航栈 (3s 后)\n'
            '========================================\n'
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_start_imu,
        declare_use_madgwick,
        startup_info,
        imu_driver_launch,
        madgwick_timer,
        nav_launch,
    ])
