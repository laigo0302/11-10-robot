#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, LogInfo, TimerAction, ExecuteProcess, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit

def generate_launch_description():
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_rviz", default_value="true",
            description="Launch RViz2 for visualization"
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "start_rsp", default_value="true",
            description="Whether to start robot_state_publisher in bringup"
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "prefix", default_value="",
            description="Prefix for the robot"
        )
    )

    # Initialize Arguments
    use_rviz = LaunchConfiguration("use_rviz")
    start_rsp = LaunchConfiguration("start_rsp")
    prefix = LaunchConfiguration("prefix")

    # Get URDF via xacro
    robot_description_content = Command(
        [
            "xacro",
            " ",
            PathJoinSubstitution([
                FindPackageShare("newarm_description"),
                "urdf",
                "newarm.urdf.xacro"
            ]),
            " prefix:=", prefix
        ]
    )
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    # Get controller config
    robot_controllers = PathJoinSubstitution([
        FindPackageShare("newarm_bringup"),
        "config",
        "controllers.yaml"
    ])

    rviz_config_file = PathJoinSubstitution([
        FindPackageShare("newarm_description"),
        "rviz",
        "newarm.rviz"
    ])

    # ros2_control node 
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )

    # Robot state publisher subscribes to default 'joint_states' (from controller + JSP completer)
    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description, {"publish_default_positions": True}],
        condition=IfCondition(start_rsp)
    )

    # Joint state publisher (non-GUI) as completer: subscribes to /joint_states and only publishes missing joints
    joint_state_pub_completer = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="both",
        parameters=[
            robot_description,
            {"rate": 30.0, "source_list": ["/joint_states"]},
        ],
        # publish to the default 'joint_states' (no remap) so RSP reads the combined stream
    )

    # Joint State Broadcaster spawner (wait for controller_manager to be ready)
    jsb_spawner_node = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60"
        ],
        output="both",
    )
    joint_state_broadcaster_spawner = TimerAction(period=2.0, actions=[jsb_spawner_node])

    # Joint Trajectory Controller spawner (start slightly later and with explicit timeout)
    jtc_spawner_node = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60"
        ],
        output="both",
    )
    joint_trajectory_controller_spawner = TimerAction(period=4.0, actions=[jtc_spawner_node])

    # RViz node
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(use_rviz)
    )

    # Homing step: run newarm_home_joint1 first, then start the rest after it exits
    homing_process = ExecuteProcess(
        cmd=[
            "ros2", "run", "newarm_hardware", "newarm_home_joint1"
            # Add arguments here if needed, e.g., "--if", "can1"
        ],
        output="both"
    )

    start_after_home = RegisterEventHandler(
        OnProcessExit(
            target_action=homing_process,
            on_exit=[
                control_node,
                joint_state_broadcaster_spawner,
                joint_trajectory_controller_spawner,
                joint_state_pub_completer,
                robot_state_pub_node,
                rviz_node,
            ],
        )
    )

    # Only launch homing first, then others upon its exit
    nodes = [
        homing_process,
        start_after_home,
    ]

    return LaunchDescription(declared_arguments + nodes)



