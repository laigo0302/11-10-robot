#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_rviz", default_value="true",
            description="Launch RViz2 for visualization"
        )
    )

    use_rviz = LaunchConfiguration("use_rviz")

    # Fake system URDF inline
    fake_urdf = """
<robot name=\"newarm_fake\" xmlns:xacro=\"http://www.ros.org/wiki/xacro\">
  <ros2_control name=\"newarm_fake_system\" type=\"system\">
    <hardware>
      <plugin>fake_components/GenericSystem</plugin>
      <param name=\"fake_sensor_commands\">true</param>
    </hardware>
    <joint name=\"_joint_1\">
      <command_interface name=\"position\"/>
      <state_interface name=\"position\"/>
      <state_interface name=\"velocity\"/>
    </joint>
    <joint name=\"_joint_2\">
      <command_interface name=\"position\"/>
      <state_interface name=\"position\"/>
      <state_interface name=\"velocity\"/>
    </joint>
    <joint name=\"_joint_3\">
      <command_interface name=\"position\"/>
      <state_interface name=\"position\"/>
      <state_interface name=\"velocity\"/>
    </joint>
    <joint name=\"_joint_4\">
      <command_interface name=\"position\"/>
      <state_interface name=\"position\"/>
      <state_interface name=\"velocity\"/>
    </joint>
    <joint name=\"_joint_5\">
      <command_interface name=\"position\"/>
      <state_interface name=\"position\"/>
      <state_interface name=\"velocity\"/>
    </joint>
    <joint name=\"_joint_6\">
      <command_interface name=\"position\"/>
      <state_interface name=\"position\"/>
      <state_interface name=\"velocity\"/>
    </joint>
  </ros2_control>
</robot>
"""

    robot_description = {"robot_description": fake_urdf}

    # Controller config (reuse same controllers)
    robot_controllers = PathJoinSubstitution([
        FindPackageShare("newarm_bringup"),
        "config",
        "controllers.yaml"
    ])

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    joint_trajectory_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_trajectory_controller", "--controller-manager", "/controller_manager"],
    )

    nodes = [
        control_node,
        joint_state_broadcaster_spawner,
        joint_trajectory_controller_spawner,
    ]

    return LaunchDescription(nodes)