#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    nav2_params = LaunchConfiguration('nav2_params')
    ekf_params = LaunchConfiguration('ekf_params')
    can_port = LaunchConfiguration('can_port')
    lidar_frame = LaunchConfiguration('lidar_frame')
    start_imu = LaunchConfiguration('start_imu')
    use_madgwick = LaunchConfiguration('use_madgwick')
    auto_init_pose_enable = LaunchConfiguration('auto_init_pose_enable')
    start_rviz = LaunchConfiguration('start_rviz')
    include_model = LaunchConfiguration('include_model')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    declare_map = DeclareLaunchArgument(
        'map',
        default_value='/home/sdurobot/armrobot/src/maps/new_map.yaml'
    )
    declare_nav2_params = DeclareLaunchArgument(
        'nav2_params',
        default_value=os.path.join(
            get_package_share_directory('ros2_mapping'), 'config', 'nav2_params_humble.yaml')
    )
    declare_ekf_params = DeclareLaunchArgument(
        'ekf_params',
        default_value=os.path.join(
            get_package_share_directory('ros2_mapping'), 'config', 'ekf.yaml')
    )
    declare_can_port = DeclareLaunchArgument('can_port', default_value='can2')
    declare_lidar_frame = DeclareLaunchArgument('lidar_frame', default_value='lidar_link')
    declare_start_imu = DeclareLaunchArgument('start_imu', default_value='true')
    declare_use_madgwick = DeclareLaunchArgument('use_madgwick', default_value='true')
    declare_auto_init_pose = DeclareLaunchArgument('auto_init_pose_enable', default_value='true')
    declare_initial_pose_x = DeclareLaunchArgument('initial_pose_x', default_value='0.0')
    declare_initial_pose_y = DeclareLaunchArgument('initial_pose_y', default_value='0.0')
    declare_initial_pose_yaw = DeclareLaunchArgument('initial_pose_yaw', default_value='0.0')
    declare_start_rviz = DeclareLaunchArgument('start_rviz', default_value='true')
    declare_include_model = DeclareLaunchArgument('include_model', default_value='true')

    lslidar_params = os.path.join(
        get_package_share_directory('lslidar_driver'),
        'params', 'lidar_uart_ros2', 'lsn10p.yaml'
    )

    description_share = get_package_share_directory('niryo_one_description')
    xacro_path = os.path.join(description_share, 'urdf', 'niryo_scout_full.urdf.xacro')
    robot_description_content = xacro.process_file(xacro_path, mappings={'prefix': ''}).toxml()

    joint_state_publisher = Node(
        package='joint_state_publisher', executable='joint_state_publisher', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(include_model)
    )

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'use_sim_time': use_sim_time}, {'robot_description': robot_description_content}, {'use_tf_static': True}],
        condition=IfCondition(include_model)
    )

    static_lidar_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['0.2', '0', '0.25', '0', '0', '0', 'base_link', lidar_frame]
    )

    static_imu_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'imu_link']
    )

    lslidar_driver = Node(
        package='lslidar_driver', executable='lslidar_driver_node', output='screen',
        parameters=[lslidar_params]
    )

    scout_base = Node(
        package='scout_base', executable='scout_base_node', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'port_name': can_port,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'odom_topic_name': 'odom',
            'pub_tf': False
        }]
    )

    imu_actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('yesense_std_ros2'),
                    'launch',
                    'yesense_node.launch.py'
                )
            ),
            condition=IfCondition(start_imu)
        ),
        Node(
            package='imu_filter_madgwick', executable='imu_filter_madgwick_node', output='screen',
            name='imu_filter_madgwick',
            parameters=[{'use_sim_time': use_sim_time}, {'use_mag': False}, {'world_frame': 'enu'}],
            remappings=[('imu/data_raw', '/imu/data_raw'), ('imu/data', '/imu/data')],
            condition=IfCondition(use_madgwick)
        )
    ]
    imu_group = GroupAction(imu_actions)

    ekf_node = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='log',
        parameters=[ekf_params, {'use_sim_time': use_sim_time}]
    )

    map_server = Node(
        package='nav2_map_server', executable='map_server', output='screen',
        parameters=[{'use_sim_time': use_sim_time}, {'yaml_filename': map_yaml}]
    )

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            nav2_params,
            {
                'set_initial_pose': True,
                'always_set_initial_pose': True,
                'initial_pose': [
                    LaunchConfiguration('initial_pose_x'),
                    LaunchConfiguration('initial_pose_y'),
                    0.0,
                    LaunchConfiguration('initial_pose_yaw'),
                ],
            },
        ],
        remappings=[('scan', 'scan')]
    )

    controller_server = Node(
        package='nav2_controller', executable='controller_server', output='screen',
        parameters=[nav2_params]
    )

    planner_server = Node(
        package='nav2_planner', executable='planner_server', output='screen',
        parameters=[nav2_params]
    )

    behavior_server = Node(
        package='nav2_behaviors', executable='behavior_server', output='screen',
        parameters=[nav2_params]
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother', executable='velocity_smoother', output='screen',
        name='velocity_smoother',
        parameters=[nav2_params]
    )

    bt_xml_dir = os.path.join(get_package_share_directory('nav2_bt_navigator'), 'behavior_trees')
    bt_navigator = Node(
        package='nav2_bt_navigator', executable='bt_navigator', output='screen',
        parameters=[
            nav2_params,
            {
                'default_bt_xml_filename': os.path.join(bt_xml_dir, 'navigate_to_pose_w_replanning_and_recovery.xml'),
                'default_nav_to_pose_bt_xml': os.path.join(bt_xml_dir, 'navigate_to_pose_w_replanning_and_recovery.xml'),
                'default_nav_through_poses_bt_xml': os.path.join(bt_xml_dir, 'navigate_through_poses_w_replanning_and_recovery.xml')
            }
        ]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', output='screen',
        name='lifecycle_manager_navigation',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'autostart': True},
            {'node_names': ['map_server', 'amcl', 'controller_server', 'planner_server',
                            'behavior_server', 'bt_navigator', 'velocity_smoother']}
        ]
    )

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(
            get_package_share_directory('scout_description'), 'rviz', 'nav2_rviz.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(start_rviz)
    )

    auto_initial_pose = Node(
        package='ros2_mapping', executable='auto_initial_pose.py', name='auto_initial_pose', output='screen',
        parameters=[
            {'frame_id': 'map'},
            {'base_frame': 'base_link'},
            {'x': LaunchConfiguration('initial_pose_x')},
            {'y': LaunchConfiguration('initial_pose_y')},
            {'yaw': LaunchConfiguration('initial_pose_yaw')},
            {'attempts': 5},
            {'period': 1.0},
        ],
        condition=IfCondition(auto_init_pose_enable)
    )

    actions = [
        declare_use_sim_time,
        declare_map,
        declare_nav2_params,
        declare_ekf_params,
        declare_can_port,
        declare_lidar_frame,
        declare_start_imu,
        declare_use_madgwick,
        declare_auto_init_pose,
        declare_initial_pose_x,
        declare_initial_pose_y,
        declare_initial_pose_yaw,
        declare_start_rviz,
        declare_include_model,
        joint_state_publisher,
        robot_state_publisher,
        static_lidar_tf,
        static_imu_tf,
        lslidar_driver,
        scout_base,
        imu_group,
        ekf_node,
        map_server,
        amcl_node,
        controller_server,
        planner_server,
        behavior_server,
        velocity_smoother,
        bt_navigator,
        lifecycle_manager,
        rviz,
        auto_initial_pose,
    ]

    return LaunchDescription(actions)


