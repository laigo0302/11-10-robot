from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
import os


def generate_launch_description():
    controllers_arg = DeclareLaunchArgument(
        'controllers',
        default_value='config/moveit_controllers_real.yaml',
        description='MoveIt controllers yaml (relative to newarm_moveit_config share)'
    )

    bringup_use_rviz_arg = DeclareLaunchArgument(
        'bringup_use_rviz',
        default_value='false',
        description='Whether to run RViz in newarm_bringup (MoveIt RViz launched separately)'
    )

    bringup_pkg = get_package_share_directory('newarm_bringup')
    moveit_pkg = get_package_share_directory('newarm_moveit_config')

    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_pkg, 'launch', 'bringup.launch.py')),
        launch_arguments={'use_rviz': LaunchConfiguration('bringup_use_rviz'), 'start_rsp': 'false'}.items()
    )

    move_group_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit_pkg, 'launch', 'move_group.launch.py')),
        launch_arguments={'controllers': LaunchConfiguration('controllers')}.items()
    )

    # Configurable delayed start for RViz to ensure move_group is fully up
    rviz_delay_arg = DeclareLaunchArgument(
        'rviz_delay_sec',
        default_value='15.0',
        description='Delay (seconds) before launching MoveIt RViz to avoid early startup issues'
    )

    # 控制是否启动 RViz（默认不启动）
    start_rviz_arg = DeclareLaunchArgument(
        'start_rviz',
        default_value='false',
        description='Whether to start an additional RViz in all_in_one'
    )

    # 是否在 all_in_one 中启动相机（默认不启动，相机前置到 web_control_all）
    enable_camera_arg = DeclareLaunchArgument(
        'enable_camera',
        default_value='false',
        description='Whether to start depth camera in all_in_one'
    )

    # Camera include (same as bringup_camera_bridge)
    astra_pkg = get_package_share_directory('astra_camera')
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

    # Bridge: wait camera ready then publish static TF (delay 4s)
    bridge_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_link_bridge',
        output='log',
        arguments=['0', '0', '0', '0', '-1.5708', '-1.5708', 'camera_link_gemini', 'camera_link']
    )
    bridge_after_delay = TimerAction(period=4.0, actions=[bridge_node])

    # Our RViz with PointCloud2 preconfigured
    bringup_pkg_share = bringup_pkg
    rviz_cfg = os.path.join(bringup_pkg_share, 'rviz', 'all_in_one.rviz')
    rviz_custom = TimerAction(
        period=LaunchConfiguration('rviz_delay_sec'),
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='log',
                arguments=['-d', rviz_cfg]
            )
        ],
        condition=IfCondition(LaunchConfiguration('start_rviz'))
    )

    # Gripper node include
    gripper_pkg = get_package_share_directory('newarm_gripper')
    gripper_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gripper_pkg, 'launch', 'gripper.launch.py')),
        launch_arguments={
            'port': '/dev/arm_ch341',
            'baud': '115200',
            'id': '7',
        }.items()
    )

    return LaunchDescription([
        controllers_arg,
        bringup_use_rviz_arg,
        rviz_delay_arg,
        start_rviz_arg,
        enable_camera_arg,
        bringup_launch,
        move_group_launch,
        camera_launch,
        bridge_after_delay,
        gripper_launch,
        rviz_custom,
    ])





