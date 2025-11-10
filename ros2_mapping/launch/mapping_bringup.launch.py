import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    can_port = LaunchConfiguration('can_port')
    slam_params_file = LaunchConfiguration('slam_params_file')
    lidar_frame = LaunchConfiguration('lidar_frame')
    lidar_yaw = LaunchConfiguration('lidar_yaw')
    imu_roll = LaunchConfiguration('imu_roll')
    imu_pitch = LaunchConfiguration('imu_pitch')
    imu_yaw = LaunchConfiguration('imu_yaw')
    publish_lidar_tf = LaunchConfiguration('publish_lidar_tf')
    start_base = LaunchConfiguration('start_base')
    start_lidar = LaunchConfiguration('start_lidar')
    start_rviz = LaunchConfiguration('start_rviz')
    start_imu = LaunchConfiguration('start_imu')
    use_madgwick = LaunchConfiguration('use_madgwick')
    ekf_params_file = LaunchConfiguration('ekf_params_file')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    declare_can_port = DeclareLaunchArgument('can_port', default_value='can2')
    declare_slam_params = DeclareLaunchArgument(
        'slam_params_file', default_value=os.path.join(
            get_package_share_directory('ros2_mapping'), 'config', 'mapper_params_online_async.yaml'))
    declare_lidar_frame = DeclareLaunchArgument('lidar_frame', default_value='lidar_link')
    declare_lidar_yaw = DeclareLaunchArgument('lidar_yaw', default_value='0.0')
    declare_imu_roll = DeclareLaunchArgument('imu_roll', default_value='0.0')
    declare_imu_pitch = DeclareLaunchArgument('imu_pitch', default_value='0.0')
    declare_imu_yaw = DeclareLaunchArgument('imu_yaw', default_value='-0.523599')
    declare_publish_lidar_tf = DeclareLaunchArgument('publish_lidar_tf', default_value='true')
    declare_start_base = DeclareLaunchArgument('start_base', default_value='true')
    declare_start_lidar = DeclareLaunchArgument('start_lidar', default_value='true')
    declare_start_rviz = DeclareLaunchArgument('start_rviz', default_value='true')
    declare_start_imu = DeclareLaunchArgument('start_imu', default_value='true')
    declare_use_madgwick = DeclareLaunchArgument('use_madgwick', default_value='true')
    declare_ekf_params = DeclareLaunchArgument(
        'ekf_params_file',
        default_value=os.path.join(get_package_share_directory('ros2_mapping'), 'config', 'ekf.yaml')
    )

    # Robot description (XACRO -> URDF): niryo + scout + base
    niryo_desc_share = get_package_share_directory('niryo_one_description')
    xacro_path = os.path.join(niryo_desc_share, 'urdf', 'niryo_scout_full.urdf.xacro')
    robot_description_content = xacro.process_file(xacro_path, mappings={'prefix': ''}).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'robot_description': robot_description_content},
            # 将所有固定关节发布到 /tf_static，避免时间抖动引起的模型“散架”视觉抖动
            {'use_tf_static': True}
        ]
    )

    joint_state_publisher = Node(
        package='joint_state_publisher', executable='joint_state_publisher', output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # LSN10P params
    lslidar_params = os.path.join(
        get_package_share_directory('lslidar_driver'),
        'params', 'lidar_uart_ros2', 'lsn10p.yaml'
    )

    lslidar_driver = Node(
        package='lslidar_driver', executable='lslidar_driver_node', output='screen',
        parameters=[lslidar_params],
        condition=IfCondition(start_lidar)
    )

    scout_base = Node(
        package='scout_base', executable='scout_base_node', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'port_name': can_port,
            'odom_frame': 'odom',
            # 将底盘自带TF改到 base_link_raw，避免与EKF发布的 base_link 冲突
            'base_frame': 'base_link_raw',
            'odom_topic_name': 'odom',
            # 由 EKF 统一发布 odom->base_link，避免 TF 冲突
            'pub_tf': False
        }],
        condition=IfCondition(start_base)
    )

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
        parameters=[slam_params_file, {'use_sim_time': use_sim_time}]
    )

    static_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        # 注意 tf2 静态TF旋转顺序: yaw(Z), pitch(Y), roll(X)
        arguments=['0.2', '0', '0.25', lidar_yaw, '0', '0', 'base_link', lidar_frame],
        condition=IfCondition(publish_lidar_tf)
    )

    # IMU 外参（base_link -> imu_link），支持完整 RPY 标定
    static_tf_imu = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        # 顺序: yaw, pitch, roll
        arguments=['0', '0', '0', imu_yaw, imu_pitch, imu_roll, 'base_link', 'imu_link']
    )

    # 兼容底盘里程计 child_frame 改名为 base_link_raw：提供 base_link_raw -> base_link 的对齐变换
    # 若出现前进后退相反，请将下方 base_alias_yaw 设为 3.14159265359（绕Z轴180°）
    base_alias_yaw = LaunchConfiguration('base_alias_yaw')
    declare_base_alias_yaw = DeclareLaunchArgument('base_alias_yaw', default_value='1.57079632679')
    # Robot Localization 需要已知 base_link_raw -> base_link 的静态外参，
    # 以便将里程计(以 base_link_raw 为child)转换到 base_link 融合。
    static_tf_base_alias = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        # 顺序: yaw, pitch, roll
        arguments=['0', '0', '0', base_alias_yaw, '0', '0', 'base_link_raw', 'base_link']
    )

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(start_rviz)
    )

    # IMU 驱动（Yesense）
    yesense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('yesense_std_ros2'),
                'launch',
                'yesense_node.launch.py'
            )
        ),
        condition=IfCondition(start_imu)
    )

    # IMU 滤波（Madgwick）→ 输出 /imu/data（若未安装可关闭 use_madgwick）
    imu_filter_node = Node(
        package='imu_filter_madgwick', executable='imu_filter_madgwick_node', name='imu_filter_madgwick', output='screen',
        parameters=[{'use_sim_time': use_sim_time}, {'use_mag': False}, {'world_frame': 'enu'}],
        remappings=[('imu/data_raw', '/imu/data_raw'), ('imu/data', '/imu/data')],
        condition=IfCondition(use_madgwick)
    )

    # Robot Localization EKF：融合 /odom 与 /imu/data，输出 /odometry/filtered 与 odom->base_link
    ekf_node = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='log',
        parameters=[ekf_params_file, {'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_can_port,
        declare_slam_params,
        declare_lidar_frame,
        declare_lidar_yaw,
        declare_imu_roll,
        declare_imu_pitch,
        declare_imu_yaw,
        declare_publish_lidar_tf,
        declare_start_base,
        declare_start_lidar,
        declare_start_rviz,
        declare_start_imu,
        declare_use_madgwick,
        declare_ekf_params,
        declare_base_alias_yaw,
        joint_state_publisher,
        robot_state_publisher,
        scout_base,
        lslidar_driver,
        static_tf,
        static_tf_base_alias,
        static_tf_imu,
        yesense_launch,
        imu_filter_node,
        ekf_node,
        rviz,
        slam,
    ])





