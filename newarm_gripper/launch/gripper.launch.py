from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port_arg = DeclareLaunchArgument('port', default_value='/dev/arm_ch341')
    baud_arg = DeclareLaunchArgument('baud', default_value='115200')
    id_arg = DeclareLaunchArgument('id', default_value='7')

    node = Node(
        package='newarm_gripper',
        executable='gripper_node',
        name='gripper',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baud': LaunchConfiguration('baud'),
            'id': LaunchConfiguration('id'),
        }]
    )

    return LaunchDescription([
        port_arg,
        baud_arg,
        id_arg,
        node,
    ])


