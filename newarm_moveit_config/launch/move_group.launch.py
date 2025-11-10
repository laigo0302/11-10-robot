from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def _launch_setup(context, *args, **kwargs):
    controllers = LaunchConfiguration("controllers").perform(context)
    moveit_config = (
        MoveItConfigsBuilder("newarm", package_name="newarm_moveit_config")
        .trajectory_execution(file_path=controllers)
        .to_moveit_configs()
    )
    # OpaqueFunction expects a list of actions to add to the LaunchDescription
    return [generate_move_group_launch(moveit_config)]


def generate_launch_description():
    controllers_yaml_arg = DeclareLaunchArgument(
        "controllers",
        default_value="config/moveit_controllers_real.yaml",
        description="MoveIt controllers yaml (relative to newarm_moveit_config share)"
    )
    return LaunchDescription([
        controllers_yaml_arg,
        OpaqueFunction(function=_launch_setup),
    ])


