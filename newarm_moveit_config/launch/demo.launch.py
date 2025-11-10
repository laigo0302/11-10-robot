from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('newarm_moveit_config')

    # 强制使用 demo 的 MoveIt 控制器映射（moveit_simple_controller_manager -> JTC）
    controllers_rel = 'config/moveit_controllers.yaml'

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'rsp.launch.py'))
    )

    spawn_controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'spawn_controllers.launch.py'))
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'move_group.launch.py')),
        launch_arguments={'controllers': controllers_rel}.items(),
    )

    # 仅在 move_group 提供 "/get_planning_scene" 服务后再启动 RViz，避免初始场景请求失败
    rviz_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'moveit_rviz.launch.py')),
        launch_arguments={'controllers': controllers_rel}.items(),
    )

    # 等待服务可用（阻塞），随后触发启动 RViz
    wait_for_ps = ExecuteProcess(
        cmd=['ros2', 'service', 'wait', '/get_planning_scene'],
        output='screen'
    )
    rviz_after_wait = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_ps,
            on_exit=[rviz_include],
        )
    )

    return LaunchDescription([
        rsp,
        spawn_controllers,
        move_group,
        wait_for_ps,
        rviz_after_wait,
    ])

