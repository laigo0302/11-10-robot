#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import subprocess
import threading
import shlex
import os
import signal
from std_msgs.msg import Bool
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class ArmStackStarter(Node):
    def __init__(self):
        super().__init__('arm_stack_starter')

        # 服务：启动机械臂一体化流程
        self._srv = self.create_service(Trigger, '/newarm/start_all', self._on_start)
        # 新增：停止机械臂一体化流程（终止由本节点启动的所有子进程）
        self._srv_stop = self.create_service(Trigger, '/newarm/stop_all', self._on_stop)

        # 读取可选参数
        self.declare_parameter('controllers', 'config/moveit_controllers_real.yaml')
        self.declare_parameter('bringup_use_rviz', False)
        self.declare_parameter('rviz_delay_sec', 15.0)

        # 推理/深度/GUI参数（如需覆盖可通过 ros2 param set 注入）
        self.declare_parameter('detector_engine_path', '/home/sdurobot/yolov8-Pose/runs/pose/train/weights/hand_pose_fp16.engine')
        self.declare_parameter('detector_image_topic', '/camera/color/image_raw')
        self.declare_parameter('detector_camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('detector_num_classes', 1)
        self.declare_parameter('detector_conf_thres', 0.35)
        self.declare_parameter('detector_letterbox', True)
        self.declare_parameter('detector_show_window', True)
        self.declare_parameter('detector_publish_debug', True)

        self.declare_parameter('depth_use_pointcloud', True)
        self.declare_parameter('depth_cloud_topic', '/camera/depth/points')
        self.declare_parameter('depth_camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('depth_camera_frame', 'camera_color_optical_frame')
        self.declare_parameter('depth_target_frame', 'base_link')
        self.declare_parameter('depth_target_class_id', 0)
        self.declare_parameter('depth_min_score', 0.20)

        self.declare_parameter('auto_target_pose_topic', '/vision/target_pose_base')
        self.declare_parameter('auto_target_use_two_stage', False)
        self.declare_parameter('auto_target_use_move_action', True)

        # 记录[(name, Popen)]，便于按名称精确终止
        self._procs = []

        # 发布机械臂栈运行状态（True=已启动，False=已停止），使用“类latch”策略，便于前端随时订阅获知最新状态
        qos = QoSProfile(depth=1)
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        self._status_pub = self.create_publisher(Bool, '/newarm/arm_stack_running', qos)
        self._publish_status(False)

    def _publish_status(self, running: bool) -> None:
        try:
            self._status_pub.publish(Bool(data=bool(running)))
        except Exception:
            pass

    def _on_start(self, request, response):
        try:
            # 读取参数
            controllers = self.get_parameter('controllers').get_parameter_value().string_value
            use_rviz = bool(self.get_parameter('bringup_use_rviz').value)
            rviz_delay = float(self.get_parameter('rviz_delay_sec').value)

            engine_path = self.get_parameter('detector_engine_path').get_parameter_value().string_value
            image_topic = self.get_parameter('detector_image_topic').get_parameter_value().string_value
            camera_info_topic = self.get_parameter('detector_camera_info_topic').get_parameter_value().string_value
            num_classes = int(self.get_parameter('detector_num_classes').value)
            conf_thres = float(self.get_parameter('detector_conf_thres').value)
            letterbox = bool(self.get_parameter('detector_letterbox').value)
            show_window = bool(self.get_parameter('detector_show_window').value)
            publish_debug = bool(self.get_parameter('detector_publish_debug').value)

            use_pointcloud = bool(self.get_parameter('depth_use_pointcloud').value)
            cloud_topic = self.get_parameter('depth_cloud_topic').get_parameter_value().string_value
            depth_cam_info = self.get_parameter('depth_camera_info_topic').get_parameter_value().string_value
            cam_frame = self.get_parameter('depth_camera_frame').get_parameter_value().string_value
            target_frame = self.get_parameter('depth_target_frame').get_parameter_value().string_value
            target_class_id = int(self.get_parameter('depth_target_class_id').value)
            min_score = float(self.get_parameter('depth_min_score').value)

            target_pose_topic = self.get_parameter('auto_target_pose_topic').get_parameter_value().string_value
            use_two_stage = bool(self.get_parameter('auto_target_use_two_stage').value)
            use_move_action = bool(self.get_parameter('auto_target_use_move_action').value)

            # 启动 newarm_bringup all_in_one.launch.py
            bringup_use_rviz_str = 'true' if use_rviz else 'false'
            rviz_delay_str = str(rviz_delay)
            bringup_cmd = [
                'ros2', 'launch', 'newarm_bringup', 'all_in_one.launch.py',
                f'controllers:={controllers}',
                f'bringup_use_rviz:={bringup_use_rviz_str}',
                f'rviz_delay_sec:={rviz_delay_str}'
            ]

            # detector_trt_pose
            det_cmd = [
                'ros2', 'run', 'newarm_vision', 'detector_trt_pose', '--ros-args',
                '-p', f'engine_path:={engine_path}',
                '-p', f'image_topic:={image_topic}',
                '-p', f'camera_info_topic:={camera_info_topic}',
                '-p', f'num_classes:={num_classes}',
                '-p', f'conf_thres:={conf_thres}',
                '-p', f'letterbox:={str(letterbox)}',
                # 禁用弹窗显示，仅发布结果
                '-p', 'show_window:=false',
                '-p', f'publish_debug:={str(publish_debug)}',
            ]

            # depth_projector
            depth_cmd = [
                'ros2', 'run', 'newarm_vision', 'depth_projector', '--ros-args',
                '-p', f'use_pointcloud:={str(use_pointcloud)}',
                '-p', f'cloud_topic:={cloud_topic}',
                '-p', f'camera_info_topic:={depth_cam_info}',
                '-p', f'camera_frame:={cam_frame}',
                '-p', f'target_frame:={target_frame}',
                '-p', f'target_class_id:={target_class_id}',
                '-p', f'min_score:={min_score}',
            ]

            # 自动目标控制节点（使用 auto_target_gui 后台运行，无 GUI 窗口）
            # 这是已验证可正常工作的路径，通过 ROS 参数控制，Web UI 通过话题/服务与其交互
            auto_target_cmd = [
                'ros2', 'run', 'newarm_teleop_gui', 'auto_target_gui', '--ros-args',
                '-p', f'target_pose_topic:={target_pose_topic}',
                '-p', f'use_two_stage:={str(use_two_stage).lower()}',
                '-p', f'use_move_action:={str(use_move_action).lower()}',
                '-p', 'headless:=true',  # Run without GUI, provide service interfaces for web
            ]

            # 后台启动（非阻塞），并保存进程句柄（独立进程组，方便整体终止）
            launch_items = [
                ('bringup_all_in_one', bringup_cmd, False),
                ('detector_trt_pose', det_cmd, False),
                ('depth_projector', depth_cmd, False),
                ('auto_target_gui', auto_target_cmd, True),
            ]

            for name, cmd, show_output in launch_items:
                self.get_logger().info('启动进程: ' + ' '.join(shlex.quote(c) for c in cmd))
                popen_kwargs = {}
                if os.name != 'nt':
                    # 新建进程组，后续可以向整个组发送信号
                    popen_kwargs['preexec_fn'] = os.setsid
                else:
                    popen_kwargs['creationflags'] = subprocess.CREATE_NEW_PROCESS_GROUP  # type: ignore[attr-defined]

                if show_output:
                    proc = subprocess.Popen(cmd, **popen_kwargs)
                else:
                    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, **popen_kwargs)
                self._procs.append((name, proc))

            response.success = True
            response.message = '机械臂全栈启动命令已下发'
            self._publish_status(True)
        except Exception as e:
            self.get_logger().error(f'启动失败: {e}')
            response.success = False
            response.message = f'启动失败: {e}'
            self._publish_status(False)
        return response

    def _terminate_proc(self, proc: subprocess.Popen, name: str, timeout: float = 5.0) -> None:
        try:
            if proc.poll() is not None:
                return
            self.get_logger().info(f'终止进程 {name} (pid={proc.pid})')

            # 计算进程组ID（若可用）
            pgid = None
            if os.name != 'nt':
                try:
                    pgid = os.getpgid(proc.pid)
                except Exception:
                    pgid = None

            # 1) 首选优雅退出：SIGINT
            try:
                if os.name != 'nt':
                    if pgid is not None:
                        os.killpg(pgid, signal.SIGINT)
                    else:
                        proc.send_signal(signal.SIGINT)
                else:
                    proc.send_signal(signal.CTRL_BREAK_EVENT)  # type: ignore[attr-defined]
                proc.wait(timeout=timeout)
                return
            except subprocess.TimeoutExpired:
                self.get_logger().warn(f'{name} 优雅退出超时，发送 SIGTERM')

            # 2) 尝试 SIGTERM
            try:
                if os.name != 'nt':
                    if pgid is not None:
                        os.killpg(pgid, signal.SIGTERM)
                    else:
                        proc.terminate()
                else:
                    proc.terminate()
                proc.wait(timeout=timeout)
                return
            except subprocess.TimeoutExpired:
                self.get_logger().warn(f'{name} SIGTERM 超时，发送 SIGKILL')

            # 3) 最后手段：SIGKILL
            try:
                if os.name != 'nt':
                    if pgid is not None:
                        os.killpg(pgid, signal.SIGKILL)
                    else:
                        proc.kill()
                else:
                    proc.kill()
                proc.wait(timeout=timeout)
            except Exception as e:
                self.get_logger().error(f'强制杀死 {name} 失败: {e}')
        except Exception as e:
            self.get_logger().warn(f'终止进程 {name} 异常: {e}')

    def _on_stop(self, request, response):
        try:
            # 按逆序终止（尽量先终止上层/后启动的组件）
            for name, proc in reversed(self._procs):
                self._terminate_proc(proc, name)
            self._procs.clear()
            self._publish_status(False)
            response.success = True
            response.message = '已停止所有机械臂相关进程'
        except Exception as e:
            self.get_logger().error(f'停止失败: {e}')
            response.success = False
            response.message = f'停止失败: {e}'
        return response


def main():
    rclpy.init()
    node = ArmStackStarter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()





