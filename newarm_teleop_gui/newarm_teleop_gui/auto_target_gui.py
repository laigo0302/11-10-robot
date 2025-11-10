import threading
import queue
import math
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from builtin_interfaces.msg import Duration as DurationMsg
import json

import tf2_ros
from tf2_ros import TransformException
from tf2_geometry_msgs import do_transform_point
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.action import ActionClient

# MoveIt service API (fallback when moveit_commander is unavailable)
try:
    from moveit_msgs.srv import GetPositionIK, GetMotionPlan, ExecuteKnownTrajectory
    from moveit_msgs.msg import Constraints, JointConstraint
    from moveit_msgs.action import MoveGroup
    _HAS_MOVEIT_SRVS = True
except Exception:
    _HAS_MOVEIT_SRVS = False

# Optional: MoveIt Python interface (MoveIt 2)
try:
    from moveit_commander import MoveGroupCommander, RobotCommander, PlanningSceneInterface
    _HAS_MOVEIT = True
except Exception:
    _HAS_MOVEIT = False


DEFAULT_TARGET_TOPIC = '/detected_target_point'
DEFAULT_TARGET_POSE_TOPIC = ''  # optional PoseStamped source
DEFAULT_BASE_FRAME = 'base_link'
DEFAULT_GROUP = 'manipulator'
DEFAULT_EEF_LINK = '_tool_link'


class AutoReachNode(Node):
    def __init__(self):
        super().__init__('newarm_auto_reach_gui')
        self.declare_parameter('target_topic', DEFAULT_TARGET_TOPIC)
        self.declare_parameter('target_pose_topic', DEFAULT_TARGET_POSE_TOPIC)
        self.declare_parameter('base_frame', DEFAULT_BASE_FRAME)
        self.declare_parameter('group_name', DEFAULT_GROUP)
        self.declare_parameter('eef_link', DEFAULT_EEF_LINK)
        self.declare_parameter('approach_offset_m', 0.25)  # 【v2.5 接近距离优化】从15cm增加到25cm，确保安全距离
        self.declare_parameter('z_floor_m', 0.02)
        self.declare_parameter('speed_scale', 0.2)
        self.declare_parameter('accel_scale', 0.2)
        # 单/双段式：默认单段式（false）
        self.declare_parameter('use_two_stage', False)
        # 纯服务模式：默认禁用 moveit_commander 与 MoveGroup 动作
        self.declare_parameter('use_moveit_commander', False)
        self.declare_parameter('use_move_action', False)

        self.target_topic = self.get_parameter('target_topic').get_parameter_value().string_value
        self.target_pose_topic = self.get_parameter('target_pose_topic').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.group_name = self.get_parameter('group_name').get_parameter_value().string_value
        self.eef_link = self.get_parameter('eef_link').get_parameter_value().string_value
        self.approach_offset = float(self.get_parameter('approach_offset_m').get_parameter_value().double_value)
        self.z_floor = float(self.get_parameter('z_floor_m').get_parameter_value().double_value)
        self.speed_scale = float(self.get_parameter('speed_scale').get_parameter_value().double_value)
        self.accel_scale = float(self.get_parameter('accel_scale').get_parameter_value().double_value)
        self.use_two_stage = bool(self.get_parameter('use_two_stage').value)

        # TF
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Target subscription (robust: both reliable and sensor-data QoS)
        self._latest_target = None
        # Reliable
        self.create_subscription(PointStamped, self.target_topic, self._on_target, 10)
        # Best-effort (sensor data)
        self.create_subscription(PointStamped, self.target_topic, self._on_target, qos_profile_sensor_data)
        # Optional PoseStamped source
        if self.target_pose_topic:
            self.create_subscription(PoseStamped, self.target_pose_topic, self._on_pose, 10)
            self.create_subscription(PoseStamped, self.target_pose_topic, self._on_pose, qos_profile_sensor_data)

        # MoveIt 接口选择
        self.use_moveit_py = bool(self.get_parameter('use_moveit_commander').value)
        self.use_move_action = bool(self.get_parameter('use_move_action').value)

        # MoveIt interfaces（可选的 Python 接口）
        self._moveit_ready = False
        if _HAS_MOVEIT and self.use_moveit_py:
            try:
                self.robot = RobotCommander()
                self.scene = PlanningSceneInterface()
                self.group = MoveGroupCommander(self.group_name)
                self.group.set_end_effector_link(self.eef_link)
                self.group.set_max_velocity_scaling_factor(self.speed_scale)
                self.group.set_max_acceleration_scaling_factor(self.accel_scale)
                self._moveit_ready = True
            except Exception as e:
                self.get_logger().error(f'MoveIt initialization failed: {e}')
                self._moveit_ready = False
        else:
            if _HAS_MOVEIT and not self.use_moveit_py:
                self.get_logger().info('moveit_commander disabled by parameter; using service-based path.')
            else:
                self.get_logger().warn('moveit_commander not available; using service-based path.')

        # 准备 MoveIt 服务客户端（始终优先准备，纯服务模式更稳健）
        self._srv_ready = False
        self._action_ready = False
        if _HAS_MOVEIT_SRVS:
            try:
                self.cli_ik = self.create_client(GetPositionIK, '/compute_ik')
                self.cli_plan = self.create_client(GetMotionPlan, '/plan_kinematic_path')
                self.cli_exec = self.create_client(ExecuteKnownTrajectory, '/execute_trajectory')
                self._srv_ready = True
            except Exception as e:
                self.get_logger().error(f'MoveIt service clients init failed: {e}')
                self._srv_ready = False

        # 可选：仅在允许时启用 MoveGroup 动作客户端
        if self.use_move_action:
            try:
                self.action_move = ActionClient(self, MoveGroup, '/move_action')
                self._action_ready = True
            except Exception as e:
                self.get_logger().error(f'MoveIt action client init failed: {e}')
                self._action_ready = False

        # Thread-safe queue for GUI updates
        self.gui_queue = queue.Queue()
        
        # Web interface support (headless mode)
        # Declare headless parameter (if true, provides service interfaces instead of GUI)
        self.declare_parameter('headless', False)
        self.headless = bool(self.get_parameter('headless').value)
        
        if self.headless:
            # Create service interfaces for web control
            self.srv_move = self.create_service(Trigger, '/newarm/auto_target_move', self._srv_move_callback)
            self.srv_home = self.create_service(Trigger, '/newarm/home', self._srv_home_callback)
            # Subscribe to parameter updates from web
            self.create_subscription(String, '/newarm/auto_target_request', self._on_web_request, 10)
            # Publish status updates
            self.pub_status = self.create_publisher(String, '/newarm/auto_target_status', 10)
            self.get_logger().info('Running in headless mode with web service interfaces')

    def _on_target(self, msg: PointStamped):
        self._latest_target = msg
        # Notify GUI
        self.gui_queue.put(('target', msg))

    def _on_pose(self, msg: PoseStamped):
        # Convert PoseStamped to PointStamped
        ps = PointStamped()
        ps.header = msg.header
        ps.point = msg.pose.position
        self._on_target(ps)

    def get_latest_target(self):
        return self._latest_target

    def plan_and_execute_to_point(self, point_msg: PointStamped) -> str:
        if not self._moveit_ready and not (self._srv_ready or self._action_ready):
            return 'MoveIt not ready'
        # Transform to base frame
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, point_msg.header.frame_id, rclpy.time.Time(), Duration(seconds=0.5))
        except TransformException as ex:
            return f'TF error: {ex}'

        pt_base = do_transform_point(point_msg, tf)
        # Clamp Z
        x, y, z = pt_base.point.x, pt_base.point.y, max(self.z_floor, pt_base.point.z)

        # 【v2.6 接近方式修改】在 X 方向上回退 approach_offset，Z 方向下降 5cm，Y 保持不变
        # Build approach pose: go to a point with X reduced by 'approach_offset' meters and Z reduced by 5cm
        # 示例: 目标 (0.7, 0.1, 0.2) + offset 0.25 → 接近点 (0.45, 0.1, 0.15)
        approach = PoseStamped()
        approach.header.frame_id = self.base_frame
        d = max(0.0, float(self.approach_offset))
        z_offset = 0.05  # Z 方向下降 5cm
        
        # 接近点：X 方向回退 approach_offset，Z 方向下降 5cm，Y 保持不变
        approach.pose.position.x = x - d           # X 方向回退 approach_offset（例如 0.7 - 0.25 = 0.45）
        approach.pose.position.y = y               # Y 保持不变（例如 0.1）
        approach.pose.position.z = z - z_offset    # Z 方向下降 5cm（例如 0.2 - 0.05 = 0.15）
        
        # 【v2.4 调试】输出计算结果，便于诊断
        self.get_logger().info(f'========== Auto Target Debug ==========')
        self.get_logger().info(f'Target position: X={x:.3f}, Y={y:.3f}, Z={z:.3f}')
        self.get_logger().info(f'Approach offset: {d:.3f}m')
        self.get_logger().info(f'Approach position: X={approach.pose.position.x:.3f}, Y={approach.pose.position.y:.3f}, Z={approach.pose.position.z:.3f}')
        self.get_logger().info(f'use_two_stage: {self.use_two_stage}')
        self.get_logger().info(f'use_moveit_commander: {self.use_moveit_py}')
        self.get_logger().info(f'use_move_action: {self.use_move_action}')
        self.get_logger().info(f'======================================')
        
        # Keep current EEF orientation via TF
        try:
            tf_eef = self.tf_buffer.lookup_transform(self.base_frame, self.eef_link, rclpy.time.Time(), Duration(seconds=0.2))
            approach.pose.orientation = tf_eef.transform.rotation
        except Exception:
            approach.pose.orientation.w = 1.0
            approach.pose.orientation.x = 0.0
            approach.pose.orientation.y = 0.0
            approach.pose.orientation.z = 0.0

        # Target pose at the point (same orientation as approach/current)
        # 重要：不要做 target.pose = approach.pose 的引用赋值！否则后续修改 target 会连带修改 approach
        target = PoseStamped()
        target.header.frame_id = self.base_frame
        target.pose.orientation = approach.pose.orientation  # 仅拷贝方向
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = z

        # 记录：构造完成后两者应不同（X 应该相差 d）
        try:
            self.get_logger().info(
                f'[PostBuild] approach=({approach.pose.position.x:.3f},{approach.pose.position.y:.3f},{approach.pose.position.z:.3f}), '
                f'target=({target.pose.position.x:.3f},{target.pose.position.y:.3f},{target.pose.position.z:.3f})'
            )
        except Exception:
            pass

        try:
            if self._moveit_ready:
                if self.use_two_stage and d > 1e-6:
                    # 两段式：先到接近点
                    self.group.set_pose_target(approach, self.eef_link)
                    plan1 = self.group.plan()
                    if not _plan_succeeded(plan1):
                        return 'Plan to approach failed'
                    exec_ok = self.group.execute(plan1[1] if isinstance(plan1, tuple) else plan1, wait=True)
                    if not bool(exec_ok):
                        return 'Execute approach failed'

                    # 再到目标（尝试笛卡尔）
                    waypoints = []
                    waypoints.append(self.group.get_current_pose(self.eef_link).pose)
                    w2 = PoseStamped(); w2.header.frame_id = self.base_frame; w2.pose = target.pose
                    waypoints.append(w2.pose)
                    (path, frac) = self.group.compute_cartesian_path(waypoints, eef_step=0.01, jump_threshold=0.0)
                    if frac < 0.99:
                        self.group.set_pose_target(target, self.eef_link)
                        plan2 = self.group.plan()
                        if not _plan_succeeded(plan2):
                            return 'Plan to target failed'
                        exec_ok = self.group.execute(plan2[1] if isinstance(plan2, tuple) else plan2, wait=True)
                        if not bool(exec_ok):
                            return 'Execute target failed'
                    else:
                        exec_ok = self.group.execute(path, wait=True)
                        if not bool(exec_ok):
                            return 'Execute cartesian failed'
                else:
                    # 【v2.2 修复】单段式：到接近点而非目标点，避免碰撞
                    # 原代码去到 target（目标点），导致夹爪碰到目标
                    # 修改为去到 approach（前方 15cm 处）
                    try:
                        self.get_logger().info(
                            f'[MoveItPy] set_pose_target -> X={approach.pose.position.x:.3f}, Y={approach.pose.position.y:.3f}, Z={approach.pose.position.z:.3f}'
                        )
                    except Exception:
                        pass
                    self.group.set_pose_target(approach, self.eef_link)  # 改为 approach
                    plan = self.group.plan()
                    if not _plan_succeeded(plan):
                        return 'Plan to approach failed'
                    exec_ok = self.group.execute(plan[1] if isinstance(plan, tuple) else plan, wait=True)
                    if not bool(exec_ok):
                        return 'Execute approach failed'
            else:
                # Fallback path：若允许则优先动作，否则直接走服务
                if self.use_move_action and self._action_ready and self.action_move.wait_for_server(timeout_sec=2.0):
                    # Helper using MoveGroup action with IK-generated joint constraints
                    def action_move_to(pose_stamped: PoseStamped) -> str:
                        # 关键日志：实际要执行的姿态（Action）
                        try:
                            self.get_logger().info(
                                f'[Action] Move to: X={pose_stamped.pose.position.x:.3f}, Y={pose_stamped.pose.position.y:.3f}, Z={pose_stamped.pose.position.z:.3f}'
                            )
                        except Exception:
                            pass
                        if not self.cli_ik.wait_for_service(timeout_sec=2.0):
                            return 'IK service unavailable'
                        ik_req = GetPositionIK.Request()
                        ik_req.ik_request.group_name = self.group_name
                        ik_req.ik_request.ik_link_name = self.eef_link
                        ik_req.ik_request.pose_stamped = pose_stamped
                        ik_req.ik_request.timeout = Duration(seconds=0.5).to_msg()
                        ik_res = self.cli_ik.call(ik_req)
                        if not ik_res.error_code.val == 1:
                            return f'IK failed (code {ik_res.error_code.val})'

                        constraints = Constraints()
                        for name, pos in zip(ik_res.solution.joint_state.name, ik_res.solution.joint_state.position):
                            jc = JointConstraint()
                            jc.joint_name = name
                            jc.position = float(pos)
                            jc.tolerance_above = 0.003
                            jc.tolerance_below = 0.003
                            jc.weight = 1.0
                            constraints.joint_constraints.append(jc)

                        goal = MoveGroup.Goal()
                        goal.request.group_name = self.group_name
                        goal.request.num_planning_attempts = 3
                        goal.request.allowed_planning_time = 3.0
                        goal.request.goal_constraints = [constraints]
                        goal.planning_options.plan_only = False
                        goal.planning_options.replan = False
                        goal.planning_options.look_around = False

                        # 【v1.7 关键修复】移除 spin_until_future_complete，改用轮询等待
                        # 原因：在daemon线程中调用spin会与主线程冲突导致节点崩溃
                        send_future = self.action_move.send_goal_async(goal)
                        
                        # 轮询等待 Future 完成（不调用 spin）
                        import time
                        timeout_time = time.time() + 5.0
                        while not send_future.done() and time.time() < timeout_time:
                            time.sleep(0.01)  # 10ms 轮询间隔，让主线程的spin处理回调
                        
                        if not send_future.done():
                            self.get_logger().warn('Action send goal timeout (5s)')
                            return 'Action send goal timeout (5s)'
                        
                        goal_handle = send_future.result()
                        if goal_handle is None or not goal_handle.accepted:
                            return 'Action goal rejected'
                        
                        res_future = goal_handle.get_result_async()
                        
                        # 轮询等待执行结果
                        timeout_time = time.time() + 60.0
                        while not res_future.done() and time.time() < timeout_time:
                            time.sleep(0.05)  # 50ms 轮询间隔
                        
                        if not res_future.done():
                            self.get_logger().warn('Action execute timeout (60s)')
                            return 'Action execute timeout (60s)'
                        
                        res = res_future.result()
                        try:
                            if res is None or res.result.error_code.val != 1:
                                return f'Action failed (code {None if res is None else res.result.error_code.val})'
                        except Exception:
                            return 'Action result missing'
                        return 'OK'

                    if self.use_two_stage and d > 1e-6:
                        r = action_move_to(approach)
                        if r != 'OK':
                            return f'Approach(action): {r}'
                        r = action_move_to(target)
                        if r != 'OK':
                            return f'Target(action): {r}'
                    else:
                        # 【v2.2 修复】单段式：到接近点而非目标点
                        r = action_move_to(approach)  # 改为 approach
                        if r != 'OK':
                            return f'Approach(action): {r}'
                else:
                    # Service-based path: IK -> plan -> execute
                    if not (self.cli_ik.wait_for_service(timeout_sec=2.0) and self.cli_plan.wait_for_service(timeout_sec=2.0) and self.cli_exec.wait_for_service(timeout_sec=2.0)):
                        return 'MoveIt services unavailable'

                    def plan_exec_pose(pose_stamped: PoseStamped) -> str:
                        try:
                            self.get_logger().info(
                                f'[Service] plan_exec_pose -> X={pose_stamped.pose.position.x:.3f}, Y={pose_stamped.pose.position.y:.3f}, Z={pose_stamped.pose.position.z:.3f}'
                            )
                        except Exception:
                            pass
                        ik_req = GetPositionIK.Request()
                        ik_req.ik_request.group_name = self.group_name
                        ik_req.ik_request.ik_link_name = self.eef_link
                        ik_req.ik_request.pose_stamped = pose_stamped
                        ik_req.ik_request.timeout = Duration(seconds=0.5).to_msg()
                        ik_res = self.cli_ik.call(ik_req)
                        if not ik_res.error_code.val == 1:
                            return f'IK failed (code {ik_res.error_code.val})'

                        constraints = Constraints()
                        for name, pos in zip(ik_res.solution.joint_state.name, ik_res.solution.joint_state.position):
                            jc = JointConstraint()
                            jc.joint_name = name
                            jc.position = float(pos)
                            jc.tolerance_above = 0.002
                            jc.tolerance_below = 0.002
                            jc.weight = 1.0
                            constraints.joint_constraints.append(jc)

                        mp_req = GetMotionPlan.Request()
                        mp_req.motion_plan_request.group_name = self.group_name
                        mp_req.motion_plan_request.allowed_planning_time = 3.0
                        mp_req.motion_plan_request.num_planning_attempts = 3
                        mp_req.motion_plan_request.goal_constraints = [constraints]

                        mp_res = self.cli_plan.call(mp_req)
                        try:
                            traj = mp_res.motion_plan_response.trajectory
                            if len(traj.joint_trajectory.points) == 0:
                                return 'Plan empty'
                        except Exception:
                            return 'Plan missing'

                        ex_req = ExecuteKnownTrajectory.Request()
                        ex_req.trajectory = traj
                        ex_req.wait_for_execution = True
                        ex_res = self.cli_exec.call(ex_req)
                        if not ex_res.error_code.val == 1:
                            return f'Execute failed (code {ex_res.error_code.val})'
                        return 'OK'

                    if self.use_two_stage and d > 1e-6:
                        r = plan_exec_pose(approach)
                        if r != 'OK':
                            return f'Approach: {r}'
                        r = plan_exec_pose(target)
                        if r != 'OK':
                            return f'Target: {r}'
                    else:
                        # 【v2.2 修复】单段式：到接近点而非目标点
                        r = plan_exec_pose(approach)  # 改为 approach
                        if r != 'OK':
                            return f'Approach: {r}'
        except Exception as e:
            return f'MoveIt exception: {e}'

        return 'OK'


    def _publish_status(self, text: str):
        """Publish status update for web interface (if in headless mode)"""
        if self.headless and hasattr(self, 'pub_status'):
            try:
                self.pub_status.publish(String(data=text))
            except Exception:
                pass

    def _on_web_request(self, msg: String):
        """Handle parameter updates from web interface"""
        try:
            data = json.loads(msg.data) if msg.data else {}
            # Update parameters based on web request
            if 'approach' in data:
                self.approach_offset = float(data['approach'])
            if 'speed' in data:
                self.speed_scale = max(0.05, min(1.0, float(data['speed'])))
                if self._moveit_ready:
                    try:
                        self.group.set_max_velocity_scaling_factor(self.speed_scale)
                        self.group.set_max_acceleration_scaling_factor(min(1.0, self.speed_scale * 1.5))
                    except Exception:
                        pass
            if 'two_stage' in data:
                self.use_two_stage = bool(data['two_stage'])
            self.get_logger().info(f'Updated parameters from web: approach={self.approach_offset}, speed={self.speed_scale}, two_stage={self.use_two_stage}')
        except Exception as e:
            self.get_logger().warn(f'Failed to parse web request: {e}')

    def _srv_move_callback(self, request, response):
        """Service callback for /newarm/auto_target_move"""
        self._publish_status('Started')
        import threading
        def worker():
            msg = self.get_latest_target()
            if msg is None:
                result = 'No target'
            else:
                result = self.plan_and_execute_to_point(msg)
            self._publish_status('OK' if result == 'OK' else f'Failed: {result}')
        threading.Thread(target=worker, daemon=True).start()
        response.success = True
        response.message = 'Started'
        return response

    def _srv_home_callback(self, request, response):
        """Service callback for /newarm/home"""
        self._publish_status('HomeStarted')
        import threading
        def worker():
            result = self.home_to_zero()
            self._publish_status('HomeOK' if result == 'OK' else f'HomeFailed: {result}')
        threading.Thread(target=worker, daemon=True).start()
        response.success = True
        response.message = 'Started'
        return response

    def home_to_zero(self) -> str:
        try:
            # Preferred: MoveIt Python interface with named target 'Home' (from SRDF)
            if self._moveit_ready:
                used_named = False
                try:
                    self.group.set_named_target('Home')
                    plan = self.group.plan()
                    if _plan_succeeded(plan):
                        exec_ok = self.group.execute(plan[1] if isinstance(plan, tuple) else plan, wait=True)
                        self.group.stop(); self.group.clear_pose_targets()
                        if bool(exec_ok):
                            return 'OK'
                    used_named = True
                except Exception:
                    # fall back to joint zeros if named target not available
                    pass

                # Fallback inside Python API: set all active joints to zero
                try:
                    joint_names = []
                    try:
                        joint_names = list(self.group.get_active_joints())
                    except Exception:
                        joint_names = []
                    if not joint_names:
                        joint_names = ['_joint_1', '_joint_2', '_joint_3', '_joint_4', '_joint_5', '_joint_6']
                    target = {name: 0.0 for name in joint_names}
                    self.group.set_joint_value_target(target)
                    plan2 = self.group.plan()
                    if not _plan_succeeded(plan2):
                        return 'Plan(home) failed' if used_named else 'Plan to joint zeros failed'
                    exec_ok = self.group.execute(plan2[1] if isinstance(plan2, tuple) else plan2, wait=True)
                    self.group.stop(); self.group.clear_pose_targets()
                    return 'OK' if bool(exec_ok) else 'Execute(home) failed'
                except Exception as e:
                    return f'MoveIt home exception: {e}'

            # Service / Action fallbacks
            from moveit_msgs.msg import Constraints, JointConstraint
            joints = ['_joint_1', '_joint_2', '_joint_3', '_joint_4', '_joint_5', '_joint_6']
            constr = Constraints()
            for name in joints:
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = 0.0
                jc.tolerance_above = 0.01
                jc.tolerance_below = 0.01
                jc.weight = 1.0
                constr.joint_constraints.append(jc)

            # Prefer action if allowed and available
            if self.use_move_action and self._action_ready and self.action_move.wait_for_server(timeout_sec=2.0):
                from moveit_msgs.action import MoveGroup
                goal = MoveGroup.Goal()
                goal.request.group_name = self.group_name
                goal.request.num_planning_attempts = 3
                goal.request.allowed_planning_time = 3.0
                goal.request.goal_constraints = [constr]
                goal.planning_options.plan_only = False
                goal.planning_options.replan = False
                goal.planning_options.look_around = False
                # 【v1.7 关键修复】移除 spin_until_future_complete，改用轮询等待
                send_future = self.action_move.send_goal_async(goal)
                
                import time
                timeout_time = time.time() + 5.0
                while not send_future.done() and time.time() < timeout_time:
                    time.sleep(0.01)
                
                if not send_future.done():
                    self.get_logger().warn('Home action send timeout (5s)')
                    return 'Home action send timeout (5s)'
                
                gh = send_future.result()
                if gh is None or not gh.accepted:
                    return 'Home action rejected'
                
                res_future = gh.get_result_async()
                
                timeout_time = time.time() + 60.0
                while not res_future.done() and time.time() < timeout_time:
                    time.sleep(0.05)
                
                if not res_future.done():
                    self.get_logger().warn('Home action execute timeout (60s)')
                    return 'Home action execute timeout (60s)'
                
                res = res_future.result()
                try:
                    if res is None or res.result.error_code.val != 1:
                        return f'Home action failed (code {None if res is None else res.result.error_code.val})'
                except Exception:
                    return 'Home action result missing'
                return 'OK'

            # Otherwise use planning/execution services
            if self._srv_ready:
                from moveit_msgs.srv import GetMotionPlan, ExecuteKnownTrajectory
                mp_req = GetMotionPlan.Request()
                mp_req.motion_plan_request.group_name = self.group_name
                mp_req.motion_plan_request.allowed_planning_time = 3.0
                mp_req.motion_plan_request.num_planning_attempts = 3
                mp_req.motion_plan_request.goal_constraints = [constr]
                if not hasattr(self, 'cli_plan'):
                    self.cli_plan = self.create_client(GetMotionPlan, '/plan_kinematic_path')
                if not hasattr(self, 'cli_exec'):
                    self.cli_exec = self.create_client(ExecuteKnownTrajectory, '/execute_trajectory')
                if not (self.cli_plan.wait_for_service(timeout_sec=2.0) and self.cli_exec.wait_for_service(timeout_sec=2.0)):
                    return 'MoveIt services unavailable'
                mp_res = self.cli_plan.call(mp_req)
                try:
                    traj = mp_res.motion_plan_response.trajectory
                    if len(traj.joint_trajectory.points) == 0:
                        return 'Home plan empty'
                except Exception:
                    return 'Home plan missing'
                ex_req = ExecuteKnownTrajectory.Request()
                ex_req.trajectory = traj
                ex_req.wait_for_execution = True
                ex_res = self.cli_exec.call(ex_req)
                if not ex_res.error_code.val == 1:
                    return f'Home execute failed (code {ex_res.error_code.val})'
                return 'OK'

            return 'MoveIt not ready'
        except Exception as e:
            return f'Home exception: {e}'

def _rpy_to_quat(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return (qx, qy, qz, qw)


def _plan_succeeded(plan_result):
    # MoveIt2 Python may return tuple(success_flag, plan, planning_time, error_code)
    # or a RobotTrajectory directly. Consider success if tuple[0] is True or plan has joint_trajectory points.
    try:
        if isinstance(plan_result, tuple):
            ok_flag = bool(plan_result[0])
            if ok_flag:
                traj = plan_result[1]
                return hasattr(traj, 'joint_trajectory') and len(traj.joint_trajectory.points) > 0
            return False
        # else: RobotTrajectory
        return hasattr(plan_result, 'joint_trajectory') and len(plan_result.joint_trajectory.points) > 0
    except Exception:
        return False


class AutoReachGUI:
    def __init__(self, node: AutoReachNode):
        self.node = node
        self.root = tk.Tk()
        self.root.title('NewArm Auto Target GUI')

        # Target display
        frm_top = ttk.Frame(self.root)
        frm_top.pack(fill='x', padx=8, pady=6)
        ttk.Label(frm_top, text='Target topic:').pack(side='left')
        ttk.Label(frm_top, text=node.target_topic).pack(side='left', padx=6)
        ttk.Label(frm_top, text='Base frame:').pack(side='left', padx=16)
        ttk.Label(frm_top, text=node.base_frame).pack(side='left')

        frm_xyz = ttk.Frame(self.root)
        frm_xyz.pack(fill='x', padx=8, pady=6)
        self.var_x = tk.StringVar(value='—')
        self.var_y = tk.StringVar(value='—')
        self.var_z = tk.StringVar(value='—')
        ttk.Label(frm_xyz, text='X:').pack(side='left')
        ttk.Label(frm_xyz, textvariable=self.var_x, width=12).pack(side='left')
        ttk.Label(frm_xyz, text='Y:').pack(side='left')
        ttk.Label(frm_xyz, textvariable=self.var_y, width=12).pack(side='left')
        ttk.Label(frm_xyz, text='Z:').pack(side='left')
        ttk.Label(frm_xyz, textvariable=self.var_z, width=12).pack(side='left')

        # Controls
        frm_ctrl = ttk.Frame(self.root)
        frm_ctrl.pack(fill='x', padx=8, pady=6)
        self.btn_start = ttk.Button(frm_ctrl, text='开始', command=self._on_start)
        self.btn_start.pack(side='left')
        self.btn_home = ttk.Button(frm_ctrl, text='回零', command=self._on_home)
        self.btn_home.pack(side='left', padx=8)
        ttk.Label(frm_ctrl, text='Approach (m):').pack(side='left', padx=12)
        self.approach_var = tk.DoubleVar(value=float(self.node.approach_offset))
        ttk.Spinbox(frm_ctrl, from_=0.0, to=0.30, increment=0.01, textvariable=self.approach_var, width=6).pack(side='left')
        ttk.Label(frm_ctrl, text='Speed:').pack(side='left', padx=12)
        self.speed_var = tk.DoubleVar(value=float(self.node.speed_scale))
        ttk.Spinbox(frm_ctrl, from_=0.05, to=1.0, increment=0.05, textvariable=self.speed_var, width=6).pack(side='left')

        # Status
        self.var_status = tk.StringVar(value='等待目标...')
        ttk.Label(self.root, textvariable=self.var_status).pack(fill='x', padx=8, pady=8)

        # Periodic GUI update from node queue
        self.root.after(100, self._poll_node_queue)

    def _poll_node_queue(self):
        try:
            while True:
                kind, payload = self.node.gui_queue.get_nowait()
                if kind == 'target':
                    self.var_x.set(f'{payload.point.x:.3f} @ {payload.header.frame_id}')
                    self.var_y.set(f'{payload.point.y:.3f}')
                    self.var_z.set(f'{payload.point.z:.3f}')
        except queue.Empty:
            pass
        self.root.after(100, self._poll_node_queue)

    def _on_start(self):
        msg = self.node.get_latest_target()
        if msg is None:
            self.var_status.set('无目标：未收到目标点')
            return
        # Apply current GUI params
        self.node.approach_offset = float(self.approach_var.get())
        spd = max(0.05, min(1.0, float(self.speed_var.get())))
        if self.node._moveit_ready:
            try:
                self.node.group.set_max_velocity_scaling_factor(spd)
                self.node.group.set_max_acceleration_scaling_factor(min(1.0, spd * 1.5))
            except Exception:
                pass

        self.btn_start.configure(state=tk.DISABLED)
        self.var_status.set('规划中...')

        def worker():
            result = self.node.plan_and_execute_to_point(msg)
            def done():
                self.btn_start.configure(state=tk.NORMAL)
                if result == 'OK':
                    self.var_status.set('完成')
                else:
                    self.var_status.set(f'失败: {result}')
            self.root.after(0, done)

        threading.Thread(target=worker, daemon=True).start()

    def _on_home(self):
        self.btn_home.configure(state=tk.DISABLED)
        self.var_status.set('回零中...')

        def worker():
            result = self.node.home_to_zero()
            def done():
                self.btn_home.configure(state=tk.NORMAL)
                if result == 'OK':
                    self.var_status.set('回零完成')
                else:
                    self.var_status.set(f'回零失败: {result}')
            self.root.after(0, done)

        threading.Thread(target=worker, daemon=True).start()

    def run(self):
        self.root.protocol('WM_DELETE_WINDOW', self.root.quit)
        self.root.mainloop()


def main():
    rclpy.init()
    node = AutoReachNode()
    
    # Check if running in headless mode (no GUI)
    if node.headless:
        # Headless mode: just spin the node (provides service interfaces for web)
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    else:
        # GUI mode: spin ROS in background thread and run tkinter GUI
        t = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        t.start()
        try:
            gui = AutoReachGUI(node)
            gui.run()
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()







