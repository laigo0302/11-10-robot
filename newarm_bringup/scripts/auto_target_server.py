#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, PointStamped
from std_msgs.msg import String as StringMsg
from std_srvs.srv import Trigger
from std_msgs.msg import String as StringMsg

import tf2_ros
from tf2_ros import TransformException
from tf2_geometry_msgs import do_transform_point

from moveit_msgs.srv import GetPositionIK, GetMotionPlan, ExecuteKnownTrajectory
from moveit_msgs.msg import Constraints, JointConstraint
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup


class AutoTargetServer(Node):
    def __init__(self):
        super().__init__('auto_target_server')
        # Parameters
        self.declare_parameter('target_pose_topic', '/vision/target_pose_base')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('eef_link', '_tool_link')
        self.declare_parameter('group_name', 'manipulator')
        self.declare_parameter('approach_offset_m', 0.08)
        self.declare_parameter('speed_scale', 0.2)
        self.declare_parameter('accel_scale', 0.2)
        self.declare_parameter('use_two_stage', False)
        self.declare_parameter('use_move_action', True)

        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.eef_link = self.get_parameter('eef_link').get_parameter_value().string_value
        self.group_name = self.get_parameter('group_name').get_parameter_value().string_value
        self.approach_offset = float(self.get_parameter('approach_offset_m').get_parameter_value().double_value)
        self.speed_scale = float(self.get_parameter('speed_scale').get_parameter_value().double_value)
        self.accel_scale = float(self.get_parameter('accel_scale').get_parameter_value().double_value)
        self.use_two_stage = bool(self.get_parameter('use_two_stage').value)
        self.use_move_action = bool(self.get_parameter('use_move_action').value)

        # TF
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Subscriptions
        self._latest_target = None
        tgt_topic = self.get_parameter('target_pose_topic').get_parameter_value().string_value
        self.create_subscription(PoseStamped, tgt_topic, self._on_target_pose, 10)

        # Command channel from Web (JSON string)
        self.create_subscription(StringMsg, '/newarm/auto_target_request', self._on_request, 10)

        # Services for home / move (web可选直接调用服务触发)
        self.srv_move = self.create_service(Trigger, '/newarm/auto_target_move', self._srv_move)
        self.srv_home = self.create_service(Trigger, '/newarm/home', self._srv_home)
        self.pub_status = self.create_publisher(StringMsg, '/newarm/auto_target_status', 10)

        # MoveIt services
        self.cli_ik = self.create_client(GetPositionIK, '/compute_ik')
        self.cli_plan = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.cli_exec = self.create_client(ExecuteKnownTrajectory, '/execute_trajectory')

        # MoveGroup action（与 auto_target_gui 一致）
        self.action_move = ActionClient(self, MoveGroup, '/move_action')

        self.get_logger().info('auto_target_server ready')

    def _on_target_pose(self, msg: PoseStamped):
        self._latest_target = msg

    def _on_request(self, msg: StringMsg):
        try:
            data = json.loads(msg.data) if msg.data else {}
            approach = float(data.get('approach', self.approach_offset))
            speed = float(data.get('speed', self.speed_scale))
            two_stage = bool(data.get('two_stage', self.use_two_stage))
        except Exception:
            approach = self.approach_offset
            speed = self.speed_scale
            two_stage = self.use_two_stage
        self.approach_offset = approach
        self.speed_scale = max(0.05, min(1.0, speed))
        self.use_two_stage = two_stage
        res = self._move_to_latest()
        if res != 'OK':
            self.get_logger().warn(f'auto_target_request failed: {res}')

    def _srv_move(self, req, resp):
        # 异步执行，避免服务回调内阻塞导致动作/服务无法推进
        self._publish_status('Started')
        import threading
        def worker():
            r = self._move_to_latest()
            self._publish_status('OK' if r == 'OK' else f'Failed: {r}')
        threading.Thread(target=worker, daemon=True).start()
        resp.success = True
        resp.message = 'Started'
        return resp

    def _srv_home(self, req, resp):
        self._publish_status('HomeStarted')
        import threading
        def worker():
            r = self._home_to_zero()
            self._publish_status('HomeOK' if r == 'OK' else f'HomeFailed: {r}')
        threading.Thread(target=worker, daemon=True).start()
        resp.success = True
        resp.message = 'Started'
        return resp

    def _move_to_latest(self) -> str:
        if self._latest_target is None:
            return 'No target'
        return self._plan_and_execute_to_pose(self._latest_target)

    def _plan_and_execute_to_pose(self, target_pose: PoseStamped) -> str:
        # Ensure services
        # 若允许动作并可用，优先使用 MoveGroup action（与 auto_target_gui 参数一致）
        if self.use_move_action and self.action_move.wait_for_server(timeout_sec=2.0):
            return self._move_with_action(target_pose)

        if not (self.cli_ik.wait_for_service(timeout_sec=2.0) and self.cli_plan.wait_for_service(timeout_sec=2.0) and self.cli_exec.wait_for_service(timeout_sec=2.0)):
            return 'MoveIt services unavailable'

        # Build approach pose
        x = float(target_pose.pose.position.x)
        y = float(target_pose.pose.position.y)
        z = float(target_pose.pose.position.z)
        d = max(0.0, float(self.approach_offset))
        r = math.hypot(x, y)
        ux, uy = (x / r, y / r) if r > 1e-4 else (1.0, 0.0)
        px = x - d * ux
        py = y - d * uy
        approach = PoseStamped()
        approach.header.frame_id = self.base_frame
        # Use current EEF orientation (align with desktop GUI behavior)
        try:
            tf_eef = self.tf_buffer.lookup_transform(self.base_frame, self.eef_link, rclpy.time.Time(), Duration(seconds=0.2))
            approach.pose.orientation = tf_eef.transform.rotation
        except Exception:
            approach.pose.orientation.w = 1.0
            approach.pose.orientation.x = 0.0
            approach.pose.orientation.y = 0.0
            approach.pose.orientation.z = 0.0
        approach.pose.position.x = px
        approach.pose.position.y = py
        approach.pose.position.z = z

        def plan_exec_pose(pose_stamped: PoseStamped) -> str:
            ik_req = GetPositionIK.Request()
            ik_req.ik_request.group_name = self.group_name
            ik_req.ik_request.ik_link_name = self.eef_link
            ik_req.ik_request.pose_stamped = pose_stamped
            ik_req.ik_request.timeout = Duration(seconds=0.5).to_msg()
            ik_res = self.cli_ik.call(ik_req)
            if not ik_res.error_code.val == 1:
                return f'IK failed ({ik_res.error_code.val})'

            constraints = Constraints()
            for name, pos in zip(ik_res.solution.joint_state.name, ik_res.solution.joint_state.position):
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = float(pos)
                jc.tolerance_above = 0.003
                jc.tolerance_below = 0.003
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
                return f'Execute failed ({ex_res.error_code.val})'
            return 'OK'

        # Build target pose with same orientation as approach/current EEF
        target_pose_adj = PoseStamped()
        target_pose_adj.header.frame_id = self.base_frame
        target_pose_adj.pose = approach.pose
        target_pose_adj.pose.position.x = x
        target_pose_adj.pose.position.y = y
        target_pose_adj.pose.position.z = z

        if self.use_two_stage and d > 1e-6:
            r1 = plan_exec_pose(approach)
            if r1 != 'OK':
                return f'Approach: {r1}'
            return plan_exec_pose(target_pose_adj)
        else:
            return plan_exec_pose(target_pose_adj)

    def _move_with_action(self, target_pose: PoseStamped) -> str:
        # Two-stage via action
        x = float(target_pose.pose.position.x)
        y = float(target_pose.pose.position.y)
        z = float(target_pose.pose.position.z)
        d = max(0.0, float(self.approach_offset))
        r = math.hypot(x, y)
        ux, uy = (x / r, y / r) if r > 1e-4 else (1.0, 0.0)
        px = x - d * ux
        py = y - d * uy
        approach = PoseStamped(); approach.header.frame_id = self.base_frame
        # Use current EEF orientation for action path as well
        try:
            tf_eef = self.tf_buffer.lookup_transform(self.base_frame, self.eef_link, rclpy.time.Time(), Duration(seconds=0.2))
            approach.pose.orientation = tf_eef.transform.rotation
        except Exception:
            approach.pose.orientation.w = 1.0; approach.pose.orientation.x = 0.0; approach.pose.orientation.y = 0.0; approach.pose.orientation.z = 0.0
        approach.pose.position.x = px; approach.pose.position.y = py; approach.pose.position.z = z

        def send_goal_for_pose(pose_stamped: PoseStamped) -> str:
            if not self.cli_ik.wait_for_service(timeout_sec=2.0):
                return 'IK service unavailable'
            ik_req = GetPositionIK.Request()
            ik_req.ik_request.group_name = self.group_name
            ik_req.ik_request.ik_link_name = self.eef_link
            ik_req.ik_request.pose_stamped = pose_stamped
            ik_req.ik_request.timeout = Duration(seconds=0.5).to_msg()
            ik_res = self.cli_ik.call(ik_req)
            if ik_res.error_code.val != 1:
                return f'IK failed ({ik_res.error_code.val})'
            constraints = Constraints()
            for name, pos in zip(ik_res.solution.joint_state.name, ik_res.solution.joint_state.position):
                jc = JointConstraint(); jc.joint_name = name; jc.position = float(pos); jc.tolerance_above = 0.003; jc.tolerance_below = 0.003; jc.weight = 1.0
                constraints.joint_constraints.append(jc)
            goal = MoveGroup.Goal()
            goal.request.group_name = self.group_name
            goal.request.num_planning_attempts = 3
            goal.request.allowed_planning_time = 3.0
            goal.request.goal_constraints = [constraints]
            goal.planning_options.plan_only = False
            goal.planning_options.replan = False
            goal.planning_options.look_around = False
            send_future = self.action_move.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)
            gh = send_future.result()
            if gh is None or not gh.accepted:
                return 'Action goal rejected'
            res_future = gh.get_result_async()
            rclpy.spin_until_future_complete(self, res_future, timeout_sec=60.0)
            res = res_future.result()
            try:
                if res is None or res.result.error_code.val != 1:
                    return f'Action failed ({None if res is None else res.result.error_code.val})'
            except Exception:
                return 'Action result missing'
            return 'OK'

        # Build target pose with same orientation as approach/current EEF
        target_pose_adj = PoseStamped(); target_pose_adj.header.frame_id = self.base_frame; target_pose_adj.pose = approach.pose
        target_pose_adj.pose.position.x = x; target_pose_adj.pose.position.y = y; target_pose_adj.pose.position.z = z

        if self.use_two_stage and d > 1e-6:
            r1 = send_goal_for_pose(approach)
            if r1 != 'OK':
                return f'Approach(action): {r1}'
            return send_goal_for_pose(target_pose_adj)
        else:
            return send_goal_for_pose(target_pose_adj)

    def _publish_status(self, text: str) -> None:
        try:
            self.pub_status.publish(StringMsg(data=text))
        except Exception:
            pass

    def _home_to_zero(self) -> str:
        if not (self.cli_plan.wait_for_service(timeout_sec=2.0) and self.cli_exec.wait_for_service(timeout_sec=2.0)):
            return 'MoveIt services unavailable'
        joints = ['_joint_1', '_joint_2', '_joint_3', '_joint_4', '_joint_5', '_joint_6']
        constr = Constraints()
        zeros = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        for name, pos in zip(joints, zeros):
            jc = JointConstraint(); jc.joint_name = name; jc.position = pos
            jc.tolerance_above = 0.01; jc.tolerance_below = 0.01; jc.weight = 1.0
            constr.joint_constraints.append(jc)

        mp_req = GetMotionPlan.Request()
        mp_req.motion_plan_request.group_name = self.group_name
        mp_req.motion_plan_request.allowed_planning_time = 3.0
        mp_req.motion_plan_request.num_planning_attempts = 3
        mp_req.motion_plan_request.goal_constraints = [constr]
        mp_res = self.cli_plan.call(mp_req)
        try:
            traj = mp_res.motion_plan_response.trajectory
            if len(traj.joint_trajectory.points) == 0:
                return 'Home plan empty'
        except Exception:
            return 'Home plan missing'
        ex_req = ExecuteKnownTrajectory.Request(); ex_req.trajectory = traj; ex_req.wait_for_execution = True
        ex_res = self.cli_exec.call(ex_req)
        return 'OK' if ex_res.error_code.val == 1 else f'Home execute failed ({ex_res.error_code.val})'


def main():
    rclpy.init()
    node = AutoTargetServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()




