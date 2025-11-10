import math
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped
import tf2_ros
import tf2_geometry_msgs  # 必须导入以注册 PoseStamped 的 TF2 转换
from moveit_msgs.srv import GetMotionPlan, ExecuteKnownTrajectory
from moveit_msgs.msg import MotionPlanRequest, Constraints, PositionConstraint, OrientationConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive

try:
    from moveit_commander import MoveGroupCommander, RobotCommander, roscpp_initialize
    MOVEIT_AVAILABLE = True
except Exception:
    MOVEIT_AVAILABLE = False


class GoToTarget(Node):
    def __init__(self):
        super().__init__('go_to_target')
        # 可配置参数
        self.declare_parameter('group_name', 'manipulator')
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('end_effector_link', '')  # 为空则使用默认
        self.declare_parameter('constraint_link', '')  # 服务模式下用于 PositionConstraint 的 link
        self.declare_parameter('max_velocity_scaling', 0.3)
        self.declare_parameter('max_acceleration_scaling', 0.3)
        self.declare_parameter('position_tolerance', 0.005)
        self.declare_parameter('orientation_tolerance', 0.05)
        self.declare_parameter('planning_time', 5.0)
        self.declare_parameter('plan_only', False)
        self.declare_parameter('use_two_stage', True)
        self.declare_parameter('approach_distance', 0.10)
        self.declare_parameter('use_fixed_orientation', False)
        self.declare_parameter('fixed_orientation_rpy', [0.0, 3.1416, 0.0])  # roll, pitch, yaw

        self.group_name = self.get_parameter('group_name').get_parameter_value().string_value
        self.target_frame = self.get_parameter('target_frame').get_parameter_value().string_value
        self.end_effector_link = self.get_parameter('end_effector_link').get_parameter_value().string_value
        self.constraint_link = self.get_parameter('constraint_link').get_parameter_value().string_value
        self.max_vel = float(self.get_parameter('max_velocity_scaling').value)
        self.max_acc = float(self.get_parameter('max_acceleration_scaling').value)
        self.pos_tol = float(self.get_parameter('position_tolerance').value)
        self.ori_tol = float(self.get_parameter('orientation_tolerance').value)
        self.planning_time = float(self.get_parameter('planning_time').value)
        self.plan_only = bool(self.get_parameter('plan_only').value)
        self.use_two_stage = bool(self.get_parameter('use_two_stage').value)
        self.approach_dist = float(self.get_parameter('approach_distance').value)
        self.use_fixed_ori = bool(self.get_parameter('use_fixed_orientation').value)
        try:
            self.fixed_rpy = list(self.get_parameter('fixed_orientation_rpy').value)
        except Exception:
            self.fixed_rpy = [0.0, 3.1416, 0.0]
        # TF buffer 用于将输入姿态变换到规划坐标系
        self.tfbuf = tf2_ros.Buffer()
        self.tflistener = tf2_ros.TransformListener(self.tfbuf, self)

        if MOVEIT_AVAILABLE:
            roscpp_initialize([])
            self.robot = RobotCommander()
            self.group = MoveGroupCommander(self.group_name)
            try:
                self.group.set_pose_reference_frame(self.target_frame)
            except Exception:
                pass
            if self.end_effector_link:
                try:
                    self.group.set_end_effector_link(self.end_effector_link)
                except Exception:
                    self.get_logger().warn(f'Failed to set end_effector_link={self.end_effector_link}, using default')
            self.group.set_max_velocity_scaling_factor(self.max_vel)
            self.group.set_max_acceleration_scaling_factor(self.max_acc)
            try:
                self.group.set_goal_position_tolerance(self.pos_tol)
                self.group.set_goal_orientation_tolerance(self.ori_tol)
            except Exception:
                pass
            try:
                self.group.set_planning_time(self.planning_time)
            except Exception:
                pass
        else:
            self.get_logger().warn('moveit_commander not available; will just log poses')
            self.group = None
        self.create_subscription(PoseStamped, '/vision/target_pose_base', self.cb_pose, 10)

    def cb_pose(self, msg: PoseStamped):
        self.get_logger().info(f'Received target: {msg.pose.position.x:.3f},{msg.pose.position.y:.3f},{msg.pose.position.z:.3f}')
        if self.group is None:
            self.cb_pose_service_mode(msg)
            return
        # 1) 将目标姿态变换到规划坐标系
        try:
            pose_in = PoseStamped()
            pose_in.header = msg.header
            pose_in.pose = msg.pose
            pose_in_base = self.tfbuf.transform(pose_in, self.target_frame, timeout=Duration(seconds=0.2))
        except Exception as e:
            self.get_logger().warn(f'TF to {self.target_frame} failed: {e}')
            return

        # 2) 可选固定末端姿态（例如 Z 轴向下抓取）
        if self.use_fixed_ori:
            qx, qy, qz, qw = self._quat_from_rpy(self.fixed_rpy)
            pose_in_base.pose.orientation.x = float(qx)
            pose_in_base.pose.orientation.y = float(qy)
            pose_in_base.pose.orientation.z = float(qz)
            pose_in_base.pose.orientation.w = float(qw)

        # 3) 两段式接近：先到目标上方（+Z 方向抬高）
        if self.use_two_stage and self.approach_dist > 1e-6:
            approach = PoseStamped()
            approach.header.frame_id = pose_in_base.header.frame_id
            approach.pose = pose_in_base.pose
            approach.pose.position.z += float(self.approach_dist)
            self.group.set_start_state_to_current_state()
            self.group.set_pose_target(approach)
            plan1 = self.group.plan()
            ok1 = bool(plan1 and getattr(plan1, 'joint_trajectory', None) and plan1.joint_trajectory.points)
            self.get_logger().info(f'Approach plan ok={ok1}, plan_only={self.plan_only}')
            if ok1 and (not self.plan_only):
                exec_ok1 = self.group.execute(plan1, wait=True)
                self.get_logger().info(f'Approach execute ok={exec_ok1}')
                ok1 = ok1 and bool(exec_ok1)
            self.group.stop(); self.group.clear_pose_targets()
            if not ok1:
                self.get_logger().warn('Approach plan/execute failed')
                return

        # 4) 最终落点
        self.group.set_start_state_to_current_state()
        self.group.set_pose_target(pose_in_base)
        plan2 = self.group.plan()
        ok2 = bool(plan2 and getattr(plan2, 'joint_trajectory', None) and plan2.joint_trajectory.points)
        self.get_logger().info(f'Final plan ok={ok2}, plan_only={self.plan_only}')
        if ok2 and (not self.plan_only):
            exec_ok2 = self.group.execute(plan2, wait=True)
            self.get_logger().info(f'Final execute ok={exec_ok2}')
            ok2 = ok2 and bool(exec_ok2)
        self.group.stop(); self.group.clear_pose_targets()
        if not ok2:
            self.get_logger().warn('Final plan/execute failed')

    def cb_pose_service_mode(self, msg: PoseStamped):
        # 1) 目标坐标系变换到 target_frame
        try:
            if not msg.header.frame_id or msg.header.frame_id == self.target_frame:
                pose_in_base = PoseStamped()
                pose_in_base.header.frame_id = self.target_frame
                pose_in_base.header.stamp = msg.header.stamp
                pose_in_base.pose = msg.pose
            else:
                pose_in = PoseStamped()
                pose_in.header = msg.header
                pose_in.pose = msg.pose
                pose_in_base = self.tfbuf.transform(pose_in, self.target_frame, timeout=Duration(seconds=0.5))
        except Exception as e:
            self.get_logger().warn(f'[svc] TF to {self.target_frame} failed: {e}')
            return

        # 2) 构造位置约束（以小球包络目标点）
        bv = BoundingVolume()
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [max(0.01, self.pos_tol)]  # 半径
        bv.primitives = [sphere]
        bv.primitive_poses = [pose_in_base.pose]

        pos_c = PositionConstraint()
        pos_c.header = pose_in_base.header
        # 选择用于约束的末端链接
        link = self.constraint_link or self.end_effector_link or 'tool0'
        pos_c.link_name = link
        pos_c.constraint_region = bv
        pos_c.weight = 1.0

        constr = Constraints()
        constr.position_constraints = [pos_c]
        if self.use_fixed_ori:
            oc = OrientationConstraint()
            oc.header = pose_in_base.header
            oc.link_name = link
            oc.orientation = pose_in_base.pose.orientation
            oc.absolute_x_axis_tolerance = max(0.05, self.ori_tol)
            oc.absolute_y_axis_tolerance = max(0.05, self.ori_tol)
            oc.absolute_z_axis_tolerance = max(0.05, self.ori_tol)
            oc.weight = 1.0
            constr.orientation_constraints = [oc]

        mpr = MotionPlanRequest()
        mpr.group_name = self.group_name
        mpr.allowed_planning_time = float(self.planning_time)
        mpr.goal_constraints = [constr]
        mpr.start_state.is_diff = True

        if not hasattr(self, 'plan_client'):
            self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        if not hasattr(self, 'exec_client'):
            self.exec_client = self.create_client(ExecuteKnownTrajectory, '/execute_kinematic_path')
        if not self.plan_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('[svc] /plan_kinematic_path not available')
            return

        req = GetMotionPlan.Request()
        req.motion_plan_request = mpr
        future = self.plan_client.call_async(req)
        done = rclpy.spin_until_future_complete(self, future, timeout_sec=self.planning_time + 5.0)
        if not done or future.result() is None:
            self.get_logger().warn('[svc] plan timeout or no result')
            return
        resp = future.result()
        mprsp = getattr(resp, 'motion_plan_response', None)
        if mprsp is None or not mprsp.trajectory.joint_trajectory.points:
            self.get_logger().warn('[svc] empty plan')
            return
        self.get_logger().info(f"[svc] plan ok, points={len(mprsp.trajectory.joint_trajectory.points)}, plan_only={self.plan_only}")
        if self.plan_only:
            return
        if not self.exec_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('[svc] /execute_kinematic_path not available')
            return
        exec_req = ExecuteKnownTrajectory.Request()
        exec_req.trajectory = mprsp.trajectory
        exec_req.wait_for_execution = True
        future2 = self.exec_client.call_async(exec_req)
        done2 = rclpy.spin_until_future_complete(self, future2, timeout_sec=max(10.0, self.planning_time + 10.0))
        if not done2 or future2.result() is None:
            self.get_logger().warn('[svc] execute timeout or no result')
            return
        self.get_logger().info('[svc] execute done')

    @staticmethod
    def _quat_from_rpy(rpy):
        try:
            roll, pitch, yaw = float(rpy[0]), float(rpy[1]), float(rpy[2])
        except Exception:
            roll = pitch = 0.0; yaw = math.pi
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
        return qx, qy, qz, qw


def main():
    rclpy.init()
    node = GoToTarget()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()



