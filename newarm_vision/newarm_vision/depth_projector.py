import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
from cv_bridge import CvBridge
import numpy as np
import struct
import tf2_ros
import tf2_geometry_msgs
from rclpy.duration import Duration


class DepthProjector(Node):
    def __init__(self):
        super().__init__('depth_projector')
        self.declare_parameter('use_pointcloud', True)
        self.declare_parameter('cloud_topic', '/camera/depth_registered/points')
        self.declare_parameter('depth_topic', '/camera/depth/image_rect_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('camera_frame', 'camera_link_gemini')
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('min_score', 0.40)
        self.declare_parameter('stickiness_distance', 0.07)  # m
        self.declare_parameter('ema_alpha', 0.5)  # 0~1, 越大越跟随新值
        self.declare_parameter('cloud_window', 7)  # 点云邻域窗口，奇数
        # 目标类别过滤：单个或列表（二选一，列表优先）
        self.declare_parameter('target_class_id', -1)
        self.declare_parameter('target_class_ids', [])
        self.use_pc = bool(self.get_parameter('use_pointcloud').value)
        self.target_frame = self.get_parameter('target_frame').get_parameter_value().string_value
        self.camera_frame = self.get_parameter('camera_frame').get_parameter_value().string_value
        self.min_score = float(self.get_parameter('min_score').value)
        self.stickiness = float(self.get_parameter('stickiness_distance').value)
        self.ema_alpha = float(self.get_parameter('ema_alpha').value)
        self.cloud_window = int(self.get_parameter('cloud_window').value)
        # 解析类别过滤参数
        try:
            ids_list = list(self.get_parameter('target_class_ids').value)
        except Exception:
            ids_list = []
        single_id = int(self.get_parameter('target_class_id').value)
        if ids_list:
            # 统一为字符串，方便与检测的字符串 class_id 对比
            self.class_filter = set([str(int(x)) for x in ids_list])
        elif single_id >= 0:
            self.class_filter = {str(int(single_id))}
        else:
            self.class_filter = set()

        self.bridge = CvBridge()
        self.tfbuf = tf2_ros.Buffer()
        self.tflistener = tf2_ros.TransformListener(self.tfbuf, self)

        self.fx = self.fy = self.cx = self.cy = None
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value, self.cb_info, 10)
        if self.use_pc:
            self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value, self.cb_cloud, 5)
        else:
            self.create_subscription(Image, self.get_parameter('depth_topic').value, self.cb_depth, 5)
        self.create_subscription(Detection2DArray, '/vision/dets', self.cb_dets, 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/vision/target_pose_base', 10)
        self.pub_marker = self.create_publisher(Marker, '/vision/nearest_marker', 10)

        self.latest_cloud = None
        self.latest_depth = None
        self.latest_dets = None
        self.last_pose_base = None

    def cb_info(self, msg: CameraInfo):
        self.fx = msg.k[0]; self.fy = msg.k[4]
        self.cx = msg.k[2]; self.cy = msg.k[5]

    def cb_cloud(self, msg: PointCloud2):
        self.latest_cloud = msg

    def cb_depth(self, msg: Image):
        self.latest_depth = msg

    def cb_dets(self, msg: Detection2DArray):
        self.latest_dets = msg
        if (not self.use_pc) and (self.fx is None):
            return
        if self.use_pc and self.latest_cloud is None:
            return
        if not self.use_pc and self.latest_depth is None:
            return

        # 遍历所有检测，计算到 base_link 的距离，选择最近的一个
        best_det = None
        best_pose_base = None
        best_dist = float('inf')

        for det in msg.detections:
            if not det.results:
                continue
            # 过滤置信度
            score = float(det.results[0].hypothesis.score)
            if score < self.min_score:
                continue
            # 过滤类别
            if self.class_filter:
                cls_id = det.results[0].hypothesis.class_id
                if cls_id not in self.class_filter:
                    continue
            cx_pix = int(det.bbox.center.position.x)
            cy_pix = int(det.bbox.center.position.y)

            if self.use_pc:
                X, Y, Z = self.sample_from_cloud(self.latest_cloud, cx_pix, cy_pix, window=self.cloud_window)
            else:
                X, Y, Z = self.backproject_from_depth(self.latest_depth, cx_pix, cy_pix)
            if Z is None or Z <= 0:
                continue

            pose_cam = PoseStamped()
            pose_cam.header = msg.header
            pose_cam.header.frame_id = self.camera_frame
            # 使用最新 TF（避免时间外推问题）
            pose_cam.header.stamp = rclpy.time.Time().to_msg()
            pose_cam.pose.position.x = float(X)
            pose_cam.pose.position.y = float(Y)
            pose_cam.pose.position.z = float(Z)
            pose_cam.pose.orientation.w = 1.0

            try:
                # 直接用 tf2_ros 的便捷接口进行变换，超时 0.2s
                pose_base = self.tfbuf.transform(pose_cam, self.target_frame, timeout=Duration(seconds=0.2))
            except Exception as e:
                self.get_logger().warn(f'TF transform failed: {e}')
                continue

            px = pose_base.pose.position.x
            py = pose_base.pose.position.y
            pz = pose_base.pose.position.z
            dist = float(np.sqrt(px * px + py * py + pz * pz))

            # 优先“粘附”到上次目标（减少跳变）
            if self.last_pose_base is not None:
                lx = self.last_pose_base.pose.position.x
                ly = self.last_pose_base.pose.position.y
                lz = self.last_pose_base.pose.position.z
                d_last = float(np.sqrt((px - lx) ** 2 + (py - ly) ** 2 + (pz - lz) ** 2))
                if d_last <= self.stickiness:
                    # 与上次足够近，强优先选它
                    best_dist = -1.0
                    best_det = det
                    best_pose_base = pose_base
                    break
            if dist < best_dist:
                best_dist = dist
                best_det = det
                best_pose_base = pose_base

        if best_pose_base is None:
            return

        # EMA 平滑，减小抖动
        if self.last_pose_base is not None:
            lp = self.last_pose_base.pose.position
            np_x = self.ema_alpha * best_pose_base.pose.position.x + (1.0 - self.ema_alpha) * lp.x
            np_y = self.ema_alpha * best_pose_base.pose.position.y + (1.0 - self.ema_alpha) * lp.y
            np_z = self.ema_alpha * best_pose_base.pose.position.z + (1.0 - self.ema_alpha) * lp.z
            best_pose_base.pose.position.x = float(np_x)
            best_pose_base.pose.position.y = float(np_y)
            best_pose_base.pose.position.z = float(np_z)

        # 发布最近目标的位姿
        self.pub_pose.publish(best_pose_base)
        self.last_pose_base = best_pose_base

        # 发布 RViz Marker（球）标注最近目标
        marker = Marker()
        marker.header = best_pose_base.header
        marker.ns = 'vision'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose = best_pose_base.pose
        marker.scale.x = 0.04
        marker.scale.y = 0.04
        marker.scale.z = 0.04
        marker.color.r = 0.1
        marker.color.g = 1.0
        marker.color.b = 0.1
        marker.color.a = 0.9
        marker.lifetime = Duration(seconds=0.5).to_msg()
        self.pub_marker.publish(marker)

    def sample_from_cloud(self, cloud: PointCloud2, u, v, window=5):
        # 假设组织化点云（深度注册到彩色），按行列索引
        if cloud.height == 0 or cloud.width == 0:
            return 0.0, 0.0, None
        u = np.clip(u, 0, cloud.width - 1)
        v = np.clip(v, 0, cloud.height - 1)
        xs = []; ys = []; zs = []
        half = window // 2
        for j in range(v - half, v + half + 1):
            if j < 0 or j >= cloud.height:
                continue
            for i in range(u - half, u + half + 1):
                if i < 0 or i >= cloud.width:
                    continue
                idx = j * cloud.row_step + i * cloud.point_step
                # 取 x,y,z 三个 float32
                x = struct.unpack_from('f', cloud.data, idx + 0)[0]
                y = struct.unpack_from('f', cloud.data, idx + 4)[0]
                z = struct.unpack_from('f', cloud.data, idx + 8)[0]
                if np.isfinite(z) and z > 0:
                    xs.append(x); ys.append(y); zs.append(z)
        if not zs:
            return 0.0, 0.0, None
        k = int(len(zs) * 0.2)  # 取较小的若干，近似最近邻
        order = np.argsort(zs)
        sel = order[:max(1, k)]
        xs_sel = np.array(xs)[sel]
        ys_sel = np.array(ys)[sel]
        zs_sel = np.array(zs)[sel]
        # 使用中位数更稳健
        return float(np.median(xs_sel)), float(np.median(ys_sel)), float(np.median(zs_sel))

    def backproject_from_depth(self, depth_msg: Image, u, v, win=5):
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        u = np.clip(u, 0, depth.shape[1] - 1)
        v = np.clip(v, 0, depth.shape[0] - 1)
        half = win // 2
        roi = depth[max(0, v - half):v + half + 1, max(0, u - half):u + half + 1]
        roi = roi[np.isfinite(roi)]
        roi = roi[roi > 0]
        if roi.size == 0:
            return 0.0, 0.0, None
        Z = float(np.median(roi))
        X = (u - self.cx) * Z / self.fx
        Y = (v - self.cy) * Z / self.fy
        return X, Y, Z


def main():
    rclpy.init()
    node = DepthProjector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()



