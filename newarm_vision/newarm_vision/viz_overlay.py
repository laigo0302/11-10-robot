import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray
from cv_bridge import CvBridge
import cv2
import numpy as np


class VizOverlay(Node):
    def __init__(self):
        super().__init__('viz_overlay')
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('dets_topic', '/vision/dets')
        self.declare_parameter('show_window', True)
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('window_name', 'YOLO Overlay')
        self.declare_parameter('names', [])  # 可选：类别名列表
        # 稳定可视化参数
        self.declare_parameter('min_score', 0.25)
        self.declare_parameter('iou_match_thres', 0.4)
        self.declare_parameter('ema_alpha', 0.5)
        self.declare_parameter('appear_min_hits', 2)
        self.declare_parameter('disappear_tolerance', 6)

        self.image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        self.dets_topic = self.get_parameter('dets_topic').get_parameter_value().string_value
        self.show_window = bool(self.get_parameter('show_window').value)
        self.publish_debug = bool(self.get_parameter('publish_debug').value)
        self.window_name = self.get_parameter('window_name').get_parameter_value().string_value
        try:
            self.names = list(self.get_parameter('names').value)
        except Exception:
            self.names = []

        self.min_score = float(self.get_parameter('min_score').value)
        self.iou_th = float(self.get_parameter('iou_match_thres').value)
        self.ema_alpha = float(self.get_parameter('ema_alpha').value)
        self.appear_min_hits = int(self.get_parameter('appear_min_hits').value)
        self.disappear_tol = int(self.get_parameter('disappear_tolerance').value)

        self.bridge = CvBridge()
        self.last_dets = None
        self.next_track_id = 1
        self.tracks = []  # list of dict: {id, bbox[x1,y1,x2,y2], cls, score, hits, miss}

        self.create_subscription(Image, self.image_topic, self.cb_image, 10)
        self.create_subscription(Detection2DArray, self.dets_topic, self.cb_dets, 10)
        self.pub_debug = self.create_publisher(Image, '/vision/debug/image_marked', 10)

        if self.show_window:
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)

        self.get_logger().info(f'viz_overlay listening image={self.image_topic}, dets={self.dets_topic}')

    def cb_dets(self, msg: Detection2DArray):
        self.last_dets = msg

    def cb_image(self, msg: Image):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge convert failed: {e}')
            return

        if self.last_dets is not None:
            # 更新跟踪并绘制稳定后的框
            self.update_tracks_from_dets(self.last_dets, img.shape[1], img.shape[0])
            self.draw_tracks(img)

        if self.publish_debug:
            try:
                dbg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
                dbg.header = msg.header
                self.pub_debug.publish(dbg)
            except Exception as e:
                self.get_logger().warn(f'publish debug image failed: {e}')

        if self.show_window:
            try:
                cv2.imshow(self.window_name, img)
                cv2.waitKey(1)
            except Exception:
                pass

    def update_tracks_from_dets(self, det_array: Detection2DArray, img_w: int, img_h: int):
        # 将检测转为结构化列表
        dets = []
        if det_array is not None and det_array.detections:
            for det in det_array.detections:
                if det.bbox is None or not det.results:
                    continue
                score = float(det.results[0].hypothesis.score)
                if score < self.min_score:
                    continue
                cls_txt = det.results[0].hypothesis.class_id
                try:
                    cls_id = int(cls_txt)
                except Exception:
                    cls_id = 0
                cx = float(det.bbox.center.position.x)
                cy = float(det.bbox.center.position.y)
                bw = float(det.bbox.size_x)
                bh = float(det.bbox.size_y)
                x1 = max(0.0, cx - bw / 2.0)
                y1 = max(0.0, cy - bh / 2.0)
                x2 = min(float(img_w - 1), cx + bw / 2.0)
                y2 = min(float(img_h - 1), cy + bh / 2.0)
                if x2 <= x1 or y2 <= y1:
                    continue
                dets.append({'bbox': np.array([x1, y1, x2, y2], dtype=np.float32), 'cls': cls_id, 'score': score})

        # 标记旧 track 为未匹配
        for t in self.tracks:
            t['matched'] = False

        # 先按置信度从高到低匹配（同类优先 + IoU 阈值）
        dets.sort(key=lambda d: d['score'], reverse=True)
        for d in dets:
            best_iou = 0.0
            best_idx = -1
            for idx, t in enumerate(self.tracks):
                if t.get('matched', False):
                    continue
                if t['cls'] != d['cls']:
                    continue
                iou = self.iou_xyxy(t['bbox'], d['bbox'])
                if iou > best_iou:
                    best_iou = iou
                    best_idx = idx
            if best_iou >= self.iou_th and best_idx >= 0:
                # 更新已匹配 track（EMA 平滑位置与尺寸）
                t = self.tracks[best_idx]
                t['bbox'] = self.ema_alpha * d['bbox'] + (1.0 - self.ema_alpha) * t['bbox']
                t['score'] = float(self.ema_alpha * d['score'] + (1.0 - self.ema_alpha) * t['score'])
                t['hits'] += 1
                t['miss'] = 0
                t['matched'] = True
            else:
                # 新建 track
                self.tracks.append({
                    'id': self.next_track_id,
                    'bbox': d['bbox'].copy(),
                    'cls': d['cls'],
                    'score': d['score'],
                    'hits': 1,
                    'miss': 0,
                    'matched': True,
                })
                self.next_track_id += 1

        # 未匹配的旧 track 递增 miss，超阈值删除
        kept = []
        for t in self.tracks:
            if not t.get('matched', False):
                t['miss'] += 1
            # 仅保留 miss 不超过容忍的轨迹
            if t['miss'] <= self.disappear_tol:
                kept.append(t)
        self.tracks = kept

    def draw_tracks(self, img):
        if not self.tracks:
            return
        h, w = img.shape[:2]
        for t in self.tracks:
            # 仅显示稳定出现的轨迹
            if t['hits'] < self.appear_min_hits:
                continue
            x1, y1, x2, y2 = t['bbox']
            x1 = int(max(0, min(w - 1, x1)))
            y1 = int(max(0, min(h - 1, y1)))
            x2 = int(max(0, min(w - 1, x2)))
            y2 = int(max(0, min(h - 1, y2)))
            color = self.color_for_id(t['id'])
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            label = self.id_to_name(t['cls'])
            text = f"{label} {t['score']:.2f} (T{t['id']})"
            self.draw_label(img, text, x1, y1, color)

    @staticmethod
    def iou_xyxy(a: np.ndarray, b: np.ndarray) -> float:
        ax1, ay1, ax2, ay2 = a
        bx1, by1, bx2, by2 = b
        inter_x1 = max(ax1, bx1)
        inter_y1 = max(ay1, by1)
        inter_x2 = min(ax2, bx2)
        inter_y2 = min(ay2, by2)
        iw = max(0.0, inter_x2 - inter_x1)
        ih = max(0.0, inter_y2 - inter_y1)
        inter = iw * ih
        if inter <= 0:
            return 0.0
        area_a = max(0.0, (ax2 - ax1)) * max(0.0, (ay2 - ay1))
        area_b = max(0.0, (bx2 - bx1)) * max(0.0, (by2 - by1))
        union = area_a + area_b - inter
        if union <= 0:
            return 0.0
        return float(inter / union)

    def id_to_name(self, cls_id: int) -> str:
        if self.names and 0 <= cls_id < len(self.names):
            return self.names[cls_id]
        return str(cls_id)

    @staticmethod
    def color_for_id(cls_id: int):
        r = (37 * cls_id) % 255
        g = (17 * cls_id) % 255
        b = (29 * cls_id) % 255
        return int(b), int(g), int(r)

    @staticmethod
    def draw_label(img, text, x, y, color):
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = 0.5
        thickness = 1
        (tw, th), _ = cv2.getTextSize(text, font, scale, thickness)
        y = max(th + 4, y)
        cv2.rectangle(img, (x, y - th - 6), (x + tw + 4, y + 2), (0, 0, 0), -1)
        cv2.putText(img, text, (x + 2, y - 4), font, scale, color, thickness, cv2.LINE_AA)


def main():
    rclpy.init()
    node = VizOverlay()
    rclpy.spin(node)
    node.destroy_node()
    try:
        cv2.destroyAllWindows()
    except Exception:
        pass
    rclpy.shutdown()



