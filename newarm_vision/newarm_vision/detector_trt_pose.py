import os
import math
import ctypes
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose, BoundingBox2D

try:
    from cv_bridge import CvBridge  # 兜底使用
except Exception:
    CvBridge = None

import tensorrt as trt


def nms_xyxy(boxes: np.ndarray, scores: np.ndarray, iou_thres: float) -> list:
    if boxes.size == 0:
        return []
    x1 = boxes[:, 0]
    y1 = boxes[:, 1]
    x2 = boxes[:, 2]
    y2 = boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x1[i], x1[order[1:]])
        yy1 = np.maximum(y1[i], y1[order[1:]])
        xx2 = np.minimum(x2[i], x2[order[1:]])
        yy2 = np.minimum(y2[i], y2[order[1:]])
        w = np.maximum(0.0, xx2 - xx1)
        h = np.maximum(0.0, yy2 - yy1)
        inter = w * h
        iou = inter / (areas[i] + areas[order[1:]] - inter + 1e-9)
        inds = np.where(iou <= iou_thres)[0]
        order = order[inds + 1]
    return keep


class TrtYoloPose(Node):
    def __init__(self):
        super().__init__('detector_trt_pose')
        # 参数
        self.declare_parameter('engine_path', '/home/sdurobot/models/hand_pose_fp16.engine')
        self.declare_parameter('conf_thres', 0.25)
        self.declare_parameter('nms_thres', 0.5)
        self.declare_parameter('kpt_thres', 0.2)
        self.declare_parameter('num_keypoints', 21)
        self.declare_parameter('num_classes', 1)  # hand 单类
        self.declare_parameter('letterbox', True)
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('show_window', True)
        self.declare_parameter('window_name', 'YOLO Pose')
        # 关键点坐标解码选项
        # kpts_are_bbox_relative: True 表示 (x,y) 为相对 bbox 的归一化坐标；False 表示绝对坐标（网络输入坐标系）
        # kpt_xy_order: 'xy' 或 'yx'（部分模型导出可能交换了次序）
        # kpt_mode: 'auto'（根据数值范围自动判定是否为相对 bbox）或 'manual'
        self.declare_parameter('kpts_are_bbox_relative', True)
        self.declare_parameter('kpt_xy_order', 'xy')
        self.declare_parameter('kpt_mode', 'auto')
        # 手指顺序修正
        self.declare_parameter('swap_thumb_pinky', False)
        self.declare_parameter('auto_swap_thumb_pinky', False)
        # 全局左右镜像修正（坐标整体反向）
        # flip_horizontal: 是否对关键点做左右镜像
        # flip_ref: 'image' 以整幅图像宽度为参考镜像；'bbox' 以每个手的 bbox 中线为参考镜像
        self.declare_parameter('flip_horizontal', False)
        self.declare_parameter('flip_ref', 'bbox')

        self.engine_path = self.get_parameter('engine_path').get_parameter_value().string_value
        self.conf_thres = float(self.get_parameter('conf_thres').value)
        self.nms_thres = float(self.get_parameter('nms_thres').value)
        self.kpt_thres = float(self.get_parameter('kpt_thres').value)
        self.num_kpts = int(self.get_parameter('num_keypoints').value)
        self.num_classes = int(self.get_parameter('num_classes').value)
        self.use_letterbox = bool(self.get_parameter('letterbox').value)
        self.image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        self.camera_info_topic = self.get_parameter('camera_info_topic').get_parameter_value().string_value
        self.publish_debug = bool(self.get_parameter('publish_debug').value)
        self.show_window = bool(self.get_parameter('show_window').value)
        self.window_name = self.get_parameter('window_name').get_parameter_value().string_value
        self.kpts_are_bbox_relative = bool(self.get_parameter('kpts_are_bbox_relative').value)
        self.kpt_xy_order = self.get_parameter('kpt_xy_order').get_parameter_value().string_value
        self.kpt_mode = self.get_parameter('kpt_mode').get_parameter_value().string_value
        self.swap_thumb_pinky = bool(self.get_parameter('swap_thumb_pinky').value)
        self.auto_swap_thumb_pinky = bool(self.get_parameter('auto_swap_thumb_pinky').value)
        self.flip_horizontal = bool(self.get_parameter('flip_horizontal').value)
        self.flip_ref = self.get_parameter('flip_ref').get_parameter_value().string_value

        if not os.path.exists(self.engine_path):
            self.get_logger().error(f'TensorRT engine not found: {self.engine_path}')
            raise RuntimeError('engine_path not found')

        # TensorRT 载入
        self.logger = trt.Logger(trt.Logger.WARNING)
        with open(self.engine_path, 'rb') as f, trt.Runtime(self.logger) as rt:
            self.engine = rt.deserialize_cuda_engine(f.read())
        self.trt_context = self.engine.create_execution_context()

        # 绑定 I/O 名称
        assert self.engine.num_io_tensors >= 2
        self.input_name = None
        self.output_name = None
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            mode = self.engine.get_tensor_mode(name)
            if mode == trt.TensorIOMode.INPUT:
                self.input_name = name
            else:
                self.output_name = name
        assert self.input_name and self.output_name

        # 输入形状
        inp_shape = self.engine.get_tensor_shape(self.input_name)
        try:
            self.batch, self.c, self.h, self.w = inp_shape
        except Exception:
            self.batch, self.c, self.h, self.w = (1, 3, 640, 640)
        if self.h <= 0 or self.w <= 0:
            self.h, self.w = 640, 640

        # dtype
        def trt_to_np(t):
            if t == trt.DataType.FLOAT:
                return np.float32
            if t == trt.DataType.HALF:
                return np.float16
            if t == trt.DataType.INT32:
                return np.int32
            return np.float32
        self.in_np_dtype = trt_to_np(self.engine.get_tensor_dtype(self.input_name))
        self.out_np_dtype = trt_to_np(self.engine.get_tensor_dtype(self.output_name))

        # CUDA 资源延迟创建
        self.stream = None
        self.d_in = None
        self.d_out = None
        self.cudart = None
        self.out_size = None
        self.last_preproc = None

        # ROS IO
        self.bridge = CvBridge() if CvBridge is not None else None
        self.sub_img = self.create_subscription(Image, self.image_topic, self.cb_image, 10)
        self.sub_info = self.create_subscription(CameraInfo, self.camera_info_topic, self.cb_caminfo, 10)
        self.pub_det = self.create_publisher(Detection2DArray, '/vision/dets', 10)
        self.pub_debug = self.create_publisher(Image, '/vision/debug/image_pose', 10)
        if self.show_window:
            try:
                cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
            except Exception:
                self.show_window = False
        self.get_logger().info('detector_trt_pose node ready')

        # 手部骨架连接（常见索引：0腕，1-4拇指，5-8食指，9-12中指，13-16无名指，17-20小指）
        self.skeleton_edges = [
            # 拇指
            (0, 1), (1, 2), (2, 3), (3, 4),
            # 食指
            (0, 5), (5, 6), (6, 7), (7, 8),
            # 中指
            (0, 9), (9, 10), (10, 11), (11, 12),
            # 无名指
            (0, 13), (13, 14), (14, 15), (15, 16),
            # 小指
            (0, 17), (17, 18), (18, 19), (19, 20),
            # 手掌连线（5-9-13-17）
            (5, 9), (9, 13), (13, 17),
        ]

        self.cam_info = None

    def cb_caminfo(self, msg: CameraInfo):
        self.cam_info = msg

    def preprocess(self, img_bgr: np.ndarray) -> np.ndarray:
        orig_h, orig_w = img_bgr.shape[:2]
        img_rgb = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)
        if self.use_letterbox:
            r = min(self.w / float(orig_w), self.h / float(orig_h))
            new_w = int(round(orig_w * r))
            new_h = int(round(orig_h * r))
            resized = cv2.resize(img_rgb, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
            padded = np.full((self.h, self.w, 3), 114, dtype=np.uint8)
            dw = (self.w - new_w) // 2
            dh = (self.h - new_h) // 2
            padded[dh:dh + new_h, dw:dw + new_w, :] = resized
            img_in = padded
            self.last_preproc = {'letterbox': True, 'r': r, 'dw': float(dw), 'dh': float(dh), 'orig_w': float(orig_w), 'orig_h': float(orig_h)}
        else:
            resized = cv2.resize(img_rgb, (self.w, self.h), interpolation=cv2.INTER_LINEAR)
            img_in = resized
            self.last_preproc = {'letterbox': False, 'r_w': self.w / float(orig_w), 'r_h': self.h / float(orig_h), 'orig_w': float(orig_w), 'orig_h': float(orig_h)}
        img = img_in.astype(np.float32) / 255.0
        img = np.transpose(img, (2, 0, 1))
        img = np.expand_dims(img, 0)
        return np.ascontiguousarray(img)

    def map_to_orig_xy(self, x: float, y: float) -> tuple:
        if self.last_preproc and self.last_preproc.get('letterbox', False):
            r = self.last_preproc['r']
            dw = self.last_preproc['dw']
            dh = self.last_preproc['dh']
            x = (x - dw) / max(r, 1e-9)
            y = (y - dh) / max(r, 1e-9)
        else:
            gain_w = self.last_preproc['orig_w'] / float(self.w)
            gain_h = self.last_preproc['orig_h'] / float(self.h)
            x = x * gain_w
            y = y * gain_h
        return float(x), float(y)

    def postprocess(self, out: np.ndarray, orig_w: float, orig_h: float):
        # 期望输出： (1, 68, N) 或 (1, N, 68) 或 (N, 68)
        # 68 = 4(xywh) + 1(obj) + 21*3(kpts)
        feat = None
        if out.ndim == 3:
            b, a, n = out.shape
            if a == (5 + self.num_kpts * 3):
                feat = out[0].transpose(1, 0)  # (N, 68)
            elif n == (5 + self.num_kpts * 3):
                feat = out[0]  # (N, 68)
        elif out.ndim == 2:
            if out.shape[1] == (5 + self.num_kpts * 3):
                feat = out
            elif out.shape[0] == (5 + self.num_kpts * 3):
                feat = out.transpose(1, 0)
        if feat is None:
            # 尝试 reshape（兜底）
            fd = 5 + self.num_kpts * 3
            n = out.size // fd
            feat = out.reshape(n, fd)

        boxes_xywh = feat[:, :4].astype(np.float32)
        obj = feat[:, 4].astype(np.float32)
        kpts = feat[:, 5:].reshape(-1, self.num_kpts, 3).astype(np.float32)

        # 可选交换 (x,y) 次序（某些导出/版本会颠倒）
        if self.kpt_xy_order == 'yx':
            kpts[:, :, [0, 1]] = kpts[:, :, [1, 0]]

        conf = obj  # 单类，无类别维度
        mask = conf >= self.conf_thres
        if not np.any(mask):
            return []
        boxes_xywh = boxes_xywh[mask]
        conf = conf[mask]
        kpts = kpts[mask]

        # xywh -> xyxy（当前在网络输入坐标系）
        boxes_xyxy_net = np.zeros_like(boxes_xywh, dtype=np.float32)
        boxes_xyxy_net[:, 0] = boxes_xywh[:, 0] - boxes_xywh[:, 2] / 2.0
        boxes_xyxy_net[:, 1] = boxes_xywh[:, 1] - boxes_xywh[:, 3] / 2.0
        boxes_xyxy_net[:, 2] = boxes_xywh[:, 0] + boxes_xywh[:, 2] / 2.0
        boxes_xyxy_net[:, 3] = boxes_xywh[:, 1] + boxes_xywh[:, 3] / 2.0

        # 自动判断是否相对 bbox（仅当设置为 auto）
        if self.kpt_mode == 'auto':
            # 如果大部分 kpt 坐标在 [0,1] 区间内，认为是相对坐标
            frac_small = float(np.mean((kpts[:, :, 0] >= 0.0) & (kpts[:, :, 0] <= 1.5) & (kpts[:, :, 1] >= 0.0) & (kpts[:, :, 1] <= 1.5)))
            auto_rel = (frac_small > 0.8)
            are_rel = auto_rel
        else:
            are_rel = self.kpts_are_bbox_relative

        # 将关键点转换到网络输入坐标系的绝对像素
        if are_rel:
            bw = (boxes_xyxy_net[:, 2] - boxes_xyxy_net[:, 0]).reshape(-1, 1)
            bh = (boxes_xyxy_net[:, 3] - boxes_xyxy_net[:, 1]).reshape(-1, 1)
            x1n = boxes_xyxy_net[:, 0].reshape(-1, 1)
            y1n = boxes_xyxy_net[:, 1].reshape(-1, 1)
            kpts[:, :, 0] = x1n + kpts[:, :, 0] * np.maximum(bw, 1e-9)
            kpts[:, :, 1] = y1n + kpts[:, :, 1] * np.maximum(bh, 1e-9)

        # 将 boxes 和 kpts 从网络输入坐标映射回原图
        if self.last_preproc and self.last_preproc.get('letterbox', False):
            r = self.last_preproc['r']
            dw = self.last_preproc['dw']
            dh = self.last_preproc['dh']
            boxes_xyxy = boxes_xyxy_net.copy()
            boxes_xyxy[:, [0, 2]] = (boxes_xyxy[:, [0, 2]] - dw) / max(r, 1e-9)
            boxes_xyxy[:, [1, 3]] = (boxes_xyxy[:, [1, 3]] - dh) / max(r, 1e-9)
            kpts[:, :, 0] = (kpts[:, :, 0] - dw) / max(r, 1e-9)
            kpts[:, :, 1] = (kpts[:, :, 1] - dh) / max(r, 1e-9)
        else:
            gain_w = orig_w / float(self.w)
            gain_h = orig_h / float(self.h)
            boxes_xyxy = boxes_xyxy_net.copy()
            boxes_xyxy[:, [0, 2]] *= gain_w
            boxes_xyxy[:, [1, 3]] *= gain_h
            kpts[:, :, 0] *= gain_w
            kpts[:, :, 1] *= gain_h

        # 可选：拇指/小指顺序交换（部分导出会左右对调）
        if self.swap_thumb_pinky or (
            self.auto_swap_thumb_pinky and
            np.isfinite(kpts).all() and
            kpts.shape[0] > 0
        ):
            # 自动判定：若 1-4 平均 x 明显大于 17-20（或相反），按手心朝内的常见布局矫正
            do_swap = self.swap_thumb_pinky
            if not do_swap and kpts.shape[1] >= 21:
                mean_thumb_x = float(np.nanmean(kpts[:, 1:5, 0]))
                mean_pinky_x = float(np.nanmean(kpts[:, 17:21, 0]))
                # 简单阈值：当两者差距大于 5 像素，认为排序可能相反
                do_swap = abs(mean_thumb_x - mean_pinky_x) > 5.0 and (mean_thumb_x > mean_pinky_x)
            if do_swap and kpts.shape[1] >= 21:
                kpts_tmp = kpts.copy()
                kpts[:, 1:5, :] = kpts_tmp[:, 17:21, :]
                kpts[:, 17:21, :] = kpts_tmp[:, 1:5, :]

        # 全局左右镜像（在原图坐标系下执行）
        if self.flip_horizontal:
            if self.flip_ref == 'image':
                kpts[:, :, 0] = (orig_w - 1.0) - kpts[:, :, 0]
                boxes_xyxy[:, [0, 2]] = (orig_w - 1.0) - boxes_xyxy[:, [2, 0]]
            else:  # bbox
                mid_x = ((boxes_xyxy[:, 0] + boxes_xyxy[:, 2]) / 2.0).reshape(-1, 1)
                kpts[:, :, 0] = mid_x * 2.0 - kpts[:, :, 0]
                # 交换并镜像 bbox 左右
                x1 = boxes_xyxy[:, 0].copy()
                x2 = boxes_xyxy[:, 2].copy()
                boxes_xyxy[:, 0] = mid_x.flatten() * 2.0 - x2
                boxes_xyxy[:, 2] = mid_x.flatten() * 2.0 - x1

        # 裁剪
        boxes_xyxy[:, 0] = np.clip(boxes_xyxy[:, 0], 0.0, orig_w - 1.0)
        boxes_xyxy[:, 1] = np.clip(boxes_xyxy[:, 1], 0.0, orig_h - 1.0)
        boxes_xyxy[:, 2] = np.clip(boxes_xyxy[:, 2], 0.0, orig_w - 1.0)
        boxes_xyxy[:, 3] = np.clip(boxes_xyxy[:, 3], 0.0, orig_h - 1.0)

        # NMS
        keep = nms_xyxy(boxes_xyxy, conf, self.nms_thres)
        results = []
        for i in keep:
            x1, y1, x2, y2 = boxes_xyxy[i]
            cx = float((x1 + x2) / 2.0)
            cy = float((y1 + y2) / 2.0)
            bw = float(max(0.0, x2 - x1))
            bh = float(max(0.0, y2 - y1))
            kp = kpts[i]
            results.append({'bbox': (x1, y1, x2, y2), 'center': (cx, cy), 'size': (bw, bh), 'score': float(conf[i]), 'kpts': kp})
        return results

    def draw_pose(self, img: np.ndarray, det) -> None:
        x1, y1, x2, y2 = det['bbox']
        score = det['score']
        cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
        label = f'hand {score:.2f}'
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        yb = max(int(y1), th + 4)
        cv2.rectangle(img, (int(x1), yb - th - 6), (int(x1) + tw + 4, yb + 2), (0, 0, 0), -1)
        cv2.putText(img, label, (int(x1) + 2, yb - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

    def image_to_bgr_numpy(self, msg: Image):
        try:
            h = msg.height
            w = msg.width
            enc = msg.encoding.lower() if msg.encoding else ''
            if msg.step == 0 or len(msg.data) == 0:
                return None
            expected_min = h * msg.step
            if len(msg.data) < expected_min:
                return None
            data = np.frombuffer(msg.data, dtype=np.uint8)
            if enc in ('bgr8', 'bgr8c3'):
                stride_cols = msg.step // 3
                if stride_cols < w:
                    return None
                img = data.reshape(h, stride_cols, 3)[:, :w, :]
                return img.copy()
            if enc in ('rgb8', 'rgb8c3'):
                stride_cols = msg.step // 3
                if stride_cols < w:
                    return None
                img = data.reshape(h, stride_cols, 3)[:, :w, :]
                return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            if enc in ('mono8', '8uc1', 'y8'):
                if msg.step < w:
                    return None
                img = data.reshape(h, msg.step)[:, :w]
                return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            if CvBridge is not None:
                return self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            return None
        except Exception:
            return None

    def cb_image(self, msg: Image):
        img = self.image_to_bgr_numpy(msg)
        if img is None:
            return
        orig_h, orig_w = img.shape[:2]
        inp = self.preprocess(img)
        if inp.dtype != self.in_np_dtype:
            inp = inp.astype(self.in_np_dtype, copy=False)

        # cudart 延迟加载
        if self.cudart is None:
            try:
                from cuda import cudart as _cudart
                self.cudart = _cudart
            except Exception as e:
                self.get_logger().error(f'Import cudart failed: {e}')
                return

        # 资源创建
        if self.stream is None:
            status, stream = self.cudart.cudaStreamCreate()
            if status != 0:
                self.get_logger().error(f'cudaStreamCreate failed: {status}')
                return
            self.stream = stream
        if self.d_in is None:
            in_bytes_total = self.batch * self.c * self.h * self.w * np.dtype(self.in_np_dtype).itemsize
            status, d_in = self.cudart.cudaMalloc(in_bytes_total)
            if status != 0:
                self.get_logger().error(f'cudaMalloc(d_in) failed: {status}')
                return
            self.d_in = d_in

        # 绑定并推理
        self.trt_context.set_input_shape(self.input_name, (1, 3, self.h, self.w))
        out_shape_ctx = self.trt_context.get_tensor_shape(self.output_name)
        out_size_now = int(np.prod(out_shape_ctx))

        # 分配输出显存
        if (self.d_out is None) or (self.out_size is None) or (out_size_now != self.out_size):
            if self.d_out is not None:
                try:
                    self.cudart.cudaFree(self.d_out)
                except Exception:
                    pass
            out_bytes_total = out_size_now * np.dtype(self.out_np_dtype).itemsize
            status, d_out = self.cudart.cudaMalloc(out_bytes_total)
            if status != 0:
                self.get_logger().error(f'cudaMalloc(d_out) failed: {status}')
                return
            self.d_out = d_out
            self.out_size = out_size_now

        # HtoD
        in_bytes = inp.nbytes
        self.cudart.cudaMemcpyAsync(self.d_in, inp.ctypes.data, in_bytes, self.cudart.cudaMemcpyKind.cudaMemcpyHostToDevice, self.stream)
        self.trt_context.set_tensor_address(self.input_name, int(self.d_in))
        self.trt_context.set_tensor_address(self.output_name, int(self.d_out))
        self.trt_context.execute_async_v3(int(self.stream))

        # DtoH
        out_host = np.empty(out_size_now, dtype=self.out_np_dtype)
        out_bytes = out_host.nbytes
        self.cudart.cudaMemcpyAsync(out_host.ctypes.data, self.d_out, out_bytes, self.cudart.cudaMemcpyKind.cudaMemcpyDeviceToHost, self.stream)
        self.cudart.cudaStreamSynchronize(self.stream)

        out_array = out_host.astype(np.float32, copy=False).reshape(out_shape_ctx)
        detections = self.postprocess(out_array, float(orig_w), float(orig_h))

        # 发布 Detection2DArray（bbox+score，class_id 固定为 0）
        arr = Detection2DArray()
        arr.header = msg.header
        for det in detections:
            x1, y1, x2, y2 = det['bbox']
            cx = float((x1 + x2) / 2.0)
            cy = float((y1 + y2) / 2.0)
            bw = float(max(0.0, x2 - x1))
            bh = float(max(0.0, y2 - y1))
            d = Detection2D()
            d.bbox = BoundingBox2D()
            try:
                _ = d.bbox.center.x
                d.bbox.center.x = cx
                d.bbox.center.y = cy
            except Exception:
                try:
                    d.bbox.center.position.x = cx
                    d.bbox.center.position.y = cy
                except Exception:
                    from geometry_msgs.msg import Pose2D
                    d.bbox.center = Pose2D()
                    d.bbox.center.x = cx
                    d.bbox.center.y = cy
            d.bbox.size_x = bw
            d.bbox.size_y = bh
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = '0'
            hyp.hypothesis.score = float(det['score'])
            d.results.append(hyp)
            arr.detections.append(d)
        self.pub_det.publish(arr)

        # 可视化
        img_draw = img.copy()
        for det in detections:
            self.draw_pose(img_draw, det)
        if self.publish_debug and self.bridge is not None:
            try:
                dbg = self.bridge.cv2_to_imgmsg(img_draw, encoding='bgr8')
                dbg.header = msg.header
                self.pub_debug.publish(dbg)
            except Exception:
                pass
        if self.show_window:
            try:
                cv2.imshow(self.window_name, img_draw)
                cv2.waitKey(1)
            except Exception:
                pass


def main():
    rclpy.init()
    node = TrtYoloPose()
    rclpy.spin(node)
    node.destroy_node()
    try:
        cv2.destroyAllWindows()
    except Exception:
        pass
    rclpy.shutdown()



