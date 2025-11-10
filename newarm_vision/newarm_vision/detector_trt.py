import os
import time
import ctypes
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose, BoundingBox2D
# cv_bridge 可能与系统 NumPy/OpenCV 版本存在二进制兼容性问题，这里尽量不用
try:
    from cv_bridge import CvBridge  # 仅作兜底
except Exception:
    CvBridge = None
import tensorrt as trt


class TrtYoloDetector(Node):
    def __init__(self):
        super().__init__('detector_trt')
        self.declare_parameter('engine_path', '/home/sdurobot/models/yolov8n_fp16.engine')
        self.declare_parameter('conf_thres', 0.25)
        self.declare_parameter('nms_thres', 0.45)
        self.declare_parameter('num_classes', 80)
        self.declare_parameter('letterbox', True)

        self.bridge = CvBridge() if CvBridge is not None else None
        self.engine_path = self.get_parameter('engine_path').get_parameter_value().string_value
        self.conf_thres = float(self.get_parameter('conf_thres').value)
        self.nms_thres = float(self.get_parameter('nms_thres').value)
        self.num_classes = int(self.get_parameter('num_classes').value)
        self.use_letterbox = bool(self.get_parameter('letterbox').value)

        if not os.path.exists(self.engine_path):
            self.get_logger().error(f'TensorRT engine not found: {self.engine_path}')
            raise RuntimeError(f'engine_path not found: {self.engine_path}')

        self.logger = trt.Logger(trt.Logger.WARNING)
        with open(self.engine_path, 'rb') as f, trt.Runtime(self.logger) as rt:
            self.engine = rt.deserialize_cuda_engine(f.read())
        # 避免与 rclpy.Node 的只读属性名冲突，使用 trt_context
        self.trt_context = self.engine.create_execution_context()

        # IO tensors (TRT 10)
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

        inp_shape = self.engine.get_tensor_shape(self.input_name)
        # 处理动态维度（-1）；若未知则默认 1x3x640x640
        try:
            self.batch, self.c, self.h, self.w = inp_shape
        except Exception:
            self.batch, self.c, self.h, self.w = (1, 3, 640, 640)
        if self.h <= 0 or self.w <= 0:
            self.h, self.w = 640, 640
        self.get_logger().info(f'Bindings: input={self.input_name}{inp_shape}, output={self.output_name}{self.engine.get_tensor_shape(self.output_name)}')

        # DType mapping (TRT -> numpy)
        self.in_trt_dtype = self.engine.get_tensor_dtype(self.input_name)
        self.out_trt_dtype = self.engine.get_tensor_dtype(self.output_name)
        def trt_to_np(t):
            if t == trt.DataType.FLOAT:
                return np.float32
            if t == trt.DataType.HALF:
                return np.float16
            if t == trt.DataType.INT32:
                return np.int32
            # 默认回退 float32
            return np.float32
        self.in_np_dtype = trt_to_np(self.in_trt_dtype)
        self.out_np_dtype = trt_to_np(self.out_trt_dtype)
        self.get_logger().info(f'I/O dtypes: in={self.in_trt_dtype}, out={self.out_trt_dtype}')

        # CUDA 资源延迟到首帧图像时再创建，避免启动阶段潜在的崩溃
        self.out_size = None  # 动态在每帧设置输入形状后再计算
        self.stream = None
        self.d_in = None
        self.d_out = None
        self.cudart = None  # lazy import on first image
        self.last_preproc = None  # 保存 letterbox 的缩放与填充参数

        # ROS IO
        self.sub_img = self.create_subscription(Image, '/camera/color/image_raw', self.cb_image, 10)
        self.sub_info = self.create_subscription(CameraInfo, '/camera/color/camera_info', self.cb_caminfo, 10)
        self.pub_det = self.create_publisher(Detection2DArray, '/vision/dets', 10)
        self.cam_info = None
        self.get_logger().info('detector_trt node ready')

    def cb_caminfo(self, msg: CameraInfo):
        self.cam_info = msg

    def preprocess(self, img_bgr):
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
            self.last_preproc = {
                'r': r,
                'dw': float(dw),
                'dh': float(dh),
                'orig_w': float(orig_w),
                'orig_h': float(orig_h),
                'letterbox': True,
            }
        else:
            resized = cv2.resize(img_rgb, (self.w, self.h), interpolation=cv2.INTER_LINEAR)
            img_in = resized
            self.last_preproc = {
                'r_w': self.w / float(orig_w),
                'r_h': self.h / float(orig_h),
                'orig_w': float(orig_w),
                'orig_h': float(orig_h),
                'letterbox': False,
            }
        img = img_in.astype(np.float32) / 255.0
        img = np.transpose(img, (2, 0, 1))  # CHW
        img = np.expand_dims(img, 0)  # NCHW
        return np.ascontiguousarray(img)

    def postprocess(self, out, orig_w, orig_h):
        # 自适应 YOLO 输出：支持 (1, 84/85, N) / (1, N, 84/85) / (N, 84/85)
        # 84 = 4(box) + 80(classes)（无 obj）；85 = 4 + 1(obj) + 80
        feat_dim_candidates = (self.num_classes + 5, self.num_classes + 4)
        pred = None
        feat_dim = None
        if out.ndim == 3:
            b, a, n = out.shape
            if a in feat_dim_candidates:
                pred = out[0].transpose(1, 0)  # (N, A)
                feat_dim = a
            elif n in feat_dim_candidates:
                pred = out[0]  # (N, A)
                feat_dim = n
            else:
                # 回退：按最大可能的 feat_dim 试图 reshape
                for fd in feat_dim_candidates:
                    if (out.size % fd) == 0:
                        pred = out.reshape(-1, fd)
                        feat_dim = fd
                        break
        elif out.ndim == 2:
            if out.shape[1] in feat_dim_candidates:
                pred = out
                feat_dim = out.shape[1]
            elif out.shape[0] in feat_dim_candidates:
                pred = out.transpose(1, 0)
                feat_dim = pred.shape[1]
        if pred is None:
            # 最后兜底：尝试按 num_classes+5
            fd = self.num_classes + 5
            n = out.size // fd
            pred = out.reshape(n, fd)
            feat_dim = fd

        has_obj = (feat_dim == self.num_classes + 5)
        if has_obj:
            boxes = pred[:, :4]
            obj = pred[:, 4]
            cls_scores = pred[:, 5:]
            if cls_scores.size == 0:
                return []
            class_ids = np.argmax(cls_scores, axis=1)
            best_cls_scores = cls_scores[np.arange(cls_scores.shape[0]), class_ids]
            confs = obj * best_cls_scores
        else:
            boxes = pred[:, :4]
            cls_scores = pred[:, 4:]
            if cls_scores.size == 0:
                return []
            class_ids = np.argmax(cls_scores, axis=1)
            confs = cls_scores[np.arange(cls_scores.shape[0]), class_ids]
        mask = confs >= self.conf_thres
        boxes, confs, class_ids = boxes[mask], confs[mask], class_ids[mask]
        if boxes.size == 0:
            return []

        # xywh -> xyxy（当前在网络输入坐标系）
        boxes_xyxy = np.zeros_like(boxes, dtype=np.float32)
        boxes_xyxy[:, 0] = boxes[:, 0] - boxes[:, 2] / 2.0
        boxes_xyxy[:, 1] = boxes[:, 1] - boxes[:, 3] / 2.0
        boxes_xyxy[:, 2] = boxes[:, 0] + boxes[:, 2] / 2.0
        boxes_xyxy[:, 3] = boxes[:, 1] + boxes[:, 3] / 2.0

        # 映射回原图坐标
        if self.last_preproc is not None and self.last_preproc.get('letterbox', False):
            r = self.last_preproc['r']
            dw = self.last_preproc['dw']
            dh = self.last_preproc['dh']
            boxes_xyxy[:, [0, 2]] -= dw
            boxes_xyxy[:, [1, 3]] -= dh
            boxes_xyxy /= r
        else:
            gain_w = orig_w / float(self.w)
            gain_h = orig_h / float(self.h)
            boxes_xyxy[:, [0, 2]] *= gain_w
            boxes_xyxy[:, [1, 3]] *= gain_h

        # 裁剪到图像边界
        boxes_xyxy[:, 0] = np.clip(boxes_xyxy[:, 0], 0.0, orig_w - 1.0)
        boxes_xyxy[:, 1] = np.clip(boxes_xyxy[:, 1], 0.0, orig_h - 1.0)
        boxes_xyxy[:, 2] = np.clip(boxes_xyxy[:, 2], 0.0, orig_w - 1.0)
        boxes_xyxy[:, 3] = np.clip(boxes_xyxy[:, 3], 0.0, orig_h - 1.0)

        # NMS
        keep = self.nms(boxes_xyxy, confs, self.nms_thres)
        results = []
        for i in keep:
            x1, y1, x2, y2 = boxes_xyxy[i]
            cx = float((x1 + x2) / 2.0)
            cy = float((y1 + y2) / 2.0)
            w = float(max(0.0, x2 - x1))
            h = float(max(0.0, y2 - y1))
            det = Detection2D()
            det.bbox = BoundingBox2D()
            # 兼容不同 vision_msgs 版本：某些版本的 center 是 geometry_msgs/Pose2D，字段为 x/y/theta
            # 也有实现为 geometry_msgs/Pose2D.msg，ROS2 Python 绑定可能将字段暴露为 'x'/'y' 或 'position.x'/'position.y'
            try:
                # 常见：Pose2D 直接有 x/y
                _ = det.bbox.center.x
                det.bbox.center.x = cx
                det.bbox.center.y = cy
            except Exception:
                try:
                    # 备选：有 position 子字段
                    det.bbox.center.position.x = cx
                    det.bbox.center.position.y = cy
                except Exception:
                    # 最后：直接替换为新建的 Pose2D 风格对象（避免赋值失败）
                    from geometry_msgs.msg import Pose2D
                    det.bbox.center = Pose2D()
                    det.bbox.center.x = cx
                    det.bbox.center.y = cy
            det.bbox.size_x = w
            det.bbox.size_y = h
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = str(int(class_ids[i]))
            hyp.hypothesis.score = float(confs[i])
            det.results.append(hyp)
            results.append(det)
        return results

    @staticmethod
    def nms(boxes, scores, iou_thres):
        if len(boxes) == 0:
            return []
        x1 = boxes[:, 0]
        y1 = boxes[:, 1]
        x2 = boxes[:, 2]
        y2 = boxes[:, 3]
        areas = np.maximum(0.0, (x2 - x1)) * np.maximum(0.0, (y2 - y1))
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
            iou = inter / (areas[i] + areas[order[1:]] - inter)
            inds = np.where(iou <= iou_thres)[0]
            order = order[inds + 1]
        return keep

    def cb_image(self, msg: Image):
        img = self.image_to_bgr_numpy(msg)
        if img is None:
            return
        orig_h, orig_w = img.shape[:2]
        inp = self.preprocess(img)
        # match engine input dtype
        if inp.dtype != self.in_np_dtype:
            inp = inp.astype(self.in_np_dtype, copy=False)

        # Lazy import cudart
        if self.cudart is None:
            try:
                from cuda import cudart as _cudart
                self.cudart = _cudart
            except Exception as e:
                self.get_logger().error(f'Import cudart failed: {e}')
                return

        # Lazy init CUDA resources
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
        # 注意：输出缓冲在获得实际 out_shape_ctx 之后再分配（见下）

        # Bind and infer
        self.trt_context.set_input_shape(self.input_name, (1, 3, self.h, self.w))
        # 动态获取输出形状并分配显存
        out_shape_ctx = self.trt_context.get_tensor_shape(self.output_name)
        out_size_now = int(np.prod(out_shape_ctx))
        # HtoD copy
        in_bytes = inp.nbytes
        self.cudart.cudaMemcpyAsync(self.d_in, inp.ctypes.data, in_bytes,
                               self.cudart.cudaMemcpyKind.cudaMemcpyHostToDevice, self.stream)
        self.trt_context.set_tensor_address(self.input_name, int(self.d_in))
        if (self.d_out is None) or (self.out_size is None) or (out_size_now != self.out_size):
            # 重新分配输出缓冲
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
        self.trt_context.set_tensor_address(self.output_name, int(self.d_out))
        self.trt_context.execute_async_v3(int(self.stream))
        out_host = np.empty(out_size_now, dtype=self.out_np_dtype)
        out_bytes = out_host.nbytes
        self.cudart.cudaMemcpyAsync(out_host.ctypes.data, self.d_out, out_bytes,
                               self.cudart.cudaMemcpyKind.cudaMemcpyDeviceToHost, self.stream)
        self.cudart.cudaStreamSynchronize(self.stream)

        # Ensure float32 for postprocess math
        out_array = out_host.astype(np.float32, copy=False).reshape(out_shape_ctx)
        dets = self.postprocess(out_array, float(orig_w), float(orig_h))
        arr = Detection2DArray()
        arr.header = msg.header
        arr.detections = dets
        self.pub_det.publish(arr)

    def image_to_bgr_numpy(self, msg: Image):
        try:
            h = msg.height
            w = msg.width
            enc = msg.encoding.lower() if msg.encoding else ''
            if msg.step == 0 or len(msg.data) == 0:
                self.get_logger().warn('empty image data or step==0')
                return None
            expected_min = h * msg.step
            if len(msg.data) < expected_min:
                self.get_logger().warn(f'bad image buffer size: got {len(msg.data)}, expect >= {expected_min} for {enc}')
                return None
            data = np.frombuffer(msg.data, dtype=np.uint8)

            # 常见编码分支
            if enc in ('bgr8', 'bgr8c3'):
                stride_cols = msg.step // 3
                if stride_cols < w:
                    self.get_logger().warn(f'bad stride for bgr8: step={msg.step}, w={w}')
                    return None
                img = data.reshape(h, stride_cols, 3)[:, :w, :]
                return img.copy()
            if enc in ('rgb8', 'rgb8c3'):
                stride_cols = msg.step // 3
                if stride_cols < w:
                    self.get_logger().warn(f'bad stride for rgb8: step={msg.step}, w={w}')
                    return None
                img = data.reshape(h, stride_cols, 3)[:, :w, :]
                return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            if enc in ('bgra8',):
                stride_cols = msg.step // 4
                if stride_cols < w:
                    self.get_logger().warn(f'bad stride for bgra8: step={msg.step}, w={w}')
                    return None
                img = data.reshape(h, stride_cols, 4)[:, :w, :]
                return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
            if enc in ('rgba8',):
                stride_cols = msg.step // 4
                if stride_cols < w:
                    self.get_logger().warn(f'bad stride for rgba8: step={msg.step}, w={w}')
                    return None
                img = data.reshape(h, stride_cols, 4)[:, :w, :]
                return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
            if enc in ('mono8', '8uc1', 'y8'):
                if msg.step < w:
                    self.get_logger().warn(f'bad stride for mono8: step={msg.step}, w={w}')
                    return None
                img = data.reshape(h, msg.step)[:, :w]
                return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            # 常见 UVC 颜色格式（YUYV/YUV422）
            if enc in ('yuyv', 'yuy2', 'yuv422', 'yuv422_yuy2'):
                stride_cols = msg.step // 2
                if stride_cols < w:
                    self.get_logger().warn(f'bad stride for yuyv: step={msg.step}, w={w}')
                    return None
                img2 = data.reshape(h, stride_cols, 2)[:, :w, :]
                return cv2.cvtColor(img2, cv2.COLOR_YUV2BGR_YUY2)
            if enc in ('uyvy', 'yuv422_uyvy'):
                stride_cols = msg.step // 2
                if stride_cols < w:
                    self.get_logger().warn(f'bad stride for uyvy: step={msg.step}, w={w}')
                    return None
                img2 = data.reshape(h, stride_cols, 2)[:, :w, :]
                return cv2.cvtColor(img2, cv2.COLOR_YUV2BGR_UYVY)

            # 兜底：尝试 cv_bridge（如可用）
            if self.bridge is not None:
                return self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            else:
                self.get_logger().warn(f'Unsupported encoding: {msg.encoding}')
                return None
        except Exception as e:
            self.get_logger().warn(f'image_to_bgr_numpy failed: {e}')
            return None


def main():
    rclpy.init()
    node = TrtYoloDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()




