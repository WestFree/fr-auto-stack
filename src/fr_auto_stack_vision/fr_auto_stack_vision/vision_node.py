"""真实相机视觉节点：检测、测距、TF2 变换并发布 DetectedObjectArray."""

from __future__ import annotations

import math
import time
from typing import Any

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point, Quaternion, Vector3
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool
from std_msgs.msg import Header
import tf2_ros

from fr_auto_stack_interfaces.msg import DetectedObject, DetectedObjectArray
from fr_auto_stack_vision.bottle_geometry import (
    estimate_bottle_axis,
    estimate_bottle_axis_free,
)
from fr_auto_stack_vision.detector import Detection, Detector, YoloDetector
from fr_auto_stack_vision.geometry import (
    make_detected_object,
    make_detected_object_array,
    make_top_face_pose,
    pixel_to_optical_point,
    transform_point,
    yaw_to_quaternion,
)


DEFAULT_COLOR_TOPIC = '/camera/camera/color/image_raw'
DEFAULT_DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'
DEFAULT_INFO_TOPIC = '/camera/camera/color/camera_info'
DEFAULT_OUTPUT_TOPIC = '/vision/detected_objects'
DEFAULT_TARGET_FRAME = 'base_link'
DEFAULT_TARGET_CLASS = 'carton'
BOTTLE_AXIS_TOPIC = '/vision/bottle_axis'


def make_detection_qos() -> QoSProfile:
    """返回检测结果话题约定的 QoS 配置."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def make_sensor_qos(
    depth: int = 1,
    reliability: str = 'reliable',
) -> QoSProfile:
    """返回相机传感器订阅 QoS，默认匹配 D435 的 RELIABLE 发布端."""
    if reliability == 'reliable':
        reliability_policy = ReliabilityPolicy.RELIABLE
    elif reliability == 'best_effort':
        reliability_policy = ReliabilityPolicy.BEST_EFFORT
    else:
        raise ValueError(
            'sensor_qos_reliability 必须是 reliable 或 best_effort'
        )
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=reliability_policy,
        durability=DurabilityPolicy.VOLATILE,
    )


def stamp_to_nanoseconds(stamp: Any) -> int:
    """把 ROS 2 Time 消息转换为整数纳秒."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def sample_depth(
    depth_m: np.ndarray,
    u: float,
    v: float,
    window_px: int,
) -> float | None:
    """在像素邻域内取有效深度中值，深度单位为米."""
    height, width = depth_m.shape[:2]
    if width <= 0 or height <= 0:
        return None
    column = int(round(u))
    row = int(round(v))
    column = max(0, min(column, width - 1))
    row = max(0, min(row, height - 1))

    half_window = max(0, int(window_px))
    u_start = max(0, column - half_window)
    u_end = min(width, column + half_window + 1)
    v_start = max(0, row - half_window)
    v_end = min(height, row + half_window + 1)
    patch = depth_m[v_start:v_end, u_start:u_end]
    valid = patch[np.isfinite(patch) & (patch > 0.0)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def mask_centroid(mask_xy: tuple[tuple[float, float], ...]) -> tuple[float, float] | None:
    """计算多边形轮廓质心，失败时退回顶点平均值."""
    if len(mask_xy) < 3:
        return None
    area_twice = 0.0
    centroid_x = 0.0
    centroid_y = 0.0
    count = len(mask_xy)
    for index in range(count):
        x1, y1 = mask_xy[index]
        x2, y2 = mask_xy[(index + 1) % count]
        cross = x1 * y2 - x2 * y1
        area_twice += cross
        centroid_x += (x1 + x2) * cross
        centroid_y += (y1 + y2) * cross
    if abs(area_twice) > 1e-6:
        return (
            centroid_x / (3.0 * area_twice),
            centroid_y / (3.0 * area_twice),
        )
    return (
        sum(point[0] for point in mask_xy) / count,
        sum(point[1] for point in mask_xy) / count,
    )


def limit_detections_by_confidence(
    detections: list[Detection],
    max_targets: int,
) -> list[Detection]:
    """按置信度降序排列，并在需要时限制每帧最多保留的目标数."""
    if max_targets < 0:
        raise ValueError('max_targets 不能为负数')
    ordered = sorted(
        detections,
        key=lambda item: item.confidence,
        reverse=True,
    )
    if max_targets == 0:
        return ordered
    return ordered[:max_targets]


def estimate_object_size(
    detection: Detection,
    depth_m: float,
    fx: float,
    fy: float,
    assumed_height_m: float,
) -> Vector3:
    """用边界框像素尺寸和深度估算物体平面尺寸，高度使用假设值."""
    width_m = detection.bbox_width * depth_m / fx
    height_m = detection.bbox_height * depth_m / fy
    long_side = max(width_m, height_m)
    short_side = min(width_m, height_m)
    return Vector3(
        x=float(long_side),
        y=float(short_side),
        z=float(assumed_height_m),
    )


class VisionNode(Node):
    """真实相机视觉节点：检测、测距、TF 变换与发布."""

    def __init__(self, detector: Detector | None = None, **node_kwargs: Any):
        """声明参数、初始化检测器和 ROS 2 通信对象."""
        super().__init__('fr_auto_stack_vision', **node_kwargs)

        self.declare_parameter('color_topic', DEFAULT_COLOR_TOPIC)
        self.declare_parameter('depth_topic', DEFAULT_DEPTH_TOPIC)
        self.declare_parameter('camera_info_topic', DEFAULT_INFO_TOPIC)
        self.declare_parameter('output_topic', DEFAULT_OUTPUT_TOPIC)
        self.declare_parameter('debug_image_topic', '~/debug_image')
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('target_frame', DEFAULT_TARGET_FRAME)
        self.declare_parameter('model_path', '')
        self.declare_parameter('target_class', DEFAULT_TARGET_CLASS)
        self.declare_parameter('confidence_threshold', 0.6)
        self.declare_parameter('iou_threshold', 0.7)
        self.declare_parameter('max_targets', 0)
        self.declare_parameter('device', 'auto')
        self.declare_parameter('detect_rate_hz', 2.0)
        self.declare_parameter('max_depth_m', 1.8)
        self.declare_parameter('min_depth_m', 0.1)
        self.declare_parameter('depth_window_px', 2)
        self.declare_parameter('sensor_qos_reliability', 'reliable')
        self.declare_parameter('max_sync_diff_sec', 0.25)
        self.declare_parameter('max_frame_age_sec', 1.0)
        self.declare_parameter('tf_timeout_sec', 0.05)
        self.declare_parameter('assumed_box_height_m', 0.10)
        self.declare_parameter('default_yaw_rad', 0.0)
        self.declare_parameter('stats_log_period_sec', 5.0)
        self.declare_parameter('estimate_bottle_axis', False)
        self.declare_parameter('bottle_require_table_plane', False)
        self.declare_parameter('bottle_table_plane', [0.0, 0.0, 0.0])
        self.declare_parameter('bottle_axis_height_m', 0.030)
        self.declare_parameter('bottle_border_px', 10)
        self.declare_parameter('quiet', False)
        self.declare_parameter('quiet_topic', '/fr_auto_stack_vision/set_quiet')

        self._color_topic = str(self.get_parameter('color_topic').value)
        self._depth_topic = str(self.get_parameter('depth_topic').value)
        self._camera_info_topic = str(
            self.get_parameter('camera_info_topic').value
        )
        self._output_topic = str(self.get_parameter('output_topic').value)
        self._debug_image_topic = str(
            self.get_parameter('debug_image_topic').value
        )
        self._debug_image_enabled = bool(
            self.get_parameter('publish_debug_image').value
        )
        self._target_frame = str(self.get_parameter('target_frame').value)
        self._model_path = str(self.get_parameter('model_path').value)
        self._target_class = str(self.get_parameter('target_class').value)
        self._confidence_threshold = float(
            self.get_parameter('confidence_threshold').value
        )
        self._iou_threshold = float(
            self.get_parameter('iou_threshold').value
        )
        self._max_targets = int(self.get_parameter('max_targets').value)
        self._device = str(self.get_parameter('device').value)
        self._detect_rate_hz = float(
            self.get_parameter('detect_rate_hz').value
        )
        self._max_depth_m = float(self.get_parameter('max_depth_m').value)
        self._min_depth_m = float(self.get_parameter('min_depth_m').value)
        self._depth_window_px = int(
            self.get_parameter('depth_window_px').value
        )
        self._sensor_qos_reliability = str(
            self.get_parameter('sensor_qos_reliability').value
        )
        self._max_sync_diff_sec = float(
            self.get_parameter('max_sync_diff_sec').value
        )
        self._max_frame_age_sec = float(
            self.get_parameter('max_frame_age_sec').value
        )
        self._tf_timeout_sec = float(
            self.get_parameter('tf_timeout_sec').value
        )
        self._assumed_box_height_m = float(
            self.get_parameter('assumed_box_height_m').value
        )
        self._default_yaw_rad = float(
            self.get_parameter('default_yaw_rad').value
        )
        self._stats_log_period_sec = float(
            self.get_parameter('stats_log_period_sec').value
        )
        self._estimate_bottle_axis = self.get_parameter('estimate_bottle_axis').value
        self._bottle_require_table_plane = bool(
            self.get_parameter('bottle_require_table_plane').value
        )
        self._bottle_table_plane = np.asarray(self.get_parameter('bottle_table_plane').value)
        self._bottle_axis_height_m = self.get_parameter('bottle_axis_height_m').value
        self._bottle_border_px = self.get_parameter('bottle_border_px').value
        self._quiet = bool(self.get_parameter('quiet').value)
        if self._estimate_bottle_axis:
            if (self._target_class != 'bottle' or self._target_frame != 'base_link'
                    or self._output_topic != BOTTLE_AXIS_TOPIC or self._confidence_threshold < 0.60
                    or not 0.015 <= self._bottle_axis_height_m <= 0.080
                    or self._bottle_border_px < 1):
                raise ValueError('瓶轴输出需要 base_link、瓶轴专用话题、有效瓶体参数与阈值 ≥ 0.60')
            if self._bottle_require_table_plane and (
                    self._bottle_table_plane.shape != (3,)
                    or not np.isfinite(self._bottle_table_plane).all()):
                raise ValueError('固定台面模式需要有效的 bottle_table_plane')

        self._detector_injected = detector is not None
        self._validate_parameters()

        if detector is not None:
            self._detector = detector
        else:
            target_classes = (
                {self._target_class} if self._target_class else None
            )
            self._detector = YoloDetector(
                model_path=self._model_path,
                confidence_threshold=self._confidence_threshold,
                iou_threshold=self._iou_threshold,
                device=self._device,
                target_classes=target_classes,
            )
            self.get_logger().info(
                f'已加载 YOLO 模型: {self._detector.model_path}，'
                f'推理设备: {self._detector.device}，目标类别: '
                f'{self._target_class or "(全部)"}，置信度阈值: '
                f'{self._confidence_threshold:.2f}，每帧最大目标数: '
                f'{self._max_targets if self._max_targets > 0 else "不限"}'
            )

        self._bridge = CvBridge()
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer,
            self,
        )

        self._color_image: np.ndarray | None = None
        self._color_header: Header | None = None
        self._depth_image: np.ndarray | None = None
        self._depth_header: Header | None = None
        self._intrinsics: tuple[float, float, float, float] | None = None
        self._camera_info_frame_id = ''
        self._last_processed_stamps: tuple[int, int] | None = None
        self._warned_encodings: set[str] = set()
        self._last_log_times: dict[str, float] = {}
        self._last_published_count: int | None = None
        self._stats = {
            'frames': 0,
            'frames_with_raw': 0,
            'frames_with_published': 0,
            'raw_boxes': 0,
            'published_boxes': 0,
            'depth_skips': 0,
            'tf_skips': 0,
            'confidence_min': math.inf,
            'confidence_max': -math.inf,
            'confidence_sum': 0.0,
            'inference_ms_sum': 0.0,
        }
        self._stats_started_at = time.monotonic()

        self.create_subscription(
            Image,
            self._color_topic,
            self._color_callback,
            make_sensor_qos(depth=1, reliability=self._sensor_qos_reliability),
        )
        self.create_subscription(
            Image,
            self._depth_topic,
            self._depth_callback,
            make_sensor_qos(depth=1, reliability=self._sensor_qos_reliability),
        )
        self.create_subscription(
            CameraInfo,
            self._camera_info_topic,
            self._camera_info_callback,
            make_sensor_qos(depth=5, reliability=self._sensor_qos_reliability),
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('quiet_topic').value),
            self._quiet_callback,
            make_detection_qos(),
        )

        self._detections_publisher = self.create_publisher(
            DetectedObjectArray,
            self._output_topic,
            make_detection_qos(),
        )
        self._debug_image_publisher = None
        if self._debug_image_enabled:
            self._debug_image_publisher = self.create_publisher(
                Image,
                self._debug_image_topic,
                make_detection_qos(),
            )

        self._timer = self.create_timer(
            1.0 / self._detect_rate_hz,
            self._process_latest_frame,
        )
        self.get_logger().info(
            f'视觉节点已启动：彩色={self._color_topic}，'
            f'深度={self._depth_topic}，内参={self._camera_info_topic}，'
            f'输出={self._output_topic}，目标坐标系={self._target_frame}'
        )

    def _validate_parameters(self) -> None:
        """校验节点参数，避免带着非法配置启动."""
        if not self._target_frame:
            raise ValueError('target_frame 不能为空')
        if not math.isfinite(self._detect_rate_hz) or (
            self._detect_rate_hz <= 0.0
        ):
            raise ValueError('detect_rate_hz 必须是大于 0 的有限数值')
        if not math.isfinite(self._confidence_threshold) or not (
            0.0 <= self._confidence_threshold <= 1.0
        ):
            raise ValueError('confidence_threshold 必须在 [0.0, 1.0] 之间')
        if not math.isfinite(self._iou_threshold) or not (
            0.0 <= self._iou_threshold <= 1.0
        ):
            raise ValueError('iou_threshold 必须在 [0.0, 1.0] 之间')
        if self._max_targets < 0:
            raise ValueError('max_targets 不能为负数')
        if not math.isfinite(self._min_depth_m) or (
            self._min_depth_m <= 0.0
        ):
            raise ValueError('min_depth_m 必须是大于 0 的有限数值')
        if not math.isfinite(self._max_depth_m) or (
            self._max_depth_m <= self._min_depth_m
        ):
            raise ValueError('max_depth_m 必须大于 min_depth_m')
        if not math.isfinite(self._assumed_box_height_m) or (
            self._assumed_box_height_m <= 0.0
        ):
            raise ValueError('assumed_box_height_m 必须是大于 0 的有限数值')
        if self._depth_window_px < 0:
            raise ValueError('depth_window_px 不能为负数')
        if self._sensor_qos_reliability not in (
            'reliable',
            'best_effort',
        ):
            raise ValueError(
                'sensor_qos_reliability 必须是 reliable 或 best_effort'
            )
        if not math.isfinite(self._default_yaw_rad):
            raise ValueError('default_yaw_rad 必须是有限数值')
        if (
            not math.isfinite(self._stats_log_period_sec)
            or self._stats_log_period_sec <= 0.0
        ):
            raise ValueError('stats_log_period_sec 必须是大于 0 的有限数值')
        if not self._model_path and not self._detector_injected:
            raise ValueError('必须通过 model_path 指定 YOLO 模型路径')

    def _log_throttled(
        self,
        key: str,
        message: str,
        period_sec: float = 3.0,
    ) -> None:
        """按 key 限制同类警告日志的频率."""
        if self._quiet:
            return
        now = time.monotonic()
        last_time = self._last_log_times.get(key, -math.inf)
        if now - last_time < period_sec:
            return
        self._last_log_times[key] = now
        self.get_logger().warn(message)

    def _quiet_callback(self, message: Bool) -> None:
        """接收静默开关：任务 Action 下发后关闭视觉提醒."""
        self._quiet = bool(message.data)

    def _color_callback(self, message: Image) -> None:
        """缓存最新彩色图像和 Header."""
        try:
            image = self._bridge.imgmsg_to_cv2(
                message,
                desired_encoding='bgr8',
            )
        except CvBridgeError as exc:
            self.get_logger().error(f'彩色图像转换失败: {exc}')
            return
        self._color_image = image
        self._color_header = message.header

    def _depth_callback(self, message: Image) -> None:
        """缓存最新对齐深度图并统一换算为米."""
        try:
            if message.encoding == '16UC1':
                depth_raw = self._bridge.imgmsg_to_cv2(
                    message,
                    desired_encoding='passthrough',
                )
                depth_m = depth_raw.astype(np.float32) * 0.001
            elif message.encoding == '32FC1':
                depth_m = self._bridge.imgmsg_to_cv2(
                    message,
                    desired_encoding='passthrough',
                ).astype(np.float32, copy=False)
            else:
                if message.encoding not in self._warned_encodings:
                    self._warned_encodings.add(message.encoding)
                    self.get_logger().warn(
                        f'不支持的深度编码: {message.encoding}'
                    )
                return
        except CvBridgeError as exc:
            self.get_logger().error(f'深度图像转换失败: {exc}')
            return
        self._depth_image = depth_m
        self._depth_header = message.header

    def _camera_info_callback(self, message: CameraInfo) -> None:
        """读取相机内参，校验后缓存."""
        if len(message.k) < 9:
            self._log_throttled('camera_info', 'CameraInfo.k 长度不足 9')
            return
        fx = float(message.k[0])
        fy = float(message.k[4])
        cx = float(message.k[2])
        cy = float(message.k[5])
        if not all(math.isfinite(value) for value in (fx, fy, cx, cy)):
            self._log_throttled('camera_info', 'CameraInfo 内参包含非有限数值')
            return
        if fx <= 0.0 or fy <= 0.0:
            self._log_throttled('camera_info', 'CameraInfo 焦距必须大于 0')
            return
        self._intrinsics = (fx, fy, cx, cy)
        self._camera_info_frame_id = message.header.frame_id

    def _process_latest_frame(self) -> None:
        """按定时器处理最新一帧：检测、测距、TF 变换和发布."""
        if (
            self._color_image is None
            or self._color_header is None
            or self._depth_image is None
            or self._depth_header is None
            or self._intrinsics is None
        ):
            self._log_throttled(
                'waiting',
                '等待相机数据：需要彩色图、对齐深度图和 CameraInfo',
            )
            return

        color_header = self._color_header
        depth_header = self._depth_header
        color_stamp_ns = stamp_to_nanoseconds(color_header.stamp)
        depth_stamp_ns = stamp_to_nanoseconds(depth_header.stamp)
        max_sync_diff_ns = int(self._max_sync_diff_sec * 1e9)
        if abs(color_stamp_ns - depth_stamp_ns) > max_sync_diff_ns:
            return

        now_ns = self.get_clock().now().nanoseconds
        if now_ns - color_stamp_ns > int(self._max_frame_age_sec * 1e9):
            self._log_throttled('stale', '最新相机帧已过期，跳过处理')
            return
        frame_stamps = (color_stamp_ns, depth_stamp_ns)
        if frame_stamps == self._last_processed_stamps:
            return

        source_frame = color_header.frame_id
        if not source_frame:
            self._log_throttled('frame_id', '彩色图 Header.frame_id 为空')
            return
        if not self._target_frame:
            self._log_throttled('target_frame', 'target_frame 为空')
            return

        color_image = self._color_image
        depth_image = self._depth_image
        fx, fy, cx, cy = self._intrinsics

        inference_start = time.perf_counter()
        try:
            detections = limit_detections_by_confidence(
                self._detector.detect(color_image),
                0 if self._estimate_bottle_axis else self._max_targets,
            )
        except Exception as exc:  # noqa: BLE001
            self._log_throttled(
                'detector',
                f'检测器推理失败: {exc}',
            )
            return
        inference_ms = (time.perf_counter() - inference_start) * 1000.0

        output_header = Header()
        output_header.stamp = color_header.stamp
        output_header.frame_id = self._target_frame

        objects: list[DetectedObject] = []
        published_ids: set[str] = set()
        candidates = detections
        if self._estimate_bottle_axis:
            candidates = [item for item in detections if item.class_name == 'bottle'
                          and item.confidence >= self._confidence_threshold]
            if len(candidates) > 1:
                self._log_throttled('bottle_axis', '多个瓶体候选，拒绝发布抓取目标')
                candidates = []
        for index, detection in enumerate(candidates):
            self._update_confidence_stats(detection.confidence)
            if self._estimate_bottle_axis:
                try:
                    if depth_image.shape != color_image.shape[:2]:
                        raise ValueError('彩色图与对齐深度尺寸不同')
                    transform = self._lookup_base_transform(
                        source_frame, color_header.stamp,
                    )
                    q = transform.rotation
                    t = transform.translation
                    if self._bottle_require_table_plane:
                        axis = estimate_bottle_axis(
                            depth_image, detection.bbox_xyxy, self._intrinsics,
                            [q.x, q.y, q.z, q.w], [t.x, t.y, t.z],
                            self._bottle_table_plane,
                            self._bottle_axis_height_m,
                            (self._min_depth_m, self._max_depth_m),
                            self._bottle_border_px,
                        )
                    else:
                        axis = estimate_bottle_axis_free(
                            depth_image, detection.bbox_xyxy, self._intrinsics,
                            [q.x, q.y, q.z, q.w], [t.x, t.y, t.z],
                            self._bottle_axis_height_m,
                            (self._min_depth_m, self._max_depth_m),
                            self._bottle_border_px,
                        )
                    x, y, z = map(float, axis.center_m)
                    sx, sy, sz = map(float, axis.size_m)
                    if axis.upright:
                        # 长轴（局部 +X）指向基座 +Z，夹爪按顶部竖直抓取。
                        half = math.sqrt(0.5)
                        orientation = Quaternion(
                            x=0.0, y=-half, z=0.0, w=half,
                        )
                    else:
                        orientation = yaw_to_quaternion(axis.yaw_rad)
                    pose = make_top_face_pose(
                        Point(x=x, y=y, z=z), orientation,
                    )
                    objects.append(make_detected_object(
                        header=output_header, object_id=f'bottle-{index}', class_name='bottle',
                        pose=pose, size=Vector3(x=sx, y=sy, z=sz), confidence=detection.confidence,
                    ))
                except (ValueError, np.linalg.LinAlgError, tf2_ros.TransformException) as exc:
                    self._log_throttled('bottle_axis', f'瓶轴观测拒绝：{exc}')
                continue

            centroid = detection.bbox_center
            if detection.mask_xy is not None:
                mask_point = mask_centroid(detection.mask_xy)
                if mask_point is not None:
                    centroid = mask_point
            u, v = centroid

            depth_m = sample_depth(
                depth_image,
                u,
                v,
                self._depth_window_px,
            )
            if depth_m is None or not (
                self._min_depth_m <= depth_m <= self._max_depth_m
            ):
                self._stats['depth_skips'] += 1
                continue

            try:
                optical_point = pixel_to_optical_point(
                    u=u,
                    v=v,
                    depth_m=depth_m,
                    fx=fx,
                    fy=fy,
                    cx=cx,
                    cy=cy,
                )
                if self._target_frame == source_frame:
                    target_point = optical_point
                else:
                    transform = self._tf_buffer.lookup_transform(
                        self._target_frame,
                        source_frame,
                        Time.from_msg(color_header.stamp),
                        timeout=Duration(seconds=self._tf_timeout_sec),
                    )
                    target_point = transform_point(
                        optical_point,
                        transform,
                    )
                pose = make_top_face_pose(
                    target_point,
                    yaw_to_quaternion(self._default_yaw_rad),
                )
                size = estimate_object_size(
                    detection,
                    depth_m,
                    fx,
                    fy,
                    self._assumed_box_height_m,
                )
                object_id = f'{detection.class_name}-{index}'
                if object_id in published_ids:
                    object_id = f'{object_id}-{len(published_ids)}'
                published_ids.add(object_id)
                objects.append(
                    make_detected_object(
                        header=output_header,
                        object_id=object_id,
                        class_name=detection.class_name,
                        pose=pose,
                        size=size,
                        confidence=detection.confidence,
                    )
                )
            except Exception as exc:  # noqa: BLE001
                self._stats['tf_skips'] += 1
                self._log_throttled(
                    'transform',
                    f'TF 查询或消息构造失败: {exc}',
                )
                continue

        message = make_detected_object_array(output_header, objects)
        self._detections_publisher.publish(message)
        self._last_processed_stamps = frame_stamps
        self._update_inference_stats(
            raw_detection_count=len(detections),
            published_count=len(objects),
            inference_ms=inference_ms,
        )
        self._log_frame_summary(detections, objects, inference_ms)
        if self._debug_image_publisher is not None:
            self._publish_debug_frame(
                color_image,
                detections,
                color_header,
            )

    def _update_confidence_stats(self, confidence: float) -> None:
        """累计置信度统计."""
        self._stats['raw_boxes'] += 1
        self._stats['confidence_min'] = min(
            self._stats['confidence_min'],
            confidence,
        )
        self._stats['confidence_max'] = max(
            self._stats['confidence_max'],
            confidence,
        )
        self._stats['confidence_sum'] += confidence

    def _lookup_base_transform(self, source_frame: str, stamp: Any) -> Any:
        """查询 base_link 到相机坐标系的变换，时间戳超前时退回最新 TF."""
        try:
            return self._tf_buffer.lookup_transform(
                'base_link', source_frame, Time.from_msg(stamp),
                timeout=Duration(seconds=self._tf_timeout_sec),
            ).transform
        except tf2_ros.ExtrapolationException:
            return self._tf_buffer.lookup_transform(
                'base_link', source_frame, Time(),
                timeout=Duration(seconds=self._tf_timeout_sec),
            ).transform

    def _update_inference_stats(
        self,
        raw_detection_count: int,
        published_count: int,
        inference_ms: float,
    ) -> None:
        """累计帧数、发布数量和推理耗时."""
        self._stats['frames'] += 1
        if raw_detection_count > 0:
            self._stats['frames_with_raw'] += 1
        if published_count > 0:
            self._stats['frames_with_published'] += 1
        self._stats['published_boxes'] += published_count
        self._stats['inference_ms_sum'] += inference_ms

    def _log_frame_summary(
        self,
        detections: list[Detection],
        objects: list[DetectedObject],
        inference_ms: float,
    ) -> None:
        """仅在发布状态变化时输出摘要；周期统计降为 debug 避免刷屏."""
        del inference_ms
        published = len(objects)
        if self._quiet:
            self._last_published_count = published
            return
        if published != self._last_published_count:
            detail = ', '.join(
                f'{item.class_name}:{item.confidence:.3f}'
                for item in detections[:5]
            )
            if published > 0:
                self.get_logger().info(
                    f'视觉：已发布 {published} 个抓取目标（{detail}）'
                )
            elif detections:
                self.get_logger().warning(
                    f'视觉：检测到 {len(detections)} 个目标但未发布抓取点'
                    f'（{detail}）'
                )
            else:
                self.get_logger().info('视觉：当前帧未检测到目标')
            self._last_published_count = published

        now = time.monotonic()
        elapsed = now - self._stats_started_at
        if elapsed < self._stats_log_period_sec:
            return

        frames = self._stats['frames']
        raw_boxes = self._stats['raw_boxes']
        if raw_boxes > 0:
            conf_min = self._stats['confidence_min']
            conf_max = self._stats['confidence_max']
            conf_avg = self._stats['confidence_sum'] / raw_boxes
            conf_text = (
                f'min={conf_min:.3f}, max={conf_max:.3f}, '
                f'avg={conf_avg:.3f}'
            )
        else:
            conf_text = '无检测框'

        fps = frames / elapsed if elapsed > 0.0 else 0.0
        avg_inference = (
            self._stats['inference_ms_sum'] / frames
            if frames > 0
            else 0.0
        )
        self.get_logger().debug(
            f'检测统计（{elapsed:.1f}s）：处理帧={frames}，'
            f'有检测帧={self._stats["frames_with_raw"]}，'
            f'已发布帧={self._stats["frames_with_published"]}，'
            f'原始检测框={raw_boxes}，已发布目标='
            f'{self._stats["published_boxes"]}，置信度[{conf_text}]，'
            f'平均推理={avg_inference:.1f}ms，处理频率={fps:.2f}Hz，'
            f'深度无效={self._stats["depth_skips"]}，'
            f'TF/构造失败={self._stats["tf_skips"]}'
        )
        self._reset_stats()

    def _reset_stats(self) -> None:
        """重置周期统计窗口."""
        self._stats = {
            'frames': 0,
            'frames_with_raw': 0,
            'frames_with_published': 0,
            'raw_boxes': 0,
            'published_boxes': 0,
            'depth_skips': 0,
            'tf_skips': 0,
            'confidence_min': math.inf,
            'confidence_max': -math.inf,
            'confidence_sum': 0.0,
            'inference_ms_sum': 0.0,
        }
        self._stats_started_at = time.monotonic()

    def _publish_debug_frame(
        self,
        color_image: np.ndarray,
        detections: list[Detection],
        color_header: Header,
    ) -> None:
        """在原图上绘制检测框并发布调试图像."""
        debug_image = color_image.copy()
        for detection in detections:
            x1, y1, x2, y2 = (
                int(round(value)) for value in detection.bbox_xyxy
            )
            cv2.rectangle(debug_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
            label = (
                f'{detection.class_name} '
                f'{detection.confidence:.2f}'
            )
            cv2.putText(
                debug_image,
                label,
                (x1, max(20, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )
        try:
            debug_message = self._bridge.cv2_to_imgmsg(
                debug_image,
                encoding='bgr8',
            )
            debug_message.header = color_header
            self._debug_image_publisher.publish(debug_message)
        except (CvBridgeError, AttributeError) as exc:
            self._log_throttled('debug_image', f'调试图像发布失败: {exc}')


def main(args: list[str] | None = None) -> None:
    """启动真实相机视觉节点."""
    rclpy.init(args=args)
    node = None
    try:
        node = VisionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
