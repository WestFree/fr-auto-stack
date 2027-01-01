"""真实视觉节点的合成帧集成测试与纯函数测试."""

import time

from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Header

from fr_auto_stack_interfaces.msg import DetectedObjectArray
from fr_auto_stack_vision.detector import Detection
from fr_auto_stack_vision.vision_node import (
    VisionNode,
    estimate_object_size,
    limit_detections_by_confidence,
    mask_centroid,
    sample_depth,
)
from tf2_ros import StaticTransformBroadcaster


class _FakeDetector:
    def __init__(self, first_detections):
        self._first_detections = first_detections
        self._called = False

    def detect(self, image_bgr):
        if not self._called:
            self._called = True
            return list(self._first_detections)
        return []


def test_depth_and_mask_helpers():
    """深度采样、掩码质心和尺寸估算应满足几何约定."""
    depth = np.zeros((5, 5), dtype=np.float32)
    depth[2, 2] = 1.0
    depth[2, 3] = 2.0
    assert sample_depth(depth, 2.2, 2.0, 1) == pytest.approx(1.5)
    assert sample_depth(depth, 0.0, 0.0, 0) is None

    centroid = mask_centroid(
        ((50.0, 60.0), (150.0, 60.0), (150.0, 140.0), (50.0, 140.0))
    )
    assert centroid is not None
    assert centroid[0] == pytest.approx(100.0)
    assert centroid[1] == pytest.approx(100.0)

    size = estimate_object_size(
        Detection('carton', 0.91, (0.0, 0.0, 100.0, 80.0)),
        depth_m=1.0,
        fx=500.0,
        fy=250.0,
        assumed_height_m=0.10,
    )
    assert size.x == pytest.approx(0.32)
    assert size.y == pytest.approx(0.20)
    assert size.z == pytest.approx(0.10)


def test_limit_detections_by_confidence_keeps_best_target():
    """max_targets 应限制每帧目标数，并优先保留最高置信度目标."""
    detections = [
        Detection('bottle', 0.72, (0.0, 0.0, 20.0, 20.0)),
        Detection('bottle', 0.96, (10.0, 10.0, 40.0, 40.0)),
        Detection('bottle', 0.88, (20.0, 20.0, 50.0, 50.0)),
    ]

    limited = limit_detections_by_confidence(detections, 1)
    assert len(limited) == 1
    assert limited[0].confidence == pytest.approx(0.96)

    unlimited = limit_detections_by_confidence(detections, 0)
    assert [item.confidence for item in unlimited] == pytest.approx(
        [0.96, 0.88, 0.72]
    )

    with pytest.raises(ValueError):
        limit_detections_by_confidence(detections, -1)


def test_bottle_axis_topic_reports_center_and_accepts_cropped_frame():
    """专用话题发布瓶轴中心；贴边裁切的帧也发布可抓取目标。"""
    rclpy.init()
    receiver = Node('bottle_axis_receiver')
    topic = '/vision/bottle_axis'
    received = []
    receiver.create_subscription(DetectedObjectArray, topic, received.append, 10)
    fake = _FakeDetector([Detection('bottle', 0.83, (70.0, 93.0, 250.0, 148.0))])
    vision = VisionNode(detector=fake, parameter_overrides=[
        Parameter('target_class', value='bottle'), Parameter('output_topic', value=topic),
        Parameter('estimate_bottle_axis', value=True),
        Parameter('bottle_table_plane', value=[0.0, 0.0, -0.55]),
        Parameter('publish_debug_image', value=False),
    ])
    executor = SingleThreadedExecutor()
    executor.add_node(receiver)
    executor.add_node(vision)
    try:
        deadline = time.monotonic() + 3.0
        while not vision.count_subscribers(topic) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        stamp = vision.get_clock().now().to_msg()
        frame = 'camera_color_optical_frame'
        tf = TransformStamped(
            header=Header(stamp=stamp, frame_id='base_link'), child_frame_id=frame,
        )
        tf.transform.rotation.x = 1.0
        tf.transform.rotation.w = 0.0
        tf.transform.translation.z = 0.05
        vision._tf_buffer.set_transform_static(tf, 'test')
        vision._intrinsics = (450.0, 450.0, 160.0, 120.0)
        vision._color_image = np.zeros((240, 320, 3), dtype=np.uint8)
        vision._depth_image = np.full((240, 320), 0.600, dtype=np.float32)
        vision._depth_image[100:140, 77:243] = 0.527
        for index in range(2):
            if index:
                vision._detector = _FakeDetector([
                    Detection('bottle', 0.95, (0.0, 93.0, 250.0, 148.0)),
                ])
            header = Header(stamp=vision.get_clock().now().to_msg(), frame_id=frame)
            vision._color_header = header
            vision._depth_header = header
            vision._process_latest_frame()
            deadline = time.monotonic() + 2.0
            while len(received) <= index and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.02)
            assert len(received) > index
            assert received[index].header.stamp == header.stamp
        assert received[0].header.frame_id == 'base_link' and len(received[0].objects) == 1
        assert received[0].objects[0].pose.position.z == pytest.approx(-0.520, abs=0.002)
        assert len(received[1].objects) == 1
        assert received[1].objects[0].pose.position.z == pytest.approx(-0.520, abs=0.002)
    finally:
        executor.remove_node(vision)
        executor.remove_node(receiver)
        executor.shutdown()
        vision.destroy_node()
        receiver.destroy_node()
        rclpy.try_shutdown()


def test_vision_node_publishes_detection_and_empty_frame():
    """合成彩色/深度/内参应能产生检测消息，并在无目标时发布空数组."""
    rclpy.init()
    bridge = CvBridge()
    broadcaster_node = Node('test_vision_tf_broadcaster')
    driver_node = Node('test_vision_frame_driver')
    receiver_node = Node('test_vision_receiver')

    static_broadcaster = StaticTransformBroadcaster(broadcaster_node)
    transform = TransformStamped()
    transform.header.stamp = broadcaster_node.get_clock().now().to_msg()
    transform.header.frame_id = 'base_link'
    transform.child_frame_id = 'camera_color_optical_frame'
    transform.transform.translation.x = 0.5
    transform.transform.translation.y = 0.0
    transform.transform.translation.z = 1.0
    transform.transform.rotation.w = 1.0
    static_broadcaster.sendTransform(transform)

    color_publisher = driver_node.create_publisher(Image, '/test/color', 10)
    depth_publisher = driver_node.create_publisher(Image, '/test/depth', 10)
    info_publisher = driver_node.create_publisher(
        CameraInfo,
        '/test/info',
        10,
    )

    received = []
    receiver_node.create_subscription(
        DetectedObjectArray,
        '/test/detections',
        received.append,
        10,
    )
    debug_images = []
    receiver_node.create_subscription(
        Image,
        '/test/debug_image',
        debug_images.append,
        10,
    )

    fake_detector = _FakeDetector([
        Detection(
            class_name='carton',
            confidence=0.91,
            bbox_xyxy=(100.0, 100.0, 200.0, 180.0),
        )
    ])
    parameter_overrides = [
        Parameter('color_topic', Parameter.Type.STRING, '/test/color'),
        Parameter('depth_topic', Parameter.Type.STRING, '/test/depth'),
        Parameter('camera_info_topic', Parameter.Type.STRING, '/test/info'),
        Parameter('output_topic', Parameter.Type.STRING, '/test/detections'),
        Parameter(
            'debug_image_topic',
            Parameter.Type.STRING,
            '/test/debug_image',
        ),
        Parameter('publish_debug_image', Parameter.Type.BOOL, True),
        Parameter('detect_rate_hz', Parameter.Type.DOUBLE, 20.0),
        Parameter('max_frame_age_sec', Parameter.Type.DOUBLE, 5.0),
        Parameter('stats_log_period_sec', Parameter.Type.DOUBLE, 100.0),
    ]
    vision_node = VisionNode(
        detector=fake_detector,
        parameter_overrides=parameter_overrides,
    )

    executor = SingleThreadedExecutor()
    for node in (broadcaster_node, driver_node, receiver_node, vision_node):
        executor.add_node(node)

    try:
        for _ in range(10):
            executor.spin_once(timeout_sec=0.05)

        color_image = np.zeros((480, 640, 3), dtype=np.uint8)
        depth_image = np.full((480, 640), 1000, dtype=np.uint16)

        deadline = time.monotonic() + 6.0
        while len(received) < 2 and time.monotonic() < deadline:
            stamp = vision_node.get_clock().now().to_msg()

            color_message = bridge.cv2_to_imgmsg(color_image, encoding='bgr8')
            color_message.header.stamp = stamp
            color_message.header.frame_id = 'camera_color_optical_frame'
            color_publisher.publish(color_message)

            depth_message = bridge.cv2_to_imgmsg(
                depth_image,
                encoding='16UC1',
            )
            depth_message.header.stamp = stamp
            depth_message.header.frame_id = 'camera_color_optical_frame'
            depth_publisher.publish(depth_message)

            info_message = CameraInfo()
            info_message.header.stamp = stamp
            info_message.header.frame_id = 'camera_color_optical_frame'
            info_message.width = 640
            info_message.height = 480
            info_message.k = [
                500.0, 0.0, 320.0,
                0.0, 500.0, 240.0,
                0.0, 0.0, 1.0,
            ]
            info_publisher.publish(info_message)

            executor.spin_once(timeout_sec=0.1)

        assert len(received) >= 2
        detected_message = received[0]
        assert detected_message.header.frame_id == 'base_link'
        assert len(detected_message.objects) == 1

        detected_object = detected_message.objects[0]
        assert detected_object.object_id == 'carton-0'
        assert detected_object.class_name == 'carton'
        assert detected_object.confidence == pytest.approx(0.91)
        assert detected_object.pose.position.x == pytest.approx(0.16)
        assert detected_object.pose.position.y == pytest.approx(-0.20)
        assert detected_object.pose.position.z == pytest.approx(2.0)
        assert detected_object.size.x == pytest.approx(0.20)
        assert detected_object.size.y == pytest.approx(0.16)
        assert detected_object.size.z == pytest.approx(0.10)
        assert detected_object.pose.orientation.w == pytest.approx(1.0)

        empty_message = received[1]
        assert empty_message.header.frame_id == 'base_link'
        assert len(empty_message.objects) == 0
        assert debug_images
        assert debug_images[0].header.frame_id == 'camera_color_optical_frame'
    finally:
        for node in (broadcaster_node, driver_node, receiver_node, vision_node):
            executor.remove_node(node)
        vision_node.destroy_node()
        receiver_node.destroy_node()
        driver_node.destroy_node()
        broadcaster_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_vision_node_quiet_switch_stops_reminders():
    """行动下发后通过 set_quiet 让视觉节点进入静默模式."""
    rclpy.init()
    publisher_node = Node('quiet_switch_publisher')
    publisher = publisher_node.create_publisher(
        Bool, '/fr_auto_stack_vision/set_quiet', 1,
    )
    vision = VisionNode(
        detector=_FakeDetector([]),
        parameter_overrides=[Parameter('publish_debug_image', value=False)],
    )
    executor = SingleThreadedExecutor()
    executor.add_node(publisher_node)
    executor.add_node(vision)
    try:
        deadline = time.monotonic() + 3.0
        while (
            vision.count_subscribers('/fr_auto_stack_vision/set_quiet') < 1
            and time.monotonic() < deadline
        ):
            executor.spin_once(timeout_sec=0.02)
        assert vision.count_subscribers('/fr_auto_stack_vision/set_quiet') >= 1
        publisher.publish(Bool(data=True))
        deadline = time.monotonic() + 3.0
        while not vision._quiet and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert vision._quiet is True
    finally:
        executor.remove_node(vision)
        executor.remove_node(publisher_node)
        executor.shutdown()
        vision.destroy_node()
        publisher_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
