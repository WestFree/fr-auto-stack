"""阶段 2 的 CPU 模拟视觉节点，用于离线验证 ROS 2 发布链路."""

import math

from fr_auto_stack_interfaces.msg import DetectedObject, DetectedObjectArray
from geometry_msgs.msg import Point, Vector3
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Header

from fr_auto_stack_vision.geometry import (
    make_detected_object,
    make_detected_object_array,
    make_top_face_pose,
    yaw_to_quaternion,
)


DEFAULT_TOPIC = '/vision/detected_objects'
DEFAULT_FRAME_ID = 'base_link'
DEFAULT_PUBLISH_RATE_HZ = 2.0


def make_detection_qos() -> QoSProfile:
    """返回检测结果话题约定的 QoS 配置."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def build_mock_objects(header: Header) -> list[DetectedObject]:
    """构造两个合成箱子检测结果，供离线链路测试使用."""
    specifications = (
        (
            'mock-box-0',
            (0.50, -0.10, 0.80),
            0.0,
            (0.30, 0.20, 0.15),
            0.95,
        ),
        (
            'mock-box-1',
            (0.50, 0.15, 0.80),
            math.pi / 2.0,
            (0.30, 0.20, 0.15),
            0.90,
        ),
    )

    objects = []
    for object_id, center, yaw_rad, dimensions, confidence in specifications:
        pose = make_top_face_pose(
            Point(x=center[0], y=center[1], z=center[2]),
            yaw_to_quaternion(yaw_rad),
        )
        size = Vector3(
            x=dimensions[0],
            y=dimensions[1],
            z=dimensions[2],
        )
        objects.append(
            make_detected_object(
                header=header,
                object_id=object_id,
                class_name='carton',
                pose=pose,
                size=size,
                confidence=confidence,
            )
        )
    return objects


class MockVisionNode(Node):
    """发布合成检测结果的模拟视觉节点."""

    def __init__(self):
        """初始化节点参数、发布者和发布定时器."""
        super().__init__('fr_auto_stack_mock_vision')

        self.declare_parameter('output_topic', DEFAULT_TOPIC)
        self.declare_parameter('frame_id', DEFAULT_FRAME_ID)
        self.declare_parameter('publish_rate_hz', DEFAULT_PUBLISH_RATE_HZ)

        self._output_topic = str(
            self.get_parameter('output_topic').value
        )
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._publish_rate_hz = float(
            self.get_parameter('publish_rate_hz').value
        )

        if not self._output_topic:
            raise ValueError('output_topic 不能为空')
        if not self._frame_id:
            raise ValueError('frame_id 不能为空')
        if (
            not math.isfinite(self._publish_rate_hz)
            or self._publish_rate_hz <= 0.0
        ):
            raise ValueError('publish_rate_hz 必须是大于 0 的有限数值')

        self._publisher = self.create_publisher(
            DetectedObjectArray,
            self._output_topic,
            make_detection_qos(),
        )
        self._published_once = False
        self._timer = self.create_timer(
            1.0 / self._publish_rate_hz,
            self._publish_frame,
        )

    def _publish_frame(self):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self._frame_id

        objects = build_mock_objects(header)
        message = make_detected_object_array(header, objects)
        self._publisher.publish(message)

        if not self._published_once:
            self.get_logger().info(
                f'模拟视觉节点开始向 {self._output_topic} 发布'
                f' {len(message.objects)} 个检测目标'
            )
            self._published_once = True


def main(args=None):
    """启动模拟视觉节点的可执行入口."""
    rclpy.init(args=args)
    node = None
    try:
        node = MockVisionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
