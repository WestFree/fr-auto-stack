"""模拟视觉节点的 CPU 发布/订阅集成测试."""

import math
import time

import pytest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from fr_auto_stack_interfaces.msg import DetectedObjectArray
from fr_auto_stack_vision.mock_vision_node import MockVisionNode


def test_mock_vision_node_publishes_valid_detection_array():
    """节点发布的消息应满足接口契约，并可被另一个节点收到."""
    rclpy.init()
    vision_node = MockVisionNode()
    receiver = Node('test_detection_receiver')
    received = []
    receiver.create_subscription(
        DetectedObjectArray,
        '/vision/detected_objects',
        received.append,
        10,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(vision_node)
    executor.add_node(receiver)

    try:
        deadline = time.monotonic() + 5.0
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)

        assert received, '5 秒内没有收到模拟视觉检测消息'
        message = received[0]

        assert message.header.frame_id == 'base_link'
        assert (
            message.header.stamp.sec > 0
            or message.header.stamp.nanosec > 0
        )
        assert len(message.objects) == 2
        assert [obj.object_id for obj in message.objects] == [
            'mock-box-0',
            'mock-box-1',
        ]

        for object_msg in message.objects:
            assert object_msg.header.frame_id == message.header.frame_id
            assert object_msg.header.stamp.sec == message.header.stamp.sec
            assert (
                object_msg.header.stamp.nanosec
                == message.header.stamp.nanosec
            )
            assert object_msg.class_name == 'carton'
            assert object_msg.size.x == pytest.approx(0.30)
            assert object_msg.size.y == pytest.approx(0.20)
            assert object_msg.size.z == pytest.approx(0.15)
            assert 0.0 <= object_msg.confidence <= 1.0

            orientation = object_msg.pose.orientation
            norm = math.sqrt(
                orientation.x * orientation.x
                + orientation.y * orientation.y
                + orientation.z * orientation.z
                + orientation.w * orientation.w
            )
            assert norm == pytest.approx(1.0)

        first = message.objects[0]
        assert first.pose.position.x == pytest.approx(0.50)
        assert first.pose.position.y == pytest.approx(-0.10)
        assert first.pose.position.z == pytest.approx(0.80)
        assert first.pose.orientation.z == pytest.approx(0.0, abs=1e-9)
        assert first.pose.orientation.w == pytest.approx(1.0)

        second = message.objects[1]
        assert second.pose.orientation.z == pytest.approx(math.sqrt(0.5))
        assert second.pose.orientation.w == pytest.approx(math.sqrt(0.5))
    finally:
        executor.remove_node(vision_node)
        executor.remove_node(receiver)
        vision_node.destroy_node()
        receiver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
