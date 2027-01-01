"""发布 flange 到相机光学坐标系的 eye-in-hand 静态 TF."""

from __future__ import annotations

import sys

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from fr_auto_stack_bringup.eye_in_hand_config import (
    EyeInHandConfig,
    EyeInHandConfigError,
    load_eye_in_hand_config,
    quality_warning,
)
from fr_auto_stack_bringup.transform_config import (
    rotation_matrix_to_quaternion,
)


def make_static_transform(
    config: EyeInHandConfig,
    stamp: Time,
) -> TransformStamped:
    """把 eye-in-hand 配置转换为 flange 父节点的 TransformStamped."""
    quaternion_x, quaternion_y, quaternion_z, quaternion_w = (
        rotation_matrix_to_quaternion(config.rotation_matrix)
    )
    transform = TransformStamped()
    transform.header.stamp = stamp
    transform.header.frame_id = config.parent_frame
    transform.child_frame_id = config.child_frame
    transform.transform.translation.x = float(config.translation_m[0])
    transform.transform.translation.y = float(config.translation_m[1])
    transform.transform.translation.z = float(config.translation_m[2])
    transform.transform.rotation.x = quaternion_x
    transform.transform.rotation.y = quaternion_y
    transform.transform.rotation.z = quaternion_z
    transform.transform.rotation.w = quaternion_w
    return transform


class EyeInHandTfPublisher(Node):
    """读取 eye-in-hand 站点配置并发布一次静态 TF 的节点."""

    def __init__(self) -> None:
        """声明参数、加载配置、记录质量提示并发布静态 TF."""
        super().__init__('eye_in_hand_tf_publisher')
        self.declare_parameter('site_config', '')
        site_config_path = str(
            self.get_parameter('site_config').value
        ).strip()
        if not site_config_path:
            raise EyeInHandConfigError(
                '必须通过 site_config 指定 eye-in-hand 站点配置'
            )
        self.config = load_eye_in_hand_config(site_config_path)
        warning = quality_warning(self.config)
        if warning is None:
            self.get_logger().info(
                'eye-in-hand 标定质量状态: quality_passed=true, '
                f'acceptance_status={self.config.metadata.acceptance_status}'
            )
        else:
            self.get_logger().warning(warning)
        transform = make_static_transform(
            self.config,
            self.get_clock().now().to_msg(),
        )
        self._broadcaster = StaticTransformBroadcaster(self)
        self._broadcaster.sendTransform(transform)
        self.get_logger().info(
            '已发布静态 TF: '
            f'{self.config.parent_frame} -> {self.config.child_frame}'
        )


def main(args: list[str] | None = None) -> int:
    """启动静态 TF 发布节点；配置非法时返回非零退出码."""
    rclpy.init(args=args)
    node: EyeInHandTfPublisher | None = None
    exit_code = 0
    try:
        node = EyeInHandTfPublisher()
        rclpy.spin(node)
    except EyeInHandConfigError as exc:
        print(
            f'[ERROR] eye-in-hand 静态 TF 配置错误: {exc}',
            file=sys.stderr,
        )
        exit_code = 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
