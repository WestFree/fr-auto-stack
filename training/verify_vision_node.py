#!/usr/bin/env python3
"""订阅真实视觉节点输出，验收连续单目标帧并保存调试图和统计结果."""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import statistics
import time
from typing import Any

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image

from fr_auto_stack_interfaces.msg import DetectedObjectArray


def parse_args() -> argparse.Namespace:
    """解析实时验收参数."""
    parser = argparse.ArgumentParser(description='视觉节点实时验收')
    parser.add_argument('--class-name', default='bottle', help='目标类别名')
    parser.add_argument('--frames', type=int, default=40, help='连续帧数')
    parser.add_argument(
        '--min-confidence',
        type=float,
        default=0.9,
        help='最低置信度',
    )
    parser.add_argument(
        '--detections-topic',
        default='/vision/detected_objects',
        help='DetectedObjectArray 话题',
    )
    parser.add_argument(
        '--color-topic',
        default='/camera/camera/color/image_raw',
        help='原始彩色图话题，用于核对 Header',
    )
    parser.add_argument(
        '--debug-topic',
        default='/fr_auto_stack_vision/debug_image',
        help='视觉节点调试图话题',
    )
    parser.add_argument(
        '--target-frame',
        default='camera_color_optical_frame',
        help='要求的输出坐标系',
    )
    parser.add_argument(
        '--min-depth',
        type=float,
        default=0.1,
        help='允许的最小 z 深度（米）',
    )
    parser.add_argument(
        '--max-depth',
        type=float,
        default=1.8,
        help='允许的最大 z 深度（米）',
    )
    parser.add_argument(
        '--max-x-range',
        type=float,
        default=0.05,
        help='连续帧 x 极差上限（米）',
    )
    parser.add_argument(
        '--max-y-range',
        type=float,
        default=0.05,
        help='连续帧 y 极差上限（米）',
    )
    parser.add_argument(
        '--max-z-range',
        type=float,
        default=0.03,
        help='连续帧 z 极差上限（米）',
    )
    parser.add_argument(
        '--timeout',
        type=float,
        default=90.0,
        help='等待连续帧的最长秒数',
    )
    parser.add_argument(
        '--warmup-sec',
        type=float,
        default=1.5,
        help='启动后忽略消息的预热秒数',
    )
    parser.add_argument(
        '--output-dir',
        type=Path,
        required=True,
        help='验收结果输出目录',
    )
    return parser.parse_args()


def stamp_to_nanoseconds(stamp: Any) -> int:
    """把 ROS 2 Time 消息转换为整数纳秒."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def make_qos(reliability: ReliabilityPolicy, depth: int) -> QoSProfile:
    """构造订阅 QoS."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=reliability,
        durability=DurabilityPolicy.VOLATILE,
    )


class VisionNodeVerifier(Node):
    """订阅视觉输出、彩色 Header 和调试图并统计连续帧."""

    def __init__(self, args: argparse.Namespace):
        """创建订阅器并初始化验收状态."""
        super().__init__('bottle_vision_node_verifier')
        self.args = args
        self.bridge = CvBridge()
        self.collecting = False

        self.color_headers: dict[int, str] = {}
        self.debug_cache: dict[int, Any] = {}
        self.wanted_debug: dict[int, tuple[int, Path]] = {}
        self.saved_debug_by_attempt: dict[int, list[str]] = {}

        self.streak: list[dict[str, Any]] = []
        self.attempt_id = 0
        self.resets = 0
        self.total_messages = 0
        self.max_objects_seen = 0
        self.violations: list[str] = []
        self.streak_done = False
        self.completed_at: float | None = None

        self.create_subscription(
            DetectedObjectArray,
            args.detections_topic,
            self._on_detections,
            make_qos(ReliabilityPolicy.RELIABLE, 10),
        )
        self.create_subscription(
            Image,
            args.color_topic,
            self._on_color,
            make_qos(ReliabilityPolicy.RELIABLE, 200),
        )
        self.create_subscription(
            Image,
            args.debug_topic,
            self._on_debug_image,
            make_qos(ReliabilityPolicy.RELIABLE, 20),
        )

    def _on_color(self, message: Image) -> None:
        """缓存彩色图 Header，供精确时间戳匹配."""
        stamp_ns = stamp_to_nanoseconds(message.header.stamp)
        self.color_headers[stamp_ns] = message.header.frame_id
        if len(self.color_headers) > 800:
            oldest = next(iter(self.color_headers))
            self.color_headers.pop(oldest, None)

    def _prune_debug_cache(self) -> None:
        """只保留最近一段调试图，避免内存无限增长."""
        while len(self.debug_cache) > 100:
            oldest = next(iter(self.debug_cache))
            self.debug_cache.pop(oldest, None)

    def _on_debug_image(self, message: Image) -> None:
        """接收调试图；若该帧被选中则立即落盘."""
        try:
            image = self.bridge.imgmsg_to_cv2(
                message,
                desired_encoding='bgr8',
            )
        except Exception as exc:  # noqa: BLE001
            self.violations.append(f'调试图转换失败: {exc}')
            return

        stamp_ns = stamp_to_nanoseconds(message.header.stamp)
        requested = self.wanted_debug.get(stamp_ns)
        if requested is not None:
            attempt, path = requested
            path.parent.mkdir(parents=True, exist_ok=True)
            if cv2.imwrite(str(path), image):
                self.saved_debug_by_attempt.setdefault(attempt, []).append(
                    str(path)
                )
            self.wanted_debug.pop(stamp_ns, None)
            return

        self.debug_cache[stamp_ns] = image
        self._prune_debug_cache()

    def _request_debug(
        self,
        stamp_ns: int,
        frame_index: int,
    ) -> Path:
        """请求保存当前尝试中的关键帧调试图."""
        path = (
            self.args.output_dir
            / f'debug_attempt{self.attempt_id:02d}_{frame_index:03d}.png'
        )
        cached = self.debug_cache.get(stamp_ns)
        if cached is not None:
            path.parent.mkdir(parents=True, exist_ok=True)
            if cv2.imwrite(str(path), cached):
                self.saved_debug_by_attempt.setdefault(
                    self.attempt_id,
                    [],
                ).append(str(path))
            self.debug_cache.pop(stamp_ns, None)
        else:
            self.wanted_debug[stamp_ns] = (self.attempt_id, path)
        return path

    def _reset_streak(self, reason: str) -> None:
        """中断当前连续帧计数."""
        if self.streak:
            self.resets += 1
        self.streak = []
        if reason:
            self.violations.append(reason)

    def _on_detections(self, message: DetectedObjectArray) -> None:
        """校验每条检测消息，累计连续合格单目标帧."""
        if not self.collecting or self.streak_done:
            return

        self.total_messages += 1
        stamp_ns = stamp_to_nanoseconds(message.header.stamp)
        frame_id = message.header.frame_id
        object_count = len(message.objects)
        self.max_objects_seen = max(self.max_objects_seen, object_count)

        if object_count > 1:
            self._reset_streak(
                f'stamp={stamp_ns} 出现多目标: {object_count}'
            )
            return

        if object_count == 0:
            self._reset_streak('')
            return

        if frame_id != self.args.target_frame:
            self._reset_streak(
                f'stamp={stamp_ns} 数组 frame_id={frame_id} 不符合要求'
            )
            return

        color_frame_id = self.color_headers.get(stamp_ns)
        if color_frame_id is None:
            self._reset_streak(
                f'stamp={stamp_ns} 未找到时间戳完全一致的彩色图 Header'
            )
            return
        if color_frame_id != self.args.target_frame:
            self._reset_streak(
                f'stamp={stamp_ns} 彩色图 frame_id={color_frame_id} '
                f'不符合要求'
            )
            return

        item = message.objects[0]
        if stamp_to_nanoseconds(item.header.stamp) != stamp_ns:
            self._reset_streak(
                f'stamp={stamp_ns} 目标 Header 与数组 Header 不一致'
            )
            return
        if item.header.frame_id != frame_id:
            self._reset_streak(
                f'stamp={stamp_ns} 目标 frame_id 与数组不一致'
            )
            return
        if item.class_name != self.args.class_name:
            self._reset_streak(
                f'stamp={stamp_ns} 类别错误: {item.class_name}'
            )
            return
        if not math.isfinite(item.confidence) or (
            item.confidence < self.args.min_confidence
        ):
            self._reset_streak(
                f'stamp={stamp_ns} 置信度不足: {item.confidence:.3f}'
            )
            return

        x = float(item.pose.position.x)
        y = float(item.pose.position.y)
        z = float(item.pose.position.z)
        if not all(math.isfinite(value) for value in (x, y, z)):
            self._reset_streak(
                f'stamp={stamp_ns} 三维坐标包含非有限数值'
            )
            return
        if not self.args.min_depth <= z <= self.args.max_depth:
            self._reset_streak(
                f'stamp={stamp_ns} 深度 z={z:.4f} 超出允许范围'
            )
            return

        if not self.streak:
            self.attempt_id += 1

        frame_index = len(self.streak) + 1
        sample = {
            'index': frame_index,
            'stamp_ns': stamp_ns,
            'frame_id': frame_id,
            'class_name': item.class_name,
            'confidence': float(item.confidence),
            'x': x,
            'y': y,
            'z': z,
            'object_count': object_count,
            'color_header_matched': True,
        }
        self.streak.append(sample)

        save_indices = {
            1,
            max(1, self.args.frames // 2),
            self.args.frames,
        }
        if frame_index in save_indices:
            self._request_debug(stamp_ns, frame_index)

        if frame_index >= self.args.frames:
            self.streak_done = True
            self.completed_at = time.monotonic()

    def build_result(self) -> dict[str, Any]:
        """汇总连续帧统计并给出验收结论."""
        frames = len(self.streak)
        xs = [item['x'] for item in self.streak]
        ys = [item['y'] for item in self.streak]
        zs = [item['z'] for item in self.streak]
        confidences = [item['confidence'] for item in self.streak]

        def spread(values: list[float]) -> float | None:
            if not values:
                return None
            return max(values) - min(values)

        x_range = spread(xs)
        y_range = spread(ys)
        z_range = spread(zs)
        debug_files = self.saved_debug_by_attempt.get(self.attempt_id, [])
        duration_sec = None
        rate_hz = None
        if frames >= 2:
            duration_sec = (
                self.streak[-1]['stamp_ns'] - self.streak[0]['stamp_ns']
            ) / 1e9
            if duration_sec > 0.0:
                rate_hz = (frames - 1) / duration_sec

        checks = {
            'consecutive_frames': frames >= self.args.frames,
            'max_one_object_every_frame': self.max_objects_seen <= 1,
            'all_frames_single_target': all(
                item['object_count'] == 1 for item in self.streak
            ),
            'all_class_correct': all(
                item['class_name'] == self.args.class_name
                for item in self.streak
            ),
            'all_confidence_ok': all(
                item['confidence'] >= self.args.min_confidence
                for item in self.streak
            ),
            'all_points_finite': all(
                math.isfinite(item['x'])
                and math.isfinite(item['y'])
                and math.isfinite(item['z'])
                for item in self.streak
            ),
            'x_range_ok': x_range is not None
            and x_range <= self.args.max_x_range,
            'y_range_ok': y_range is not None
            and y_range <= self.args.max_y_range,
            'z_range_ok': z_range is not None
            and z_range <= self.args.max_z_range,
            'debug_image_saved': bool(debug_files),
        }
        passed = all(checks.values()) and not self.violations

        summary: dict[str, Any] = {
            'frames': frames,
            'duration_sec': duration_sec,
            'message_rate_hz': rate_hz,
            'x_min_max_range': [min(xs), max(xs), x_range] if xs else None,
            'y_min_max_range': [min(ys), max(ys), y_range] if ys else None,
            'z_min_max_range': [min(zs), max(zs), z_range] if zs else None,
            'x_mean_std': [
                statistics.mean(xs),
                statistics.pstdev(xs),
            ] if xs else None,
            'y_mean_std': [
                statistics.mean(ys),
                statistics.pstdev(ys),
            ] if ys else None,
            'z_mean_std': [
                statistics.mean(zs),
                statistics.pstdev(zs),
            ] if zs else None,
            'confidence_min_max_mean': [
                min(confidences),
                max(confidences),
                statistics.mean(confidences),
            ] if confidences else None,
        }
        return {
            'timestamp': datetime.now().astimezone().isoformat(),
            'config': {
                'class_name': self.args.class_name,
                'frames_required': self.args.frames,
                'min_confidence': self.args.min_confidence,
                'target_frame': self.args.target_frame,
                'depth_range_m': [
                    self.args.min_depth,
                    self.args.max_depth,
                ],
                'max_ranges_m': {
                    'x': self.args.max_x_range,
                    'y': self.args.max_y_range,
                    'z': self.args.max_z_range,
                },
            },
            'passed': passed,
            'checks': checks,
            'attempts': self.attempt_id,
            'resets': self.resets,
            'total_messages_seen': self.total_messages,
            'max_objects_seen': self.max_objects_seen,
            'violations': self.violations,
            'debug_files': debug_files,
            'summary': summary,
            'samples': self.streak,
        }


def main() -> int:
    """运行实时验收并写出 JSON 结果."""
    args = parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = VisionNodeVerifier(args)
    try:
        warmup_end = time.monotonic() + args.warmup_sec
        while time.monotonic() < warmup_end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)

        node.collecting = True
        deadline = time.monotonic() + args.timeout
        while (
            not node.streak_done
            and time.monotonic() < deadline
            and rclpy.ok()
        ):
            rclpy.spin_once(node, timeout_sec=0.05)

        if node.streak_done:
            debug_deadline = time.monotonic() + 1.0
            while (
                node.wanted_debug
                and time.monotonic() < debug_deadline
                and rclpy.ok()
            ):
                rclpy.spin_once(node, timeout_sec=0.05)

        result = node.build_result()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    result_path = args.output_dir / 'verification.json'
    result_path.write_text(
        json.dumps(result, ensure_ascii=False, indent=2),
        encoding='utf-8',
    )

    summary = result['summary']
    print(f'验收结果: {"通过" if result["passed"] else "失败"}')
    print(
        f'连续帧={summary["frames"]}/{args.frames}，'
        f'尝试={result["attempts"]}，重置={result["resets"]}，'
        f'最大目标数={result["max_objects_seen"]}'
    )
    if summary['x_min_max_range'] is not None:
        print(
            'x/y/z 极差: '
            f'{summary["x_min_max_range"][2]:.4f} / '
            f'{summary["y_min_max_range"][2]:.4f} / '
            f'{summary["z_min_max_range"][2]:.4f} m'
        )
        print(
            'z 均值: '
            f'{summary["z_mean_std"][0]:.4f} m'
        )
        print(
            '置信度 min/max/mean: '
            f'{summary["confidence_min_max_mean"][0]:.3f} / '
            f'{summary["confidence_min_max_mean"][1]:.3f} / '
            f'{summary["confidence_min_max_mean"][2]:.3f}'
        )
    print(f'调试图数量: {len(result["debug_files"])}')
    print(f'结果文件: {result_path}')
    if result['violations']:
        print('问题记录:')
        for violation in result['violations'][-10:]:
            print(f'  - {violation}')
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
