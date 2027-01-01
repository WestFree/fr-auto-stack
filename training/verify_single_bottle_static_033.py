"""只读采集单瓶基座系定位，汇总多姿态一致性及已知点误差。"""

import argparse
import json
from pathlib import Path
import time

import numpy as np
import rclpy

from fr_auto_stack_interfaces.msg import DetectedObjectArray
from fr_auto_stack_task.task_node import make_detection_qos
from fr_auto_stack_task.vision_target_planner import (
    VisionTargetError,
    snapshot_from_detected_object_array,
)


def collect(args):
    """监听现有视觉结果，保留同一次采集的连续有效帧。"""
    samples = []
    confidences = []
    rejected = 0
    previous_stamp = 0.0
    rclpy.init(args=[])
    node = rclpy.create_node('verify_single_bottle_static_033')

    def accept(message):
        nonlocal rejected, previous_stamp
        try:
            snapshot = snapshot_from_detected_object_array(message)
        except VisionTargetError:
            rejected += 1
            samples.clear()
            confidences.clear()
            return
        age = node.get_clock().now().nanoseconds * 1e-9 - snapshot.stamp_s
        valid_frame = (snapshot.frame_id == 'base_link' and -0.05 <= age <= 1.0
                       and snapshot.stamp_s > previous_stamp and len(snapshot.objects) == 1)
        if valid_frame:
            item = snapshot.objects[0]
            valid_frame = (
                item.frame_id == snapshot.frame_id and item.stamp_s == snapshot.stamp_s
                and item.class_name == 'bottle' and args.min_confidence <= item.confidence <= 1.0
                and np.all(np.isfinite(item.position_m))
            )
        if valid_frame:
            previous_stamp = snapshot.stamp_s
            samples.append(item.position_m)
            confidences.append(item.confidence)
        else:
            rejected += 1
            samples.clear()
            confidences.clear()

    try:
        node.create_subscription(DetectedObjectArray, args.topic, accept, make_detection_qos())
        deadline = time.monotonic() + args.timeout
        while len(samples) < args.frames and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    report = {'pose': args.pose, 'valid_frames': len(samples), 'rejected_frames': rejected,
              'samples_base_m': samples, 'min_confidence': args.min_confidence, 'passed': False}
    if samples:
        spread = np.ptp(samples, axis=0) * 1000.0
        stddev = np.std(samples, axis=0) * 1000.0
        report.update(
            mean_base_m=np.mean(samples, axis=0).tolist(),
            spread_mm=spread.tolist(), stddev_mm=stddev.tolist(),
            confidence_range=[min(confidences), max(confidences)],
            passed=bool(len(samples) == args.frames and args.frames >= 30
                        and np.max(spread) <= 10.0 and np.max(stddev) <= 5.0),
        )
    return report


def summarize(records, reference_m=None, reference_tolerance_mm=None):
    """按 033 的建议门槛比较各姿态均值，已知点误差单独报告。"""
    valid = [record for record in records if record['passed']]
    pose_names = {record['pose'] for record in valid}
    report = {'pose_count': len(pose_names), 'total_records': len(records), 'passed': False}
    if not valid:
        return report
    means = np.array([record['mean_base_m'] for record in valid])
    spread = np.ptp(means, axis=0) * 1000.0
    consistent = bool(len(pose_names) == len(records) and len(pose_names) >= 4
                      and np.max(spread) <= 20.0)
    report.update(cross_pose_spread_mm=spread.tolist(), consistency_passed=consistent)
    if reference_m is None:
        report['reference_verified'] = False
    else:
        errors = np.linalg.norm(means - np.array(reference_m), axis=1) * 1000.0
        report['reference_errors_mm'] = errors.tolist()
        report['reference_tolerance_mm'] = reference_tolerance_mm
        report['reference_verified'] = bool(np.max(errors) <= reference_tolerance_mm)
    report['passed'] = consistent and report['reference_verified']
    return report


def main():
    """收集单姿态记录或汇总已保存的现场记录。"""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    capture = commands.add_parser('capture')
    capture.add_argument('--pose', required=True)
    capture.add_argument('--topic', default='/vision/detected_objects')
    capture.add_argument('--frames', type=int, default=30)
    capture.add_argument('--timeout', type=float, default=20.0)
    capture.add_argument('--min-confidence', type=float, default=0.90)
    capture.add_argument('--output', required=True, type=Path)
    summary = commands.add_parser('summarize')
    summary.add_argument('inputs', type=Path, nargs='+')
    summary.add_argument('--reference-m', type=float, nargs=3)
    summary.add_argument('--reference-tolerance-mm', type=float)
    summary.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.command == 'capture':
        if args.frames < 30 or not np.isfinite(args.timeout) or args.timeout <= 0.0:
            parser.error('至少采集 30 帧，timeout 必须是大于零的有限值')
        if not 0.0 <= args.min_confidence <= 1.0:
            parser.error('min-confidence 必须在 [0, 1] 内')
        result = collect(args)
    else:
        if args.reference_m is not None and (
            not np.all(np.isfinite(args.reference_m))
            or args.reference_tolerance_mm is None
            or not np.isfinite(args.reference_tolerance_mm)
            or args.reference_tolerance_mm <= 0.0
        ):
            parser.error('已知点校验需要有限的坐标和大于零的误差门槛')
        records = [json.loads(path.read_text(encoding='utf-8')) for path in args.inputs]
        result = summarize(records, args.reference_m, args.reference_tolerance_mm)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8',
    )
    print(f'{args.output}: passed={result["passed"]}')
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
