#!/usr/bin/env python3
"""在隔离 ROS 域中验收任务节点、RunStackTask Action 和假执行闭环."""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from typing import Any, Callable

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
import rclpy

from fr_auto_stack_interfaces.action import RunStackTask
from fr_auto_stack_interfaces.msg import (
    DetectedObject,
    DetectedObjectArray,
)
from fr_auto_stack_task.gripper_task import EXECUTION_PHASES


ROS_DOMAIN_ID = '95'
DETECTIONS_TOPIC = '/vision/detected_objects'
ACTION_NAME = '/task/run_stack_task'
EXPECTED_DRY_RUN_PHASES = [
    'waiting_for_observations',
    'validating',
    'planning',
    'dry_run_complete',
]
EXPECTED_FAKE_PHASES = [
    'waiting_for_observations',
    'validating',
    'planning',
    *EXECUTION_PHASES,
    'retreating',
]


def parse_args() -> argparse.Namespace:
    """解析验收输出目录和超时参数."""
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description='任务节点与 Action 验收')
    parser.add_argument(
        '--output',
        default=str(repo_root.parent / 'fr_auto_stack_training/task_action_032'),
        help='验收结果输出目录',
    )
    return parser.parse_args()


def _stamp_parts(stamp_s: float) -> tuple[int, int]:
    """把浮点秒拆成 ROS Time 的 sec 和 nanosec."""
    if not math.isfinite(stamp_s) or stamp_s < 0.0:
        raise ValueError('stamp_s 必须是非负有限数值')
    seconds = int(math.floor(stamp_s))
    nanoseconds = int(round((stamp_s - seconds) * 1e9))
    if nanoseconds >= 1_000_000_000:
        seconds += 1
        nanoseconds -= 1_000_000_000
    return seconds, nanoseconds


def _make_detection_array(
    stamp_s: float,
    *,
    frame_id: str = 'base_link',
    object_specs: list[dict[str, Any]] | None = None,
) -> DetectedObjectArray:
    """构造带统一 Header 的 DetectedObjectArray 消息."""
    seconds, nanoseconds = _stamp_parts(stamp_s)
    message = DetectedObjectArray()
    message.header.frame_id = frame_id
    message.header.stamp.sec = seconds
    message.header.stamp.nanosec = nanoseconds
    specs = [{}] if object_specs is None else list(object_specs)
    for index, spec in enumerate(specs):
        item = DetectedObject()
        item.header.frame_id = spec.get('frame_id', frame_id)
        item.header.stamp.sec = seconds
        item.header.stamp.nanosec = nanoseconds
        item.object_id = str(spec.get('object_id', f'bottle-{index}'))
        item.class_name = str(spec.get('class_name', 'bottle'))
        position = spec.get('position_m', (0.40, -0.20, 0.28))
        item.pose.position.x = float(position[0])
        item.pose.position.y = float(position[1])
        item.pose.position.z = float(position[2])
        orientation = spec.get('orientation_xyzw', (0.0, 0.0, 0.0, 1.0))
        item.pose.orientation.x = float(orientation[0])
        item.pose.orientation.y = float(orientation[1])
        item.pose.orientation.z = float(orientation[2])
        item.pose.orientation.w = float(orientation[3])
        size = spec.get('size_m', (0.23, 0.06, 0.06))
        item.size.x = float(size[0])
        item.size.y = float(size[1])
        item.size.z = float(size[2])
        item.confidence = float(spec.get('confidence', 0.99))
        message.objects.append(item)
    return message


def _feedback_qos() -> QoSProfile:
    """返回与任务节点匹配且能保留完整阶段序列的 Feedback QoS."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=64,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class VerifyClient:
    """单线程执行器上的验收客户端，可重复启动任务节点子进程."""

    def __init__(self) -> None:
        """初始化节点、发布器、执行器和日志目录状态."""
        self.node = Node('verify_task_action_032')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.publisher = self.node.create_publisher(
            DetectedObjectArray,
            DETECTIONS_TOPIC,
            1,
        )
        self.client: ActionClient | None = None
        self.feedback: list[dict[str, Any]] = []
        self.process: subprocess.Popen[bytes] | None = None
        self.log_handle: Any = None
        self.log_path: Path | None = None
        self._stream: tuple[threading.Event, threading.Thread] | None = None

    def spin_for(self, duration_s: float) -> None:
        """在单线程执行器上处理回调，持续指定秒数."""
        deadline = time.monotonic() + float(duration_s)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return
            self.executor.spin_once(timeout_sec=min(0.02, remaining))

    def wait_future(self, future: Any, timeout_s: float) -> Any:
        """等待 Future 完成并返回结果."""
        deadline = time.monotonic() + float(timeout_s)
        while not future.done():
            if time.monotonic() >= deadline:
                raise TimeoutError('等待 Action future 超时')
            self.executor.spin_once(timeout_sec=0.02)
        return future.result()

    def wait_until(
        self,
        predicate: Callable[[], bool],
        timeout_s: float,
    ) -> bool:
        """处理回调直到条件满足或超时."""
        deadline = time.monotonic() + float(timeout_s)
        while not predicate():
            if time.monotonic() >= deadline:
                return False
            self.executor.spin_once(timeout_sec=0.01)
        return True

    def _on_feedback(self, message: Any) -> None:
        """记录 Action Feedback 的关键字段."""
        item = message.feedback
        self.feedback.append(
            {
                'phase': str(item.phase),
                'current_index': int(item.current_index),
                'total': int(item.total),
                'progress': float(item.progress),
            },
        )

    def start_node(
        self,
        name: str,
        *,
        output_dir: Path,
        parameters: dict[str, Any],
    ) -> Path:
        """启动隔离域中的 task_node 并等待 Action 服务就绪."""
        log_dir = output_dir / 'node_logs' / name
        log_dir.mkdir(parents=True, exist_ok=True)
        log_path = output_dir / f'node_{name}.log'
        self.log_path = log_path
        self.log_handle = log_path.open('wb')
        command = ['ros2', 'run', 'fr_auto_stack_task', 'task_node']
        if parameters:
            command.append('--ros-args')
            for key, value in parameters.items():
                command.extend(['-p', f'{key}:={value}'])
        environment = os.environ.copy()
        environment['ROS_DOMAIN_ID'] = ROS_DOMAIN_ID
        environment['ROS_LOCALHOST_ONLY'] = '1'
        environment['ROS_LOG_DIR'] = str(log_dir)
        environment['PYTHONUNBUFFERED'] = '1'
        self.process = subprocess.Popen(
            command,
            stdout=self.log_handle,
            stderr=subprocess.STDOUT,
            env=environment,
            start_new_session=True,
        )
        self.client = ActionClient(
            self.node,
            RunStackTask,
            ACTION_NAME,
            feedback_sub_qos_profile=_feedback_qos(),
        )
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise RuntimeError(
                    f'任务节点提前退出：{name}，log={log_path}',
                )
            if self.client.server_is_ready():
                break
            self.executor.spin_once(timeout_sec=0.02)
        else:
            raise TimeoutError(f'等待任务 Action 服务超时：{name}')
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if self.publisher.get_subscription_count() > 0:
                return log_path
            self.executor.spin_once(timeout_sec=0.02)
        raise TimeoutError(f'等待视觉订阅匹配超时：{name}')

    def stop_node(self) -> int | None:
        """停止检测流、销毁 Action 客户端并优雅结束节点进程."""
        self.stop_stream()
        if self.client is not None:
            try:
                self.client.destroy()
            except Exception:
                pass
            self.client = None
        returncode: int | None = None
        if self.process is not None:
            process = self.process
            if process.poll() is None:
                try:
                    os.killpg(os.getpgid(process.pid), signal.SIGINT)
                except ProcessLookupError:
                    pass
                try:
                    process.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(os.getpgid(process.pid), signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                    try:
                        process.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        try:
                            os.killpg(os.getpgid(process.pid), signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                        process.wait(timeout=2.0)
            returncode = int(process.returncode)
            self.process = None
        if self.log_handle is not None:
            self.log_handle.close()
            self.log_handle = None
        return returncode

    def start_stream(
        self,
        factory: Callable[[], DetectedObjectArray],
        *,
        period_s: float = 0.05,
    ) -> None:
        """启动后台检测消息发布流."""
        self.stop_stream()
        stop_event = threading.Event()

        def publish_loop() -> None:
            """按周期发布消息直到停止."""
            while not stop_event.is_set():
                self.publisher.publish(factory())
                stop_event.wait(period_s)

        thread = threading.Thread(target=publish_loop, daemon=True)
        thread.start()
        self._stream = (stop_event, thread)

    def stop_stream(self) -> None:
        """停止当前检测消息发布流."""
        if self._stream is None:
            return
        stop_event, thread = self._stream
        stop_event.set()
        thread.join(timeout=1.0)
        self._stream = None

    def send_goal(
        self,
        target_count: int,
        dry_run: bool,
    ) -> Any:
        """异步发送 Goal."""
        if self.client is None:
            raise RuntimeError('Action 客户端尚未创建')
        goal = RunStackTask.Goal()
        goal.target_count = int(target_count)
        goal.dry_run = bool(dry_run)
        future = self.client.send_goal_async(
            goal,
            feedback_callback=self._on_feedback,
        )
        return self.wait_future(future, 5.0)

    def clear_feedback(self) -> None:
        """清空当前 Feedback 记录."""
        self.feedback = []

    def result_from_handle(
        self,
        goal_handle: Any,
        *,
        timeout_s: float = 10.0,
    ) -> dict[str, Any]:
        """等待已接受 Goal 的 Result 并转换为普通字典."""
        if goal_handle is None or not goal_handle.accepted:
            return {
                'accepted': False,
                'status': None,
                'result': None,
            }
        response = self.wait_future(
            goal_handle.get_result_async(),
            timeout_s,
        )
        result = response.result
        return {
            'accepted': True,
            'status': int(response.status),
            'result': {
                'success': bool(result.success),
                'placed_count': int(result.placed_count),
                'error_code': str(result.error_code),
                'message': str(result.message),
            },
        }

    def run_goal(
        self,
        target_count: int,
        dry_run: bool,
        *,
        timeout_s: float = 10.0,
    ) -> dict[str, Any]:
        """发送 Goal、等待 Result 并返回结果和 Feedback."""
        self.clear_feedback()
        handle = self.send_goal(target_count, dry_run)
        outcome = self.result_from_handle(handle, timeout_s=timeout_s)
        outcome['goal'] = {
            'target_count': int(target_count),
            'dry_run': bool(dry_run),
        }
        outcome['feedback'] = list(self.feedback)
        return outcome


def _phases(feedback: list[dict[str, Any]]) -> list[str]:
    """提取 Feedback 阶段名列表."""
    return [item['phase'] for item in feedback]


def _feedback_contract_ok(feedback: list[dict[str, Any]]) -> bool:
    """检查 current_index、total 和单调 progress 约定."""
    previous = 0.0
    for item in feedback:
        if item['current_index'] != 0:
            return False
        if item['total'] != 1:
            return False
        if not 0.0 <= item['progress'] <= 1.0:
            return False
        if item['progress'] < previous:
            return False
        previous = item['progress']
    return True


def _basic_result_checks(
    scenario: dict[str, Any],
    *,
    success: bool,
    error_code: str,
    status: int,
    placed_count: int,
) -> dict[str, bool]:
    """构造通用的 Result 和 Feedback 约定检查项."""
    result = scenario['result'] or {}
    feedback = scenario['feedback']
    checks = {
        'goal_accepted': scenario['accepted'] is True,
        'goal_status_matches': scenario['status'] == status,
        'result_success_matches': result.get('success') is success,
        'placed_count_matches': result.get('placed_count') == placed_count,
        'error_code_matches': result.get('error_code') == error_code,
        'feedback_contract_ok': _feedback_contract_ok(feedback),
    }
    if not success:
        checks['message_reports_real_count_zero'] = (
            'real_placed_count=0' in result.get('message', '')
        )
    return checks


def _run_node_a_scenarios(
    client: VerifyClient,
    output_dir: Path,
) -> dict[str, Any]:
    """在默认 disabled 任务节点上执行 dry-run、拒绝和超时场景."""
    results: dict[str, Any] = {}
    client.start_node(
        'disabled',
        output_dir=output_dir,
        parameters={'observation_timeout_s': 0.5},
    )
    try:
        scenario = client.run_goal(1, True, timeout_s=5.0)
        checks = _basic_result_checks(
            scenario,
            success=False,
            error_code='TIMEOUT',
            status=GoalStatus.STATUS_ABORTED,
            placed_count=0,
        )
        checks['feedback_only_waiting'] = _phases(
            scenario['feedback'],
        ) == ['waiting_for_observations']
        results['timeout'] = {'scenario': scenario, 'checks': checks}

        scenario = client.run_goal(2, True)
        checks = _basic_result_checks(
            scenario,
            success=False,
            error_code='INVALID_GOAL',
            status=GoalStatus.STATUS_ABORTED,
            placed_count=0,
        )
        checks['no_feedback_before_validation'] = (
            scenario['feedback'] == []
        )
        results['invalid_goal_two'] = {
            'scenario': scenario,
            'checks': checks,
        }

        scenario = client.run_goal(1, False)
        checks = _basic_result_checks(
            scenario,
            success=False,
            error_code='ROBOT_NOT_READY',
            status=GoalStatus.STATUS_ABORTED,
            placed_count=0,
        )
        checks['no_feedback_when_backend_disabled'] = (
            scenario['feedback'] == []
        )
        results['disabled_not_ready'] = {
            'scenario': scenario,
            'checks': checks,
        }

        client.start_stream(
            lambda: _make_detection_array(time.time()),
        )
        client.spin_for(0.3)
        scenario = client.run_goal(1, True)
        checks = _basic_result_checks(
            scenario,
            success=True,
            error_code='OK',
            status=GoalStatus.STATUS_SUCCEEDED,
            placed_count=1,
        )
        checks['feedback_phases_match'] = (
            _phases(scenario['feedback']) == EXPECTED_DRY_RUN_PHASES
        )
        checks['feedback_progress_complete'] = bool(
            scenario['feedback']
            and scenario['feedback'][-1]['progress'] == 1.0
        )
        results['dry_run_ok'] = {'scenario': scenario, 'checks': checks}

        client.start_stream(
            lambda: _make_detection_array(time.time() - 5.0),
        )
        client.spin_for(0.3)
        scenario = client.run_goal(1, True)
        checks = _basic_result_checks(
            scenario,
            success=False,
            error_code='STALE_DETECTION',
            status=GoalStatus.STATUS_ABORTED,
            placed_count=0,
        )
        checks['feedback_stops_at_validating'] = _phases(
            scenario['feedback'],
        ) == ['waiting_for_observations', 'validating']
        results['stale_detection'] = {
            'scenario': scenario,
            'checks': checks,
        }

        client.start_stream(
            lambda: _make_detection_array(
                time.time(),
                object_specs=[],
            ),
        )
        client.spin_for(0.3)
        scenario = client.run_goal(1, True)
        checks = _basic_result_checks(
            scenario,
            success=False,
            error_code='NO_OBJECTS',
            status=GoalStatus.STATUS_ABORTED,
            placed_count=0,
        )
        checks['feedback_stops_at_validating'] = _phases(
            scenario['feedback'],
        ) == ['waiting_for_observations', 'validating']
        results['no_objects'] = {'scenario': scenario, 'checks': checks}

        client.start_stream(
            lambda: _make_detection_array(
                time.time(),
                object_specs=[{'confidence': 0.5}],
            ),
        )
        client.spin_for(0.3)
        scenario = client.run_goal(1, True)
        checks = _basic_result_checks(
            scenario,
            success=False,
            error_code='INVALID_OBSERVATION',
            status=GoalStatus.STATUS_ABORTED,
            placed_count=0,
        )
        checks['feedback_stops_at_validating'] = _phases(
            scenario['feedback'],
        ) == ['waiting_for_observations', 'validating']
        results['low_confidence'] = {
            'scenario': scenario,
            'checks': checks,
        }

        client.start_stream(
            lambda: _make_detection_array(
                time.time(),
                frame_id='camera_color_optical_frame',
            ),
        )
        client.spin_for(0.3)
        scenario = client.run_goal(1, True)
        checks = _basic_result_checks(
            scenario,
            success=False,
            error_code='INVALID_OBSERVATION',
            status=GoalStatus.STATUS_ABORTED,
            placed_count=0,
        )
        checks['feedback_stops_at_validating'] = _phases(
            scenario['feedback'],
        ) == ['waiting_for_observations', 'validating']
        results['wrong_frame'] = {
            'scenario': scenario,
            'checks': checks,
        }

        client.start_stream(
            lambda: _make_detection_array(
                time.time(),
                object_specs=[{'position_m': (0.90, 0.0, 0.30)}],
            ),
        )
        client.spin_for(0.3)
        scenario = client.run_goal(1, True)
        checks = _basic_result_checks(
            scenario,
            success=False,
            error_code='WORKSPACE_VIOLATION',
            status=GoalStatus.STATUS_ABORTED,
            placed_count=0,
        )
        checks['feedback_stops_at_validating'] = _phases(
            scenario['feedback'],
        ) == ['waiting_for_observations', 'validating']
        results['workspace_violation'] = {
            'scenario': scenario,
            'checks': checks,
        }
    finally:
        results['node_exit'] = {'returncode': client.stop_node()}
    return results


def _run_node_b_scenarios(
    client: VerifyClient,
    output_dir: Path,
) -> dict[str, Any]:
    """在 fake 任务节点上执行 8 阶段、并发拒绝和取消场景."""
    results: dict[str, Any] = {}
    client.start_node(
        'fake',
        output_dir=output_dir,
        parameters={
            'execution_backend': 'fake',
            'gripper_open_time_s': 0.0,
            'gripper_close_time_s': 0.0,
            'fake_phase_delay_s': 0.12,
        },
    )
    try:
        client.start_stream(
            lambda: _make_detection_array(time.time()),
        )
        client.spin_for(0.3)
        scenario = client.run_goal(1, False, timeout_s=15.0)
        checks = _basic_result_checks(
            scenario,
            success=True,
            error_code='OK',
            status=GoalStatus.STATUS_SUCCEEDED,
            placed_count=1,
        )
        message = (scenario['result'] or {}).get('message', '')
        checks['message_marks_fake_backend'] = (
            'fake backend' in message
            and 'real_placed_count=0' in message
        )
        checks['feedback_phases_match'] = (
            _phases(scenario['feedback']) == EXPECTED_FAKE_PHASES
        )
        checks['feedback_progress_complete'] = bool(
            scenario['feedback']
            and scenario['feedback'][-1]['progress'] == 1.0
        )
        results['fake_ok'] = {'scenario': scenario, 'checks': checks}

        client.clear_feedback()
        first_handle = client.send_goal(1, False)
        active_seen = client.wait_until(
            lambda: len(client.feedback) > 0,
            5.0,
        )
        second_handle = client.send_goal(1, True)
        second_accepted = bool(
            second_handle is not None and second_handle.accepted
        )
        first_outcome = client.result_from_handle(
            first_handle,
            timeout_s=15.0,
        )
        first_outcome['goal'] = {'target_count': 1, 'dry_run': False}
        first_outcome['feedback'] = list(client.feedback)
        checks = _basic_result_checks(
            first_outcome,
            success=True,
            error_code='OK',
            status=GoalStatus.STATUS_SUCCEEDED,
            placed_count=1,
        )
        checks['active_goal_was_running'] = active_seen
        checks['second_goal_rejected'] = second_accepted is False
        checks['first_goal_completed_eight_phases'] = (
            _phases(first_outcome['feedback']) == EXPECTED_FAKE_PHASES
        )
        results['concurrent_reject'] = {
            'first_goal': first_outcome,
            'second_goal_accepted': second_accepted,
            'checks': checks,
        }

        client.clear_feedback()
        goal_handle = client.send_goal(1, False)
        reached_phase = client.wait_until(
            lambda: 'descending_to_grasp' in _phases(client.feedback),
            5.0,
        )
        cancel_response = client.wait_future(
            goal_handle.cancel_goal_async(),
            5.0,
        )
        cancel_accepted = (
            int(cancel_response.return_code) == 0
            and len(cancel_response.goals_canceling) >= 1
        )
        outcome = client.result_from_handle(goal_handle, timeout_s=15.0)
        outcome['goal'] = {'target_count': 1, 'dry_run': False}
        outcome['feedback'] = list(client.feedback)
        feedback_count_at_result = len(client.feedback)
        client.spin_for(0.3)
        checks = _basic_result_checks(
            outcome,
            success=False,
            error_code='CANCELLED',
            status=GoalStatus.STATUS_CANCELED,
            placed_count=0,
        )
        checks['cancel_request_accepted'] = bool(cancel_accepted)
        checks['cancel_reached_target_phase'] = bool(reached_phase)
        checks['no_feedback_after_cancel'] = (
            len(client.feedback) == feedback_count_at_result
        )
        phases = _phases(outcome['feedback'])
        checks['cancel_stopped_before_retreat'] = (
            'retreating' not in phases
            and 'opening_gripper' not in phases
        )
        results['cancel_mid_run'] = {
            'scenario': outcome,
            'feedback_after_wait': list(client.feedback),
            'checks': checks,
        }
    finally:
        results['node_exit'] = {'returncode': client.stop_node()}
    return results


def _flatten_checks(group: dict[str, Any]) -> dict[str, bool]:
    """提取一个节点分组中所有场景的检查结果."""
    flattened: dict[str, bool] = {}
    for name, payload in group.items():
        if not isinstance(payload, dict) or 'checks' not in payload:
            continue
        for check_name, value in payload['checks'].items():
            flattened[f'{name}.{check_name}'] = bool(value)
    return flattened


def main() -> int:
    """运行全部隔离验收场景并写出结果 JSON."""
    args = parse_args()
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = ROS_DOMAIN_ID
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init()
    client = VerifyClient()
    try:
        node_a = _run_node_a_scenarios(client, output_dir)
        node_b = _run_node_b_scenarios(client, output_dir)
    finally:
        client.stop_node()
        client.node.destroy_node()
        rclpy.try_shutdown()

    checks = {}
    checks.update(_flatten_checks(node_a))
    checks.update(_flatten_checks(node_b))
    accepted = bool(checks) and all(checks.values())
    summary = {
        'timestamp': datetime.now().isoformat(timespec='seconds'),
        'ros_domain_id': ROS_DOMAIN_ID,
        'ros_localhost_only': True,
        'action_name': ACTION_NAME,
        'detections_topic': DETECTIONS_TOPIC,
        'scenarios': {
            'disabled_node': node_a,
            'fake_node': node_b,
        },
        'checks': checks,
        'acceptance': {
            'passed': accepted,
            'total_checks': len(checks),
            'failed_checks': [
                name for name, value in checks.items() if not value
            ],
        },
    }
    summary_path = output_dir / 'summary.json'
    summary_path.write_text(
        json.dumps(summary, ensure_ascii=False, indent=2),
        encoding='utf-8',
    )
    print(f'验收结果：{summary_path}')
    print(
        f"passed={accepted} checks={len(checks)} "
        f"failed={summary['acceptance']['failed_checks']}",
    )
    return 0 if accepted else 1


if __name__ == '__main__':
    sys.exit(main())
