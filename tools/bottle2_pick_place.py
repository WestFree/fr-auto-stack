#!/usr/bin/env python3
"""单瓶 bottle2 视觉抓放的一键编排器。

本工具由项目根目录的 run_bottle2_pick_place.sh 启动。它只负责启动已有节点、
检查输入时序和发送正式 RunStackTask Action，不绕过任务节点的碰撞预检或安全门控。
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Any

from action_msgs.msg import GoalStatus
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetStateValidity
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
import yaml

from fr_auto_stack_interfaces.action import RunStackTask
from fr_auto_stack_interfaces.msg import DetectedObjectArray


ROOT = Path(__file__).resolve().parents[1]
TASK_CONFIG = ROOT / 'config/site/single_bottle_task.yaml'
PLACE_POINTS = ROOT / 'config/site/place_points.yaml'
SCENE_CONFIG = ROOT / 'config/site/single_bottle_scene.yaml'
VISION_CONFIG = ROOT / 'config/site/single_bottle_vision.yaml'
EYE_IN_HAND_CONFIG = ROOT / 'config/site/eye_in_hand.yaml'
KINEMATICS_URDF = ROOT / 'config/site/fairino5_v6_gripper_calibrated.urdf'
CONTROL_URDF = ROOT / 'config/site/fairino5_v6_gripper_control.urdf'
CONTROLLER_CONFIG = ROOT / 'config/site/single_bottle_controllers.yaml'
RVIZ_CONFIG = ROOT / 'src/fr_auto_stack_task/rviz/site_preview.rviz'
JOINT_READER = ROOT / 'tools/fr5_joint_stream/fr5-joint-stream'
DEFAULT_WEIGHTS = ROOT / 'models/bottle2_yolo26/best.pt'
DEFAULT_VISION_PYTHON = Path.home() / 'yolo_venv/bin/python'

TASK_NODE_NAME = 'fr_auto_stack_task_node'
VISION_NODE_NAME = 'fr_auto_stack_vision'
JOINT_NAMES = ('j1', 'j2', 'j3', 'j4', 'j5', 'j6')
ACTION_NAME = '/task/run_stack_task'
DEBUG_IMAGE_TOPIC = '/fr_auto_stack_vision/debug_image'

ROBOT_CONFLICT_PATTERNS = (
    re.compile(r'site_preview\.launch\.py'),
    re.compile(r'live_joint_bridge'),
    re.compile(r'fr5-joint-stream'),
    re.compile(r'single_bottle_site\.launch\.py'),
    re.compile(r'single_bottle_fairino_control\.launch\.py'),
    re.compile(r'ros2_control_node'),
    re.compile(r'ros2_cmd_server'),
    re.compile(r'(^|/)arm_control(\s|$)'),
    re.compile(r'tools/fr5_gripper/fr5-gripper'),
    re.compile(r'/fr_auto_stack_task/task_node'),
    re.compile(r'fr_auto_stack_vision\.vision_node'),
)
CAMERA_CONFLICT_PATTERNS = (
    re.compile(r'realsense2_camera'),
    re.compile(r'rs_launch\.py'),
)


class CliError(RuntimeError):
    """表示配置、冲突或运行条件不满足。"""


class StopRequested(RuntimeError):
    """表示用户通过 SIGINT/SIGTERM 请求停止。"""


@dataclass(frozen=True)
class TargetObservation:
    """当前帧中可用的单个瓶体目标。"""

    stamp_s: float
    object_id: str
    class_name: str
    position_m: np.ndarray
    yaw_rad: float
    size_m: np.ndarray
    confidence: float

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典。"""
        return {
            'stamp_s': float(self.stamp_s),
            'object_id': self.object_id,
            'class_name': self.class_name,
            'position_m': [float(value) for value in self.position_m],
            'yaw_rad': float(self.yaw_rad),
            'yaw_deg': math.degrees(float(self.yaw_rad)),
            'size_m': [float(value) for value in self.size_m],
            'confidence': float(self.confidence),
        }


@dataclass
class ManagedProcess:
    """记录一个由本进程启动的子进程组和日志句柄。"""

    name: str
    process: subprocess.Popen
    log_path: Path
    log_handle: Any
    required: bool


class ProcessManager:
    """统一启动、健康检查和回收子进程组。"""

    def __init__(self, log_dir: Path) -> None:
        """初始化输出目录和子进程表。"""
        self._log_dir = log_dir
        self._children: dict[str, ManagedProcess] = {}
        self._environment = os.environ.copy()
        self._environment['PYTHONUNBUFFERED'] = '1'
        self._environment['ROS_LOG_DIR'] = str(log_dir / 'ros_logs')
        Path(self._environment['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)

    def start(
        self,
        name: str,
        command: list[str],
        *,
        required: bool,
    ) -> ManagedProcess:
        """在独立进程组中启动子进程并写入独立日志文件。"""
        log_path = self._log_dir / f'{name}.log'
        log_handle = log_path.open('wb')
        try:
            process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=log_handle,
                stderr=subprocess.STDOUT,
                env=self._environment,
                start_new_session=True,
            )
        except Exception:
            log_handle.close()
            raise
        child = ManagedProcess(name, process, log_path, log_handle, required)
        self._children[name] = child
        return child

    def check_required(self) -> None:
        """发现必需子进程提前退出时立即报错并附最近日志。"""
        for child in self._children.values():
            if not child.required:
                continue
            code = child.process.poll()
            if code is not None:
                raise CliError(
                    f'{child.name} 提前退出（code={code}）。'
                    f'日志：{child.log_path}\n{tail_text(child.log_path)}',
                )

    def stop(self, name: str, *, timeout_s: float = 8.0) -> None:
        """先发 SIGINT，再逐级终止单个子进程组。"""
        child = self._children.get(name)
        if child is None:
            return
        process = child.process
        if process.poll() is None:
            self._signal_group(process, signal.SIGINT)
            try:
                process.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                self._signal_group(process, signal.SIGTERM)
                try:
                    process.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    self._signal_group(process, signal.SIGKILL)
                    try:
                        process.wait(timeout=3.0)
                    except subprocess.TimeoutExpired:
                        pass
        try:
            child.log_handle.close()
        except Exception:
            pass

    def stop_all(self, order: list[str]) -> None:
        """按给定顺序回收全部子进程。"""
        called: set[str] = set()
        for name in order:
            called.add(name)
            self.stop(name)
        for name in reversed(list(self._children)):
            if name not in called:
                self.stop(name)

    @staticmethod
    def _signal_group(process: subprocess.Popen, sig: int) -> None:
        """向子进程所属进程组发送信号。"""
        try:
            os.killpg(os.getpgid(process.pid), sig)
        except ProcessLookupError:
            pass
        except PermissionError:
            try:
                process.send_signal(sig)
            except ProcessLookupError:
                pass


class TargetStability:
    """要求连续多帧瓶体位置和瓶轴保持一致后再执行。"""

    def __init__(
        self,
        *,
        position_tolerance_m: float = 0.01,
        yaw_tolerance_deg: float = 5.0,
        min_samples: int = 3,
        min_span_s: float = 0.25,
    ) -> None:
        """保存一致性阈值和滑动样本。"""
        self._position_tolerance_m = position_tolerance_m
        self._yaw_tolerance_deg = yaw_tolerance_deg
        self._min_samples = min_samples
        self._min_span_s = min_span_s
        self._last_stamp_s = -math.inf
        self._samples: deque[TargetObservation] = deque(maxlen=5)

    def update(self, observation: TargetObservation) -> bool:
        """加入新帧；返回是否已经形成稳定序列。"""
        if observation.stamp_s <= self._last_stamp_s:
            return self.stable
        self._last_stamp_s = observation.stamp_s
        if self._samples:
            first = self._samples[0]
            position_delta = float(np.linalg.norm(
                observation.position_m - first.position_m,
            ))
            yaw_delta = abs(math.degrees(line_angle_difference(
                observation.yaw_rad - first.yaw_rad,
            )))
            if (
                position_delta > self._position_tolerance_m
                or yaw_delta > self._yaw_tolerance_deg
            ):
                self._samples.clear()
        self._samples.append(observation)
        return self.stable

    @property
    def stable(self) -> bool:
        """返回当前窗口是否满足数量和时间跨度要求。"""
        if len(self._samples) < self._min_samples:
            return False
        span = self._samples[-1].stamp_s - self._samples[0].stamp_s
        return span >= self._min_span_s


class OperatorNode(Node):
    """订阅视觉与关节反馈、检查工位场景并发送正式任务 Action。"""

    def __init__(
        self,
        *,
        detections_topic: str,
        target_class: str,
        min_confidence: float,
        max_detection_age_s: float,
        joint_max_age_s: float,
        need_tool_do: bool,
    ) -> None:
        """创建订阅、服务和 Action 客户端。"""
        super().__init__('bottle2_pick_place_operator')
        self._target_class = target_class
        self._min_confidence = min_confidence
        self._max_detection_age_s = max_detection_age_s
        self._joint_max_age_s = joint_max_age_s

        self._vision_message: DetectedObjectArray | None = None
        self._vision_count = 0
        self._vision_stamp_s = -math.inf
        self._last_joint_state: JointState | None = None

        detection_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        feedback_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=64,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            DetectedObjectArray,
            detections_topic,
            self._on_vision,
            detection_qos,
        )
        self.create_subscription(
            JointState,
            '/joint_states',
            self._on_joint_state,
            qos_profile_sensor_data,
        )

        self.scene_client = self.create_client(
            GetPlanningScene,
            '/get_planning_scene',
        )
        self.validity_client = self.create_client(
            GetStateValidity,
            '/check_state_validity',
        )
        self.planning_client = self.create_client(
            GetMotionPlan,
            '/plan_kinematic_path',
        )
        self.action_client = ActionClient(
            self,
            RunStackTask,
            ACTION_NAME,
            feedback_sub_qos_profile=feedback_qos,
        )
        self.tool_do_client = None
        if need_tool_do:
            try:
                from fairino_msgs.srv import RemoteCmdInterface
            except Exception as exc:
                raise CliError(
                    '无法导入 fairino_msgs，不能检查 Tool DO 服务是否就绪',
                ) from exc
            self.tool_do_client = self.create_client(
                RemoteCmdInterface,
                '/fairino_remote_command_service',
            )

        self._scene_future = None
        self._scene_ids: set[str] | None = None
        self._scene_error = ''
        self._scene_next_query_at = 0.0
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)

    def spin_once(self, timeout_s: float = 0.05) -> None:
        """执行一轮回调。"""
        self._executor.spin_once(timeout_sec=max(0.0, timeout_s))

    def close(self) -> None:
        """关闭 Action 客户端和执行器。"""
        try:
            self.action_client.destroy()
        except Exception:
            pass
        self._executor.shutdown()

    def _on_vision(self, message: DetectedObjectArray) -> None:
        """保存最新瓶轴消息并记录是否收到过视觉输出。"""
        self._vision_message = message
        self._vision_count += 1
        try:
            self._vision_stamp_s = stamp_to_seconds(message.header.stamp)
        except ValueError:
            self._vision_stamp_s = -math.inf

    def _on_joint_state(self, message: JointState) -> None:
        """保存最新六轴关节反馈。"""
        self._last_joint_state = message

    @property
    def vision_seen(self) -> bool:
        """返回是否已经从视觉节点收到过消息。"""
        return self._vision_count > 0

    @property
    def vision_stamp_s(self) -> float:
        """返回最新视觉消息的消息时间。"""
        return self._vision_stamp_s

    @property
    def joints_ready(self) -> bool:
        """返回六轴反馈是否完整且未过期。"""
        message = self._last_joint_state
        if message is None or not message.name:
            return False
        positions = dict(zip(message.name, message.position))
        if any(name not in positions for name in JOINT_NAMES):
            return False
        try:
            age = self.now_s() - stamp_to_seconds(message.header.stamp)
        except ValueError:
            return False
        if not -0.05 <= age <= self._joint_max_age_s:
            return False
        return all(
            isinstance(positions[name], (int, float))
            and math.isfinite(float(positions[name]))
            for name in JOINT_NAMES
        )

    @property
    def validity_ready(self) -> bool:
        """返回 MoveIt 状态有效性服务是否可用。"""
        return self.validity_client.service_is_ready()

    @property
    def planning_ready(self) -> bool:
        """返回 OMPL 自由空间规划服务是否可用。"""
        return self.planning_client.service_is_ready()

    @property
    def action_ready(self) -> bool:
        """返回任务 Action 服务是否可用。"""
        return self.action_client.server_is_ready()

    @property
    def tool_do_ready(self) -> bool:
        """返回 Fairino Tool DO 服务是否可用。"""
        return (
            self.tool_do_client is None
            or self.tool_do_client.service_is_ready()
        )

    def now_s(self) -> float:
        """返回节点当前 ROS 时间，单位为秒。"""
        return self.get_clock().now().nanoseconds * 1e-9

    def latest_target(self) -> TargetObservation | None:
        """解析最新消息；只有单瓶、新鲜且字段合法时返回目标。"""
        message = self._vision_message
        if message is None:
            return None
        header = message.header
        if header.frame_id != 'base_link':
            return None
        if len(message.objects) != 1:
            return None
        try:
            stamp_s = stamp_to_seconds(header.stamp)
        except ValueError:
            return None
        age = self.now_s() - stamp_s
        if not -0.05 <= age <= self._max_detection_age_s:
            return None
        item = message.objects[0]
        if item.class_name != self._target_class:
            return None
        if not math.isfinite(item.confidence) or (
            item.confidence < self._min_confidence
        ):
            return None
        if item.header.frame_id != header.frame_id:
            return None
        try:
            item_stamp_s = stamp_to_seconds(item.header.stamp)
        except ValueError:
            return None
        if not math.isclose(item_stamp_s, stamp_s, rel_tol=0.0, abs_tol=1e-6):
            return None
        position = np.array([
            item.pose.position.x,
            item.pose.position.y,
            item.pose.position.z,
        ], dtype=float)
        size = np.array([item.size.x, item.size.y, item.size.z], dtype=float)
        if not np.all(np.isfinite(position)) or not np.all(size > 0.0):
            return None
        quaternion = np.array([
            item.pose.orientation.x,
            item.pose.orientation.y,
            item.pose.orientation.z,
            item.pose.orientation.w,
        ], dtype=float)
        norm = float(np.linalg.norm(quaternion))
        if not np.all(np.isfinite(quaternion)) or norm <= 1e-9:
            return None
        x, y, z, w = quaternion / norm
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return TargetObservation(
            stamp_s=stamp_s,
            object_id=str(item.object_id),
            class_name=str(item.class_name),
            position_m=position,
            yaw_rad=yaw,
            size_m=size,
            confidence=float(item.confidence),
        )

    def poll_scene(self, expected_ids: set[str]) -> set[str] | None:
        """异步读取工位场景；有结果时返回当前世界物体 ID 集合。"""
        now = time.monotonic()
        if self._scene_future is not None:
            if not self._scene_future.done():
                return self._scene_ids
            future = self._scene_future
            self._scene_future = None
            try:
                response = future.result()
            except Exception as exc:
                self._scene_error = str(exc)
                self._scene_next_query_at = now + 0.5
                return self._scene_ids
            self._scene_ids = {
                str(item.id)
                for item in response.scene.world.collision_objects
                if item.primitives or item.meshes or item.planes
            }
            self._scene_error = ''
            if expected_ids <= self._scene_ids:
                return self._scene_ids
        if (
            self.scene_client.service_is_ready()
            and now >= self._scene_next_query_at
        ):
            request = GetPlanningScene.Request()
            request.components.components = (
                request.components.WORLD_OBJECT_GEOMETRY
            )
            self._scene_future = self.scene_client.call_async(request)
            self._scene_next_query_at = now + 0.5
        return self._scene_ids

    @property
    def scene_error(self) -> str:
        """返回最近一次场景读取错误。"""
        return self._scene_error

    def spin_until_future(
        self,
        future: Any,
        timeout_s: float,
        *,
        stop_event: threading.Event,
        check_children: Any,
    ) -> Any:
        """在可中断和可检查子进程的循环中等待 Future。"""
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if stop_event.is_set():
                raise StopRequested()
            check_children()
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError('等待 ROS Future 超时')
            self.spin_once(min(0.05, remaining))
        return future.result()

    def run_action(
        self,
        *,
        dry_run: bool,
        timeout_s: float,
        stop_event: threading.Event,
        check_children: Any,
    ) -> dict[str, Any]:
        """发送一次 RunStackTask Goal 并等待终态。"""
        deadline = time.monotonic() + 10.0
        while not self.action_client.server_is_ready():
            if stop_event.is_set():
                raise StopRequested()
            check_children()
            if time.monotonic() >= deadline:
                raise CliError('任务 Action 服务未就绪：' + ACTION_NAME)
            self.spin_once(0.05)

        goal = RunStackTask.Goal()
        goal.target_count = 1
        goal.dry_run = bool(dry_run)
        feedback_events: list[dict[str, Any]] = []
        last_phase = None

        def on_feedback(message: Any) -> None:
            """打印阶段变化并收集反馈序列。"""
            nonlocal last_phase
            item = message.feedback
            event = {
                'phase': str(item.phase),
                'current_index': int(item.current_index),
                'total': int(item.total),
                'progress': float(item.progress),
            }
            feedback_events.append(event)
            if event['phase'] != last_phase:
                last_phase = event['phase']
                print(
                    f"  [{event['progress'] * 100:5.1f}%] {event['phase']}",
                    flush=True,
                )

        goal_future = self.action_client.send_goal_async(
            goal,
            feedback_callback=on_feedback,
        )
        handle = self.spin_until_future(
            goal_future,
            10.0,
            stop_event=stop_event,
            check_children=check_children,
        )
        if handle is None or not handle.accepted:
            return {
                'accepted': False,
                'status': None,
                'status_name': 'REJECTED',
                'success': False,
                'error_code': 'GOAL_REJECTED',
                'message': '任务节点拒绝 Goal',
                'placed_count': 0,
                'feedback_events': feedback_events,
            }

        print('Action 已接受，正在执行/规划；按 Ctrl+C 请求取消。', flush=True)
        result_future = handle.get_result_async()
        cancel_future = None
        cancel_deadline = None
        result_deadline = time.monotonic() + timeout_s
        while not result_future.done():
            check_children()
            if stop_event.is_set() and cancel_future is None:
                print('收到停止请求，正在取消任务…', flush=True)
                cancel_future = handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 20.0
            if cancel_deadline is not None and time.monotonic() > cancel_deadline:
                raise TimeoutError('取消后等待任务终态超时')
            if (
                cancel_future is None
                and time.monotonic() > result_deadline
            ):
                raise TimeoutError('等待任务终态超时')
            if cancel_future is not None and not cancel_future.done():
                self.spin_once(0.05)
            else:
                self.spin_once(0.05)

        response = result_future.result()
        status = int(response.status)
        result = response.result
        names = {
            GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
            GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
            GoalStatus.STATUS_EXECUTING: 'EXECUTING',
            GoalStatus.STATUS_CANCELING: 'CANCELING',
            GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_CANCELED: 'CANCELED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
        }
        return {
            'accepted': True,
            'status': status,
            'status_name': names.get(status, f'UNKNOWN({status})'),
            'success': bool(result.success),
            'error_code': str(result.error_code),
            'message': str(result.message),
            'placed_count': int(result.placed_count),
            'feedback_events': feedback_events,
        }


def stamp_to_seconds(stamp: Any) -> float:
    """把 ROS Time 转换为有限秒值。"""
    seconds = stamp.sec
    nanoseconds = stamp.nanosec
    if (
        isinstance(seconds, bool)
        or isinstance(nanoseconds, bool)
        or not isinstance(seconds, int)
        or not isinstance(nanoseconds, int)
        or nanoseconds < 0
        or nanoseconds >= 1_000_000_000
    ):
        raise ValueError('ROS 时间戳非法')
    return float(seconds) + float(nanoseconds) * 1e-9


def line_angle_difference(angle_rad: float) -> float:
    """把无向直线的角度差归一化到 [-π/2, π/2]。"""
    return 0.5 * math.atan2(math.sin(2.0 * angle_rad), math.cos(2.0 * angle_rad))


def tail_text(path: Path, lines: int = 30) -> str:
    """读取日志末尾，用于错误提示。"""
    try:
        content = path.read_text(encoding='utf-8', errors='replace').splitlines()
    except OSError:
        return '（无法读取日志）'
    return '\n'.join(content[-lines:])


def sha256_file(path: Path) -> str:
    """计算文件 SHA-256。"""
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def load_yaml(path: Path) -> Any:
    """读取 YAML 文件并给出路径明确的错误。"""
    try:
        return yaml.safe_load(path.read_text(encoding='utf-8'))
    except Exception as exc:
        raise CliError(f'无法读取 YAML：{path}：{exc}') from exc


def task_parameters(config: Any) -> dict[str, Any]:
    """返回任务节点参数映射。"""
    try:
        values = config[TASK_NODE_NAME]['ros__parameters']
    except (KeyError, TypeError) as exc:
        raise CliError(f'{TASK_CONFIG} 缺少 {TASK_NODE_NAME}.ros__parameters') from exc
    if not isinstance(values, dict):
        raise CliError(f'{TASK_CONFIG} 的任务参数不是映射')
    return values


def vision_parameters(config: Any) -> dict[str, Any]:
    """返回视觉节点参数映射。"""
    try:
        values = config[VISION_NODE_NAME]['ros__parameters']
    except (KeyError, TypeError) as exc:
        raise CliError(f'{VISION_CONFIG} 缺少 {VISION_NODE_NAME}.ros__parameters') from exc
    if not isinstance(values, dict):
        raise CliError(f'{VISION_CONFIG} 的视觉参数不是映射')
    return values


def expected_scene_ids(scene_config: Any) -> set[str]:
    """从场景 YAML 中读取全部障碍物 ID。"""
    if not isinstance(scene_config, dict):
        raise CliError(f'{SCENE_CONFIG} 顶层必须是映射')
    boxes = scene_config.get('boxes')
    if not isinstance(boxes, list) or not boxes:
        raise CliError(f'{SCENE_CONFIG} 必须包含 boxes')
    ids = {
        str(item.get('id'))
        for item in boxes
        if isinstance(item, dict) and item.get('id')
    }
    if len(ids) != len(boxes):
        raise CliError(f'{SCENE_CONFIG} 中存在空或重复的物体 id')
    return ids


def place_target(place_config: Any, name: str) -> dict[str, list[float]]:
    """读取指定放置点的 TCP 位置与姿态。"""
    try:
        point = place_config['points'][name]
        tcp = point['tcp']
        position = [float(value) for value in tcp['position_m']]
        orientation = [
            float(value) for value in tcp['orientation_rpy_deg']
        ]
    except (KeyError, TypeError, ValueError) as exc:
        raise CliError(f'{PLACE_POINTS} 缺少放置点 {name}：{exc}') from exc
    if len(position) != 3 or len(orientation) != 3:
        raise CliError(f'放置点 {name} 的位置或姿态不是三维')
    return {'position_m': position, 'orientation_rpy_deg': orientation}


def validate_place_config(
    params: dict[str, Any],
    expected: dict[str, list[float]],
    name: str,
) -> None:
    """确认任务配置与选定示教放置点一致。"""
    try:
        actual_position = np.asarray(
            [float(value) for value in params['place_position_m']],
            dtype=float,
        )
        actual_orientation = np.asarray(
            [float(value) for value in params['place_orientation_rpy_deg']],
            dtype=float,
        )
    except (KeyError, TypeError, ValueError) as exc:
        raise CliError(f'任务配置缺少有效的放置位置或姿态：{exc}') from exc
    expected_position = np.asarray(expected['position_m'], dtype=float)
    expected_orientation = np.asarray(
        expected['orientation_rpy_deg'],
        dtype=float,
    )
    if not (
        np.allclose(actual_position, expected_position, rtol=0.0, atol=1e-7)
        and np.allclose(
            actual_orientation,
            expected_orientation,
            rtol=0.0,
            atol=1e-7,
        )
    ):
        raise CliError(
            f'{TASK_CONFIG} 的放置位姿与 {PLACE_POINTS} 中 {name} 不一致；'
            '请先同步任务配置再启动。',
        )


def check_required_files(weights: Path, vision_python: Path) -> None:
    """启动前检查本地文件与可执行程序。"""
    paths = (
        TASK_CONFIG,
        PLACE_POINTS,
        SCENE_CONFIG,
        VISION_CONFIG,
        EYE_IN_HAND_CONFIG,
        KINEMATICS_URDF,
        CONTROL_URDF,
        CONTROLLER_CONFIG,
        RVIZ_CONFIG,
        JOINT_READER,
        weights,
        vision_python,
    )
    missing = [str(path) for path in paths if not path.is_file()]
    if missing:
        raise CliError('缺少必要文件：\n  ' + '\n  '.join(missing))
    if not os.access(JOINT_READER, os.X_OK):
        raise CliError(f'只读关节读取器不可执行：{JOINT_READER}')
    if not os.access(vision_python, os.X_OK):
        raise CliError(f'视觉 Python 不可执行：{vision_python}')
    if not Path('/dev/video0').exists():
        raise CliError('找不到 /dev/video0，RealSense 相机可能未连接')
    if shutil.which('ros2') is None:
        raise CliError('当前环境找不到 ros2 命令，请通过 run_bottle2_pick_place.sh 启动')


def detect_conflicts() -> None:
    """拒绝与已有相机、Fairino 控制或站点任务进程并发运行。"""
    output = subprocess.check_output(
        ['ps', '-eo', 'pid=,args='],
        text=True,
    )
    conflicts: list[str] = []
    for line in output.splitlines():
        stripped = line.strip()
        if not stripped:
            continue
        parts = stripped.split(None, 1)
        if len(parts) != 2:
            continue
        pid_text, command = parts
        if int(pid_text) == os.getpid():
            continue
        if any(pattern.search(command) for pattern in ROBOT_CONFLICT_PATTERNS):
            conflicts.append(f'{pid_text}: {command}')
            continue
        if any(pattern.search(command) for pattern in CAMERA_CONFLICT_PATTERNS):
            conflicts.append(f'{pid_text}: {command}')
    if conflicts:
        raise CliError(
            '检测到会占用相机或 Fairino RPC 的进程，请先在对应终端停止后重试：\n  '
            + '\n  '.join(conflicts),
        )


def check_execute_gate(params: dict[str, Any]) -> None:
    """执行模式必须通过任务配置中的现场验收和运动开关。"""
    missing = [
        name
        for name in ('site_setup_verified', 'site_motion_enabled')
        if params.get(name) is not True
    ]
    if missing:
        raise CliError(
            '执行模式被拒绝：'
            f'{TASK_CONFIG} 中 {", ".join(missing)} 仍为 false。'
            '请先完成正式链路 dry-run、停止和夹爪验收，再按现场规程启用；'
            '本脚本不会自动修改安全开关。',
        )


def confirm_execute(args: argparse.Namespace) -> None:
    """真机执行前要求操作员确认现场条件。"""
    text = (
        '真机执行会激活 Fairino 驱动、使能机械臂并发送夹爪 Tool DO 指令。\n'
        '请确认：工作区内无人、无手和无关物品，急停可达，瓶子与工位已核对。'
    )
    if args.yes:
        print(text + '（已通过 --yes 确认）', flush=True)
        return
    if not sys.stdin.isatty():
        raise CliError('非交互终端执行真机模式必须显式传入 --yes')
    print(text, flush=True)
    try:
        answer = input('确认继续请输入 YES（其他输入取消）：').strip()
    except EOFError as exc:
        raise CliError('未收到确认，已取消') from exc
    if answer not in ('YES', 'yes', 'y', 'Y', '执行'):
        raise CliError('操作员未确认，已取消')


def install_stop_handlers(stop_event: threading.Event) -> None:
    """把 SIGINT/SIGTERM 转成可轮询的停止标志。"""
    def request_stop(_signum, _frame) -> None:
        if not stop_event.is_set():
            print('\n收到停止请求，正在结束当前操作并回收进程…', flush=True)
        stop_event.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)


def wait_until_ready(
    monitor: OperatorNode,
    manager: ProcessManager,
    *,
    args: argparse.Namespace,
    expected_ids: set[str],
    stop_event: threading.Event,
    need_scene: bool,
) -> set[str] | None:
    """等待关节、视觉管线、工位场景和相关服务就绪。"""
    deadline = time.monotonic() + args.startup_timeout
    last_report = 0.0
    scene_ids: set[str] | None = None
    while True:
        if stop_event.is_set():
            raise StopRequested()
        manager.check_required()
        monitor.spin_once(0.05)
        now = time.monotonic()
        if need_scene:
            scene_ids = monitor.poll_scene(expected_ids)
        scene_ok = (
            not need_scene
            or (
                scene_ids is not None
                and expected_ids <= scene_ids
                and monitor.validity_ready
                and monitor.planning_ready
                and monitor.action_ready
                and monitor.tool_do_ready
            )
        )
        if monitor.joints_ready and monitor.vision_seen and scene_ok:
            return scene_ids
        if now > deadline:
            details = []
            if not monitor.joints_ready:
                details.append('六轴 /joint_states 未就绪或已过期')
            if not monitor.vision_seen:
                details.append('未收到 /vision/bottle_axis')
            if need_scene:
                if scene_ids is None:
                    reason = (
                        f'（{monitor.scene_error}）'
                        if monitor.scene_error else ''
                    )
                    details.append(f'MoveIt 场景服务未返回{reason}')
                elif not expected_ids <= scene_ids:
                    details.append(
                        'MoveIt 场景缺少：'
                        + ', '.join(sorted(expected_ids - scene_ids)),
                    )
                if not monitor.validity_ready:
                    details.append('/check_state_validity 未就绪')
                if not monitor.planning_ready:
                    details.append('/plan_kinematic_path 未就绪')
                if not monitor.action_ready:
                    details.append(f'{ACTION_NAME} 未就绪')
                if not monitor.tool_do_ready:
                    details.append('/fairino_remote_command_service 未就绪')
            raise CliError(
                f'等待启动在 {args.startup_timeout:.1f} s 内超时：'
                + '；'.join(details),
            )
        if now - last_report >= 3.0:
            last_report = now
            print(
                '等待启动：'
                f'关节={"就绪" if monitor.joints_ready else "等待"}，'
                f'视觉={"已出流" if monitor.vision_seen else "等待"}，'
                f'场景={"就绪" if (not need_scene or scene_ok) else "等待"}',
                flush=True,
            )


def wait_stable_target(
    monitor: OperatorNode,
    manager: ProcessManager,
    *,
    timeout_s: float,
    stop_event: threading.Event,
) -> TargetObservation:
    """等待连续稳定视觉帧，期间报告当前检测状态。"""
    stability = TargetStability()
    deadline = time.monotonic() + timeout_s
    last_printed_stamp = -math.inf
    last_wait_report = 0.0
    while True:
        if stop_event.is_set():
            raise StopRequested()
        manager.check_required()
        monitor.spin_once(0.05)
        observation = monitor.latest_target()
        if observation is not None and stability.update(observation):
            return observation
        now = time.monotonic()
        if now > deadline:
            raise TimeoutError(
                f'在 {timeout_s:.1f} s 内未获得稳定的瓶体视觉目标',
            )
        if now - last_wait_report >= 2.0:
            last_wait_report = now
            if observation is None:
                print('等待视觉：当前帧没有有效 bottle 目标', flush=True)
            elif observation.stamp_s != last_printed_stamp:
                last_printed_stamp = observation.stamp_s
                print(
                    '等待视觉稳定：'
                    f'{describe_target(observation)}',
                    flush=True,
                )


def describe_target(observation: TargetObservation) -> str:
    """格式化单个视觉目标摘要。"""
    x, y, z = observation.position_m
    sx, sy, sz = observation.size_m
    return (
        f'{observation.object_id} {observation.class_name} '
        f'conf={observation.confidence:.3f} '
        f'pos=({x:+.3f}, {y:+.3f}, {z:+.3f}) m '
        f'yaw={math.degrees(observation.yaw_rad):+.1f}° '
        f'size=({sx:.3f}, {sy:.3f}, {sz:.3f}) m'
    )


def run_preview_loop(
    monitor: OperatorNode,
    manager: ProcessManager,
    stop_event: threading.Event,
) -> None:
    """持续显示实时检测目标，直到 Ctrl+C。"""
    last_stamp = -math.inf
    last_report = 0.0
    while not stop_event.is_set():
        manager.check_required()
        monitor.spin_once(0.05)
        now = time.monotonic()
        if monitor.vision_stamp_s > last_stamp:
            last_stamp = monitor.vision_stamp_s
            observation = monitor.latest_target()
            if observation is not None:
                print('视觉：' + describe_target(observation), flush=True)
            elif now - last_report >= 2.0:
                print('视觉：当前帧没有有效 bottle 目标', flush=True)
                last_report = now


def build_camera_command() -> list[str]:
    """返回与正式视觉节点匹配的 RealSense RGB-D 启动命令。"""
    return [
        'ros2', 'launch', 'realsense2_camera', 'rs_launch.py',
        'enable_color:=true',
        'enable_depth:=true',
        'align_depth.enable:=true',
        'rgb_camera.color_profile:=640x480x15',
        'depth_module.depth_profile:=640x480x15',
        'publish_tf:=false',
    ]


def build_site_command(
    *,
    args: argparse.Namespace,
    weights: Path,
) -> list[str]:
    """返回正式站点栈启动命令。"""
    command = [
        'ros2', 'launch', 'fr_auto_stack_task',
        'single_bottle_site.launch.py',
        f'kinematics_urdf:={KINEMATICS_URDF}',
        f'eye_in_hand_config:={EYE_IN_HAND_CONFIG}',
        f'task_params:={TASK_CONFIG}',
        f'scene_yaml:={SCENE_CONFIG}',
        f'vision_params:={VISION_CONFIG}',
        f'vision_python:={args.vision_python}',
        f'bottle_weights:={weights}',
        f'place:={args.place}',
        f'place_points:={PLACE_POINTS}',
    ]
    if args.mode == 'execute':
        command.extend([
            f'control_urdf:={CONTROL_URDF}',
            f'controller_config:={CONTROLLER_CONFIG}',
            'activate:=true',
        ])
    if args.speed is not None:
        command.append(f'max_tcp_speed_m_s:={args.speed / 1000.0!r}')
    if args.joint_speed is not None:
        command.append(f'max_joint_speed_rad_s:={args.joint_speed!r}')
    return command


def build_bridge_command(robot_ip: str) -> list[str]:
    """返回只读关节桥启动命令。"""
    return [
        'ros2', 'run', 'fr_auto_stack_task', 'live_joint_bridge',
        '--ros-args',
        '-p', f'reader_command:={JOINT_READER}',
        '-p', f'robot_ip:={robot_ip}',
        '-p', 'reader_rate_hz:=10.0',
    ]


def write_session_file(
    path: Path,
    *,
    args: argparse.Namespace,
    weights: Path,
    place: dict[str, list[float]],
    speeds: dict[str, float] | None,
    scene_ids: set[str] | None,
    target: TargetObservation | None,
    result: dict[str, Any] | None,
    error: str | None,
    exit_code: int,
    started_at: str,
) -> None:
    """保存本次启动摘要，便于复现与审计。"""
    payload = {
        'mode': args.mode,
        'started_at': started_at,
        'finished_at': datetime.now().astimezone().isoformat(),
        'exit_code': int(exit_code),
        'weights': str(weights),
        'weights_sha256': sha256_file(weights),
        'vision_python': str(args.vision_python),
        'task_config': str(TASK_CONFIG),
        'scene_config': str(SCENE_CONFIG),
        'place_name': args.place,
        'place_tcp': place,
        'speed': speeds,
        'scene_objects_verified': (
            sorted(scene_ids) if scene_ids is not None else None
        ),
        'target': None if target is None else target.to_dict(),
        'action_result': result,
        'error': error,
        'environment': {
            'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID'),
            'ROS_LOCALHOST_ONLY': os.environ.get('ROS_LOCALHOST_ONLY'),
        },
    }
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8',
    )


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """解析命令行参数。"""
    parser = argparse.ArgumentParser(
        prog='run_bottle2_pick_place.sh',
        description=(
            '用 bottle2_yolo26/best.pt 实时检测，并按正式 RunStackTask 链路'
            '抓取后放置到指定示教点。默认 dry-run，真机执行必须显式选择 execute。'
        ),
    )
    parser.add_argument(
        'mode',
        nargs='?',
        default='dry-run',
        choices=('preview', 'dry-run', 'execute'),
        help='preview=仅实时检测；dry-run=只读关节+整路径预检；execute=真机抓放',
    )
    parser.add_argument(
        '--place',
        default='place_1',
        help='使用 place_points.yaml 中的放置点名称（默认 place_1）',
    )
    parser.add_argument(
        '--weights',
        type=Path,
        default=DEFAULT_WEIGHTS,
        help=f'bottle2 权重路径（默认 {DEFAULT_WEIGHTS}）',
    )
    parser.add_argument(
        '--vision-python',
        type=Path,
        default=DEFAULT_VISION_PYTHON,
        help=f'视觉节点 Python（默认 {DEFAULT_VISION_PYTHON}）',
    )
    parser.add_argument(
        '--robot-ip',
        default='127.0.0.1',
        help='FR5 控制器 IP（默认 127.0.0.1，现场需按实际地址覆盖）',
    )
    parser.add_argument(
        '--startup-timeout',
        type=float,
        default=60.0,
        help='等待相机、关节、视觉和 MoveIt 服务就绪的秒数（默认 60）',
    )
    parser.add_argument(
        '--timeout',
        type=float,
        default=40.0,
        help='等待稳定视觉瓶体目标的秒数（默认 40）',
    )
    parser.add_argument(
        '--speed',
        type=float,
        default=None,
        help='TCP 线速度上限，单位 mm/s（默认沿用任务 YAML 的 max_tcp_speed_m_s）',
    )
    parser.add_argument(
        '--joint-speed',
        type=float,
        default=None,
        help='关节角速度上限，单位 rad/s（默认沿用任务 YAML 的 max_joint_speed_rad_s）',
    )
    parser.add_argument(
        '--action-timeout',
        type=float,
        default=None,
        help='等待 Action 终态的秒数；dry-run 默认 180，execute 默认 1200',
    )
    parser.add_argument(
        '--no-camera-view',
        action='store_true',
        help='不打开 rqt_image_view 实时检测窗口',
    )
    parser.add_argument(
        '--rviz',
        action='store_true',
        help='同时打开 RViz，显示机器人、已测障碍物和当前姿态',
    )
    parser.add_argument(
        '--no-gui',
        action='store_true',
        help='不打开摄像头窗口或 RViz，适合自动验收',
    )
    parser.add_argument(
        '--yes',
        action='store_true',
        help='execute 模式跳过交互确认；仅供已确认现场安全时使用',
    )
    args = parser.parse_args(argv)
    for name in ('startup_timeout', 'timeout'):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0.0:
            parser.error(f'--{name.replace("_", "-")} 必须大于 0')
    for name in ('speed', 'joint_speed'):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value <= 0.0):
            parser.error(f'--{name.replace("_", "-")} 必须大于 0')
    if args.action_timeout is None:
        args.action_timeout = 180.0 if args.mode == 'dry-run' else 1200.0
    elif not math.isfinite(args.action_timeout) or args.action_timeout <= 0.0:
        parser.error('--action-timeout 必须大于 0')
    args.weights = args.weights.expanduser().resolve()
    # 保留虚拟环境入口路径，不能 resolve 到系统 Python，否则会丢失 venv site-packages。
    args.vision_python = Path(os.path.abspath(args.vision_python.expanduser()))
    return args


def main(argv: list[str] | None = None) -> int:
    """准备环境、启动站点并执行所选模式。"""
    args = parse_args(argv)
    stop_event = threading.Event()
    started_at = datetime.now().astimezone().isoformat()
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    log_dir = ROOT / 'log' / 'bottle2_pick_place' / f'{timestamp}_{args.mode}'
    log_dir.mkdir(parents=True, exist_ok=True)

    monitor: OperatorNode | None = None
    manager: ProcessManager | None = None
    rclpy_started = False
    scene_ids: set[str] | None = None
    target: TargetObservation | None = None
    result: dict[str, Any] | None = None
    error: str | None = None
    exit_code = 1
    effective_speeds: dict[str, float] | None = None

    try:
        check_required_files(args.weights, args.vision_python)
        task_params = task_parameters(load_yaml(TASK_CONFIG))
        vision_params = vision_parameters(load_yaml(VISION_CONFIG))
        scene_config = load_yaml(SCENE_CONFIG)
        places = load_yaml(PLACE_POINTS)
        expected_ids = expected_scene_ids(scene_config)
        selected_place = place_target(places, args.place)
        validate_place_config(task_params, selected_place, args.place)
        effective_speeds = {
            'tcp_mm_s': (
                float(args.speed) if args.speed is not None
                else float(task_params.get('max_tcp_speed_m_s', 0.0)) * 1000.0
            ),
            'joint_rad_s': (
                float(args.joint_speed) if args.joint_speed is not None
                else float(task_params.get('max_joint_speed_rad_s', 0.0))
            ),
        }
        if args.mode == 'execute':
            check_execute_gate(task_params)
            confirm_execute(args)
        detect_conflicts()

        print(
            f'模式={args.mode}，模型={args.weights}，放置点={args.place}',
            flush=True,
        )
        print(
            '放置 TCP='
            f'{selected_place["position_m"]}，RPY='
            f'{selected_place["orientation_rpy_deg"]}',
            flush=True,
        )
        print(
            f'速度：TCP={effective_speeds["tcp_mm_s"]:g} mm/s，'
            f'关节={effective_speeds["joint_rad_s"]:g} rad/s',
            flush=True,
        )
        print('日志目录：' + str(log_dir), flush=True)

        rclpy.init(
            args=None,
            signal_handler_options=SignalHandlerOptions.NO,
        )
        rclpy_started = True
        install_stop_handlers(stop_event)
        monitor = OperatorNode(
            detections_topic=str(vision_params.get(
                'output_topic', '/vision/bottle_axis',
            )),
            target_class=str(task_params.get('target_class', 'bottle')),
            min_confidence=float(task_params.get('min_confidence', 0.70)),
            max_detection_age_s=float(
                task_params.get('max_detection_age_s', 1.0),
            ),
            joint_max_age_s=float(
                task_params.get('joint_state_max_age_s', 0.5),
            ),
            need_tool_do=args.mode == 'execute',
        )

        manager = ProcessManager(log_dir)
        manager.start('realsense', build_camera_command(), required=True)
        manager.start(
            'site_stack',
            build_site_command(args=args, weights=args.weights),
            required=True,
        )
        if args.mode != 'execute':
            manager.start(
                'joint_bridge',
                build_bridge_command(args.robot_ip),
                required=True,
            )

        display_available = bool(os.environ.get('DISPLAY'))
        if (
            display_available
            and not args.no_gui
            and not args.no_camera_view
        ):
            manager.start(
                'camera_view',
                [
                    'ros2', 'run', 'rqt_image_view', 'rqt_image_view',
                    DEBUG_IMAGE_TOPIC,
                ],
                required=False,
            )
        if display_available and not args.no_gui and args.rviz:
            manager.start(
                'scene_markers',
                [
                    'ros2', 'run', 'fr_auto_stack_task', 'site_preview',
                    '--ros-args',
                    '-p', f'scene_yaml:={SCENE_CONFIG}',
                    '-p', 'floor_z_m:=-0.67',
                ],
                required=False,
            )
            manager.start(
                'rviz',
                ['rviz2', '-d', str(RVIZ_CONFIG)],
                required=False,
            )

        need_scene = args.mode != 'preview'
        scene_ids = wait_until_ready(
            monitor,
            manager,
            args=args,
            expected_ids=expected_ids,
            stop_event=stop_event,
            need_scene=need_scene,
        )
        if scene_ids is not None:
            print(
                'MoveIt 场景已确认障碍物：' + ', '.join(sorted(scene_ids)),
                flush=True,
            )
        print(
            '站点栈已就绪：'
            f'{"真实控制已激活" if args.mode == "execute" else "只读关节反馈"}，'
            f'相机与视觉已出流。',
            flush=True,
        )
        if display_available and not args.no_gui:
            print(
                '实时检测窗口=' + ('关' if args.no_camera_view else '开')
                + '，RViz=' + ('开' if args.rviz else '关'),
                flush=True,
            )

        if args.mode == 'preview':
            print('实时检测中；按 Ctrl+C 结束。', flush=True)
            run_preview_loop(monitor, manager, stop_event)
            exit_code = 0
        else:
            target = wait_stable_target(
                monitor,
                manager,
                timeout_s=args.timeout,
                stop_event=stop_event,
            )
            print('稳定视觉目标：' + describe_target(target), flush=True)
            current = monitor.latest_target()
            if current is None:
                raise CliError('发送 Goal 前最新视觉帧已失效，请重试')
            result = monitor.run_action(
                dry_run=args.mode == 'dry-run',
                timeout_s=args.action_timeout,
                stop_event=stop_event,
                check_children=manager.check_required,
            )
            print(
                'Action 终态：'
                f"{result['status_name']}，success={result['success']}，"
                f"error_code={result['error_code']}",
                flush=True,
            )
            print(result['message'], flush=True)
            if args.mode == 'execute' and result['success']:
                print(
                    '命令链已完成，但真实任务回报的 placed_count 只统计模拟数量；'
                    f'请现场确认瓶子已被夹住并放在 {args.place}。',
                    flush=True,
                )
            exit_code = 0 if (
                result['success'] and result['status_name'] == 'SUCCEEDED'
            ) else 4
    except StopRequested:
        error = '用户停止'
        exit_code = 130
    except KeyboardInterrupt:
        error = '用户停止'
        exit_code = 130
    except TimeoutError as exc:
        error = str(exc)
        exit_code = 3
    except CliError as exc:
        error = str(exc)
        exit_code = 2
    except Exception as exc:
        error = f'{type(exc).__name__}: {exc}'
        exit_code = 1
    finally:
        if manager is not None:
            if args.mode == 'execute':
                stop_order = [
                    'rviz', 'scene_markers', 'camera_view',
                    'site_stack', 'realsense',
                ]
            else:
                stop_order = [
                    'rviz', 'scene_markers', 'camera_view',
                    'joint_bridge', 'site_stack', 'realsense',
                ]
            manager.stop_all(stop_order)
        if monitor is not None:
            monitor.close()
        if rclpy_started:
            rclpy.try_shutdown()

    if error is not None and exit_code != 130:
        print('错误：' + error, file=sys.stderr, flush=True)
    elif error is not None:
        print(error, file=sys.stderr, flush=True)
    if args.mode == 'dry-run' and result is not None and result['success']:
        print(
            'dry-run 通过：未发送机械臂轨迹或 Tool DO 命令。'
            '真机执行还需完成现场验收并启用安全开关。',
            flush=True,
        )
    if args.mode == 'preview' and exit_code == 0 and result is None:
        print('实时检测已结束。', flush=True)
    print('本次日志目录：' + str(log_dir), flush=True)

    try:
        write_session_file(
            log_dir / 'session.json',
            args=args,
            weights=args.weights,
            place=selected_place if 'selected_place' in locals() else {},
            speeds=effective_speeds,
            scene_ids=scene_ids,
            target=target,
            result=result,
            error=error,
            exit_code=exit_code,
            started_at=started_at,
        )
    except Exception as exc:
        print(f'警告：写入 session.json 失败：{exc}', file=sys.stderr)
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
