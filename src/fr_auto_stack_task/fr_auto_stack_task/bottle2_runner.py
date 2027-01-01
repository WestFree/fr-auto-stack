"""单瓶视觉抓放 launch 的运行节点：等待就绪、稳定视觉并发送任务 Action。"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import signal
import sys
import threading
import time
from typing import Any

from action_msgs.msg import GoalStatus
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetStateValidity
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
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
from std_msgs.msg import Bool

from fr_auto_stack_interfaces.action import RunStackTask
from fr_auto_stack_interfaces.msg import DetectedObjectArray


JOINT_NAMES = ('j1', 'j2', 'j3', 'j4', 'j5', 'j6')


def stamp_to_seconds(stamp: Any) -> float:
    """把 ROS 时间戳转换为浮点秒。"""
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def line_angle_difference(angle_rad: float) -> float:
    """把无向直线的角度差归一化到 [-π/2, π/2]。"""
    return 0.5 * math.atan2(
        math.sin(2.0 * angle_rad),
        math.cos(2.0 * angle_rad),
    )


@dataclass(frozen=True)
class TargetObservation:
    """当前帧中可用的单个瓶体目标。"""

    stamp_s: float
    object_id: str
    class_name: str
    position_m: np.ndarray
    yaw_rad: float
    upright: bool
    size_m: np.ndarray
    confidence: float


def describe_target(observation: TargetObservation) -> str:
    """格式化单个视觉目标摘要。"""
    x, y, z = observation.position_m
    sx, sy, sz = observation.size_m
    pose = '直立' if observation.upright else '横放'
    return (
        f'{observation.object_id} {observation.class_name} '
        f'{pose} conf={observation.confidence:.3f} '
        f'pos=({x:+.3f}, {y:+.3f}, {z:+.3f}) m '
        f'yaw={math.degrees(observation.yaw_rad):+.1f}° '
        f'size=({sx:.3f}, {sy:.3f}, {sz:.3f}) m'
    )


class TargetStability:
    """要求连续多帧瓶体位置和姿态保持一致后再执行。"""

    def __init__(
        self,
        *,
        position_tolerance_m: float = 0.01,
        yaw_tolerance_deg: float = 5.0,
        min_samples: int = 3,
        min_span_s: float = 0.25,
    ) -> None:
        self._position_tolerance_m = position_tolerance_m
        self._yaw_tolerance_deg = yaw_tolerance_deg
        self._min_samples = min_samples
        self._min_span_s = min_span_s
        self._last_stamp_s = -math.inf
        self._samples: deque[TargetObservation] = deque(maxlen=5)

    @property
    def stable(self) -> bool:
        """返回当前窗口是否满足数量和时长要求。"""
        if len(self._samples) < self._min_samples:
            return False
        span = self._samples[-1].stamp_s - self._samples[0].stamp_s
        return span >= self._min_span_s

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
            if first.upright or observation.upright:
                yaw_delta = 0.0
            else:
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


class Bottle2Runner(Node):
    """订阅视觉与关节反馈、检查工位场景并发送正式任务 Action。"""

    def __init__(self) -> None:
        super().__init__('bottle2_runner')
        self.declare_parameter('mode', 'dry-run')
        self.declare_parameter('detections_topic', '/vision/bottle_axis')
        self.declare_parameter('target_class', 'bottle')
        self.declare_parameter('min_confidence', 0.70)
        self.declare_parameter('max_detection_age_s', 1.0)
        self.declare_parameter('joint_state_max_age_s', 0.5)
        self.declare_parameter('startup_timeout_s', 60.0)
        self.declare_parameter('target_timeout_s', 40.0)
        self.declare_parameter('action_timeout_s', 180.0)
        self.declare_parameter('require_scene', True)
        self.declare_parameter('expected_scene_objects', ['pallet'])
        self.declare_parameter('need_tool_do', False)
        self.declare_parameter('position_tolerance_m', 0.01)
        self.declare_parameter('axis_tolerance_deg', 5.0)
        self.declare_parameter('place_name', '')
        self.declare_parameter('log_path', '')
        self.declare_parameter(
            'quiet_topic', '/fr_auto_stack_vision/set_quiet',
        )

        self.mode = str(self.get_parameter('mode').value)
        if self.mode not in ('preview', 'dry-run', 'execute'):
            raise ValueError(f'不支持的 mode：{self.mode}')
        self._target_class = str(self.get_parameter('target_class').value)
        self._min_confidence = float(
            self.get_parameter('min_confidence').value,
        )
        self._max_detection_age_s = float(
            self.get_parameter('max_detection_age_s').value,
        )
        self._joint_state_max_age_s = float(
            self.get_parameter('joint_state_max_age_s').value,
        )
        self.startup_timeout_s = float(
            self.get_parameter('startup_timeout_s').value,
        )
        self.target_timeout_s = float(
            self.get_parameter('target_timeout_s').value,
        )
        self.action_timeout_s = float(
            self.get_parameter('action_timeout_s').value,
        )
        self._require_scene = bool(self.get_parameter('require_scene').value)
        self._expected_scene = {
            str(item) for item in self.get_parameter('expected_scene_objects').value
        }
        self._need_tool_do = bool(self.get_parameter('need_tool_do').value)

        self._vision_message: DetectedObjectArray | None = None
        self._vision_count = 0
        self._vision_stamp_s = -math.inf
        self._last_joint_state: JointState | None = None
        self._scene_ids: set[str] | None = None
        self._scene_future = None
        self._scene_error = ''
        self._scene_next_query_at = 0.0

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
            str(self.get_parameter('detections_topic').value),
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
            GetPlanningScene, '/get_planning_scene',
        )
        self.validity_client = self.create_client(
            GetStateValidity, '/check_state_validity',
        )
        self.planning_client = self.create_client(
            GetMotionPlan, '/plan_kinematic_path',
        )
        self.action_client = ActionClient(
            self,
            RunStackTask,
            '/task/run_stack_task',
            feedback_sub_qos_profile=feedback_qos,
        )
        self._quiet_publisher = self.create_publisher(
            Bool, str(self.get_parameter('quiet_topic').value), 1,
        )
        self.tool_do_client = None
        if self._need_tool_do:
            from fairino_msgs.srv import RemoteCmdInterface
            self.tool_do_client = self.create_client(
                RemoteCmdInterface, '/fairino_remote_command_service',
            )

    def _on_vision(self, message: DetectedObjectArray) -> None:
        self._vision_message = message
        self._vision_count += 1
        try:
            self._vision_stamp_s = stamp_to_seconds(message.header.stamp)
        except Exception:
            self._vision_stamp_s = -math.inf

    def _on_joint_state(self, message: JointState) -> None:
        self._last_joint_state = message

    @property
    def vision_seen(self) -> bool:
        return self._vision_count > 0

    @property
    def vision_stamp_s(self) -> float:
        return self._vision_stamp_s

    @property
    def joints_ready(self) -> bool:
        message = self._last_joint_state
        if message is None or not message.name:
            return False
        positions = dict(zip(message.name, message.position))
        if any(name not in positions for name in JOINT_NAMES):
            return False
        age = self.now_s() - stamp_to_seconds(message.header.stamp)
        if not -0.05 <= age <= self._joint_state_max_age_s:
            return False
        return all(
            isinstance(positions[name], (int, float))
            and math.isfinite(float(positions[name]))
            for name in JOINT_NAMES
        )

    @property
    def scene_ids(self) -> set[str] | None:
        return self._scene_ids

    @property
    def scene_error(self) -> str:
        return self._scene_error

    @property
    def validity_ready(self) -> bool:
        return self.validity_client.service_is_ready()

    @property
    def planning_ready(self) -> bool:
        return self.planning_client.service_is_ready()

    @property
    def action_ready(self) -> bool:
        return self.action_client.server_is_ready()

    @property
    def tool_do_ready(self) -> bool:
        return self.tool_do_client is None or self.tool_do_client.service_is_ready()

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def latest_target(self) -> TargetObservation | None:
        """解析最新消息；单瓶、新鲜且字段合法时返回目标。"""
        message = self._vision_message
        if message is None or message.header.frame_id != 'base_link':
            return None
        if len(message.objects) != 1:
            return None
        stamp_s = stamp_to_seconds(message.header.stamp)
        age = self.now_s() - stamp_s
        if not -0.05 <= age <= self._max_detection_age_s:
            return None
        item = message.objects[0]
        if item.class_name != self._target_class:
            return None
        confidence = float(item.confidence)
        if not math.isfinite(confidence) or confidence < self._min_confidence:
            return None
        if item.header.frame_id != message.header.frame_id:
            return None
        if abs(stamp_to_seconds(item.header.stamp) - stamp_s) > 1e-6:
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
        # 局部 +X 为瓶体长轴；竖直时按直立瓶处理。
        axis = np.array([
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y + z * w),
            2.0 * (x * z - y * w),
        ])
        upright = abs(float(axis[2])) >= 0.7
        yaw = math.atan2(axis[1], axis[0])
        return TargetObservation(
            stamp_s=stamp_s,
            object_id=str(item.object_id),
            class_name=str(item.class_name),
            position_m=position,
            yaw_rad=yaw,
            upright=upright,
            size_m=size,
            confidence=confidence,
        )

    def poll_scene(self) -> set[str] | None:
        """异步读取工位场景世界物体 ID 集合。"""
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

    def scene_ready(self) -> bool:
        if not self._require_scene:
            return True
        return (
            self._scene_ids is not None
            and self._expected_scene <= self._scene_ids
            and self.validity_ready
            and self.planning_ready
            and self.action_ready
            and self.tool_do_ready
        )

    def send_goal(
        self, dry_run: bool, stop_event: threading.Event,
    ) -> tuple[bool, str]:
        """发送一次 RunStackTask Goal，打印反馈并返回是否成功。"""
        self._set_vision_quiet()
        goal = RunStackTask.Goal()
        goal.target_count = 1
        goal.dry_run = bool(dry_run)
        last_phase = None

        def on_feedback(message: Any) -> None:
            nonlocal last_phase
            item = message.feedback
            phase = str(item.phase)
            if phase != last_phase:
                last_phase = phase
                print(
                    f"  [{float(item.progress) * 100:5.1f}%] {phase}",
                    flush=True,
                )

        goal_future = self.action_client.send_goal_async(
            goal, feedback_callback=on_feedback,
        )
        deadline = time.monotonic() + 10.0
        while not goal_future.done():
            if stop_event.is_set():
                return False, '用户停止'
            self._spin_once()
            if time.monotonic() > deadline:
                return False, '等待 Action 接受超时'
        handle = goal_future.result()
        if handle is None or not handle.accepted:
            return False, '任务节点拒绝 Goal'
        print('Action 已接受，正在执行/规划；按 Ctrl+C 请求取消。', flush=True)
        result_future = handle.get_result_async()
        deadline = time.monotonic() + self.action_timeout_s
        while not result_future.done():
            if stop_event.is_set():
                handle.cancel_goal_async()
                stop_deadline = time.monotonic() + 20.0
                while not result_future.done() and time.monotonic() < stop_deadline:
                    self._spin_once()
                return False, '用户停止'
            self._spin_once()
            if time.monotonic() > deadline:
                handle.cancel_goal_async()
                return False, f'等待任务终态超过 {self.action_timeout_s:.0f} s'
        response = result_future.result()
        names = {
            GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_CANCELED: 'CANCELED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
        }
        status_name = names.get(int(response.status), str(response.status))
        result = response.result
        print(
            f'Action 终态：{status_name}，success={bool(result.success)}，'
            f'error_code={result.error_code}',
            flush=True,
        )
        print(str(result.message), flush=True)
        ok = bool(result.success) and status_name == 'SUCCEEDED'
        return ok, str(result.message)

    def _set_vision_quiet(self) -> None:
        """行动下发时让视觉节点停止继续输出提醒."""
        message = Bool()
        message.data = True
        self._quiet_publisher.publish(message)
        for _ in range(3):
            self._spin_once(0.02)

    def _spin_once(self, timeout_s: float = 0.05) -> None:
        time.sleep(0.0)
        self._executor.spin_once(timeout_sec=timeout_s)

    def attach_executor(self, executor: SingleThreadedExecutor) -> None:
        self._executor = executor


class _Tee:
    """把 stdout/stderr 同时写到终端和日志文件。"""

    def __init__(self, stream: Any, handle: Any) -> None:
        self._stream = stream
        self._handle = handle

    def write(self, text: str) -> int:
        try:
            self._stream.write(text)
        except Exception:
            pass
        try:
            self._handle.write(text)
            self._handle.flush()
        except Exception:
            pass
        return len(text)

    def flush(self) -> None:
        try:
            self._stream.flush()
        except Exception:
            pass
        try:
            self._handle.flush()
        except Exception:
            pass


def main(argv: list[str] | None = None) -> int:
    """运行等待、预览或任务执行流程。"""
    rclpy.init(
        args=argv, signal_handler_options=SignalHandlerOptions.NO,
    )
    node = None
    executor = None
    stopping = threading.Event()
    stdout, stderr = sys.stdout, sys.stderr
    log_handle = None

    def request_stop(_signum, _frame) -> None:
        stopping.set()

    handlers = {
        sig: signal.signal(sig, request_stop)
        for sig in (signal.SIGINT, signal.SIGTERM)
    }
    try:
        node = Bottle2Runner()
        log_path = str(node.get_parameter('log_path').value).strip()
        if log_path:
            from pathlib import Path
            path = Path(log_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            log_handle = path.open('a', encoding='utf-8')
            sys.stdout = _Tee(stdout, log_handle)
            sys.stderr = _Tee(stderr, log_handle)
            print(f'日志文件：{path}', flush=True)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        node.attach_executor(executor)
        mode = node.mode
        print(
            '单瓶任务启动：'
            f'mode={mode}'
            + (
                f' place={node.get_parameter("place_name").value}'
                if node.get_parameter('place_name').value else ''
            )
            + '，等待关节、视觉与场景就绪…',
            flush=True,
        )
        deadline = time.monotonic() + node.startup_timeout_s
        last_report = 0.0
        while True:
            if stopping.is_set():
                print('已停止。', flush=True)
                return 0
            node._spin_once()
            if node._require_scene:
                node.poll_scene()
            ready = (
                node.joints_ready
                and node.vision_seen
                and node.scene_ready()
            )
            if ready:
                break
            if time.monotonic() > deadline:
                details = []
                if not node.joints_ready:
                    details.append('六轴 /joint_states 未就绪或已过期')
                if not node.vision_seen:
                    details.append('未收到 /vision/bottle_axis')
                if node._require_scene:
                    if node.scene_ids is None:
                        reason = f'（{node.scene_error}）' if node.scene_error else ''
                        details.append(f'MoveIt 场景服务未返回{reason}')
                    elif not node._expected_scene <= node.scene_ids:
                        details.append(
                            'MoveIt 场景缺少：'
                            + ', '.join(sorted(node._expected_scene - node.scene_ids)),
                        )
                    if not node.validity_ready:
                        details.append('/check_state_validity 未就绪')
                    if not node.planning_ready:
                        details.append('/plan_kinematic_path 未就绪')
                    if not node.action_ready:
                        details.append('/task/run_stack_task 未就绪')
                    if not node.tool_do_ready:
                        details.append('/fairino_remote_command_service 未就绪')
                print(
                    f'等待启动超时（{node.startup_timeout_s:.0f} s）：'
                    + '；'.join(details),
                    file=sys.stderr,
                    flush=True,
                )
                return 2
            now = time.monotonic()
            if now - last_report >= 3.0:
                last_report = now
                print(
                    '等待启动：'
                    f'关节={"就绪" if node.joints_ready else "等待"}，'
                    f'视觉={"已出流" if node.vision_seen else "等待"}，'
                    f'场景={"就绪" if node.scene_ready() else "等待"}',
                    flush=True,
                )
        if node._require_scene and node.scene_ids is not None:
            print(
                'MoveIt 场景已确认障碍物：'
                + ', '.join(sorted(node.scene_ids)),
                flush=True,
            )
        print(
            '站点栈已就绪：'
            f'{"真实控制已激活" if mode == "execute" else "只读关节反馈"}，'
            '相机与视觉已出流。',
            flush=True,
        )

        if mode == 'preview':
            print('实时检测中；按 Ctrl+C 结束。', flush=True)
            last_stamp = -math.inf
            last_report = 0.0
            while True:
                if stopping.is_set():
                    print('实时检测已结束。', flush=True)
                    return 0
                node._spin_once()
                if node.vision_stamp_s > last_stamp:
                    last_stamp = node.vision_stamp_s
                    target = node.latest_target()
                    if target is not None:
                        print('视觉：' + describe_target(target), flush=True)
                    elif time.monotonic() - last_report >= 2.0:
                        print('视觉：当前帧没有有效 bottle 目标', flush=True)
                        last_report = time.monotonic()

        stability = TargetStability(
            position_tolerance_m=float(
                node.get_parameter('position_tolerance_m').value,
            ),
            yaw_tolerance_deg=float(
                node.get_parameter('axis_tolerance_deg').value,
            ),
        )
        target_deadline = time.monotonic() + node.target_timeout_s
        last_wait_report = 0.0
        while True:
            if stopping.is_set():
                print('已停止。', flush=True)
                return 0
            node._spin_once()
            target = node.latest_target()
            if target is not None and stability.update(target):
                break
            if time.monotonic() > target_deadline:
                print(
                    f'在 {node.target_timeout_s:.0f} s 内未获得稳定的瓶体视觉目标',
                    file=sys.stderr,
                    flush=True,
                )
                return 3
            if time.monotonic() - last_wait_report >= 2.0:
                last_wait_report = time.monotonic()
                if target is None:
                    print('等待视觉：当前帧没有有效 bottle 目标', flush=True)
                else:
                    print('等待视觉稳定：' + describe_target(target), flush=True)
        print('稳定视觉目标：' + describe_target(target), flush=True)
        ok, message = node.send_goal(
            dry_run=(mode != 'execute'), stop_event=stopping,
        )
        if stopping.is_set():
            print('已停止。', flush=True)
            return 0
        if ok and mode == 'dry-run':
            print('dry-run 通过：未发送机械臂轨迹或 Tool DO 命令。', flush=True)
        elif ok and mode == 'execute':
            print('命令链已完成；请现场确认瓶子已被夹住并放到指定放置点。', flush=True)
        return 0 if ok else 4
    except (KeyboardInterrupt, ExternalShutdownException):
        print('已停止。', flush=True)
        return 0
    except Exception as exc:  # noqa: BLE001
        print(f'运行失败：{type(exc).__name__}: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        sys.stdout, sys.stderr = stdout, stderr
        if log_handle is not None:
            try:
                log_handle.close()
            except Exception:
                pass
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
