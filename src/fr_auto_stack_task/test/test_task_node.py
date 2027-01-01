"""在隔离 ROS 域中验证任务节点的 Action、并发、取消与超时."""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Any, Callable
from uuid import uuid4

from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
import pytest

from fr_auto_stack_interfaces.action import RunStackTask
from fr_auto_stack_interfaces.msg import (
    DetectedObject,
    DetectedObjectArray,
)
from fr_auto_stack_task.gripper_task import EXECUTION_PHASES
from fr_auto_stack_task.task_node import TaskNode, make_feedback_qos
from fr_auto_stack_task.task_session import TaskSessionError


DETECTIONS_TOPIC = '/vision/detected_objects'
ACTION_NAME = '/task/run_stack_task'


@pytest.fixture(scope='module', autouse=True)
def _ros_context():
    """本模块测试共享一次 rclpy 初始化."""
    os.environ['ROS_DOMAIN_ID'] = '96'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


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
    specs = (
        [{}]
        if object_specs is None
        else list(object_specs)
    )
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


class TaskHarness:
    """在后台多线程执行器中运行任务节点和 Action 客户端."""

    def __init__(
        self,
        overrides: dict[str, Any] | None = None,
    ) -> None:
        """创建节点、发布器、Action 客户端并等待服务就绪."""
        parameters = [
            Parameter(name=name, value=value)
            for name, value in (overrides or {}).items()
        ]
        self.task_node = TaskNode(parameter_overrides=parameters)
        self.client_node = Node(f'task_test_client_{uuid4().hex[:8]}')
        self.detections = self.client_node.create_publisher(
            DetectedObjectArray,
            DETECTIONS_TOPIC,
            1,
        )
        self.action_client = ActionClient(
            self.client_node,
            RunStackTask,
            ACTION_NAME,
            feedback_sub_qos_profile=make_feedback_qos(),
        )
        self._feedback: list[Any] = []
        self._feedback_lock = threading.Lock()
        # 直接验证服务端发布的所有 Feedback。rclpy 收到 Result 后清除 ActionClient 回调。
        self._feedback_subscription = self.client_node.create_subscription(
            RunStackTask.Impl.FeedbackMessage, ACTION_NAME + '/_action/feedback',
            self._on_feedback, make_feedback_qos(),
        )
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.task_node)
        self.executor.add_node(self.client_node)
        self._thread = threading.Thread(
            target=self.executor.spin,
            daemon=True,
        )
        self._thread.start()
        self._goal_handles: list[Any] = []
        self._streams: list[tuple[threading.Event, threading.Thread]] = []
        self._closed = False
        try:
            if not self.action_client.wait_for_server(timeout_sec=5.0):
                raise RuntimeError('任务 Action 服务在 5 秒内未就绪')
            self._wait_for_subscription()
        except Exception:
            self.close()
            raise

    def _wait_for_subscription(self, timeout_s: float = 5.0) -> None:
        """等待任务节点匹配检测 Topic 订阅."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.detections.get_subscription_count() > 0:
                return
            time.sleep(0.05)
        raise RuntimeError('任务节点未订阅检测 Topic')

    def _on_feedback(self, message: Any) -> None:
        """记录 Action Feedback 中的 Feedback 字段."""
        with self._feedback_lock:
            self._feedback.append(message.feedback)

    def snapshot_feedback(self) -> list[Any]:
        """返回当前已收到的 Feedback 快照."""
        with self._feedback_lock:
            return list(self._feedback)

    def clear_feedback(self) -> None:
        """清空 Feedback 记录."""
        with self._feedback_lock:
            self._feedback.clear()

    def start_stream(
        self,
        factory: Callable[[], DetectedObjectArray],
        *,
        period_s: float = 0.05,
    ) -> threading.Event:
        """在后台周期性发布由 factory 构造的检测消息."""
        stop_event = threading.Event()

        def publish_loop() -> None:
            """按周期发布，直到测试停止."""
            while not stop_event.is_set():
                self.detections.publish(factory())
                stop_event.wait(period_s)

        thread = threading.Thread(target=publish_loop, daemon=True)
        thread.start()
        self._streams.append((stop_event, thread))
        return stop_event

    @staticmethod
    def wait_future(future: Any, timeout_s: float = 8.0) -> Any:
        """等待 rclpy Future 完成并返回结果."""
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if time.monotonic() >= deadline:
                raise TimeoutError('等待 Action future 超时')
            time.sleep(0.01)
        return future.result()

    def send_goal_async(
        self,
        target_count: int,
        dry_run: bool,
    ) -> Any:
        """异步发送 RunStackTask Goal 并返回 Goal future."""
        goal = RunStackTask.Goal()
        goal.target_count = int(target_count)
        goal.dry_run = bool(dry_run)
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(self._remember_goal)
        return future

    def _remember_goal(self, future: Any) -> None:
        """记录已收到响应的 GoalHandle 以便测试清理."""
        try:
            handle = future.result()
        except Exception:
            return
        if handle is not None:
            self._goal_handles.append(handle)

    def run_goal(
        self,
        target_count: int = 1,
        dry_run: bool = True,
        *,
        timeout_s: float = 8.0,
    ) -> tuple[Any, Any, list[Any]]:
        """发送 Goal 并等待 Result，返回 GoalHandle、响应和 Feedback."""
        self.clear_feedback()
        goal_handle = self.wait_future(
            self.send_goal_async(target_count, dry_run),
            timeout_s,
        )
        if goal_handle is None:
            return None, None, self.snapshot_feedback()
        response = self.wait_future(
            goal_handle.get_result_async(),
            timeout_s,
        )
        return goal_handle, response, self.snapshot_feedback()

    def close(self) -> None:
        """停止发布线程和执行器并销毁节点."""
        if self._closed:
            return
        self._closed = True
        for stop_event, thread in self._streams:
            stop_event.set()
        for _, thread in self._streams:
            thread.join(timeout=1.0)
        for handle in list(self._goal_handles):
            if not getattr(handle, 'accepted', False):
                continue
            try:
                result_future = handle.get_result_async()
                if not result_future.done():
                    try:
                        handle.cancel_goal_async()
                    except Exception:
                        pass
                _wait_future_with_timeout(result_future, 3.0)
            except Exception:
                pass
        self.executor.shutdown()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        try:
            self.action_client.destroy()
        except Exception:
            pass
        self.client_node.destroy_node()
        self.task_node.destroy_node()


@pytest.fixture
def make_harness():
    """创建测试 Harness 并在测试结束后统一清理."""
    harnesses: list[TaskHarness] = []

    def factory(**overrides: Any) -> TaskHarness:
        harness = TaskHarness(overrides)
        harnesses.append(harness)
        return harness

    yield factory
    for harness in harnesses:
        harness.close()


def _assert_feedback_contract(feedback: list[Any]) -> None:
    """检查 Feedback 的索引、总数和单调进度约定."""
    previous = 0.0
    for item in feedback:
        assert item.current_index == 0
        assert item.total == 1
        assert 0.0 <= item.progress <= 1.0
        assert item.progress >= previous
        previous = item.progress


def _wait_future_with_timeout(
    future: Any,
    timeout_s: float,
) -> bool:
    """等待 Future 完成，不抛异常."""
    deadline = time.monotonic() + timeout_s
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.01)
    return future.done()


def test_dry_run_success_with_cached_observations(
    make_harness: Callable[..., TaskHarness],
) -> None:
    """默认 disabled 后端应允许 dry-run 并返回完整 Feedback."""
    harness = make_harness()
    harness.start_stream(
        lambda: _make_detection_array(time.time()),
    )
    time.sleep(0.25)
    goal_handle, response, feedback = harness.run_goal(1, True)
    assert goal_handle is not None
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    result = response.result
    assert result.success is True
    assert result.placed_count == 1
    assert result.error_code == 'OK'
    assert 'dry-run' in result.message
    assert 'real_placed_count=0' in result.message
    assert [item.phase for item in feedback] == [
        'waiting_for_observations',
        'validating',
        'planning',
        'dry_run_complete',
    ]
    _assert_feedback_contract(feedback)
    assert [item.progress for item in feedback] == [0.0, 0.0, 0.0, 1.0]


def test_fake_execution_success_emits_eight_phases(
    make_harness: Callable[..., TaskHarness],
) -> None:
    """Fake 后端应完成 8 阶段并发布从 0 到 1 的阶段 Feedback."""
    harness = make_harness(
        execution_backend='fake',
        gripper_open_time_s=0.0,
        gripper_close_time_s=0.0,
        fake_phase_delay_s=0.0,
    )
    harness.start_stream(
        lambda: _make_detection_array(time.time()),
    )
    time.sleep(0.25)
    goal_handle, response, feedback = harness.run_goal(1, False)
    assert goal_handle is not None
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    result = response.result
    assert result.success is True
    assert result.placed_count == 1
    assert result.error_code == 'OK'
    assert 'fake backend' in result.message
    assert 'real_placed_count=0' in result.message
    phases = [
        'waiting_for_observations',
        'validating',
        'planning',
        *EXECUTION_PHASES,
        'retreating',
    ]
    # Result 和 Feedback 分别经由服务与话题传输，末尾 Feedback 可能稍后到达。
    deadline = time.monotonic() + 1.0
    while len(feedback) < len(phases) and time.monotonic() < deadline:
        time.sleep(0.01)
        feedback = harness.snapshot_feedback()
    assert [item.phase for item in feedback] == phases
    _assert_feedback_contract(feedback)
    assert feedback[-1].progress == pytest.approx(1.0)
    assert feedback[-1].phase == 'retreating'


def test_disabled_backend_returns_robot_not_ready(
    make_harness: Callable[..., TaskHarness],
) -> None:
    """默认 disabled 后端收到非 dry-run Goal 应立即返回 ROBOT_NOT_READY."""
    harness = make_harness()
    _, response, feedback = harness.run_goal(1, False)
    assert response.status == GoalStatus.STATUS_ABORTED
    result = response.result
    assert result.success is False
    assert result.placed_count == 0
    assert result.error_code == 'ROBOT_NOT_READY'
    assert 'real_placed_count=0' in result.message
    assert feedback == []


@pytest.mark.parametrize('target_count', [0, 2])
def test_invalid_goal_target_count_is_aborted(
    make_harness: Callable[..., TaskHarness],
    target_count: int,
) -> None:
    """target_count 不是 1 时应返回 INVALID_GOAL 且不等待观测."""
    harness = make_harness()
    _, response, feedback = harness.run_goal(target_count, True)
    assert response.status == GoalStatus.STATUS_ABORTED
    result = response.result
    assert result.success is False
    assert result.placed_count == 0
    assert result.error_code == 'INVALID_GOAL'
    assert feedback == []


def test_observation_timeout_returns_timeout(
    make_harness: Callable[..., TaskHarness],
) -> None:
    """没有视觉消息时应在 observation_timeout_s 后返回 TIMEOUT."""
    harness = make_harness(observation_timeout_s=0.3)
    _, response, feedback = harness.run_goal(
        1,
        True,
        timeout_s=5.0,
    )
    assert response.status == GoalStatus.STATUS_ABORTED
    result = response.result
    assert result.success is False
    assert result.placed_count == 0
    assert result.error_code == 'TIMEOUT'
    assert [item.phase for item in feedback] == [
        'waiting_for_observations',
    ]
    assert feedback[0].progress == 0.0


def test_stale_detection_is_rejected(
    make_harness: Callable[..., TaskHarness],
) -> None:
    """已缓存但过期的视觉帧应直接返回 STALE_DETECTION."""
    harness = make_harness()
    harness.start_stream(
        lambda: _make_detection_array(time.time() - 5.0),
    )
    time.sleep(0.25)
    _, response, feedback = harness.run_goal(1, True)
    assert response.status == GoalStatus.STATUS_ABORTED
    result = response.result
    assert result.success is False
    assert result.placed_count == 0
    assert result.error_code == 'STALE_DETECTION'
    assert [item.phase for item in feedback] == [
        'waiting_for_observations',
        'validating',
    ]


def test_empty_detection_array_returns_no_objects(
    make_harness: Callable[..., TaskHarness],
) -> None:
    """合法 frame 但 objects 为空时应返回 NO_OBJECTS."""
    harness = make_harness()
    harness.start_stream(
        lambda: _make_detection_array(
            time.time(),
            object_specs=[],
        ),
    )
    time.sleep(0.25)
    _, response, feedback = harness.run_goal(1, True)
    assert response.status == GoalStatus.STATUS_ABORTED
    result = response.result
    assert result.success is False
    assert result.placed_count == 0
    assert result.error_code == 'NO_OBJECTS'
    assert [item.phase for item in feedback] == [
        'waiting_for_observations',
        'validating',
    ]


def test_valid_frame_followed_by_empty_frames_still_succeeds(
    make_harness: Callable[..., TaskHarness],
) -> None:
    """有效帧之后紧跟空数组帧时，应沿用最近有效观测而不是立即失败."""
    harness = make_harness()
    harness.detections.publish(_make_detection_array(time.time()))
    time.sleep(0.1)
    harness.start_stream(
        lambda: _make_detection_array(time.time(), object_specs=[]),
    )
    time.sleep(0.15)
    _, response, _ = harness.run_goal(1, True)
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.success is True


@pytest.mark.parametrize(
    'object_spec',
    [
        {'confidence': 0.5},
        {'class_name': 'carton'},
        {'position_m': (float('nan'), 0.0, 0.28)},
    ],
)
def test_invalid_observation_details_return_invalid_observation(
    make_harness: Callable[..., TaskHarness],
    object_spec: dict[str, Any],
) -> None:
    """低置信度、错误类别和 NaN 位姿均应映射为 INVALID_OBSERVATION."""
    harness = make_harness()
    harness.start_stream(
        lambda: _make_detection_array(
            time.time(),
            object_specs=[object_spec],
        ),
    )
    time.sleep(0.25)
    _, response, feedback = harness.run_goal(1, True)
    assert response.status == GoalStatus.STATUS_ABORTED
    result = response.result
    assert result.success is False
    assert result.placed_count == 0
    assert result.error_code == 'INVALID_OBSERVATION'
    assert [item.phase for item in feedback] == [
        'waiting_for_observations',
        'validating',
    ]


def test_second_goal_is_rejected_while_first_is_running(
    make_harness: Callable[..., TaskHarness],
) -> None:
    """活动 Goal 运行期间第二个 Goal 应在 Goal 回调被拒绝."""
    harness = make_harness(
        execution_backend='fake',
        gripper_open_time_s=0.0,
        gripper_close_time_s=0.0,
        fake_phase_delay_s=0.15,
    )
    harness.start_stream(
        lambda: _make_detection_array(time.time()),
    )
    time.sleep(0.25)
    first_future = harness.send_goal_async(1, False)
    first_handle = harness.wait_future(first_future, 5.0)
    assert first_handle is not None
    assert first_handle.accepted is True

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if harness.snapshot_feedback():
            break
        time.sleep(0.01)
    assert harness.snapshot_feedback(), '首个 Goal 未产生 Feedback'

    second_future = harness.send_goal_async(1, True)
    second_handle = harness.wait_future(second_future, 5.0)
    assert second_handle is not None
    assert second_handle.accepted is False

    response = harness.wait_future(
        first_handle.get_result_async(),
        10.0,
    )
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.success is True
    assert response.result.placed_count == 1
    assert response.result.error_code == 'OK'
    feedback = harness.snapshot_feedback()
    phases = [item.phase for item in feedback]
    assert 'retreating' in phases
    assert phases[-1] == 'retreating'
    assert feedback[-2].phase == 'retreating'
    assert feedback[-2].progress == pytest.approx(0.875)
    assert feedback[-1].progress == pytest.approx(1.0)


def test_cancel_running_goal_returns_cancelled(
    make_harness: Callable[..., TaskHarness],
) -> None:
    """在阶段边界取消应返回 CANCELLED 且停止后续阶段 Feedback."""
    harness = make_harness(
        execution_backend='fake',
        gripper_open_time_s=0.0,
        gripper_close_time_s=0.0,
        fake_phase_delay_s=0.2,
    )
    harness.start_stream(
        lambda: _make_detection_array(time.time()),
    )
    time.sleep(0.25)
    goal_handle = harness.wait_future(
        harness.send_goal_async(1, False),
        5.0,
    )
    assert goal_handle is not None
    assert goal_handle.accepted is True

    deadline = time.monotonic() + 5.0
    saw_target_phase = False
    while time.monotonic() < deadline:
        phases = [
            item.phase for item in harness.snapshot_feedback()
        ]
        if 'descending_to_grasp' in phases:
            saw_target_phase = True
            break
        time.sleep(0.01)
    assert saw_target_phase, '未观察到 descending_to_grasp 阶段'

    cancel_future = goal_handle.cancel_goal_async()
    cancel_response = harness.wait_future(cancel_future, 5.0)
    assert cancel_response.return_code == 0
    assert len(cancel_response.goals_canceling) == 1

    response = harness.wait_future(
        goal_handle.get_result_async(),
        10.0,
    )
    assert response.status == GoalStatus.STATUS_CANCELED
    result = response.result
    assert result.success is False
    assert result.placed_count == 0
    assert result.error_code == 'CANCELLED'
    assert 'real_placed_count=0' in result.message

    feedback_count = len(harness.snapshot_feedback())
    time.sleep(0.3)
    assert len(harness.snapshot_feedback()) == feedback_count
    phases = [item.phase for item in harness.snapshot_feedback()]
    assert 'closing_gripper' not in phases
    assert 'retreating' not in phases


@pytest.mark.parametrize(
    ('overrides', 'expected_code'),
    [
        ({'execution_backend': 'real'}, 'CONFIG_INVALID'),
        ({'fake_phase_delay_s': -0.1}, 'CONFIG_INVALID'),
        ({'place_position_m': [0.40, 0.20]}, 'CONFIG_INVALID'),
        ({'min_confidence': 'high'}, 'CONFIG_INVALID'),
    ],
)
def test_invalid_startup_parameters_fail_node_creation(
    overrides: dict[str, Any],
    expected_code: str,
) -> None:
    """非法或类型错误的参数应在节点构造阶段失败."""
    parameters = [
        Parameter(name=name, value=value)
        for name, value in overrides.items()
    ]
    with pytest.raises(TaskSessionError) as info:
        TaskNode(parameter_overrides=parameters)
    assert info.value.code == expected_code


def test_empty_dynamic_array_parameter_from_yaml_is_accepted() -> None:
    """Humble 将 YAML 空序列读成 None 时，可选数组参数应视为空."""
    node = TaskNode(parameter_overrides=[
        Parameter(name='execution_backend', value='trajectory_mock'),
        Parameter(name='grasp_orientation_rpy_deg', value=None),
    ])
    try:
        assert node._trajectory is not None
    finally:
        node.destroy_node()
