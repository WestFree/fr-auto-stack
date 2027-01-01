"""ROS 2 任务节点：订阅视觉检测并提供 RunStackTask Action."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field
import math
from pathlib import Path
import signal
import sys
import threading
import time
from typing import Any

from ament_index_python.packages import get_package_share_directory
import numpy as np
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import (
    ExternalShutdownException,
    MultiThreadedExecutor,
)
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
import rclpy
from rclpy.signals import SignalHandlerOptions

from fr_auto_stack_interfaces.action import RunStackTask
from fr_auto_stack_interfaces.msg import DetectedObjectArray

from .fairino_tool_do import FairinoToolDOService
from .gripper_interface import FairinoToolDOGripper
from .gripper_task import (
    MotionCancelledError,
    MotionError,
    MotionInvalidTargetError,
    MotionUnreachableError,
)
from .task_session import (
    ERROR_CANCELLED,
    ERROR_EXECUTION_FAILED,
    ERROR_INTERNAL_ERROR,
    ERROR_INVALID_GOAL,
    ERROR_INVALID_OBSERVATION,
    ERROR_PLANNING_FAILED,
    ERROR_ROBOT_NOT_READY,
    ERROR_TIMEOUT,
    WAITING_PHASE,
    TaskFeedback,
    TaskOutcome,
    TaskSessionConfig,
    TaskSessionError,
    map_vision_error,
    run_dry_run,
    run_task,
    validate_goal_request,
)
from .trajectory_backend import (
    TrajectoryMotionBackend,
    TrajectorySettings,
    TrajectoryUnavailable,
)
from .vision_target_planner import (
    DetectionArraySnapshot,
    VisionTargetError,
    VisionTargetPlan,
    plan_pick_place_targets,
    snapshot_from_detected_object_array,
)


DEFAULT_DETECTIONS_TOPIC = '/vision/detected_objects'
DEFAULT_ACTION_NAME = '/task/run_stack_task'
DEFAULT_OBSERVATION_TIMEOUT_S = 2.0
DEFAULT_PLACE_POSITION_M = [0.40, 0.20, 0.25]
DEFAULT_FEEDBACK_HISTORY_DEPTH = 64
TRAJECTORY_MODES = ('trajectory_mock', 'trajectory_real')


def make_detection_qos() -> QoSProfile:
    """返回与视觉检测发布端匹配的订阅 QoS."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def make_feedback_qos() -> QoSProfile:
    """返回深度足够保留完整阶段序列的 Feedback QoS."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=DEFAULT_FEEDBACK_HISTORY_DEPTH,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def _finite_number(value: Any, name: str) -> float:
    """校验有限数值参数."""
    if isinstance(value, bool):
        raise TaskSessionError('CONFIG_INVALID', f'{name} 不能是布尔值')
    try:
        converted = float(value)
    except (TypeError, ValueError) as exc:
        raise TaskSessionError(
            'CONFIG_INVALID',
            f'{name} 不是合法数值',
        ) from exc
    if not math.isfinite(converted):
        raise TaskSessionError(
            'CONFIG_INVALID',
            f'{name} 必须是有限数值',
        )
    return converted


def _non_empty_name(value: Any, name: str) -> str:
    """校验非空且不含空白字符的名称参数."""
    if not isinstance(value, str) or not value.strip():
        raise TaskSessionError('CONFIG_INVALID', f'{name} 必须是非空字符串')
    if any(character.isspace() for character in value):
        raise TaskSessionError('CONFIG_INVALID', f'{name} 不能包含空白字符')
    return value


@dataclass(frozen=True)
class TaskNodeConfig:
    """任务节点的 Topic、Action、后端和观测超时配置."""

    detections_topic: str = DEFAULT_DETECTIONS_TOPIC
    action_name: str = DEFAULT_ACTION_NAME
    execution_backend: str = 'disabled'
    observation_timeout_s: float = DEFAULT_OBSERVATION_TIMEOUT_S
    session: TaskSessionConfig = field(default_factory=TaskSessionConfig)

    def __post_init__(self) -> None:
        """校验节点级参数范围."""
        object.__setattr__(
            self,
            'detections_topic',
            _non_empty_name(self.detections_topic, 'detections_topic'),
        )
        object.__setattr__(
            self,
            'action_name',
            _non_empty_name(self.action_name, 'action_name'),
        )
        modes = ('disabled', 'fake', *TRAJECTORY_MODES)
        if self.execution_backend not in modes:
            raise TaskSessionError(
                'CONFIG_INVALID',
                f'execution_backend 必须是 {modes} 之一，'
                f'实际为 {self.execution_backend!r}',
            )
        timeout = _finite_number(
            self.observation_timeout_s,
            'observation_timeout_s',
        )
        if timeout <= 0.0:
            raise TaskSessionError(
                'CONFIG_INVALID',
                'observation_timeout_s 必须大于 0',
            )
        object.__setattr__(self, 'observation_timeout_s', timeout)
        if not isinstance(self.session, TaskSessionConfig):
            raise TaskSessionError(
                'CONFIG_INVALID',
                'session 必须是 TaskSessionConfig',
            )

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典."""
        return {
            'detections_topic': self.detections_topic,
            'action_name': self.action_name,
            'execution_backend': self.execution_backend,
            'observation_timeout_s': float(self.observation_timeout_s),
            'session': self.session.to_dict(),
        }


@dataclass(frozen=True)
class _CachedObservation:
    """最新一帧视觉消息的解析结果，解析失败时记录错误."""

    snapshot: DetectionArraySnapshot | None
    error: VisionTargetError | None


class TaskNode(Node):
    """订阅视觉检测并提供 RunStackTask Action 的任务节点."""

    def __init__(
        self,
        *,
        parameter_overrides: Sequence[Any] | None = None,
    ) -> None:
        """声明参数、校验配置、创建订阅和 Action Server."""
        try:
            super().__init__(
                'fr_auto_stack_task_node',
                parameter_overrides=parameter_overrides,
            )
        except Exception as exc:
            raise TaskSessionError(
                'CONFIG_INVALID',
                f'节点参数初始化失败：{exc}',
            ) from exc
        try:
            self.config = self._load_config()
            self._state_lock = threading.Lock()
            self._observation_condition = threading.Condition()
            self._latest_observation: _CachedObservation | None = None
            self._last_valid_observation: _CachedObservation | None = None
            self._pending_goal = False
            self._stopping = False
            self._active_goal_id: bytes | None = None
            self._active_cancel_event: threading.Event | None = None
            self._callback_group = ReentrantCallbackGroup()
            self._trajectory = None
            self._tool_do = None
            self._site_motion_enabled = False
            self.shutdown_timeout_s = 3.0 + max(
                self.config.session.gripper_open_time_s, self.config.session.gripper_close_time_s,
            )
            if self.config.execution_backend in TRAJECTORY_MODES:
                self._configure_trajectory()
            self._subscription = self.create_subscription(
                DetectedObjectArray,
                self.config.detections_topic,
                self._on_detections,
                make_detection_qos(),
                callback_group=self._callback_group,
            )
            self._action_server = ActionServer(
                self,
                RunStackTask,
                self.config.action_name,
                self._execute_callback,
                callback_group=self._callback_group,
                goal_callback=self._goal_callback,
                handle_accepted_callback=self._handle_accepted_callback,
                cancel_callback=self._cancel_callback,
                feedback_pub_qos_profile=make_feedback_qos(),
            )
        except Exception:
            self.destroy_node()
            raise
        self.get_logger().info(
            'fr_auto_stack_task_node 已启动：'
            f'observations={self.config.detections_topic}，'
            f'action={self.config.action_name}，'
            f'execution_backend={self.config.execution_backend}'
        )

    def destroy_node(self):
        """释放轨迹客户端以及节点拥有的 ROS 实体。"""
        trajectory = getattr(self, '_trajectory', None)
        if trajectory is not None:
            trajectory.close()
            self._trajectory = None
        return super().destroy_node()

    def begin_shutdown(self) -> None:
        """拒绝新 Goal，并在 ROS 通信仍可用时取消活动任务。"""
        with self._state_lock:
            self._stopping = True
            if self._active_cancel_event is not None:
                self._active_cancel_event.set()
        with self._observation_condition:
            self._observation_condition.notify_all()

    def has_active_work(self) -> bool:
        """返回执行器是否仍需处理 Goal、取消或最后的控制器反馈。"""
        with self._state_lock:
            return self._pending_goal or self._active_goal_id is not None

    def _declare_parameter(self, name: str, default: Any) -> Any:
        """声明并读取单个参数，类型或声明失败转换为配置错误."""
        try:
            return self.declare_parameter(name, default).value
        except Exception as exc:
            raise TaskSessionError(
                'CONFIG_INVALID',
                f'参数 {name} 声明或类型校验失败：{exc}',
            ) from exc

    def _load_config(self) -> TaskNodeConfig:
        """读取全部节点参数并构造已校验配置."""
        axis_height = self._declare_parameter('bottle_axis_grasp_height_m', -1.0)
        grasp_orientation = self._optional_array('grasp_orientation_rpy_deg')
        place_orientation = self._optional_array('place_orientation_rpy_deg')
        session = TaskSessionConfig(
            place_position_m=self._declare_parameter(
                'place_position_m',
                DEFAULT_PLACE_POSITION_M,
            ),
            target_class=self._declare_parameter(
                'target_class',
                'bottle',
            ),
            min_confidence=self._declare_parameter(
                'min_confidence',
                0.9,
            ),
            max_detection_age_s=self._declare_parameter(
                'max_detection_age_s',
                1.0,
            ),
            bottle_diameter_m=self._declare_parameter(
                'bottle_diameter_m',
                0.060,
            ),
            grasp_depth_below_detection_m=self._declare_parameter(
                'grasp_depth_below_detection_m',
                0.030,
            ),
            workspace_radius_m=self._declare_parameter(
                'workspace_radius_m',
                0.85,
            ),
            min_safe_z_m=self._declare_parameter(
                'min_safe_z_m',
                0.05,
            ),
            approach_height_m=self._declare_parameter(
                'approach_height_m',
                0.10,
            ),
            lift_height_m=self._declare_parameter(
                'lift_height_m',
                0.10,
            ),
            retreat_height_m=self._declare_parameter(
                'retreat_height_m',
                0.10,
            ),
            retreat_inward_m=self._declare_parameter(
                'retreat_inward_m',
                0.0,
            ),
            motion_timeout_s=self._declare_parameter(
                'motion_timeout_s',
                10.0,
            ),
            gripper_open_time_s=self._declare_parameter(
                'gripper_open_time_s',
                0.5,
            ),
            gripper_close_time_s=self._declare_parameter(
                'gripper_close_time_s',
                0.5,
            ),
            fake_phase_delay_s=self._declare_parameter(
                'fake_phase_delay_s',
                0.0,
            ),
            grasp_yaw_rad=self._declare_parameter('grasp_yaw_rad', 0.0),
            hover_trial_above_detection_m=self._declare_parameter(
                'hover_trial_above_detection_m', 0.0,
            ),
            hover_trial_transfer_to_place=self._declare_parameter(
                'hover_trial_transfer_to_place', False,
            ),
            grasp_orientation_rpy_deg=grasp_orientation or None,
            grasp_yaw_tracks_bottle_axis=self._declare_parameter(
                'grasp_yaw_tracks_bottle_axis', False,
            ),
            grasp_reference_axis_yaw_deg=self._declare_parameter(
                'grasp_reference_axis_yaw_deg', 0.0,
            ),
            place_orientation_rpy_deg=place_orientation or None,
            bottle_axis_grasp_height_m=None if axis_height == -1.0 else axis_height,
            bottle_upright_grasp_depth_m=self._declare_parameter(
                'bottle_upright_grasp_depth_m', 0.065,
            ),
            closing_axis_tool_deg=self._declare_parameter('closing_axis_tool_deg', 0.0),
            max_grasp_axis_error_deg=self._declare_parameter('max_grasp_axis_error_deg', 15.0),
        )
        session.vision_config()
        return TaskNodeConfig(
            detections_topic=self._declare_parameter(
                'detections_topic',
                DEFAULT_DETECTIONS_TOPIC,
            ),
            action_name=self._declare_parameter(
                'action_name',
                DEFAULT_ACTION_NAME,
            ),
            execution_backend=self._declare_parameter(
                'execution_backend',
                'disabled',
            ),
            observation_timeout_s=self._declare_parameter(
                'observation_timeout_s',
                DEFAULT_OBSERVATION_TIMEOUT_S,
            ),
            session=session,
        )

    def _positive_parameter(self, name: str, default: float) -> float:
        value = _finite_number(self._declare_parameter(name, default), name)
        if value <= 0.0:
            raise TaskSessionError('CONFIG_INVALID', f'{name} 必须大于 0')
        return value

    def _optional_array(self, name: str) -> tuple:
        """读取可选数组，未配置时保留空值。"""
        descriptor = ParameterDescriptor(dynamic_typing=True)
        value = self.declare_parameter(name, [], descriptor).value
        # ROS 2 Humble 会把 YAML 中的空序列 [] 读成 None，而不是空列表。
        if value is None:
            return ()
        if not isinstance(value, (list, tuple, bytes)):
            raise TaskSessionError('CONFIG_INVALID', f'{name} 必须是数值数组')
        return tuple(_finite_number(item, name) for item in value)

    def _optional_strings(self, name: str) -> tuple[str, ...]:
        """读取可选字符串数组，YAML 空序列按空元组处理。"""
        descriptor = ParameterDescriptor(dynamic_typing=True)
        value = self.declare_parameter(name, [], descriptor).value
        if value is None:
            return ()
        if not isinstance(value, (list, tuple)) or not all(
            isinstance(item, str) and item.strip() for item in value
        ):
            raise TaskSessionError('CONFIG_INVALID', f'{name} 必须是非空字符串数组')
        return tuple(item.strip() for item in value)

    def _configure_trajectory(self) -> None:
        """建立轨迹后端，真实模式从已配置的站点服务读取信息。"""
        real = self.config.execution_backend == 'trajectory_real'
        action = self._declare_parameter(
            'trajectory_action',
            '/fairino5_controller/follow_joint_trajectory' if real else
            '/bottle_mock/sim_arm_controller/follow_joint_trajectory',
        )
        joint_states = self._declare_parameter(
            'joint_states_topic', '/joint_states' if real else '/bottle_mock/joint_states',
        )
        mock_endpoints = all(name.startswith('/bottle_mock/') for name in (action, joint_states))
        if not real and not mock_endpoints:
            raise TaskSessionError('CONFIG_INVALID', 'trajectory_mock 只使用 /bottle_mock 下的端点')
        validity_service = self._declare_parameter(
            'state_validity_service', '/check_state_validity' if real else '',
        )
        if real and not validity_service:
            raise TaskSessionError('CONFIG_INVALID', '真实模式必须配置工位碰撞检查服务')
        objects = self.declare_parameter(
            'required_scene_objects', ['workbench'] if real else [],
            ParameterDescriptor(dynamic_typing=True),
        ).value
        if not isinstance(objects, (list, tuple, bytes)) or not all(
            isinstance(item, str) and item.strip() for item in objects
        ):
            raise TaskSessionError('CONFIG_INVALID', 'required_scene_objects 必须是物体 ID 数组')
        required_scene_objects = tuple(name.strip() for name in objects)
        if real and not required_scene_objects:
            raise TaskSessionError('CONFIG_INVALID', '真实模式需要配置工位场景物体 ID')
        default_speed = 0.15 if real else 0.5
        if self.config.session.hover_trial_above_detection_m > 0.0:
            default_speed = 0.08
        tcp_speed = _finite_number(
            self._declare_parameter('max_tcp_speed_m_s', 0.0), 'max_tcp_speed_m_s',
        )
        if tcp_speed < 0.0:
            raise TaskSessionError('CONFIG_INVALID', 'max_tcp_speed_m_s 不能小于 0')
        elbow_bend = _finite_number(self._declare_parameter('min_elbow_bend_deg', 0.0),
                                    'min_elbow_bend_deg')
        if elbow_bend < 0.0:
            raise TaskSessionError('CONFIG_INVALID', 'J3 余量不合法')
        planning_service = self._declare_parameter(
            'planning_service', '/plan_kinematic_path' if real else '',
        )
        if not isinstance(planning_service, str):
            raise TaskSessionError('CONFIG_INVALID', 'planning_service 必须是字符串')
        planning_service = planning_service.strip()
        if real and not planning_service:
            raise TaskSessionError(
                'CONFIG_INVALID', '真实模式必须配置 OMPL 自由空间规划服务',
            )
        ompl_group = _non_empty_name(
            self._declare_parameter('ompl_group', 'fairino5_v6_group'),
            'ompl_group',
        )
        ompl_planning_time = self._positive_parameter('ompl_planning_time_s', 2.0)
        ompl_response_timeout = self._positive_parameter('ompl_response_timeout_s', 5.0)
        ompl_sample_step = self._positive_parameter('ompl_sample_step_rad', 0.05)
        if ompl_response_timeout <= ompl_planning_time:
            raise TaskSessionError(
                'CONFIG_INVALID', 'OMPL 响应超时必须大于规划时间',
            )
        lifting_support_objects = self._optional_strings(
            'lifting_support_objects',
        )
        lifting_support_clearance = _finite_number(
            self._declare_parameter('lifting_support_clearance_m', 0.0),
            'lifting_support_clearance_m',
        )
        if lifting_support_clearance < 0.0 or (
            lifting_support_clearance > 0.0 and not lifting_support_objects
        ):
            raise TaskSessionError(
                'CONFIG_INVALID',
                '起瓶支撑接触余量必须非负，且配置余量时必须指定支撑物体',
            )
        settings = TrajectorySettings(
            action=action,
            joint_states=joint_states,
            validity_service=validity_service,
            planning_group=self._declare_parameter('planning_group', ''),
            scene_service=self._declare_parameter('planning_scene_service', '/get_planning_scene'),
            required_scene_objects=required_scene_objects,
            payload_length_m=self._positive_parameter('bottle_length_m', 0.23),
            max_state_age_s=self._positive_parameter('joint_state_max_age_s', 0.5),
            max_joint_speed_rad_s=self._positive_parameter(
                'max_joint_speed_rad_s', default_speed,
            ),
            max_tcp_speed_m_s=tcp_speed,
            min_point_period_s=self._positive_parameter('min_point_period_s', 0.12),
            position_tolerance_m=self._positive_parameter('position_tolerance_m', 0.002),
            orientation_tolerance_deg=self._positive_parameter('orientation_tolerance_deg', 0.5),
            start_tolerance_rad=self._positive_parameter('start_tolerance_rad', 0.01),
            response_timeout_s=self._positive_parameter('controller_response_timeout_s', 2.0),
            settle_timeout_s=self._positive_parameter('controller_settle_timeout_s', 1.0),
            planning_service=planning_service,
            ompl_group=ompl_group,
            ompl_planning_time_s=ompl_planning_time,
            ompl_response_timeout_s=ompl_response_timeout,
            ompl_sample_step_rad=ompl_sample_step,
            min_elbow_bend_rad=math.radians(elbow_bend),
            monitor_scene_changes=self._declare_parameter('monitor_scene_changes', real),
            lifting_support_objects=lifting_support_objects,
            lifting_support_clearance_m=lifting_support_clearance,
        )
        default_urdf = (Path(get_package_share_directory('fr_auto_stack_task'))
                        / 'urdf' / 'fairino5_v6_gripper.urdf')
        urdf = Path(self._declare_parameter('kinematics_urdf', str(default_urdf)))
        self._trajectory = TrajectoryMotionBackend(self, self._callback_group, urdf, settings)
        self._flange_tcp = self._trajectory.flange_tcp
        self.shutdown_timeout_s += 2.0 * settings.response_timeout_s
        self._pregrasp_recheck = self._declare_parameter('require_pregrasp_recheck', False)
        self._pregrasp_timeout_s = self._positive_parameter('pregrasp_recheck_timeout_s', 2.0)
        self._drift_tolerance_m = self._positive_parameter('grasp_target_drift_m', 0.01)
        self._axis_drift_deg = self._positive_parameter('bottle_axis_drift_deg', 10.0)
        if real:
            self._site_motion_enabled = self._declare_parameter('site_motion_enabled', False)
            site_setup_verified = self._declare_parameter('site_setup_verified', False)
            self._open_pulse_ms = self._declare_parameter('gripper_open_pulse_ms', 0)
            self._close_pulse_ms = self._declare_parameter('gripper_close_pulse_ms', 0)
            if self._site_motion_enabled:
                if not site_setup_verified:
                    raise TaskSessionError('CONFIG_INVALID', '真机工位、停机及夹爪尚未完成现场验收')
                if not settings.planning_service or not settings.monitor_scene_changes:
                    raise TaskSessionError(
                        'CONFIG_INVALID', '真实任务须配置 OMPL 自由空间规划和场景监测',
                    )
                if self.config.session.target_class != 'bottle' or (
                    self.config.session.min_confidence < 0.60
                ):
                    raise TaskSessionError('CONFIG_INVALID', '真实单瓶任务要求 bottle 阈值至少 0.60')
                if not all(1 <= ms <= 2000 for ms in (self._open_pulse_ms, self._close_pulse_ms)):
                    raise TaskSessionError('CONFIG_INVALID', '启用真机前需要填入实测开合脉宽')
                tool_timeout = self._positive_parameter('tool_do_timeout_s', 1.0)
                self._tool_do = FairinoToolDOService(
                    self, self._callback_group,
                    self._declare_parameter('tool_do_service', '/fairino_remote_command_service'),
                    tool_timeout,
                )
                self.shutdown_timeout_s += tool_timeout + max(
                    self._open_pulse_ms, self._close_pulse_ms,
                ) / 1000.0

    def _on_detections(self, message: DetectedObjectArray) -> None:
        """缓存最新视觉检测消息，不在订阅回调中执行规划或运动."""
        try:
            observation = _CachedObservation(
                snapshot=snapshot_from_detected_object_array(message),
                error=None,
            )
        except VisionTargetError as exc:
            observation = _CachedObservation(snapshot=None, error=exc)
            self.get_logger().debug(f'视觉消息解析失败：{exc}')
        except Exception as exc:
            observation = _CachedObservation(
                snapshot=None,
                error=VisionTargetError(
                    'DETECTION_SCHEMA_INVALID',
                    f'视觉消息适配异常：{exc}',
                ),
            )
            self.get_logger().warning(f'视觉消息适配异常：{exc}')
        with self._observation_condition:
            self._latest_observation = observation
            snapshot = observation.snapshot
            if (snapshot is not None and snapshot.frame_id == 'base_link'
                    and len(snapshot.objects) == 1):
                item = snapshot.objects[0]
                age = self.get_clock().now().nanoseconds * 1e-9 - snapshot.stamp_s
                if (item.class_name == self.config.session.target_class
                        and item.confidence >= self.config.session.min_confidence
                        and -0.05 <= age <= self.config.session.max_detection_age_s
                        and (self._last_valid_observation is None
                             or snapshot.stamp_s > self._last_valid_observation.snapshot.stamp_s)):
                    self._last_valid_observation = observation
            self._observation_condition.notify_all()

    def _goal_callback(self, goal_request: Any) -> GoalResponse:
        """同一时间只接受一个活动 Goal，其余在 Goal 阶段直接拒绝."""
        del goal_request
        with self._state_lock:
            busy = self._stopping or self._active_goal_id is not None or self._pending_goal
            if not busy:
                self._pending_goal = True
        if busy:
            self.get_logger().warning('已有活动或刚接受的任务，拒绝新的 Goal')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _handle_accepted_callback(self, goal_handle: Any) -> None:
        """登记活动 Goal 和取消信号，再启动执行回调."""
        goal_id = bytes(goal_handle.goal_id.uuid)
        with self._state_lock:
            self._pending_goal = False
            self._active_goal_id = goal_id
            self._active_cancel_event = threading.Event()
            if self._stopping:
                self._active_cancel_event.set()
        goal_handle.execute()

    def _cancel_callback(self, goal_handle: Any) -> CancelResponse:
        """只接受当前活动 Goal 的取消请求并设置取消标志."""
        goal_id = bytes(goal_handle.goal_id.uuid)
        with self._state_lock:
            if self._active_goal_id is None or self._active_goal_id != goal_id:
                return CancelResponse.REJECT
            cancel_event = self._active_cancel_event
            if cancel_event is not None:
                cancel_event.set()
        with self._observation_condition:
            self._observation_condition.notify_all()
        self.get_logger().info('已接受取消请求，通知当前任务及已使用的轨迹控制器')
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle: Any) -> RunStackTask.Result:
        """执行一个已接受的 Goal 并发布 Feedback 与最终 Result."""
        goal_id = bytes(goal_handle.goal_id.uuid)
        with self._state_lock:
            cancel_event = self._active_cancel_event
            conflicting = False
            if self._active_goal_id is None:
                self._active_goal_id = goal_id
                cancel_event = threading.Event()
                self._active_cancel_event = cancel_event
                self._pending_goal = False
            elif self._active_goal_id != goal_id:
                cancel_event = threading.Event()
                conflicting = True
            else:
                conflicting = False
                if cancel_event is None:
                    cancel_event = threading.Event()
                    self._active_cancel_event = cancel_event
        if conflicting:
            self.get_logger().warning('收到并发执行回调，按已有活动任务处理并拒绝')
            outcome = TaskOutcome(
                success=False,
                placed_count=0,
                error_code=ERROR_INVALID_GOAL,
                message=(
                    '已有活动任务，拒绝并发执行；'
                    '未执行动作，real_placed_count=0'
                ),
            )
            return self._finish(goal_handle, outcome, threading.Event())
        try:
            try:
                outcome = self._run_goal(goal_handle, cancel_event)
            except Exception as exc:
                self.get_logger().error(f'任务执行异常：{exc}')
                outcome = TaskOutcome(
                    success=False,
                    placed_count=0,
                    error_code=ERROR_INTERNAL_ERROR,
                    message=(
                        f'任务执行内部异常：{exc}；real_placed_count=0'
                    ),
                )
            return self._finish(goal_handle, outcome, cancel_event)
        finally:
            with self._state_lock:
                if self._active_goal_id == goal_id:
                    self._active_goal_id = None
                    self._active_cancel_event = None
                    self._pending_goal = False

    def _set_terminal_state(
        self,
        goal_handle: Any,
        outcome: TaskOutcome,
    ) -> None:
        """根据结果设置 Goal 的终态."""
        try:
            if outcome.error_code == ERROR_CANCELLED:
                if self._stopping and not goal_handle.is_cancel_requested:
                    goal_handle.abort()
                    return
                # rclpy 在取消回调返回后才将 Goal 切换为 CANCELING。
                deadline = time.monotonic() + 0.25
                while not goal_handle.is_cancel_requested and time.monotonic() < deadline:
                    time.sleep(0.01)
                goal_handle.canceled()
            elif outcome.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
        except Exception as exc:
            self.get_logger().warning(f'设置 Goal 终态失败：{exc}')

    def _finish(
        self,
        goal_handle: Any,
        outcome: TaskOutcome,
        cancel_event: threading.Event,
    ) -> RunStackTask.Result:
        """处理迟到取消，设置终态并构造 Action Result."""
        if (
            cancel_event.is_set()
            and outcome.success
            and outcome.error_code != ERROR_CANCELLED
        ):
            outcome = TaskOutcome(
                success=False,
                placed_count=0,
                error_code=ERROR_CANCELLED,
                message=(
                    '任务在返回结果前收到取消请求，按取消处理；'
                    f'夹爪命令状态={self._command_state(outcome)}，'
                    'real_placed_count=0'
                ),
                plan=outcome.plan,
                task_result=outcome.task_result,
                feedback_events=outcome.feedback_events,
                simulated_placed_count=0,
                real_placed_count=0,
                transform_placeholder=outcome.transform_placeholder,
                timing_placeholder=outcome.timing_placeholder,
                target_source=outcome.target_source,
            )
        self._set_terminal_state(goal_handle, outcome)
        result = RunStackTask.Result()
        result.success = bool(outcome.success)
        result.placed_count = int(outcome.placed_count)
        result.error_code = str(outcome.error_code)
        result.message = str(outcome.message)
        if outcome.success:
            self.get_logger().info(
                f'任务完成：placed_count={result.placed_count}，'
                f'error_code={result.error_code}，{result.message}'
            )
        else:
            self.get_logger().warning(
                f'任务结束：placed_count={result.placed_count}，'
                f'error_code={result.error_code}，{result.message}'
            )
        return result

    @staticmethod
    def _command_state(outcome: TaskOutcome) -> str:
        """返回任务结果中记录的夹爪命令状态."""
        if outcome.task_result is None:
            return 'unknown'
        return str(outcome.task_result.final_commanded_state)

    def _run_goal(
        self,
        goal_handle: Any,
        cancel_event: threading.Event,
    ) -> TaskOutcome:
        """校验 Goal、等待视觉快照并执行 dry-run 或假后端."""
        request = goal_handle.request
        try:
            goal = validate_goal_request(
                int(request.target_count),
                bool(request.dry_run),
            )
        except TaskSessionError as exc:
            return TaskOutcome(
                success=False,
                placed_count=0,
                error_code=exc.code,
                message=(
                    f'Goal 被拒绝：{exc.message}；'
                    '未执行动作，real_placed_count=0'
                ),
            )

        if not goal.dry_run and (
            self.config.execution_backend == 'disabled'
            or (self.config.execution_backend == 'trajectory_real'
                and not self._site_motion_enabled)
        ):
            return TaskOutcome(
                success=False,
                placed_count=0,
                error_code=ERROR_ROBOT_NOT_READY,
                message=(
                    f'execution_backend={self.config.execution_backend}，未启用执行；'
                    '非 dry-run Goal 被拒绝，未执行运动或夹爪动作，'
                    'real_placed_count=0'
                ),
            )

        self._publish_feedback(
            goal_handle,
            TaskFeedback(
                phase=WAITING_PHASE,
                current_index=0,
                total=goal.target_count,
                progress=0.0,
            ),
        )
        observation, wait_result = self._wait_for_observation(
            self.config.observation_timeout_s,
            cancel_event,
        )
        if wait_result == 'CANCELLED':
            return TaskOutcome(
                success=False,
                placed_count=0,
                error_code=ERROR_CANCELLED,
                message=(
                    '等待视觉观测期间收到取消请求；'
                    '未执行规划、运动或夹爪动作，real_placed_count=0'
                ),
            )
        if wait_result == 'TIMEOUT' or observation is None:
            return TaskOutcome(
                success=False,
                placed_count=0,
                error_code=ERROR_TIMEOUT,
                message=(
                    f'在 {self.config.observation_timeout_s:.3f} s 内未收到 '
                    f'{self.config.detections_topic} 消息；'
                    '未执行规划、运动或夹爪动作，real_placed_count=0'
                ),
            )
        if observation.error is not None:
            code, message = map_vision_error(observation.error)
            return TaskOutcome(
                success=False,
                placed_count=0,
                error_code=code,
                message=(
                    f'视觉消息不可用：{message}；'
                    '未执行规划、运动或夹爪动作，real_placed_count=0'
                ),
            )
        snapshot = observation.snapshot
        if snapshot is None:
            return TaskOutcome(
                success=False,
                placed_count=0,
                error_code=ERROR_INVALID_OBSERVATION,
                message='视觉消息快照为空；未执行规划、运动或夹爪动作',
            )

        now_msg = self.get_clock().now().to_msg()
        now_s = float(now_msg.sec) + float(now_msg.nanosec) * 1e-9

        def _feedback_callback(feedback: TaskFeedback) -> None:
            """把纯 Python Feedback 转换为 ROS Feedback 并发布."""
            self._publish_feedback(goal_handle, feedback)

        prepare_motion = None
        if self._trajectory is not None:
            def prepare_motion(plan: VisionTargetPlan) -> None:
                self._prepare_trajectory(plan, goal.dry_run, cancel_event)

        if goal.dry_run:
            return run_dry_run(
                snapshot,
                now_s=now_s,
                config=self.config.session,
                feedback_callback=_feedback_callback,
                prepare_motion=prepare_motion,
            )
        simulated = self.config.execution_backend != 'trajectory_real'
        gripper = None
        if not simulated:
            gripper = FairinoToolDOGripper(
                self._tool_do,
                open_time_s=self.config.session.gripper_open_time_s,
                close_time_s=self.config.session.gripper_close_time_s,
                open_pulse_ms=self._open_pulse_ms,
                close_pulse_ms=self._close_pulse_ms,
            )
        outcome = run_task(
            snapshot,
            now_s=now_s,
            config=self.config.session,
            cancel_requested=cancel_event.is_set,
            feedback_callback=_feedback_callback,
            prepare_motion=prepare_motion,
            motion_backend=self._trajectory,
            transform_flange_tcp=getattr(self, '_flange_tcp', None),
            backend_name=(
                'fake backend' if self._trajectory is None else self.config.execution_backend
            ),
            simulated=simulated,
            gripper=gripper,
            confirm_pregrasp=(
                lambda plan: self._confirm_pregrasp(plan, cancel_event)
            ) if self._trajectory is not None and self._pregrasp_recheck else None,
        )
        interrupted = not outcome.success or cancel_event.is_set()
        if gripper is not None and gripper.events and interrupted:
            self._trajectory.inhibit('真实任务中止后需核对夹爪和现场状态，再重启任务节点')
        return outcome

    def _prepare_trajectory(self, plan, dry_run, cancel_event):
        """规划完整轨迹并在真实执行前重新确认目标与夹爪服务。"""
        try:
            self._trajectory.prepare(
                plan, self._flange_tcp, self.config.session.task_parameters(plan),
                cancel_event.is_set, require_controller=not dry_run,
            )
        except MotionCancelledError as exc:
            raise TaskSessionError(ERROR_CANCELLED, str(exc)) from exc
        except TrajectoryUnavailable as exc:
            raise TaskSessionError(ERROR_ROBOT_NOT_READY, str(exc)) from exc
        except MotionUnreachableError as exc:
            raise TaskSessionError(ERROR_PLANNING_FAILED, str(exc)) from exc
        except MotionError as exc:
            raise TaskSessionError(ERROR_EXECUTION_FAILED, str(exc)) from exc

        if dry_run or self.config.execution_backend != 'trajectory_real':
            return
        if self._tool_do is None or not self._tool_do.ready():
            raise TaskSessionError(ERROR_ROBOT_NOT_READY, 'Fairino 夹爪服务未就绪')
        with self._observation_condition:
            latest = self._latest_observation
            valid = self._last_valid_observation
        now_s = self.get_clock().now().nanoseconds * 1e-9
        # 视觉节点每帧都会发布数组；偶发空数组/过期帧不代表目标丢失，
        # 预检后复核优先使用最近一帧有效的单瓶观测。
        if valid is not None and valid.snapshot is not None:
            age = now_s - valid.snapshot.stamp_s
            if -0.05 <= age <= self.config.session.max_detection_age_s:
                latest = valid
        if latest is None or latest.snapshot is None:
            raise TaskSessionError(ERROR_INVALID_OBSERVATION, '预检后缺少有效视觉目标')
        try:
            current = plan_pick_place_targets(
                latest.snapshot,
                now_s=now_s,
                place_position_m=self.config.session.place_position_m,
                config=self.config.session.vision_config(),
            )
        except VisionTargetError as exc:
            code, message = map_vision_error(exc)
            raise TaskSessionError(code, message) from exc
        try:
            self._check_target_drift(plan, current)
        except MotionInvalidTargetError as exc:
            raise TaskSessionError(ERROR_INVALID_OBSERVATION, str(exc)) from exc

    def _check_target_drift(self, plan, current):
        delta = current.grasp_tcp_base.translation - plan.grasp_tcp_base.translation
        if np.linalg.norm(delta) > self._drift_tolerance_m:
            raise MotionInvalidTargetError('瓶子位置已变化，重新取样')
        if plan.observed_axis_yaw_rad is not None and current.observed_axis_yaw_rad is not None:
            difference = current.observed_axis_yaw_rad - plan.observed_axis_yaw_rad
            axis_drift = abs(math.remainder(difference, math.pi))
            if math.degrees(axis_drift) > self._axis_drift_deg:
                raise MotionInvalidTargetError('瓶轴方向已变化，重新取样')

    def _confirm_pregrasp(self, plan, cancel_event):
        """到达预抓点后只采用新帧，丢失或漂移时保持静止。"""
        since = self.get_clock().now().nanoseconds * 1e-9
        deadline = time.monotonic() + self._pregrasp_timeout_s
        reason = '预抓点未收到新视觉帧'
        while not cancel_event.is_set():
            with self._observation_condition:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    break
                latest = self._latest_observation
                snapshot = latest.snapshot if latest is not None else None
                if snapshot is None or snapshot.stamp_s <= since:
                    self._observation_condition.wait(timeout=min(remaining, 0.05))
                    continue
            since = snapshot.stamp_s
            try:
                current = plan_pick_place_targets(
                    snapshot, now_s=self.get_clock().now().nanoseconds * 1e-9,
                    place_position_m=self.config.session.place_position_m,
                    config=self.config.session.vision_config(),
                )
            except VisionTargetError as exc:
                reason = exc.message
                continue
            self._check_target_drift(plan, current)
            return
        if cancel_event.is_set():
            raise MotionCancelledError('等待预抓视觉重验时任务取消')
        with self._observation_condition:
            last = self._last_valid_observation
        stamp = last.snapshot.stamp_s if last is not None else plan.source_stamp_s
        raise MotionInvalidTargetError(f'预抓视觉重验失败，停止下降：{reason}（最近有效帧 {stamp:.3f}）')

    def _wait_for_observation(
        self,
        timeout_s: float,
        cancel_event: threading.Event,
    ) -> tuple[_CachedObservation | None, str | None]:
        """等待一帧新鲜的有效单瓶观测；空数组帧不直接判失败."""
        deadline = time.monotonic() + float(timeout_s)
        with self._observation_condition:
            while True:
                if cancel_event.is_set():
                    return None, 'CANCELLED'
                now_s = self.get_clock().now().nanoseconds * 1e-9
                valid = self._last_valid_observation
                if valid is not None and valid.snapshot is not None:
                    age = now_s - valid.snapshot.stamp_s
                    if -0.05 <= age <= self.config.session.max_detection_age_s:
                        return valid, None
                latest = self._latest_observation
                if latest is not None and latest.error is not None:
                    return latest, None
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    if latest is not None:
                        return latest, None
                    return None, 'TIMEOUT'
                self._observation_condition.wait(
                    timeout=min(remaining, 0.05),
                )

    def _publish_feedback(
        self,
        goal_handle: Any,
        feedback: TaskFeedback,
    ) -> None:
        """发布单条 Action Feedback，发送失败只记录警告."""
        message = RunStackTask.Feedback()
        message.phase = feedback.phase
        message.current_index = int(feedback.current_index)
        message.total = int(feedback.total)
        message.progress = float(feedback.progress)
        try:
            goal_handle.publish_feedback(message)
        except Exception as exc:
            self.get_logger().warning(
                f'发布 Feedback 失败（phase={feedback.phase}）：{exc}'
            )


def main(argv: Sequence[str] | None = None) -> int:
    """启动任务节点并阻塞运行，启动参数非法时返回非零退出码."""
    rclpy.init(
        args=list(argv) if argv is not None else None,
        signal_handler_options=SignalHandlerOptions.NO,
    )
    node: TaskNode | None = None
    executor: MultiThreadedExecutor | None = None
    try:
        node = TaskNode()
    except Exception as exc:
        print(f'任务节点启动失败：{exc}', file=sys.stderr)
        rclpy.try_shutdown()
        return 1
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    stopping = threading.Event()

    def request_stop(_signum, _frame):
        stopping.set()

    def spin_executor():
        try:
            executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        except Exception as exc:
            print(f'任务执行器异常：{exc}', file=sys.stderr)
        finally:
            stopping.set()

    handlers = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    executor_thread = threading.Thread(
        target=spin_executor,
        name='fr_auto_stack_task_executor',
        daemon=True,
    )
    executor_thread.start()
    try:
        while not stopping.wait(0.1):
            pass
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.begin_shutdown()
        deadline = time.monotonic() + node.shutdown_timeout_s
        while node.has_active_work() and rclpy.ok() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not executor.shutdown(timeout_sec=5.0):
            print('任务执行器未在 5 秒内完全退出', file=sys.stderr)
        executor_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
    return 0


if __name__ == '__main__':
    sys.exit(main())
