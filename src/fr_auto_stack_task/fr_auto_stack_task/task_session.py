"""纯 Python 任务会话：Goal 校验、错误码映射、dry-run 与假执行."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import logging
import math
import time
from typing import Any

from .gripper_interface import FakeGripperBackend, GripperBackend
from .gripper_pick_place_demo import placeholder_flange_tcp_transform
from .gripper_task import (
    EXECUTION_PHASES,
    HOVER_TRIAL_PHASES,
    MotionBackend,
    RecordingMotionBackend,
    RigidTransform,
    TaskParameters,
    TaskResult,
    TaskValidationError,
    build_phase_targets,
    run_pick_place,
)
from .vision_target_planner import (
    DetectionArraySnapshot,
    VisionTargetConfig,
    VisionTargetError,
    VisionTargetPlan,
    plan_pick_place_targets,
)


LOGGER = logging.getLogger(__name__)

TASK_OK = 'OK'
ERROR_INVALID_GOAL = 'INVALID_GOAL'
ERROR_NO_OBJECTS = 'NO_OBJECTS'
ERROR_STALE_DETECTION = 'STALE_DETECTION'
ERROR_WORKSPACE_VIOLATION = 'WORKSPACE_VIOLATION'
ERROR_INVALID_OBSERVATION = 'INVALID_OBSERVATION'
ERROR_TIMEOUT = 'TIMEOUT'
ERROR_ROBOT_NOT_READY = 'ROBOT_NOT_READY'
ERROR_CANCELLED = 'CANCELLED'
ERROR_PLANNING_FAILED = 'PLANNING_FAILED'
ERROR_EXECUTION_FAILED = 'EXECUTION_FAILED'
ERROR_INTERNAL_ERROR = 'INTERNAL_ERROR'

WAITING_PHASE = 'waiting_for_observations'
VALIDATING_PHASE = 'validating'
PLANNING_PHASE = 'planning'
DRY_RUN_COMPLETE_PHASE = 'dry_run_complete'

DEFAULT_CURRENT_INDEX = 0
DEFAULT_PHASE_SLICE_S = 0.02


class TaskSessionError(ValueError):
    """表示任务会话参数、Goal 或执行阶段失败，携带稳定错误码."""

    def __init__(self, code: str, message: str) -> None:
        """保存错误码和中文错误描述."""
        self.code = code
        self.message = message
        super().__init__(f'[{code}] {message}')


def _finite_number(value: Any, name: str) -> float:
    """把参数转换为有限浮点数，拒绝布尔值."""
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


def _positive_number(value: Any, name: str) -> float:
    """校验严格大于零的有限数值参数."""
    converted = _finite_number(value, name)
    if converted <= 0.0:
        raise TaskSessionError('CONFIG_INVALID', f'{name} 必须大于 0')
    return converted


def _non_negative_number(value: Any, name: str) -> float:
    """校验非负有限数值参数."""
    converted = _finite_number(value, name)
    if converted < 0.0:
        raise TaskSessionError('CONFIG_INVALID', f'{name} 不能小于 0')
    return converted


def _non_empty_text(value: Any, name: str) -> str:
    """校验非空字符串参数."""
    if not isinstance(value, str) or not value.strip():
        raise TaskSessionError('CONFIG_INVALID', f'{name} 必须是非空字符串')
    return value


def _vector3(value: Any, name: str) -> tuple[float, float, float]:
    """校验三维数值向量并返回浮点元组."""
    if isinstance(value, (str, bytes)) or isinstance(value, bool):
        raise TaskSessionError('CONFIG_INVALID', f'{name} 必须是 3 个数值')
    try:
        items = tuple(value)
    except TypeError as exc:
        raise TaskSessionError(
            'CONFIG_INVALID',
            f'{name} 必须是 3 个数值',
        ) from exc
    if len(items) != 3:
        raise TaskSessionError(
            'CONFIG_INVALID',
            f'{name} 必须包含 3 个数值',
        )
    return tuple(
        _finite_number(item, f'{name}[{index}]')
        for index, item in enumerate(items)
    )


@dataclass(frozen=True)
class TaskSessionConfig:
    """任务会话使用的视觉、路径、夹爪与假执行参数."""

    place_position_m: tuple[float, float, float] = (0.40, 0.20, 0.25)
    target_class: str = 'bottle'
    min_confidence: float = 0.9
    max_detection_age_s: float = 1.0
    bottle_diameter_m: float = 0.060
    grasp_depth_below_detection_m: float = 0.030
    workspace_radius_m: float = 0.85
    min_safe_z_m: float = 0.05
    approach_height_m: float = 0.10
    lift_height_m: float = 0.10
    retreat_height_m: float = 0.10
    retreat_inward_m: float = 0.0
    motion_timeout_s: float = 10.0
    gripper_open_time_s: float = 0.5
    gripper_close_time_s: float = 0.5
    fake_phase_delay_s: float = 0.0
    grasp_yaw_rad: float = 0.0
    hover_trial_above_detection_m: float = 0.0
    hover_trial_transfer_to_place: bool = False
    grasp_orientation_rpy_deg: tuple[float, float, float] | None = None
    grasp_yaw_tracks_bottle_axis: bool = False
    grasp_reference_axis_yaw_deg: float = 0.0
    place_orientation_rpy_deg: tuple[float, float, float] | None = None
    bottle_axis_grasp_height_m: float | None = None
    bottle_upright_grasp_depth_m: float = 0.065
    closing_axis_tool_deg: float = 0.0
    max_grasp_axis_error_deg: float = 15.0

    def __post_init__(self) -> None:
        """校验并规范化全部会话参数."""
        object.__setattr__(
            self,
            'place_position_m',
            _vector3(self.place_position_m, 'place_position_m'),
        )
        object.__setattr__(
            self,
            'target_class',
            _non_empty_text(self.target_class, 'target_class'),
        )
        min_confidence = _finite_number(
            self.min_confidence,
            'min_confidence',
        )
        if not 0.0 <= min_confidence <= 1.0:
            raise TaskSessionError(
                'CONFIG_INVALID',
                'min_confidence 必须在 [0.0, 1.0] 之间',
            )
        object.__setattr__(self, 'min_confidence', min_confidence)
        object.__setattr__(
            self, 'grasp_yaw_rad', _finite_number(self.grasp_yaw_rad, 'grasp_yaw_rad'),
        )
        object.__setattr__(self, 'min_safe_z_m', _finite_number(self.min_safe_z_m, 'min_safe_z_m'))
        for name in (
            'max_detection_age_s',
            'bottle_diameter_m',
            'grasp_depth_below_detection_m',
            'workspace_radius_m',
            'approach_height_m',
            'lift_height_m',
            'retreat_height_m',
            'motion_timeout_s',
        ):
            object.__setattr__(
                self,
                name,
                _positive_number(getattr(self, name), name),
            )
        for name in (
            'gripper_open_time_s',
            'gripper_close_time_s',
            'fake_phase_delay_s',
            'hover_trial_above_detection_m',
            'retreat_inward_m',
        ):
            object.__setattr__(
                self,
                name,
                _non_negative_number(getattr(self, name), name),
            )

    def vision_config(self) -> VisionTargetConfig:
        """构造步骤 031 的视觉目标规划配置."""
        try:
            return VisionTargetConfig(
                target_class=self.target_class,
                min_confidence=self.min_confidence,
                bottle_diameter_m=self.bottle_diameter_m,
                grasp_depth_below_detection_m=(
                    self.grasp_depth_below_detection_m
                ),
                max_detection_age_s=self.max_detection_age_s,
                workspace_radius_m=self.workspace_radius_m,
                min_safe_z_m=self.min_safe_z_m,
                grasp_yaw_rad=self.grasp_yaw_rad,
                hover_trial_above_detection_m=self.hover_trial_above_detection_m,
                hover_trial_transfer_to_place=self.hover_trial_transfer_to_place,
                grasp_orientation_rpy_deg=self.grasp_orientation_rpy_deg,
                grasp_yaw_tracks_bottle_axis=self.grasp_yaw_tracks_bottle_axis,
                grasp_reference_axis_yaw_deg=self.grasp_reference_axis_yaw_deg,
                place_orientation_rpy_deg=self.place_orientation_rpy_deg,
                bottle_axis_grasp_height_m=self.bottle_axis_grasp_height_m,
                bottle_upright_grasp_depth_m=self.bottle_upright_grasp_depth_m,
                closing_axis_tool_deg=self.closing_axis_tool_deg,
                max_grasp_axis_error_deg=self.max_grasp_axis_error_deg,
            )
        except VisionTargetError as exc:
            raise TaskSessionError('CONFIG_INVALID', exc.message) from exc

    def task_parameters(self, plan: VisionTargetPlan | None = None) -> TaskParameters:
        """构造路径参数，悬空试夹以当前观测计算路径最低高度。"""
        hover_trial = self.hover_trial_above_detection_m > 0.0
        min_safe_z_m = self.min_safe_z_m
        if hover_trial:
            if plan is None:
                raise TaskSessionError('CONFIG_INVALID', '悬空试夹缺少瓶顶位置')
            # 微小余量只用于避免 IK 数值误差将目标点本身判为低于高度门槛。
            min_safe_z_m = max(min_safe_z_m, float(plan.grasp_tcp_base.translation[2]) - 0.0001)
        try:
            return TaskParameters(
                approach_height_m=self.approach_height_m,
                lift_height_m=self.lift_height_m,
                retreat_height_m=self.retreat_height_m,
                retreat_inward_m=self.retreat_inward_m,
                motion_timeout_s=self.motion_timeout_s,
                workspace_radius_m=self.workspace_radius_m,
                min_safe_z_m=min_safe_z_m,
                hover_trial=hover_trial,
                hover_trial_transfer_to_place=self.hover_trial_transfer_to_place,
            )
        except TaskValidationError as exc:
            raise TaskSessionError('CONFIG_INVALID', str(exc)) from exc

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典."""
        return {
            'place_position_m': list(self.place_position_m),
            'target_class': self.target_class,
            'min_confidence': float(self.min_confidence),
            'max_detection_age_s': float(self.max_detection_age_s),
            'bottle_diameter_m': float(self.bottle_diameter_m),
            'grasp_depth_below_detection_m': float(
                self.grasp_depth_below_detection_m,
            ),
            'workspace_radius_m': float(self.workspace_radius_m),
            'min_safe_z_m': float(self.min_safe_z_m),
            'approach_height_m': float(self.approach_height_m),
            'lift_height_m': float(self.lift_height_m),
            'retreat_height_m': float(self.retreat_height_m),
            'retreat_inward_m': float(self.retreat_inward_m),
            'motion_timeout_s': float(self.motion_timeout_s),
            'gripper_open_time_s': float(self.gripper_open_time_s),
            'gripper_close_time_s': float(self.gripper_close_time_s),
            'fake_phase_delay_s': float(self.fake_phase_delay_s),
            'grasp_yaw_rad': self.grasp_yaw_rad,
            'hover_trial_above_detection_m': self.hover_trial_above_detection_m,
            'hover_trial_transfer_to_place': self.hover_trial_transfer_to_place,
            'grasp_orientation_rpy_deg': self.grasp_orientation_rpy_deg,
            'grasp_yaw_tracks_bottle_axis': self.grasp_yaw_tracks_bottle_axis,
            'grasp_reference_axis_yaw_deg': float(
                self.grasp_reference_axis_yaw_deg,
            ),
            'place_orientation_rpy_deg': self.place_orientation_rpy_deg,
            'bottle_axis_grasp_height_m': self.bottle_axis_grasp_height_m,
            'bottle_upright_grasp_depth_m': float(
                self.bottle_upright_grasp_depth_m,
            ),
            'closing_axis_tool_deg': self.closing_axis_tool_deg,
            'max_grasp_axis_error_deg': self.max_grasp_axis_error_deg,
        }


@dataclass(frozen=True)
class TaskGoalRequest:
    """经过校验的 RunStackTask Goal 请求."""

    target_count: int
    dry_run: bool

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典."""
        return {
            'target_count': int(self.target_count),
            'dry_run': bool(self.dry_run),
        }


def validate_goal_request(
    target_count: Any,
    dry_run: Any,
) -> TaskGoalRequest:
    """校验第一版只接受 target_count=1 的 Goal 请求."""
    if isinstance(target_count, bool) or not isinstance(target_count, int):
        raise TaskSessionError(
            ERROR_INVALID_GOAL,
            'target_count 必须是整数 1',
        )
    if target_count != 1:
        raise TaskSessionError(
            ERROR_INVALID_GOAL,
            f'第一版只支持 target_count=1，收到 {target_count}',
        )
    if not isinstance(dry_run, bool):
        raise TaskSessionError(ERROR_INVALID_GOAL, 'dry_run 必须是布尔值')
    return TaskGoalRequest(target_count=target_count, dry_run=dry_run)


@dataclass(frozen=True)
class TaskFeedback:
    """任务会话产生的一次 Feedback 快照."""

    phase: str
    current_index: int
    total: int
    progress: float

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典."""
        return {
            'phase': self.phase,
            'current_index': int(self.current_index),
            'total': int(self.total),
            'progress': float(self.progress),
        }


@dataclass(frozen=True)
class TaskOutcome:
    """一次任务 Goal 的结果、Feedback 与可追溯上下文."""

    success: bool
    placed_count: int
    error_code: str
    message: str
    plan: VisionTargetPlan | None = None
    task_result: TaskResult | None = None
    feedback_events: tuple[TaskFeedback, ...] = ()
    simulated_placed_count: int = 0
    real_placed_count: int = 0
    transform_placeholder: bool = True
    timing_placeholder: bool = True
    target_source: str = 'detected_object_array'

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典."""
        return {
            'success': bool(self.success),
            'placed_count': int(self.placed_count),
            'error_code': self.error_code,
            'message': self.message,
            'plan': None if self.plan is None else self.plan.to_dict(),
            'task_result': (
                None
                if self.task_result is None
                else self.task_result.to_dict()
            ),
            'feedback_events': [
                event.to_dict() for event in self.feedback_events
            ],
            'simulated_placed_count': int(self.simulated_placed_count),
            'real_placed_count': int(self.real_placed_count),
            'transform_placeholder': bool(self.transform_placeholder),
            'timing_placeholder': bool(self.timing_placeholder),
            'target_source': self.target_source,
        }


class _FeedbackSink:
    """收集并转发 Feedback 事件，同时隔离回调异常."""

    def __init__(
        self,
        total: int,
        callback: Callable[[TaskFeedback], None] | None,
    ) -> None:
        """初始化事件列表与转发回调."""
        self.events: list[TaskFeedback] = []
        self._total = int(total)
        self._callback = callback

    def emit(self, phase: str, progress: float) -> None:
        """记录一次 Feedback 并调用外部回调."""
        clamped = min(max(float(progress), 0.0), 1.0)
        event = TaskFeedback(
            phase=str(phase),
            current_index=DEFAULT_CURRENT_INDEX,
            total=self._total,
            progress=clamped,
        )
        self.events.append(event)
        if self._callback is None:
            return
        try:
            self._callback(event)
        except Exception as exc:
            LOGGER.warning('Feedback 回调异常：阶段=%s，%s', phase, exc)


def map_vision_error(error: VisionTargetError) -> tuple[str, str]:
    """把步骤 031 视觉错误码映射为任务 Result 错误码."""
    code = error.code
    if code == 'NO_TARGET':
        return ERROR_NO_OBJECTS, error.message
    if code == 'TARGET_STALE':
        return ERROR_STALE_DETECTION, error.message
    if code in ('OUT_OF_WORKSPACE', 'BELOW_SAFE_Z'):
        return ERROR_WORKSPACE_VIOLATION, error.message
    if code in ('CONFIG_INVALID', 'SNAPSHOT_JSON_INVALID'):
        return ERROR_PLANNING_FAILED, error.message
    return ERROR_INVALID_OBSERVATION, error.message


def map_task_error(error_code: str | None) -> str:
    """把步骤 027 状态机错误码映射为任务 Result 错误码."""
    if error_code is None:
        return TASK_OK
    if error_code == 'TASK_CANCELLED':
        return ERROR_CANCELLED
    if error_code == 'OBSERVATION_INVALID':
        return ERROR_INVALID_OBSERVATION
    if error_code in ('MOTION_TIMEOUT', 'GRIPPER_TIMEOUT'):
        return ERROR_TIMEOUT
    if error_code in ('UNREACHABLE', 'INVALID_TARGET'):
        return ERROR_PLANNING_FAILED
    if error_code in ('MOTION_FAILED', 'GRIPPER_FAULT'):
        return ERROR_EXECUTION_FAILED
    return ERROR_INTERNAL_ERROR


def _resolve_config(config: TaskSessionConfig | None) -> TaskSessionConfig:
    """返回默认或调用方传入的会话配置，并校验类型."""
    if config is None:
        return TaskSessionConfig()
    if not isinstance(config, TaskSessionConfig):
        raise TaskSessionError(
            'CONFIG_INVALID',
            'config 必须是 TaskSessionConfig',
        )
    return config


def _plan_with_feedback(
    snapshot: DetectionArraySnapshot,
    *,
    now_s: float,
    config: TaskSessionConfig,
    sink: _FeedbackSink,
) -> tuple[VisionTargetPlan | None, TaskSessionError | None]:
    """执行校验与规划，返回目标或已映射错误码."""
    sink.emit(VALIDATING_PHASE, 0.0)
    try:
        plan = plan_pick_place_targets(
            snapshot,
            now_s=now_s,
            place_position_m=config.place_position_m,
            config=config.vision_config(),
        )
    except VisionTargetError as exc:
        code, message = map_vision_error(exc)
        return None, TaskSessionError(code, message)
    except TaskSessionError as exc:
        return None, exc

    sink.emit(PLANNING_PHASE, 0.0)
    try:
        build_phase_targets(
            plan.grasp_tcp_base,
            plan.place_tcp_base,
            config.task_parameters(plan),
        )
    except TaskValidationError as exc:
        return None, TaskSessionError(ERROR_WORKSPACE_VIOLATION, str(exc))
    except TaskSessionError as exc:
        return None, exc
    return plan, None


def plan_targets(
    snapshot: DetectionArraySnapshot,
    *,
    now_s: float,
    config: TaskSessionConfig | None = None,
) -> VisionTargetPlan:
    """校验快照并规划通过 8 阶段工作空间与安全高度检查的目标."""
    active = _resolve_config(config)
    sink = _FeedbackSink(1, None)
    plan, error = _plan_with_feedback(
        snapshot,
        now_s=now_s,
        config=active,
        sink=sink,
    )
    if error is not None:
        raise error
    if plan is None:
        raise TaskSessionError(ERROR_PLANNING_FAILED, '规划未返回目标')
    return plan


def run_dry_run(
    snapshot: DetectionArraySnapshot,
    *,
    now_s: float,
    config: TaskSessionConfig | None = None,
    feedback_callback: Callable[[TaskFeedback], None] | None = None,
    prepare_motion: Callable[[VisionTargetPlan], None] | None = None,
) -> TaskOutcome:
    """只校验和规划，不调用任何夹爪或运动后端."""
    active = _resolve_config(config)
    sink = _FeedbackSink(1, feedback_callback)
    plan, error = _plan_with_feedback(
        snapshot,
        now_s=now_s,
        config=active,
        sink=sink,
    )
    if error is None and plan is not None and prepare_motion is not None:
        try:
            prepare_motion(plan)
        except TaskSessionError as exc:
            error = exc
    if error is not None:
        return TaskOutcome(
            success=False,
            placed_count=0,
            error_code=error.code,
            message=(
                f'dry-run 校验失败：{error.message}；'
                '未执行运动或夹爪动作，real_placed_count=0'
            ),
            feedback_events=tuple(sink.events),
            simulated_placed_count=0,
            real_placed_count=0,
        )
    sink.emit(DRY_RUN_COMPLETE_PHASE, 1.0)
    checked = '；已预检完整关节轨迹' if prepare_motion is not None else ''
    if active.hover_trial_transfer_to_place:
        phases = '8 阶段悬空试夹与空载转运'
    elif active.hover_trial_above_detection_m > 0.0:
        phases = '5 阶段悬空试夹'
    else:
        phases = '8 阶段'
    return TaskOutcome(
        success=True,
        placed_count=1,
        error_code=TASK_OK,
        message=(
            f'dry-run 完成：已校验 1 个视觉目标和 {phases}工作空间/安全高度{checked}；'
            '未执行运动或夹爪动作，real_placed_count=0'
        ),
        plan=plan,
        feedback_events=tuple(sink.events),
        simulated_placed_count=0,
        real_placed_count=0,
    )


def _cancelled_fake_outcome(
    plan: VisionTargetPlan | None,
    task_result: TaskResult | None,
    sink: _FeedbackSink,
    *,
    transform_placeholder: bool = True,
) -> TaskOutcome:
    """构造假执行取消结果，保留夹爪闭合不自动张开的安全说明."""
    state = (
        'unknown'
        if task_result is None
        else task_result.final_commanded_state
    )
    message = (
        '任务已取消：未继续发送后续阶段 Feedback；'
        f'夹爪命令状态={state}，real_placed_count=0'
    )
    if state == 'closed':
        message += '；夹爪保持闭合，不自动张开'
    timing_placeholder = (
        True
        if task_result is None
        else bool(task_result.timing_placeholder)
    )
    return TaskOutcome(
        success=False,
        placed_count=0,
        error_code=ERROR_CANCELLED,
        message=message,
        plan=plan,
        task_result=task_result,
        feedback_events=tuple(sink.events),
        simulated_placed_count=0,
        real_placed_count=0,
        transform_placeholder=transform_placeholder,
        timing_placeholder=timing_placeholder,
    )


def _cancellable_sleep(
    duration_s: float,
    *,
    cancel_requested: Callable[[], bool],
    sleep_fn: Callable[[float], None],
    slice_s: float,
) -> None:
    """分小段等待并在每段前检查取消标志."""
    remaining = float(duration_s)
    while remaining > 0.0:
        if cancel_requested():
            return
        step = min(slice_s, remaining)
        sleep_fn(step)
        remaining -= step


def run_task(
    snapshot: DetectionArraySnapshot,
    *,
    now_s: float,
    config: TaskSessionConfig | None = None,
    transform_flange_tcp: RigidTransform | None = None,
    cancel_requested: Callable[[], bool] | None = None,
    feedback_callback: Callable[[TaskFeedback], None] | None = None,
    fake_phase_delay_s: float | None = None,
    sleep_fn: Callable[[float], None] | None = None,
    delay_slice_s: float = DEFAULT_PHASE_SLICE_S,
    gripper: GripperBackend | None = None,
    motion_backend: MotionBackend | None = None,
    prepare_motion: Callable[[VisionTargetPlan], None] | None = None,
    backend_name: str = 'fake backend',
    simulated: bool = True,
    confirm_pregrasp: Callable[[VisionTargetPlan], None] | None = None,
) -> TaskOutcome:
    """用选定后端预检并执行搬运或悬空试夹状态机。"""
    active = _resolve_config(config)
    sink = _FeedbackSink(1, feedback_callback)
    cancel_fn: Callable[[], bool] = (
        (lambda: False) if cancel_requested is None else cancel_requested
    )
    if not callable(cancel_fn):
        raise TaskSessionError(
            'CONFIG_INVALID',
            'cancel_requested 必须是可调用对象',
        )
    delay = (
        active.fake_phase_delay_s
        if fake_phase_delay_s is None
        else _non_negative_number(fake_phase_delay_s, 'fake_phase_delay_s')
    )
    slice_s = _positive_number(delay_slice_s, 'delay_slice_s')
    sleeper: Callable[[float], None] = (
        time.sleep if sleep_fn is None else sleep_fn
    )
    if not callable(sleeper):
        raise TaskSessionError('CONFIG_INVALID', 'sleep_fn 必须是可调用对象')
    transform = (
        placeholder_flange_tcp_transform()
        if transform_flange_tcp is None
        else transform_flange_tcp
    )
    if not isinstance(transform, RigidTransform):
        raise TaskSessionError(
            'CONFIG_INVALID',
            'transform_flange_tcp 必须是 RigidTransform',
        )

    if cancel_fn():
        return _cancelled_fake_outcome(None, None, sink, transform_placeholder=simulated)

    plan, error = _plan_with_feedback(
        snapshot,
        now_s=now_s,
        config=active,
        sink=sink,
    )
    if error is None and plan is not None and prepare_motion is not None:
        try:
            prepare_motion(plan)
        except TaskSessionError as exc:
            error = exc
    if error is not None and error.code == ERROR_CANCELLED:
        return _cancelled_fake_outcome(plan, None, sink, transform_placeholder=simulated)
    if error is not None:
        return TaskOutcome(
            success=False,
            placed_count=0,
            error_code=error.code,
            message=(
                f'{backend_name} 规划失败：{error.message}；'
                '未执行运动或夹爪动作，real_placed_count=0'
            ),
            feedback_events=tuple(sink.events),
            simulated_placed_count=0,
            real_placed_count=0,
            transform_placeholder=simulated,
            timing_placeholder=simulated,
        )
    if plan is None:
        return TaskOutcome(
            success=False,
            placed_count=0,
            error_code=ERROR_PLANNING_FAILED,
            message='规划未返回目标；未执行运动或夹爪动作',
            feedback_events=tuple(sink.events),
        )

    params = active.task_parameters(plan)
    phases = EXECUTION_PHASES if params.moves_to_place else HOVER_TRIAL_PHASES
    last_phase = phases[-1]
    phase_count = len(phases)

    def _phase_callback(phase: str, completed: bool) -> None:
        """把阶段进入/完成事件转换为 Feedback，并在阶段入口做可取消延迟."""
        try:
            index = phases.index(phase)
        except ValueError:
            return
        if not completed:
            sink.emit(phase, float(index) / phase_count)
            if delay > 0.0:
                _cancellable_sleep(
                    delay,
                    cancel_requested=cancel_fn,
                    sleep_fn=sleeper,
                    slice_s=slice_s,
                )
            return
        if phase == last_phase and not cancel_fn():
            sink.emit(phase, 1.0)

    active_gripper = (
        FakeGripperBackend(
            open_time_s=active.gripper_open_time_s,
            close_time_s=active.gripper_close_time_s,
            timing_placeholder=True,
            sleep_fn=sleeper,
        )
        if gripper is None
        else gripper
    )
    active_motion = (
        RecordingMotionBackend() if motion_backend is None else motion_backend
    )
    try:
        task_result = run_pick_place(
            plan.grasp_tcp_base,
            plan.place_tcp_base,
            transform,
            params,
            active_gripper,
            active_motion,
            cancel_requested=cancel_fn,
            transform_placeholder=simulated,
            phase_callback=_phase_callback,
            simulated=simulated,
            cancel_before_dispatch=prepare_motion is not None,
            confirm_pregrasp=None if confirm_pregrasp is None else lambda: confirm_pregrasp(plan),
        )
    except Exception as exc:
        return TaskOutcome(
            success=False,
            placed_count=0,
            error_code=ERROR_INTERNAL_ERROR,
            message=(
                f'{backend_name} 异常：{exc}；未完成搬运，real_placed_count=0'
            ),
            plan=plan,
            feedback_events=tuple(sink.events),
            simulated_placed_count=0,
            real_placed_count=0,
            transform_placeholder=simulated,
            timing_placeholder=simulated,
        )

    if task_result.error_code == 'TASK_CANCELLED' or (task_result.success and cancel_fn()):
        return _cancelled_fake_outcome(
            plan, task_result, sink, transform_placeholder=simulated,
        )
    if task_result.success:
        simulated_count = task_result.simulated_placed_count
        if params.hover_trial:
            detail = f'；夹爪 TCP 在瓶顶上方 {active.hover_trial_above_detection_m:.3f} m 试夹'
            if params.hover_trial_transfer_to_place:
                detail += '，空载转运到放置点后张开'
        else:
            detail = '' if simulated else '；命令已完成，实物搬运待现场确认'
        return TaskOutcome(
            success=True,
            placed_count=simulated_count,
            error_code=TASK_OK,
            message=(
                f'{backend_name} 完成 {phase_count}/{phase_count} 阶段，'
                '夹爪事件 open -> close -> open；'
                f'simulated_placed_count={simulated_count}，real_placed_count=0，'
                f'transform_placeholder={str(simulated).lower()}，'
                f'timing_placeholder={str(task_result.timing_placeholder).lower()}'
                + detail
            ),
            plan=plan,
            task_result=task_result,
            feedback_events=tuple(sink.events),
            simulated_placed_count=simulated_count,
            real_placed_count=0,
            transform_placeholder=simulated,
            timing_placeholder=bool(task_result.timing_placeholder),
        )

    code = map_task_error(task_result.error_code)
    failed_phase = task_result.failed_phase or 'unknown'
    detail = task_result.error_message or ''
    message = (
        f'{backend_name} 在阶段 {failed_phase} 失败：'
        f'{task_result.error_code}（{detail}）；'
        f'real_placed_count=0，transform_placeholder={str(simulated).lower()}'
    )
    if task_result.final_commanded_state == 'closed':
        message += '；夹爪保持闭合，未自动张开'
    return TaskOutcome(
        success=False,
        placed_count=0,
        error_code=code,
        message=message,
        plan=plan,
        task_result=task_result,
        feedback_events=tuple(sink.events),
        simulated_placed_count=0,
        real_placed_count=0,
        transform_placeholder=simulated,
        timing_placeholder=bool(task_result.timing_placeholder),
    )


run_fake_task = run_task
