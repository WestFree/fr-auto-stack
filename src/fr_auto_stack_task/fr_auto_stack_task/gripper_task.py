"""夹爪搬运任务的刚体变换和 8 阶段状态机。"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import logging
import math
import time
from typing import Any, Callable

import numpy as np

from .gripper_interface import (
    GripperBackend,
    GripperBackendError,
    GripperTimeoutError,
)


LOGGER = logging.getLogger(__name__)
ROTATION_TOLERANCE = 1e-5
CONFIRMED_UNCONFIRMED = 'unconfirmed'

EXECUTION_PHASES = (
    'approaching_above',
    'descending_to_grasp',
    'closing_gripper',
    'lifting',
    'transporting',
    'descending_to_place',
    'opening_gripper',
    'retreating',
)
HOVER_TRIAL_PHASES = (
    'approaching_above', 'descending_to_grasp', 'closing_gripper',
    'opening_gripper', 'retreating',
)


class TaskValidationError(ValueError):
    """表示任务目标、参数或工具变换非法。"""


class MotionError(RuntimeError):
    """表示运动执行器失败。"""


class MotionTimeoutError(MotionError):
    """表示运动执行超时。"""


class MotionCancelledError(MotionError):
    """表示轨迹未发送，或已确认送出的轨迹进入终态。"""


class MotionUnreachableError(MotionError):
    """表示运动目标不可达。"""


class MotionInvalidTargetError(MotionError):
    """表示运动执行器拒绝了目标。"""


def _validate_rotation(matrix: np.ndarray, name: str) -> np.ndarray:
    """校验并返回合法的 3×3 旋转矩阵。"""
    array = np.asarray(matrix, dtype=float)
    if array.shape != (3, 3) or not np.all(np.isfinite(array)):
        raise TaskValidationError(f'{name} 必须是有限的 3×3 矩阵')
    orthogonality_error = float(
        np.max(np.abs(array.T @ array - np.eye(3))),
    )
    if orthogonality_error > ROTATION_TOLERANCE:
        raise TaskValidationError(
            f'{name} 不是正交矩阵（最大误差 {orthogonality_error:.3e}）',
        )
    determinant = float(np.linalg.det(array))
    if abs(determinant - 1.0) > ROTATION_TOLERANCE:
        raise TaskValidationError(
            f'{name} 行列式必须为 +1，当前为 {determinant:.8f}',
        )
    return array.copy()


def _validate_translation(vector: np.ndarray, name: str) -> np.ndarray:
    """校验并返回有限的三维平移向量。"""
    array = np.asarray(vector, dtype=float)
    if array.shape != (3,) or not np.all(np.isfinite(array)):
        raise TaskValidationError(f'{name} 必须是 3 个有限数值')
    return array.copy()


@dataclass(frozen=True)
class RigidTransform:
    """表示从子坐标系到父坐标系的刚体变换。"""

    rotation: np.ndarray
    translation: np.ndarray

    def __post_init__(self) -> None:
        """校验旋转矩阵和平移向量。"""
        object.__setattr__(
            self,
            'rotation',
            _validate_rotation(self.rotation, 'rotation'),
        )
        object.__setattr__(
            self,
            'translation',
            _validate_translation(self.translation, 'translation'),
        )

    @classmethod
    def identity(cls) -> 'RigidTransform':
        """返回单位变换。"""
        return cls(np.eye(3), np.zeros(3))

    @classmethod
    def from_translation(
        cls,
        x_m: float,
        y_m: float,
        z_m: float,
    ) -> 'RigidTransform':
        """由平移构造单位旋转的变换。"""
        return cls(np.eye(3), np.array([x_m, y_m, z_m], dtype=float))

    @classmethod
    def from_position_rotation(
        cls,
        position_m: Any,
        rotation: Any,
    ) -> 'RigidTransform':
        """由位置和旋转矩阵构造变换。"""
        return cls(
            np.asarray(rotation, dtype=float),
            np.asarray(position_m, dtype=float),
        )

    @property
    def position_m(self) -> np.ndarray:
        """返回位置向量。"""
        return self.translation

    def inverse(self) -> 'RigidTransform':
        """返回逆变换。"""
        inverse_rotation = self.rotation.T
        inverse_translation = -inverse_rotation @ self.translation
        return RigidTransform(inverse_rotation, inverse_translation)

    def compose(self, other: 'RigidTransform') -> 'RigidTransform':
        """计算 self · other，即先应用 other 再应用 self。"""
        if not isinstance(other, RigidTransform):
            raise TaskValidationError('只能与 RigidTransform 组合')
        rotation = self.rotation @ other.rotation
        translation = self.rotation @ other.translation + self.translation
        return RigidTransform(rotation, translation)

    def apply_point(self, point_m: Any) -> np.ndarray:
        """把子坐标系下的点变换到父坐标系。"""
        point = _validate_translation(point_m, 'point_m')
        return self.rotation @ point + self.translation

    def with_offset(self, offset_m: Any) -> 'RigidTransform':
        """在父坐标系下给位置叠加偏移，姿态保持不变。"""
        offset = _validate_translation(offset_m, 'offset_m')
        return RigidTransform(self.rotation, self.translation + offset)

    def rotation_angle_deg(self, other: 'RigidTransform') -> float:
        """计算两个变换之间的旋转夹角，单位为度。"""
        relative = self.rotation.T @ other.rotation
        cosine = float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))
        return math.degrees(math.acos(cosine))

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典。"""
        return {
            'translation_m': self.translation.tolist(),
            'rotation_matrix': self.rotation.tolist(),
        }


def top_down_rotation() -> np.ndarray:
    """返回夹爪 z 轴竖直向下的示例姿态，x 轴沿 base_link +X。"""
    return np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, -1.0],
        ],
        dtype=float,
    )


def _require_positive(value: float, name: str) -> float:
    """校验严格大于零的有限数值。"""
    if isinstance(value, bool):
        raise TaskValidationError(f'{name} 不能是布尔值')
    try:
        converted = float(value)
    except (TypeError, ValueError) as exc:
        raise TaskValidationError(f'{name} 不是合法数值') from exc
    if not math.isfinite(converted) or converted <= 0.0:
        raise TaskValidationError(f'{name} 必须是大于零的有限数值')
    return converted


def _require_finite(value: float, name: str) -> float:
    """校验有限数值。"""
    if isinstance(value, bool):
        raise TaskValidationError(f'{name} 不能是布尔值')
    try:
        converted = float(value)
    except (TypeError, ValueError) as exc:
        raise TaskValidationError(f'{name} 不是合法数值') from exc
    if not math.isfinite(converted):
        raise TaskValidationError(f'{name} 必须是有限数值')
    return converted


@dataclass(frozen=True)
class TaskParameters:
    """离线演练用的任务路径与安全参数。"""

    approach_height_m: float = 0.10
    lift_height_m: float = 0.10
    retreat_height_m: float = 0.10
    retreat_inward_m: float = 0.0
    motion_timeout_s: float = 10.0
    workspace_radius_m: float = 0.85
    min_safe_z_m: float = 0.05
    hover_trial: bool = False
    hover_trial_transfer_to_place: bool = False

    def __post_init__(self) -> None:
        """校验路径高度、超时和工作空间参数。"""
        object.__setattr__(
            self,
            'approach_height_m',
            _require_positive(self.approach_height_m, 'approach_height_m'),
        )
        object.__setattr__(
            self,
            'lift_height_m',
            _require_positive(self.lift_height_m, 'lift_height_m'),
        )
        object.__setattr__(
            self,
            'retreat_height_m',
            _require_positive(self.retreat_height_m, 'retreat_height_m'),
        )
        retreat_inward = _require_finite(
            self.retreat_inward_m, 'retreat_inward_m',
        )
        if retreat_inward < 0.0:
            raise TaskValidationError('retreat_inward_m 不能小于 0')
        object.__setattr__(self, 'retreat_inward_m', retreat_inward)
        object.__setattr__(
            self,
            'motion_timeout_s',
            _require_positive(self.motion_timeout_s, 'motion_timeout_s'),
        )
        object.__setattr__(
            self,
            'workspace_radius_m',
            _require_positive(self.workspace_radius_m, 'workspace_radius_m'),
        )
        object.__setattr__(
            self,
            'min_safe_z_m',
            _require_finite(self.min_safe_z_m, 'min_safe_z_m'),
        )

    @property
    def moves_to_place(self) -> bool:
        """返回本次任务是否需要到放置点张开夹爪。"""
        return not self.hover_trial or self.hover_trial_transfer_to_place


@dataclass(frozen=True)
class MotionMove:
    """运动后端记录的一次法兰目标。"""

    phase: str
    target_flange_pose: RigidTransform

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典。"""
        return {
            'phase': self.phase,
            'target_flange_pose': self.target_flange_pose.to_dict(),
        }


class MotionBackend(ABC):
    """任务状态机使用的运动执行器抽象。"""

    @abstractmethod
    def move_to_flange(
        self,
        phase: str,
        target_flange_pose: RigidTransform,
        timeout_s: float,
    ) -> RigidTransform:
        """移动到法兰目标并返回实际法兰位姿。"""

    def current_flange_pose(self) -> RigidTransform | None:
        """返回最近一次已知的实际法兰位姿。"""
        return None


class RecordingMotionBackend(MotionBackend):
    """只在内存中记录目标的假运动后端。"""

    def __init__(
        self,
        fail_at_phase: str | None = None,
        failure_mode: str = 'timeout',
        initial_flange_pose: RigidTransform | None = None,
    ) -> None:
        """初始化记录器和可选的故障注入。"""
        if fail_at_phase is not None and fail_at_phase not in EXECUTION_PHASES:
            raise ValueError(f'未知阶段：{fail_at_phase}')
        if failure_mode not in ('timeout', 'unreachable', 'invalid'):
            raise ValueError('failure_mode 只能是 timeout、unreachable 或 invalid')
        self._fail_at_phase = fail_at_phase
        self._failure_mode = failure_mode
        self._last_flange_pose = initial_flange_pose
        self._moves: list[MotionMove] = []

    @property
    def moves(self) -> tuple[MotionMove, ...]:
        """返回按时间顺序记录的运动目标。"""
        return tuple(self._moves)

    def current_flange_pose(self) -> RigidTransform | None:
        """返回最近一次到达的法兰位姿。"""
        return self._last_flange_pose

    def move_to_flange(
        self,
        phase: str,
        target_flange_pose: RigidTransform,
        timeout_s: float,
    ) -> RigidTransform:
        """记录目标并在注入阶段抛出对应运动异常。"""
        del timeout_s
        if phase == self._fail_at_phase:
            message = f'注入运动失败：{phase}'
            if self._failure_mode == 'timeout':
                raise MotionTimeoutError(message)
            if self._failure_mode == 'unreachable':
                raise MotionUnreachableError(message)
            raise MotionInvalidTargetError(message)
        self._moves.append(MotionMove(phase, target_flange_pose))
        self._last_flange_pose = target_flange_pose
        return target_flange_pose


@dataclass(frozen=True)
class GripperCall:
    """任务层记录的一次夹爪调用。"""

    phase: str
    command: str
    success: bool
    commanded_state: str
    message: str = ''
    placeholder: bool = False

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典。"""
        return {
            'phase': self.phase,
            'command': self.command,
            'success': self.success,
            'commanded_state': self.commanded_state,
            'message': self.message,
            'placeholder': self.placeholder,
        }


@dataclass(frozen=True)
class PhaseRecord:
    """任务阶段执行记录。"""

    index: int
    phase: str
    target_tcp_pose: RigidTransform | None
    target_flange_pose: RigidTransform | None
    actual_tcp_pose: RigidTransform | None
    commanded_state: str
    confirmed_state: str
    result: str
    error_code: str | None = None
    error_message: str | None = None
    duration_s: float = 0.0
    timestamp_s: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典。"""
        return {
            'index': self.index,
            'phase': self.phase,
            'target_tcp_pose': (
                None
                if self.target_tcp_pose is None
                else self.target_tcp_pose.to_dict()
            ),
            'target_flange_pose': (
                None
                if self.target_flange_pose is None
                else self.target_flange_pose.to_dict()
            ),
            'actual_tcp_pose': (
                None
                if self.actual_tcp_pose is None
                else self.actual_tcp_pose.to_dict()
            ),
            'commanded_state': self.commanded_state,
            'confirmed_state': self.confirmed_state,
            'result': self.result,
            'error_code': self.error_code,
            'error_message': self.error_message,
            'duration_s': self.duration_s,
            'timestamp_s': self.timestamp_s,
        }


@dataclass(frozen=True)
class TaskResult:
    """一次夹爪搬运任务的完整结果。"""

    success: bool
    status: str
    executed_phases: tuple[str, ...]
    failed_phase: str | None
    error_code: str | None
    error_message: str | None
    records: tuple[PhaseRecord, ...]
    gripper_events: tuple[GripperCall, ...]
    final_commanded_state: str
    confirmed_state: str = CONFIRMED_UNCONFIRMED
    simulated_placed_count: int = 0
    real_placed_count: int = 0
    transform_placeholder: bool = False
    timing_placeholder: bool = False

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典。"""
        return {
            'success': self.success,
            'status': self.status,
            'executed_phases': list(self.executed_phases),
            'failed_phase': self.failed_phase,
            'error_code': self.error_code,
            'error_message': self.error_message,
            'records': [record.to_dict() for record in self.records],
            'gripper_events': [
                event.to_dict() for event in self.gripper_events
            ],
            'final_commanded_state': self.final_commanded_state,
            'confirmed_state': self.confirmed_state,
            'simulated_placed_count': self.simulated_placed_count,
            'real_placed_count': self.real_placed_count,
            'transform_placeholder': self.transform_placeholder,
            'timing_placeholder': self.timing_placeholder,
        }


def validate_tcp_pose(
    pose: RigidTransform,
    label: str,
    params: TaskParameters,
) -> None:
    """校验 TCP 目标在有限工作空间和安全高度内。"""
    if not isinstance(pose, RigidTransform):
        raise TaskValidationError(f'{label} 必须是 RigidTransform')
    position = pose.position_m
    if np.linalg.norm(position) > params.workspace_radius_m:
        raise TaskValidationError(
            f'{label} 超出工作空间半径 {params.workspace_radius_m:.3f} m',
        )
    if position[2] < params.min_safe_z_m:
        raise TaskValidationError(
            f'{label} 低于最低安全高度 {params.min_safe_z_m:.3f} m',
        )


def build_phase_targets(
    grasp_tcp_base: RigidTransform,
    place_tcp_base: RigidTransform,
    params: TaskParameters,
) -> dict[str, RigidTransform]:
    """由抓取/放置 TCP 位姿生成搬运或悬空试夹的阶段目标。"""
    if not isinstance(grasp_tcp_base, RigidTransform):
        raise TaskValidationError('grasp_tcp_base 必须是 RigidTransform')
    if not isinstance(place_tcp_base, RigidTransform):
        raise TaskValidationError('place_tcp_base 必须是 RigidTransform')
    validate_tcp_pose(grasp_tcp_base, 'grasp_tcp_base', params)
    validate_tcp_pose(place_tcp_base, 'place_tcp_base', params)
    approach = np.array([0.0, 0.0, params.approach_height_m])
    release = place_tcp_base if params.moves_to_place else grasp_tcp_base
    retreat = np.array([0.0, 0.0, params.retreat_height_m])
    if params.retreat_inward_m > 0.0:
        radial = np.asarray(release.translation[:2], dtype=float)
        radius = float(np.linalg.norm(radial))
        if radius > 1e-9:
            inward = min(params.retreat_inward_m, radius)
            retreat[:2] = -radial / radius * inward
    targets = {
        'approaching_above': grasp_tcp_base.with_offset(approach),
        'descending_to_grasp': grasp_tcp_base,
        'closing_gripper': grasp_tcp_base,
    }
    if params.moves_to_place:
        lift = np.array([0.0, 0.0, params.lift_height_m])
        targets.update({
            'lifting': grasp_tcp_base.with_offset(lift),
            'transporting': place_tcp_base.with_offset(approach),
            'descending_to_place': place_tcp_base,
        })
    targets.update({'opening_gripper': release, 'retreating': release.with_offset(retreat)})
    for phase, target in targets.items():
        validate_tcp_pose(target, f'{phase} 目标', params)
    return targets


def _call_gripper(
    gripper: GripperBackend,
    command: str,
    phase: str,
    calls: list[GripperCall],
) -> str | None:
    """调用夹爪并记录结果，成功返回 None，失败返回错误码。"""
    gripper.set_context_phase(phase)
    error_code: str | None = None
    try:
        if command == 'open':
            success = bool(gripper.open())
        else:
            success = bool(gripper.close())
        message = ''
        if not success:
            detail = str(getattr(gripper, 'last_error', '') or '')
            message = f'夹爪指令返回失败：{detail}' if detail else '夹爪指令返回失败'
    except GripperTimeoutError as exc:
        success = False
        error_code = 'GRIPPER_TIMEOUT'
        message = f'夹爪超时：{exc}'
    except GripperBackendError as exc:
        success = False
        error_code = 'GRIPPER_FAULT'
        message = f'夹爪异常：{exc}'
    except Exception as exc:
        success = False
        error_code = 'GRIPPER_FAULT'
        message = f'夹爪未预期异常：{exc}'
    if not success and error_code is None:
        error_code = 'GRIPPER_FAULT'
    calls.append(
        GripperCall(
            phase=phase,
            command=command,
            success=success,
            commanded_state=gripper.commanded_state().value,
            message=message,
            placeholder=gripper.timing_placeholder(),
        ),
    )
    return error_code


def _actual_tcp_from_backend(
    motion_backend: MotionBackend,
    transform_flange_tcp: RigidTransform,
) -> RigidTransform | None:
    """从运动后端读取实际法兰位姿并换算到 TCP。"""
    flange_pose = motion_backend.current_flange_pose()
    if flange_pose is None:
        return None
    return flange_pose.compose(transform_flange_tcp)


def _notify_phase(
    phase_callback: Callable[[str, bool], None] | None,
    phase: str,
    completed: bool,
) -> None:
    """向可选阶段回调发送进入/完成通知，回调异常不影响状态机."""
    if phase_callback is None:
        return
    try:
        phase_callback(phase, completed)
    except Exception as exc:
        LOGGER.warning(
            '阶段回调异常：阶段=%s，已完成=%s，%s',
            phase,
            completed,
            exc,
        )


def run_pick_place(
    grasp_tcp_base: RigidTransform,
    place_tcp_base: RigidTransform,
    transform_flange_tcp: RigidTransform,
    params: TaskParameters,
    gripper: GripperBackend,
    motion_backend: MotionBackend,
    cancel_requested: Callable[[], bool] | None = None,
    transform_placeholder: bool = False,
    phase_callback: Callable[[str, bool], None] | None = None,
    simulated: bool = True,
    cancel_before_dispatch: bool = False,
    confirm_pregrasp: Callable[[], None] | None = None,
) -> TaskResult:
    """执行夹爪搬运或悬空试夹状态机并返回完整结果。"""
    if not isinstance(transform_flange_tcp, RigidTransform):
        raise TaskValidationError(
            'transform_flange_tcp 必须是 RigidTransform',
        )
    planned = getattr(motion_backend, 'planned_targets', None)
    targets = planned() if callable(planned) else None
    if not targets:
        targets = build_phase_targets(grasp_tcp_base, place_tcp_base, params)
    phases = tuple(targets)
    transform_tcp_flange = transform_flange_tcp.inverse()
    records: list[PhaseRecord] = []
    gripper_calls: list[GripperCall] = []
    executed_phases: list[str] = []
    last_actual_tcp = _actual_tcp_from_backend(
        motion_backend,
        transform_flange_tcp,
    )

    def abort(
        phase: str,
        error_code: str,
        error_message: str,
        target_tcp: RigidTransform | None,
        target_flange: RigidTransform | None,
        actual_tcp: RigidTransform | None,
        duration_s: float,
    ) -> TaskResult:
        """记录失败阶段并按安全策略直接返回，不自动张开夹爪。"""
        phase_index = (
            phases.index(phase) + 1
            if phase in phases
            else 0
        )
        records.append(
            PhaseRecord(
                index=phase_index,
                phase=phase,
                target_tcp_pose=target_tcp,
                target_flange_pose=target_flange,
                actual_tcp_pose=actual_tcp,
                commanded_state=gripper.commanded_state().value,
                confirmed_state=CONFIRMED_UNCONFIRMED,
                result='failed',
                error_code=error_code,
                error_message=error_message,
                duration_s=duration_s,
                timestamp_s=time.time(),
            ),
        )
        LOGGER.error(
            '任务中止：阶段=%s，错误码=%s，夹爪命令状态=%s，确认状态=%s',
            phase,
            error_code,
            gripper.commanded_state().value,
            CONFIRMED_UNCONFIRMED,
        )
        return TaskResult(
            success=False,
            status='aborted',
            executed_phases=tuple(executed_phases),
            failed_phase=phase,
            error_code=error_code,
            error_message=error_message,
            records=tuple(records),
            gripper_events=tuple(gripper_calls),
            final_commanded_state=gripper.commanded_state().value,
            confirmed_state=CONFIRMED_UNCONFIRMED,
            simulated_placed_count=0,
            real_placed_count=0,
            transform_placeholder=transform_placeholder,
            timing_placeholder=gripper.timing_placeholder(),
        )

    init_start = time.monotonic()
    if cancel_requested is not None and cancel_requested():
        return abort(
            'idle',
            'TASK_CANCELLED',
            '任务在初始化前被取消',
            None,
            None,
            last_actual_tcp,
            time.monotonic() - init_start,
        )
    gripper_error = _call_gripper(gripper, 'open', 'idle', gripper_calls)
    if gripper_error is not None:
        detail = gripper_calls[-1].message
        return abort(
            'idle',
            gripper_error,
            f'初始化张开夹爪失败：{detail}' if detail else '初始化张开夹爪失败',
            None,
            None,
            last_actual_tcp,
            time.monotonic() - init_start,
        )
    records.append(
        PhaseRecord(
            index=0,
            phase='idle',
            target_tcp_pose=None,
            target_flange_pose=None,
            actual_tcp_pose=last_actual_tcp,
            commanded_state=gripper.commanded_state().value,
            confirmed_state=CONFIRMED_UNCONFIRMED,
            result='success',
            duration_s=time.monotonic() - init_start,
            timestamp_s=time.time(),
        ),
    )

    for index, phase in enumerate(phases, start=1):
        if cancel_requested is not None and cancel_requested():
            target_tcp = targets[phase]
            return abort(
                phase,
                'TASK_CANCELLED',
                '任务在阶段开始前被取消',
                target_tcp,
                target_tcp.compose(transform_tcp_flange),
                last_actual_tcp,
                0.0,
            )
        _notify_phase(phase_callback, phase, False)
        gripper.set_context_phase(phase)
        target_tcp = targets[phase]
        target_flange = target_tcp.compose(transform_tcp_flange)
        start = time.monotonic()
        if phase == 'descending_to_grasp' and confirm_pregrasp is not None:
            try:
                confirm_pregrasp()
            except (MotionCancelledError, MotionInvalidTargetError) as exc:
                code = ('TASK_CANCELLED' if isinstance(exc, MotionCancelledError)
                        else 'OBSERVATION_INVALID')
                return abort(phase, code, str(exc), target_tcp, target_flange, last_actual_tcp,
                             time.monotonic() - start)
        if cancel_before_dispatch and cancel_requested is not None and cancel_requested():
            return abort(
                phase, 'TASK_CANCELLED', '任务在发送阶段指令前被取消',
                target_tcp, target_flange, last_actual_tcp, 0.0,
            )
        if phase == 'closing_gripper':
            gripper_error = _call_gripper(
                gripper,
                'close',
                phase,
                gripper_calls,
            )
            if gripper_error is not None:
                detail = gripper_calls[-1].message
                return abort(
                    phase,
                    gripper_error,
                    f'闭合夹爪指令失败：{detail}' if detail else '闭合夹爪指令失败',
                    target_tcp,
                    target_flange,
                    last_actual_tcp,
                    time.monotonic() - start,
                )
            if last_actual_tcp is None:
                last_actual_tcp = target_tcp
        elif phase == 'opening_gripper':
            gripper_error = _call_gripper(
                gripper,
                'open',
                phase,
                gripper_calls,
            )
            if gripper_error is not None:
                detail = gripper_calls[-1].message
                return abort(
                    phase,
                    gripper_error,
                    f'张开夹爪指令失败：{detail}' if detail else '张开夹爪指令失败',
                    target_tcp,
                    target_flange,
                    last_actual_tcp,
                    time.monotonic() - start,
                )
            if last_actual_tcp is None:
                last_actual_tcp = target_tcp
        else:
            try:
                actual_flange = motion_backend.move_to_flange(
                    phase,
                    target_flange,
                    params.motion_timeout_s,
                )
            except MotionCancelledError as exc:
                return abort(
                    phase, 'TASK_CANCELLED', str(exc), target_tcp,
                    target_flange, last_actual_tcp, time.monotonic() - start,
                )
            except MotionTimeoutError as exc:
                return abort(
                    phase,
                    'MOTION_TIMEOUT',
                    str(exc),
                    target_tcp,
                    target_flange,
                    last_actual_tcp,
                    time.monotonic() - start,
                )
            except MotionUnreachableError as exc:
                return abort(
                    phase,
                    'UNREACHABLE',
                    str(exc),
                    target_tcp,
                    target_flange,
                    last_actual_tcp,
                    time.monotonic() - start,
                )
            except MotionInvalidTargetError as exc:
                return abort(
                    phase,
                    'INVALID_TARGET',
                    str(exc),
                    target_tcp,
                    target_flange,
                    last_actual_tcp,
                    time.monotonic() - start,
                )
            except MotionError as exc:
                return abort(
                    phase,
                    'MOTION_FAILED',
                    str(exc),
                    target_tcp,
                    target_flange,
                    last_actual_tcp,
                    time.monotonic() - start,
                )
            if not isinstance(actual_flange, RigidTransform):
                return abort(
                    phase,
                    'MOTION_FAILED',
                    '运动后端未返回合法的 RigidTransform',
                    target_tcp,
                    target_flange,
                    last_actual_tcp,
                    time.monotonic() - start,
                )
            last_actual_tcp = actual_flange.compose(transform_flange_tcp)
        executed_phases.append(phase)
        duration_s = time.monotonic() - start
        records.append(
            PhaseRecord(
                index=index,
                phase=phase,
                target_tcp_pose=target_tcp,
                target_flange_pose=target_flange,
                actual_tcp_pose=last_actual_tcp,
                commanded_state=gripper.commanded_state().value,
                confirmed_state=CONFIRMED_UNCONFIRMED,
                result='success',
                duration_s=duration_s,
                timestamp_s=time.time(),
            ),
        )
        LOGGER.info(
            '阶段完成：%s，夹爪命令状态=%s，确认状态=%s',
            phase,
            gripper.commanded_state().value,
            CONFIRMED_UNCONFIRMED,
        )
        _notify_phase(phase_callback, phase, True)

    return TaskResult(
        success=True,
        status='completed',
        executed_phases=tuple(executed_phases),
        failed_phase=None,
        error_code=None,
        error_message=None,
        records=tuple(records),
        gripper_events=tuple(gripper_calls),
        final_commanded_state=gripper.commanded_state().value,
        confirmed_state=CONFIRMED_UNCONFIRMED,
        simulated_placed_count=int(simulated and not params.hover_trial),
        real_placed_count=0,
        transform_placeholder=transform_placeholder,
        timing_placeholder=gripper.timing_placeholder(),
    )
