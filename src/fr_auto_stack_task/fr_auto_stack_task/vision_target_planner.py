"""把视觉瓶子检测快照校验并转换为夹爪抓取/放置 TCP 目标."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from .gripper_task import RigidTransform, top_down_rotation


DEFAULT_EXPECTED_FRAME = 'base_link'
DEFAULT_TARGET_CLASS = 'bottle'
DEFAULT_MIN_CONFIDENCE = 0.9
DEFAULT_BOTTLE_DIAMETER_M = 0.060
DEFAULT_MAX_DETECTION_AGE_S = 1.0
DEFAULT_MAX_FUTURE_SKEW_S = 0.05
DEFAULT_WORKSPACE_RADIUS_M = 0.85
DEFAULT_MIN_SAFE_Z_M = 0.05


class VisionTargetError(ValueError):
    """表示视觉目标不合法，且携带可供日志和测试判断的错误码."""

    def __init__(self, code: str, message: str) -> None:
        """保存错误码和中文错误描述."""
        self.code = code
        self.message = message
        super().__init__(f'[{code}] {message}')


@dataclass(frozen=True)
class DetectionSnapshot:
    """表示单个 DetectedObject 的纯 Python 快照."""

    frame_id: str
    stamp_s: float
    object_id: str
    class_name: str
    position_m: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    size_m: tuple[float, float, float]
    confidence: float

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典."""
        return {
            'frame_id': self.frame_id,
            'stamp_s': float(self.stamp_s),
            'object_id': self.object_id,
            'class_name': self.class_name,
            'position_m': [float(value) for value in self.position_m],
            'orientation_xyzw': [
                float(value) for value in self.orientation_xyzw
            ],
            'size_m': [float(value) for value in self.size_m],
            'confidence': float(self.confidence),
        }


@dataclass(frozen=True)
class DetectionArraySnapshot:
    """表示单帧 DetectedObjectArray 的纯 Python 快照."""

    frame_id: str
    stamp_s: float
    objects: tuple[DetectionSnapshot, ...]

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典."""
        return {
            'frame_id': self.frame_id,
            'stamp_s': float(self.stamp_s),
            'objects': [item.to_dict() for item in self.objects],
        }


def _finite_number(value: Any, name: str, code: str) -> float:
    """把输入转换为有限浮点数，拒绝布尔值和非数值."""
    if isinstance(value, bool):
        raise VisionTargetError(code, f'{name} 不能是布尔值')
    try:
        converted = float(value)
    except (TypeError, ValueError) as exc:
        raise VisionTargetError(code, f'{name} 不是合法数值') from exc
    if not math.isfinite(converted):
        raise VisionTargetError(code, f'{name} 必须是有限数值')
    return converted


def _finite_vector(
    value: Any,
    expected_length: int,
    name: str,
    code: str,
) -> tuple[float, ...]:
    """校验并返回指定长度的有限数值向量."""
    if isinstance(value, (str, bytes)):
        raise VisionTargetError(code, f'{name} 必须是数值序列')
    try:
        items = tuple(value)
    except TypeError as exc:
        raise VisionTargetError(code, f'{name} 必须是数值序列') from exc
    if len(items) != expected_length:
        raise VisionTargetError(
            code,
            f'{name} 必须包含 {expected_length} 个数值',
        )
    return tuple(
        _finite_number(item, f'{name}[{index}]', code)
        for index, item in enumerate(items)
    )


def _require_nonempty_text(value: Any, name: str, code: str) -> str:
    """校验非空字符串字段."""
    if not isinstance(value, str) or not value.strip():
        raise VisionTargetError(code, f'{name} 必须是非空字符串')
    return value


def _line_angle_difference(angle_rad: float) -> float:
    """把无向直线的角度差归一化到 [-π/2, π/2]."""
    return 0.5 * math.atan2(
        math.sin(2.0 * angle_rad),
        math.cos(2.0 * angle_rad),
    )


@dataclass(frozen=True)
class VisionTargetConfig:
    """离线目标生成参数，所有默认值均来自既有步骤记录."""

    expected_frame: str = DEFAULT_EXPECTED_FRAME
    target_class: str = DEFAULT_TARGET_CLASS
    min_confidence: float = DEFAULT_MIN_CONFIDENCE
    bottle_diameter_m: float = DEFAULT_BOTTLE_DIAMETER_M
    grasp_depth_below_detection_m: float | None = None
    max_detection_age_s: float = DEFAULT_MAX_DETECTION_AGE_S
    max_future_skew_s: float = DEFAULT_MAX_FUTURE_SKEW_S
    workspace_radius_m: float = DEFAULT_WORKSPACE_RADIUS_M
    min_safe_z_m: float = DEFAULT_MIN_SAFE_Z_M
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
        """校验配置范围，避免非法参数进入任务状态机."""
        code = 'CONFIG_INVALID'
        _require_nonempty_text(self.expected_frame, 'expected_frame', code)
        _require_nonempty_text(self.target_class, 'target_class', code)
        object.__setattr__(
            self,
            'min_confidence',
            _finite_number(self.min_confidence, 'min_confidence', code),
        )
        if not 0.0 <= self.min_confidence <= 1.0:
            raise VisionTargetError(
                code,
                'min_confidence 必须在 [0.0, 1.0] 之间',
            )
        object.__setattr__(
            self,
            'bottle_diameter_m',
            _finite_number(
                self.bottle_diameter_m,
                'bottle_diameter_m',
                code,
            ),
        )
        if self.bottle_diameter_m <= 0.0:
            raise VisionTargetError(
                code,
                'bottle_diameter_m 必须大于 0',
            )
        if self.grasp_depth_below_detection_m is not None:
            object.__setattr__(
                self,
                'grasp_depth_below_detection_m',
                _finite_number(
                    self.grasp_depth_below_detection_m,
                    'grasp_depth_below_detection_m',
                    code,
                ),
            )
            if self.grasp_depth_below_detection_m <= 0.0:
                raise VisionTargetError(
                    code,
                    'grasp_depth_below_detection_m 必须大于 0',
                )
        for field_name in (
            'max_detection_age_s',
            'max_future_skew_s',
            'workspace_radius_m',
        ):
            value = _finite_number(
                getattr(self, field_name),
                field_name,
                code,
            )
            if value <= 0.0:
                raise VisionTargetError(code, f'{field_name} 必须大于 0')
            object.__setattr__(self, field_name, value)
        safe_z = _finite_number(self.min_safe_z_m, 'min_safe_z_m', code)
        object.__setattr__(self, 'min_safe_z_m', safe_z)
        for name in ('grasp_orientation_rpy_deg', 'place_orientation_rpy_deg'):
            value = getattr(self, name)
            if value is not None:
                object.__setattr__(self, name, _finite_vector(value, 3, name, code))
        if self.bottle_axis_grasp_height_m is not None:
            height = _finite_number(self.bottle_axis_grasp_height_m, '瓶轴夹取偏移', code)
            angle = _finite_number(self.closing_axis_tool_deg, '夹指方向', code)
            tolerance = _finite_number(self.max_grasp_axis_error_deg, '夹指对轴容差', code)
            if not 0.0 <= height or not 0.0 < tolerance < 90.0 or self.min_confidence < 0.60:
                raise VisionTargetError(code, '瓶轴偏移、夹指对轴容差或视觉阈值超出范围')
            if self.target_class != 'bottle':
                raise VisionTargetError(code, '瓶轴目标仅支持 bottle')
            object.__setattr__(self, 'bottle_axis_grasp_height_m', height)
            object.__setattr__(self, 'closing_axis_tool_deg', angle)
            object.__setattr__(self, 'max_grasp_axis_error_deg', tolerance)
        upright_depth = _finite_number(
            self.bottle_upright_grasp_depth_m,
            '直立瓶夹取深度',
            code,
        )
        if not 0.0 < upright_depth <= 0.20:
            raise VisionTargetError(code, '直立瓶夹取深度必须在 (0, 0.20] m 内')
        object.__setattr__(self, 'bottle_upright_grasp_depth_m', upright_depth)
        if not isinstance(self.grasp_yaw_tracks_bottle_axis, bool):
            raise VisionTargetError(
                code,
                'grasp_yaw_tracks_bottle_axis 必须是布尔值',
            )
        object.__setattr__(
            self,
            'grasp_reference_axis_yaw_deg',
            _finite_number(
                self.grasp_reference_axis_yaw_deg,
                'grasp_reference_axis_yaw_deg',
                code,
            ),
        )
        if (
            self.grasp_yaw_tracks_bottle_axis
            and self.bottle_axis_grasp_height_m is None
        ):
            raise VisionTargetError(
                code,
                '跟随瓶轴偏航需要配置 bottle_axis_grasp_height_m',
            )
        object.__setattr__(
            self, 'grasp_yaw_rad',
            _finite_number(self.grasp_yaw_rad, 'grasp_yaw_rad', code),
        )
        hover = _finite_number(
            self.hover_trial_above_detection_m, 'hover_trial_above_detection_m', code,
        )
        if hover < 0.0:
            raise VisionTargetError(code, 'hover_trial_above_detection_m 不能小于 0')
        object.__setattr__(self, 'hover_trial_above_detection_m', hover)
        if not isinstance(self.hover_trial_transfer_to_place, bool):
            raise VisionTargetError(code, 'hover_trial_transfer_to_place 必须是布尔值')
        if self.hover_trial_transfer_to_place and hover == 0.0:
            raise VisionTargetError(code, '空载转运需要大于 0 的悬空试夹高度')

    @property
    def effective_grasp_depth_m(self) -> float:
        """返回实际使用的抓取点下移距离."""
        if self.grasp_depth_below_detection_m is None:
            return self.bottle_diameter_m / 2.0
        return self.grasp_depth_below_detection_m

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典."""
        return {
            'expected_frame': self.expected_frame,
            'target_class': self.target_class,
            'min_confidence': float(self.min_confidence),
            'bottle_diameter_m': float(self.bottle_diameter_m),
            'grasp_depth_below_detection_m': float(
                self.effective_grasp_depth_m,
            ),
            'max_detection_age_s': float(self.max_detection_age_s),
            'max_future_skew_s': float(self.max_future_skew_s),
            'workspace_radius_m': float(self.workspace_radius_m),
            'min_safe_z_m': float(self.min_safe_z_m),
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
        }


@dataclass(frozen=True)
class VisionTargetPlan:
    """一次视觉到夹爪目标规划的完整、可记录结果."""

    grasp_tcp_base: RigidTransform
    place_tcp_base: RigidTransform
    selected_object_id: str
    class_name: str
    confidence: float
    source_frame_id: str
    source_stamp_s: float
    detection_age_s: float
    detection_position_base_m: tuple[float, float, float]
    grasp_offset_base_m: tuple[float, float, float]
    bottle_diameter_m: float
    grasp_depth_below_detection_m: float
    place_position_base_m: tuple[float, float, float]
    place_source: str = 'caller_configuration'
    fixed_orientation: bool = True
    yaw_mount_placeholder: bool = True
    transform_placeholder: bool = True
    timing_placeholder: bool = True
    observed_axis_yaw_rad: float | None = None
    observed_size_m: tuple[float, float, float] | None = None
    bottle_upright: bool = False

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典."""
        return {
            'grasp_tcp_base': self.grasp_tcp_base.to_dict(),
            'place_tcp_base': self.place_tcp_base.to_dict(),
            'selected_object_id': self.selected_object_id,
            'class_name': self.class_name,
            'confidence': float(self.confidence),
            'source_frame_id': self.source_frame_id,
            'source_stamp_s': float(self.source_stamp_s),
            'detection_age_s': float(self.detection_age_s),
            'detection_position_base_m': [
                float(value) for value in self.detection_position_base_m
            ],
            'grasp_offset_base_m': [
                float(value) for value in self.grasp_offset_base_m
            ],
            'bottle_diameter_m': float(self.bottle_diameter_m),
            'grasp_depth_below_detection_m': float(
                self.grasp_depth_below_detection_m,
            ),
            'place_position_base_m': [
                float(value) for value in self.place_position_base_m
            ],
            'place_source': self.place_source,
            'fixed_orientation': self.fixed_orientation,
            'yaw_mount_placeholder': self.yaw_mount_placeholder,
            'transform_placeholder': self.transform_placeholder,
            'timing_placeholder': self.timing_placeholder,
            'observed_axis_yaw_rad': self.observed_axis_yaw_rad,
            'observed_size_m': self.observed_size_m,
            'bottle_upright': self.bottle_upright,
        }


def _validate_detection_snapshot(
    item: Any,
    array_frame_id: str,
    array_stamp_s: float,
) -> tuple[DetectionSnapshot, np.ndarray, np.ndarray]:
    """校验单个检测快照，返回规范化对象和位置/尺寸数组."""
    if not isinstance(item, DetectionSnapshot):
        raise VisionTargetError(
            'DETECTION_SCHEMA_INVALID',
            'objects 中包含非 DetectionSnapshot 项',
        )
    code = 'DETECTION_SCHEMA_INVALID'
    frame_id = _require_nonempty_text(
        item.frame_id,
        'object.frame_id',
        code,
    )
    object_id = _require_nonempty_text(
        item.object_id,
        'object_id',
        code,
    )
    class_name = _require_nonempty_text(
        item.class_name,
        'class_name',
        code,
    )
    stamp_s = _finite_number(item.stamp_s, 'object.stamp_s', code)
    if frame_id != array_frame_id:
        raise VisionTargetError(
            'HEADER_MISMATCH',
            '目标 header.frame_id 与数组 header.frame_id 不一致',
        )
    if not math.isclose(stamp_s, array_stamp_s, rel_tol=0.0, abs_tol=1e-6):
        raise VisionTargetError(
            'HEADER_MISMATCH',
            '目标 header.stamp 与数组 header.stamp 不一致',
        )
    position = np.asarray(
        _finite_vector(item.position_m, 3, 'pose.position', code),
        dtype=float,
    )
    orientation = np.asarray(
        _finite_vector(
            item.orientation_xyzw,
            4,
            'pose.orientation',
            code,
        ),
        dtype=float,
    )
    quaternion_norm = float(np.linalg.norm(orientation))
    if quaternion_norm <= 1e-9:
        raise VisionTargetError(code, 'pose.orientation 的模长不能为 0')
    size = np.asarray(
        _finite_vector(item.size_m, 3, 'size', code),
        dtype=float,
    )
    if np.any(size <= 0.0):
        raise VisionTargetError(code, 'size 各轴必须大于 0')
    confidence = _finite_number(item.confidence, 'confidence', code)
    if not 0.0 <= confidence <= 1.0:
        raise VisionTargetError(code, 'confidence 必须在 [0.0, 1.0] 之间')
    normalized = DetectionSnapshot(
        frame_id=frame_id,
        stamp_s=stamp_s,
        object_id=object_id,
        class_name=class_name,
        position_m=tuple(float(value) for value in position),
        orientation_xyzw=tuple(float(value) for value in orientation),
        size_m=tuple(float(value) for value in size),
        confidence=confidence,
    )
    return normalized, position, size


def plan_pick_place_targets(
    snapshot: DetectionArraySnapshot,
    *,
    now_s: float,
    place_position_m: Any,
    config: VisionTargetConfig | None = None,
) -> VisionTargetPlan:
    """校验单瓶视觉快照并生成夹爪抓取和固定朝向放置目标."""
    active_config = VisionTargetConfig() if config is None else config
    if not isinstance(active_config, VisionTargetConfig):
        raise VisionTargetError(
            'CONFIG_INVALID',
            'config 必须是 VisionTargetConfig',
        )
    if not isinstance(snapshot, DetectionArraySnapshot):
        raise VisionTargetError(
            'DETECTION_SCHEMA_INVALID',
            'snapshot 必须是 DetectionArraySnapshot',
        )
    schema_code = 'DETECTION_SCHEMA_INVALID'
    frame_id = _require_nonempty_text(
        snapshot.frame_id,
        'header.frame_id',
        schema_code,
    )
    stamp_s = _finite_number(snapshot.stamp_s, 'header.stamp_s', schema_code)
    if stamp_s <= 0.0:
        raise VisionTargetError('TIMESTAMP_INVALID', '检测时间戳必须大于 0')
    now_value = _finite_number(now_s, 'now_s', 'TIMESTAMP_INVALID')
    if now_value <= 0.0:
        raise VisionTargetError('TIMESTAMP_INVALID', '当前时间必须大于 0')
    if not isinstance(snapshot.objects, (tuple, list)):
        raise VisionTargetError(schema_code, 'objects 必须是序列')

    normalized_objects: list[DetectionSnapshot] = []
    positions: list[np.ndarray] = []
    for item in snapshot.objects:
        normalized, position, _ = _validate_detection_snapshot(
            item,
            frame_id,
            stamp_s,
        )
        normalized_objects.append(normalized)
        positions.append(position)

    if frame_id != active_config.expected_frame:
        raise VisionTargetError(
            'FRAME_MISMATCH',
            f'数组 header.frame_id 必须为 {active_config.expected_frame}，'
            f'实际为 {frame_id}',
        )

    age_s = now_value - stamp_s
    if age_s < -active_config.max_future_skew_s:
        raise VisionTargetError(
            'TARGET_FUTURE',
            f'检测时间戳超前当前时间 {-age_s:.3f} s',
        )
    if age_s > active_config.max_detection_age_s:
        raise VisionTargetError(
            'TARGET_STALE',
            f'检测帧已过期 {age_s:.3f} s，'
            f'阈值为 {active_config.max_detection_age_s:.3f} s',
        )

    if len(normalized_objects) == 0:
        raise VisionTargetError('NO_TARGET', '当前帧没有可抓取目标')
    if len(normalized_objects) > 1:
        raise VisionTargetError(
            'MULTIPLE_TARGETS',
            f'第一版仅允许一个目标，实际收到 {len(normalized_objects)} 个',
        )

    selected = normalized_objects[0]
    detection_position = positions[0]
    if selected.class_name != active_config.target_class:
        raise VisionTargetError(
            'CLASS_MISMATCH',
            f'目标类别必须为 {active_config.target_class}，'
            f'实际为 {selected.class_name}',
        )
    if selected.confidence < active_config.min_confidence:
        raise VisionTargetError(
            'LOW_CONFIDENCE',
            f'目标置信度 {selected.confidence:.4f} 低于阈值 '
            f'{active_config.min_confidence:.4f}',
        )

    radius = active_config.workspace_radius_m
    hover = active_config.hover_trial_above_detection_m
    axis_height = active_config.bottle_axis_grasp_height_m
    long_axis = Rotation.from_quat(
        selected.orientation_xyzw,
    ).as_matrix()[:, 0]
    upright = bool(
        axis_height is not None and abs(float(long_axis[2])) >= 0.7
    )
    if upright:
        # 直立瓶：瓶长轴竖直，TCP 从瓶顶向下压入夹指长度以内。
        depth = 0.0
        grasp_offset = np.array([
            0.0, 0.0,
            hover + selected.size_m[2] / 2.0
            - active_config.bottle_upright_grasp_depth_m,
        ])
    else:
        depth = (0.0 if hover > 0.0 or axis_height is not None
                 else active_config.effective_grasp_depth_m)
        axis_offset = axis_height or 0.0
        if hover > 0.0 and axis_height is not None:
            # 瓶轴话题按观测外形换算到瓶顶，保持悬空距离定义。
            axis_offset = selected.size_m[2] / 2.0
        grasp_offset = np.array([0.0, 0.0, hover - depth + axis_offset])
    grasp_position = detection_position + grasp_offset
    if float(np.linalg.norm(grasp_position)) > radius:
        raise VisionTargetError(
            'OUT_OF_WORKSPACE',
            f'抓取 TCP 超出工作空间半径 {radius:.3f} m',
        )
    if float(grasp_position[2]) < active_config.min_safe_z_m:
        raise VisionTargetError(
            'BELOW_SAFE_Z',
            f'抓取 TCP 高度 {grasp_position[2]:.3f} m 低于最低安全高度 '
            f'{active_config.min_safe_z_m:.3f} m',
        )

    release_at_grasp = hover > 0.0 and not active_config.hover_trial_transfer_to_place
    place_position = grasp_position if release_at_grasp else np.asarray(
        _finite_vector(
            place_position_m,
            3,
            'place_position_m',
            'PLACE_INVALID',
        ),
        dtype=float,
    )
    if upright and not release_at_grasp:
        # 放置点按横放瓶示教；直立瓶瓶身向下伸出，须等量抬高 TCP，
        # 使瓶底落在与横放瓶相同的支撑高度附近。
        place_position = place_position.copy()
        place_position[2] += (
            (selected.size_m[2] - active_config.bottle_upright_grasp_depth_m)
            - (active_config.bottle_diameter_m / 2.0 + (axis_height or 0.0))
        )
    if float(np.linalg.norm(place_position)) > radius:
        raise VisionTargetError(
            'OUT_OF_WORKSPACE',
            f'放置 TCP 超出工作空间半径 {radius:.3f} m',
        )
    if float(place_position[2]) < active_config.min_safe_z_m:
        raise VisionTargetError(
            'BELOW_SAFE_Z',
            f'放置 TCP 高度 {place_position[2]:.3f} m 低于最低安全高度 '
            f'{active_config.min_safe_z_m:.3f} m',
        )

    yaw = active_config.grasp_yaw_rad
    base_yaw = np.array([
        [math.cos(yaw), -math.sin(yaw), 0.0],
        [math.sin(yaw), math.cos(yaw), 0.0],
        [0.0, 0.0, 1.0],
    ])
    rotation = base_yaw @ top_down_rotation()
    if active_config.grasp_orientation_rpy_deg is not None:
        rotation = Rotation.from_euler(
            'xyz', active_config.grasp_orientation_rpy_deg, degrees=True,
        ).as_matrix()
    observed_axis_yaw = None
    if axis_height is not None:
        if upright:
            angle = math.radians(active_config.closing_axis_tool_deg)
            closing_axis = rotation @ np.array([
                math.cos(angle), math.sin(angle), 0.0,
            ])
            norm = float(np.linalg.norm(closing_axis))
            limit = math.sin(
                math.radians(active_config.max_grasp_axis_error_deg),
            )
            if norm < 1e-6 or abs(float(closing_axis[2])) / norm > limit:
                raise VisionTargetError(
                    'BOTTLE_AXIS_INVALID', '夹指方向不水平，无法夹取直立瓶',
                )
        else:
            bottle_axis = long_axis[:2]
            observed_axis_yaw = math.atan2(bottle_axis[1], bottle_axis[0])
            if active_config.grasp_yaw_tracks_bottle_axis:
                delta_yaw = _line_angle_difference(
                    observed_axis_yaw
                    - math.radians(active_config.grasp_reference_axis_yaw_deg),
                )
                rotation = (
                    Rotation.from_euler('z', delta_yaw).as_matrix() @ rotation
                )
            angle = math.radians(active_config.closing_axis_tool_deg)
            closing_axis = (rotation @ np.array([
                math.cos(angle), math.sin(angle), 0.0,
            ]))[:2]
            norm_product = np.linalg.norm(bottle_axis) * np.linalg.norm(closing_axis)
            if norm_product < 0.5:
                raise VisionTargetError('BOTTLE_AXIS_INVALID', '瓶轴或夹指方向偏离水平')
            alignment = abs(bottle_axis @ closing_axis) / norm_product
            error = math.degrees(math.asin(np.clip(alignment, 0.0, 1.0)))
            if error > active_config.max_grasp_axis_error_deg:
                raise VisionTargetError('BOTTLE_AXIS_INVALID', f'夹指偏离瓶轴法向 {error:.1f}°')
    place_rotation = rotation
    if not release_at_grasp and active_config.place_orientation_rpy_deg is not None:
        place_rotation = Rotation.from_euler(
            'xyz', active_config.place_orientation_rpy_deg, degrees=True,
        ).as_matrix()
    grasp_pose = RigidTransform.from_position_rotation(
        grasp_position,
        rotation,
    )
    place_pose = RigidTransform.from_position_rotation(
        place_position,
        place_rotation,
    )
    return VisionTargetPlan(
        grasp_tcp_base=grasp_pose,
        place_tcp_base=place_pose,
        selected_object_id=selected.object_id,
        class_name=selected.class_name,
        confidence=selected.confidence,
        source_frame_id=frame_id,
        source_stamp_s=stamp_s,
        detection_age_s=age_s,
        detection_position_base_m=tuple(
            float(value) for value in detection_position
        ),
        grasp_offset_base_m=tuple(
            float(value) for value in grasp_offset
        ),
        bottle_diameter_m=active_config.bottle_diameter_m,
        grasp_depth_below_detection_m=depth,
        place_position_base_m=tuple(
            float(value) for value in place_position
        ),
        place_source='hover_trial' if release_at_grasp else 'caller_configuration',
        fixed_orientation=not active_config.grasp_yaw_tracks_bottle_axis,
        observed_axis_yaw_rad=observed_axis_yaw,
        observed_size_m=selected.size_m,
        bottle_upright=upright,
    )


def snapshot_from_detected_object_array(
    message: Any,
) -> DetectionArraySnapshot:
    """把 ROS DetectedObjectArray 消息按属性转换为纯 Python 快照."""
    schema_code = 'DETECTION_SCHEMA_INVALID'
    try:
        array_header = message.header
        array_frame_id = array_header.frame_id
        array_stamp_s = _ros_stamp_to_seconds(
            array_header.stamp,
            schema_code,
        )
        objects: list[DetectionSnapshot] = []
        for item in message.objects:
            header = item.header
            stamp_s = _ros_stamp_to_seconds(header.stamp, schema_code)
            pose = item.pose
            position = pose.position
            orientation = pose.orientation
            size = item.size
            objects.append(
                DetectionSnapshot(
                    frame_id=header.frame_id,
                    stamp_s=stamp_s,
                    object_id=item.object_id,
                    class_name=item.class_name,
                    position_m=(position.x, position.y, position.z),
                    orientation_xyzw=(
                        orientation.x,
                        orientation.y,
                        orientation.z,
                        orientation.w,
                    ),
                    size_m=(size.x, size.y, size.z),
                    confidence=item.confidence,
                ),
            )
    except VisionTargetError:
        raise
    except (AttributeError, TypeError, ValueError) as exc:
        raise VisionTargetError(
            schema_code,
            f'DetectedObjectArray 字段不符合接口约定：{exc}',
        ) from exc
    return DetectionArraySnapshot(
        frame_id=array_frame_id,
        stamp_s=array_stamp_s,
        objects=tuple(objects),
    )


def _ros_stamp_to_seconds(
    stamp: Any,
    code: str,
) -> float:
    """把 ROS Time 的秒和纳秒字段转换为浮点秒."""
    try:
        seconds = stamp.sec
        nanoseconds = stamp.nanosec
    except AttributeError as exc:
        raise VisionTargetError(code, 'header.stamp 缺少 sec/nanosec') from exc
    if isinstance(seconds, bool) or isinstance(nanoseconds, bool):
        raise VisionTargetError(code, 'header.stamp 字段不能是布尔值')
    if (
        not isinstance(seconds, int)
        or not isinstance(nanoseconds, int)
        or nanoseconds < 0
        or nanoseconds >= 1_000_000_000
    ):
        raise VisionTargetError(code, 'header.stamp 字段非法')
    return float(seconds) + float(nanoseconds) * 1e-9


def snapshot_from_dict(payload: Any) -> DetectionArraySnapshot:
    """从离线 JSON 字典构建检测快照，数值合法性留给规划函数检查."""
    code = 'SNAPSHOT_JSON_INVALID'
    if not isinstance(payload, Mapping):
        raise VisionTargetError(code, '离线快照顶层必须是对象')
    try:
        frame_id = payload['frame_id']
        stamp_s = payload['stamp_s']
        raw_objects = payload['objects']
    except KeyError as exc:
        raise VisionTargetError(code, f'缺少字段：{exc.args[0]}') from exc
    if not isinstance(frame_id, str):
        raise VisionTargetError(code, 'frame_id 必须是字符串')
    if not isinstance(raw_objects, list):
        raise VisionTargetError(code, 'objects 必须是数组')
    objects: list[DetectionSnapshot] = []
    for index, raw_item in enumerate(raw_objects):
        if not isinstance(raw_item, Mapping):
            raise VisionTargetError(
                code,
                f'objects[{index}] 必须是对象',
            )
        try:
            object_frame_id = raw_item.get('frame_id', frame_id)
            object_stamp_s = raw_item.get('stamp_s', stamp_s)
            position_m = raw_item['position_m']
            orientation_xyzw = raw_item['orientation_xyzw']
            size_m = raw_item['size_m']
            objects.append(
                DetectionSnapshot(
                    frame_id=object_frame_id,
                    stamp_s=object_stamp_s,
                    object_id=raw_item['object_id'],
                    class_name=raw_item['class_name'],
                    position_m=position_m,
                    orientation_xyzw=orientation_xyzw,
                    size_m=size_m,
                    confidence=raw_item['confidence'],
                ),
            )
        except KeyError as exc:
            raise VisionTargetError(
                code,
                f'objects[{index}] 缺少字段：{exc.args[0]}',
            ) from exc
    return DetectionArraySnapshot(
        frame_id=frame_id,
        stamp_s=stamp_s,
        objects=tuple(objects),
    )


def load_detection_snapshot_json(
    path: str | Path,
) -> DetectionArraySnapshot:
    """读取并解析离线检测快照 JSON 文件."""
    snapshot_path = Path(path)
    try:
        text = snapshot_path.read_text(encoding='utf-8')
    except OSError as exc:
        raise VisionTargetError(
            'SNAPSHOT_JSON_INVALID',
            f'无法读取离线快照 {snapshot_path}：{exc}',
        ) from exc
    try:
        payload = json.loads(text)
    except json.JSONDecodeError as exc:
        raise VisionTargetError(
            'SNAPSHOT_JSON_INVALID',
            f'离线快照 JSON 解析失败：{exc}',
        ) from exc
    return snapshot_from_dict(payload)
