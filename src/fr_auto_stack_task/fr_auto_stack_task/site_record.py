"""单瓶现场采集记录的任务配置装载与目标差值计算."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import hashlib
import math
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .gripper_task import RigidTransform
from .task_session import TaskSessionConfig
from .vision_target_planner import VisionTargetPlan


TASK_NODE_NAME = 'fr_auto_stack_task_node'
VISION_NODE_NAME = 'fr_auto_stack_vision'


def file_sha256(path: str | Path) -> str:
    """计算文件 SHA-256 十六进制摘要."""
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def load_ros_parameters(path: str | Path, node_name: str) -> dict[str, Any]:
    """读取 ROS 2 参数 YAML 中指定节点的 ros__parameters."""
    config_path = Path(path).expanduser()
    try:
        document = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    except OSError as exc:
        raise ValueError(f'无法读取配置文件 {config_path}: {exc}') from exc
    except yaml.YAMLError as exc:
        raise ValueError(f'配置文件不是合法 YAML {config_path}: {exc}') from exc
    if not isinstance(document, Mapping):
        raise ValueError(f'{config_path} 顶层必须是映射')
    section = document.get(node_name)
    if section is None:
        section = document.get('/**')
    if not isinstance(section, Mapping):
        raise ValueError(f'{config_path} 缺少节点 {node_name}')
    parameters = section.get('ros__parameters')
    if not isinstance(parameters, Mapping):
        raise ValueError(f'{config_path} 缺少 {node_name}.ros__parameters')
    return dict(parameters)


def _finite_number(value: Any, name: str) -> float:
    """校验有限标量并返回 float."""
    if isinstance(value, bool):
        raise ValueError(f'{name} 不能是布尔值')
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} 不是合法数值') from exc
    if not math.isfinite(number):
        raise ValueError(f'{name} 必须是有限数值')
    return number


def _optional_vector(
    parameters: Mapping[str, Any],
    name: str,
    length: int,
) -> tuple[float, ...] | None:
    """读取可选定长数值数组，空数组或缺失返回 None."""
    value = parameters.get(name)
    if value is None or value == [] or value == ():
        return None
    if isinstance(value, (str, bytes)) or not isinstance(value, Sequence):
        raise ValueError(f'{name} 必须是数值数组')
    if len(value) != length:
        raise ValueError(f'{name} 必须包含 {length} 个数值')
    return tuple(_finite_number(item, f'{name}[]') for item in value)


def _optional_bool(
    parameters: Mapping[str, Any],
    name: str,
    default: bool,
) -> bool:
    """读取布尔参数并拒绝字符串和数字混用."""
    value = parameters.get(name, default)
    if not isinstance(value, bool):
        raise ValueError(f'{name} 必须是布尔值')
    return value


def session_config_from_parameters(
    parameters: Mapping[str, Any],
) -> TaskSessionConfig:
    """按 task_node 的默认值和参数语义构造任务会话配置."""
    defaults = {
        'place_position_m': (0.40, 0.20, 0.25),
        'target_class': 'bottle',
        'min_confidence': 0.9,
        'max_detection_age_s': 1.0,
        'bottle_diameter_m': 0.060,
        'grasp_depth_below_detection_m': 0.030,
        'workspace_radius_m': 0.85,
        'min_safe_z_m': 0.05,
        'approach_height_m': 0.10,
        'lift_height_m': 0.10,
        'retreat_height_m': 0.10,
        'motion_timeout_s': 10.0,
        'gripper_open_time_s': 0.5,
        'gripper_close_time_s': 0.5,
        'fake_phase_delay_s': 0.0,
        'grasp_yaw_rad': 0.0,
        'hover_trial_above_detection_m': 0.0,
        'hover_trial_transfer_to_place': False,
        'grasp_yaw_tracks_bottle_axis': False,
        'grasp_reference_axis_yaw_deg': 0.0,
        'bottle_axis_grasp_height_m': -1.0,
        'closing_axis_tool_deg': 0.0,
        'max_grasp_axis_error_deg': 15.0,
    }
    axis_raw = _finite_number(
        parameters.get('bottle_axis_grasp_height_m', defaults['bottle_axis_grasp_height_m']),
        'bottle_axis_grasp_height_m',
    )
    axis_height = None if axis_raw == -1.0 else axis_raw
    place = parameters.get('place_position_m', defaults['place_position_m'])
    if isinstance(place, (str, bytes)) or not isinstance(place, Sequence) or len(place) != 3:
        raise ValueError('place_position_m 必须包含 3 个数值')
    return TaskSessionConfig(
        place_position_m=tuple(
            _finite_number(item, 'place_position_m[]') for item in place
        ),
        target_class=str(parameters.get('target_class', defaults['target_class'])),
        min_confidence=_finite_number(
            parameters.get('min_confidence', defaults['min_confidence']),
            'min_confidence',
        ),
        max_detection_age_s=_finite_number(
            parameters.get('max_detection_age_s', defaults['max_detection_age_s']),
            'max_detection_age_s',
        ),
        bottle_diameter_m=_finite_number(
            parameters.get('bottle_diameter_m', defaults['bottle_diameter_m']),
            'bottle_diameter_m',
        ),
        grasp_depth_below_detection_m=_finite_number(
            parameters.get(
                'grasp_depth_below_detection_m',
                defaults['grasp_depth_below_detection_m'],
            ),
            'grasp_depth_below_detection_m',
        ),
        workspace_radius_m=_finite_number(
            parameters.get('workspace_radius_m', defaults['workspace_radius_m']),
            'workspace_radius_m',
        ),
        min_safe_z_m=_finite_number(
            parameters.get('min_safe_z_m', defaults['min_safe_z_m']),
            'min_safe_z_m',
        ),
        approach_height_m=_finite_number(
            parameters.get('approach_height_m', defaults['approach_height_m']),
            'approach_height_m',
        ),
        lift_height_m=_finite_number(
            parameters.get('lift_height_m', defaults['lift_height_m']),
            'lift_height_m',
        ),
        retreat_height_m=_finite_number(
            parameters.get('retreat_height_m', defaults['retreat_height_m']),
            'retreat_height_m',
        ),
        motion_timeout_s=_finite_number(
            parameters.get('motion_timeout_s', defaults['motion_timeout_s']),
            'motion_timeout_s',
        ),
        gripper_open_time_s=_finite_number(
            parameters.get('gripper_open_time_s', defaults['gripper_open_time_s']),
            'gripper_open_time_s',
        ),
        gripper_close_time_s=_finite_number(
            parameters.get('gripper_close_time_s', defaults['gripper_close_time_s']),
            'gripper_close_time_s',
        ),
        fake_phase_delay_s=_finite_number(
            parameters.get('fake_phase_delay_s', defaults['fake_phase_delay_s']),
            'fake_phase_delay_s',
        ),
        grasp_yaw_rad=_finite_number(
            parameters.get('grasp_yaw_rad', defaults['grasp_yaw_rad']),
            'grasp_yaw_rad',
        ),
        hover_trial_above_detection_m=_finite_number(
            parameters.get(
                'hover_trial_above_detection_m',
                defaults['hover_trial_above_detection_m'],
            ),
            'hover_trial_above_detection_m',
        ),
        hover_trial_transfer_to_place=_optional_bool(
            parameters,
            'hover_trial_transfer_to_place',
            defaults['hover_trial_transfer_to_place'],
        ),
        grasp_orientation_rpy_deg=_optional_vector(
            parameters,
            'grasp_orientation_rpy_deg',
            3,
        ),
        grasp_yaw_tracks_bottle_axis=_optional_bool(
            parameters,
            'grasp_yaw_tracks_bottle_axis',
            defaults['grasp_yaw_tracks_bottle_axis'],
        ),
        grasp_reference_axis_yaw_deg=_finite_number(
            parameters.get(
                'grasp_reference_axis_yaw_deg',
                defaults['grasp_reference_axis_yaw_deg'],
            ),
            'grasp_reference_axis_yaw_deg',
        ),
        place_orientation_rpy_deg=_optional_vector(
            parameters,
            'place_orientation_rpy_deg',
            3,
        ),
        bottle_axis_grasp_height_m=axis_height,
        closing_axis_tool_deg=_finite_number(
            parameters.get(
                'closing_axis_tool_deg',
                defaults['closing_axis_tool_deg'],
            ),
            'closing_axis_tool_deg',
        ),
        max_grasp_axis_error_deg=_finite_number(
            parameters.get(
                'max_grasp_axis_error_deg',
                defaults['max_grasp_axis_error_deg'],
            ),
            'max_grasp_axis_error_deg',
        ),
    )


def rpy_deg_from_matrix(rotation: np.ndarray) -> list[float]:
    """按固定轴 XYZ 约定把旋转矩阵转为角度."""
    values = Rotation.from_matrix(rotation).as_euler('xyz', degrees=True)
    return [float(value) for value in values]


def quat_xyzw_from_matrix(rotation: np.ndarray) -> list[float]:
    """把旋转矩阵转为 [x, y, z, w] 四元数."""
    values = Rotation.from_matrix(rotation).as_quat()
    return [float(value) for value in values]


def canonical_targets(
    plan: VisionTargetPlan,
    flange_to_tcp: RigidTransform | None = None,
) -> dict[str, Any]:
    """把正式规划结果整理为采集记录和参考比较使用的目标字段."""
    targets: dict[str, Any] = {
        'bottle_axis_center_m': [float(value) for value in plan.detection_position_base_m],
        'bottle_axis_size_m': (
            None
            if plan.observed_size_m is None
            else [float(value) for value in plan.observed_size_m]
        ),
        'grasp_tcp_m': [float(value) for value in plan.grasp_tcp_base.translation],
        'grasp_rpy_deg': rpy_deg_from_matrix(plan.grasp_tcp_base.rotation),
        'grasp_quat_xyzw': quat_xyzw_from_matrix(plan.grasp_tcp_base.rotation),
        'place_tcp_m': [float(value) for value in plan.place_tcp_base.translation],
        'place_rpy_deg': rpy_deg_from_matrix(plan.place_tcp_base.rotation),
        'place_quat_xyzw': quat_xyzw_from_matrix(plan.place_tcp_base.rotation),
        'confidence': float(plan.confidence),
        'source_stamp_s': float(plan.source_stamp_s),
        'detection_age_s': float(plan.detection_age_s),
        'grasp_offset_m': [float(value) for value in plan.grasp_offset_base_m],
    }
    if plan.observed_axis_yaw_rad is not None:
        targets['bottle_axis_yaw_deg'] = math.degrees(plan.observed_axis_yaw_rad)
    if flange_to_tcp is not None:
        grasp_flange = plan.grasp_tcp_base.compose(flange_to_tcp.inverse())
        place_flange = plan.place_tcp_base.compose(flange_to_tcp.inverse())
        targets['grasp_flange_m'] = [float(value) for value in grasp_flange.translation]
        targets['grasp_flange_rpy_deg'] = rpy_deg_from_matrix(grasp_flange.rotation)
        targets['place_flange_m'] = [float(value) for value in place_flange.translation]
        targets['place_flange_rpy_deg'] = rpy_deg_from_matrix(place_flange.rotation)
        targets['flange_to_tcp_m'] = [float(value) for value in flange_to_tcp.translation]
        targets['flange_to_tcp_quat_xyzw'] = quat_xyzw_from_matrix(flange_to_tcp.rotation)
    return targets


def _vector(
    document: Mapping[str, Any],
    key: str,
    length: int,
    source: str,
) -> list[float] | None:
    """从参考文档读取定长向量，缺失返回 None."""
    if key not in document or document[key] is None:
        return None
    value = document[key]
    if isinstance(value, (str, bytes)) or not isinstance(value, Sequence) or len(value) != length:
        raise ValueError(f'{source}.{key} 必须包含 {length} 个数值')
    return [_finite_number(item, f'{source}.{key}[]') for item in value]


def _rpy_with_quat_fallback(
    document: Mapping[str, Any],
    rpy_key: str,
    quat_key: str,
    source: str,
) -> list[float] | None:
    """优先读取 RPY；只有四元数时转换为 RPY 角度."""
    rpy = _vector(document, rpy_key, 3, source)
    if rpy is not None:
        return rpy
    quat = _vector(document, quat_key, 4, source)
    if quat is None:
        return None
    norm = float(np.linalg.norm(quat))
    if norm <= 1e-9:
        raise ValueError(f'{source}.{quat_key} 模长不能为 0')
    return rpy_deg_from_matrix(
        Rotation.from_quat([value / norm for value in quat]).as_matrix(),
    )


def _normalize_reference_targets(
    document: Mapping[str, Any],
    source: str,
) -> dict[str, Any]:
    """把已知参考格式统一为 canonical target 字段."""
    normalized: dict[str, Any] = {}
    for key in (
        'bottle_axis_center_m',
        'bottle_axis_size_m',
        'grasp_tcp_m',
        'grasp_flange_m',
        'place_tcp_m',
        'place_flange_m',
    ):
        vector = _vector(document, key, 3, source)
        if vector is not None:
            normalized[key] = vector
    yaw = document.get('bottle_axis_yaw_deg')
    if yaw is not None:
        normalized['bottle_axis_yaw_deg'] = _finite_number(
            yaw,
            f'{source}.bottle_axis_yaw_deg',
        )
    for rpy_key, quat_key in (
        ('grasp_rpy_deg', 'grasp_quat_xyzw'),
        ('grasp_flange_rpy_deg', 'grasp_flange_quat_xyzw'),
        ('place_rpy_deg', 'place_quat_xyzw'),
        ('place_flange_rpy_deg', 'place_flange_quat_xyzw'),
    ):
        rpy = _rpy_with_quat_fallback(document, rpy_key, quat_key, source)
        if rpy is not None:
            normalized[rpy_key] = rpy
    return normalized


def reference_targets(document: Any) -> dict[str, Any]:
    """解析本脚本记录、visual_plan.json 或现场观测样本中的目标."""
    if not isinstance(document, Mapping):
        raise ValueError('参考目标 JSON 顶层必须是对象')
    if isinstance(document.get('targets'), Mapping):
        targets = _normalize_reference_targets(document['targets'], 'targets')
        if targets:
            return targets
    plan = document.get('plan')
    if isinstance(plan, Mapping):
        if isinstance(plan.get('targets'), Mapping):
            targets = _normalize_reference_targets(plan['targets'], 'plan.targets')
            if targets:
                return targets
        if 'grasp_tcp_base' in plan:
            converted = _reference_from_plan_document(plan)
            if converted:
                return converted

    normalized = _normalize_reference_targets(document, 'reference')
    # 旧版 visual_plan.json 与步骤 037 观测样本使用两套字段名.
    if 'grasp_tcp_m' not in normalized:
        vector = _vector(document, 'tcp_grasp_m', 3, 'reference')
        if vector is not None:
            normalized['grasp_tcp_m'] = vector
    if 'bottle_axis_center_m' not in normalized:
        vector = _vector(document, 'bottle_axis_point_m', 3, 'reference')
        if vector is not None:
            normalized['bottle_axis_center_m'] = vector
    observation = document.get('observation')
    if isinstance(observation, Mapping):
        if 'bottle_axis_center_m' not in normalized:
            vector = _vector(observation, 'position_m', 3, 'reference.observation')
            if vector is not None:
                normalized['bottle_axis_center_m'] = vector
        if 'bottle_axis_yaw_deg' not in normalized and observation.get('axis_yaw_deg') is not None:
            normalized['bottle_axis_yaw_deg'] = _finite_number(
                observation['axis_yaw_deg'],
                'reference.observation.axis_yaw_deg',
            )
    flange_mm_deg = _vector(document, 'flange_grasp_mm_deg', 6, 'reference')
    if flange_mm_deg is not None:
        if 'grasp_flange_m' not in normalized:
            normalized['grasp_flange_m'] = [
                value * 0.001 for value in flange_mm_deg[:3]
            ]
        if 'grasp_rpy_deg' not in normalized:
            normalized['grasp_rpy_deg'] = flange_mm_deg[3:6]
    if not normalized:
        raise ValueError('参考目标 JSON 不包含可识别的抓取或放置位姿字段')
    return normalized


def _reference_from_plan_document(plan: Mapping[str, Any]) -> dict[str, Any]:
    """解析 VisionTargetPlan.to_dict() 形式的参考文档."""
    targets: dict[str, Any] = {}
    detection_position = _vector(plan, 'detection_position_base_m', 3, 'plan')
    if detection_position is not None:
        targets['bottle_axis_center_m'] = detection_position
    yaw = plan.get('observed_axis_yaw_rad')
    if yaw is not None:
        targets['bottle_axis_yaw_deg'] = math.degrees(
            _finite_number(yaw, 'plan.observed_axis_yaw_rad'),
        )
    size = _vector(plan, 'observed_size_m', 3, 'plan')
    if size is not None:
        targets['bottle_axis_size_m'] = size
    for prefix, pose_key in (('grasp', 'grasp_tcp_base'), ('place', 'place_tcp_base')):
        pose = plan.get(pose_key)
        if not isinstance(pose, Mapping):
            continue
        translation = _vector(pose, 'translation_m', 3, f'plan.{pose_key}')
        matrix = pose.get('rotation_matrix')
        if translation is not None:
            targets[f'{prefix}_tcp_m'] = translation
        if isinstance(matrix, Sequence):
            array = np.asarray(matrix, dtype=float)
            if array.shape == (3, 3):
                targets[f'{prefix}_rpy_deg'] = rpy_deg_from_matrix(array)
    return targets


def _position_difference(
    computed: Sequence[float],
    reference: Sequence[float],
) -> dict[str, Any]:
    """计算位置差向量和模长，单位毫米."""
    delta_m = np.asarray(computed, dtype=float) - np.asarray(reference, dtype=float)
    delta_mm = delta_m * 1000.0
    return {
        'computed_m': [float(value) for value in computed],
        'reference_m': [float(value) for value in reference],
        'delta_mm': [float(value) for value in delta_mm],
        'norm_mm': float(np.linalg.norm(delta_mm)),
    }


def _orientation_difference(
    computed_rpy_deg: Sequence[float],
    reference_rpy_deg: Sequence[float],
) -> dict[str, Any]:
    """按旋转矩阵夹角计算姿态差，避免 RPY 周期跳变."""
    computed = Rotation.from_euler('xyz', computed_rpy_deg, degrees=True)
    reference = Rotation.from_euler('xyz', reference_rpy_deg, degrees=True)
    relative = reference.inv() * computed
    return {
        'computed_rpy_deg': [float(value) for value in computed_rpy_deg],
        'reference_rpy_deg': [float(value) for value in reference_rpy_deg],
        'orientation_delta_deg': float(np.rad2deg(relative.magnitude())),
    }


def _line_angle_difference_deg(computed: float, reference: float) -> float:
    """计算无向直线角度差，归一化到 [-90, 90] 度."""
    delta = math.radians(computed - reference)
    return math.degrees(0.5 * math.atan2(math.sin(2.0 * delta), math.cos(2.0 * delta)))


def compare_targets(
    computed: Mapping[str, Any],
    reference: Mapping[str, Any],
) -> dict[str, Any]:
    """输出正式计算结果相对记录目标的平移和姿态差值."""
    diff: dict[str, Any] = {}
    position_pairs = (
        ('bottle_axis_center_m', 'bottle_axis_center_m'),
        ('grasp_tcp_m', 'grasp_tcp_m'),
        ('grasp_flange_m', 'grasp_flange_m'),
        ('place_tcp_m', 'place_tcp_m'),
        ('place_flange_m', 'place_flange_m'),
    )
    orientation_pairs = (
        ('grasp_rpy_deg', 'grasp_tcp_m'),
        ('grasp_flange_rpy_deg', 'grasp_flange_m'),
        ('place_rpy_deg', 'place_tcp_m'),
        ('place_flange_rpy_deg', 'place_flange_m'),
    )
    for key, label in position_pairs:
        if key in computed and key in reference and computed[key] is not None:
            entry = dict(diff.get(label, {}))
            entry.update(_position_difference(computed[key], reference[key]))
            diff[label] = entry
    for key, label in orientation_pairs:
        if key in computed and key in reference and computed[key] is not None:
            entry = dict(diff.get(label, {}))
            entry.update(_orientation_difference(computed[key], reference[key]))
            diff[label] = entry
    if (
        'bottle_axis_yaw_deg' in computed
        and 'bottle_axis_yaw_deg' in reference
        and computed['bottle_axis_yaw_deg'] is not None
    ):
        entry = dict(diff.get('bottle_axis_center_m', {}))
        entry['yaw_delta_deg'] = _line_angle_difference_deg(
            float(computed['bottle_axis_yaw_deg']),
            float(reference['bottle_axis_yaw_deg']),
        )
        diff['bottle_axis_center_m'] = entry
    if not diff:
        raise ValueError('参考目标与计算结果没有可比较字段')
    return diff


__all__ = [
    'TASK_NODE_NAME',
    'VISION_NODE_NAME',
    'canonical_targets',
    'compare_targets',
    'file_sha256',
    'load_ros_parameters',
    'quat_xyzw_from_matrix',
    'reference_targets',
    'rpy_deg_from_matrix',
    'session_config_from_parameters',
]
