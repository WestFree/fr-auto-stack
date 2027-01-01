"""Eye-in-hand 站点外参配置的读取与严格校验."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from fr_auto_stack_bringup.transform_config import (
    TransformConfigError,
    parse_rigid_transform_mapping,
)


PARENT_FRAME = 'flange'
CHILD_FRAME = 'camera_color_optical_frame'
CALIBRATION_TYPE = 'eye_in_hand'


class EyeInHandConfigError(TransformConfigError):
    """表示 eye-in-hand 外参配置缺失或内容非法."""


@dataclass(frozen=True)
class EyeInHandMetadata:
    """保存标定质量与验收状态元数据."""

    calibration_type: str | None
    quality_passed: bool | None
    provisional: bool | None
    acceptance_status: str
    known_failed_checks: tuple[str, ...]
    metadata_present: bool


@dataclass(frozen=True)
class EyeInHandConfig:
    """保存相机光学坐标系相对法兰的静态变换."""

    parent_frame: str
    child_frame: str
    translation_m: np.ndarray
    rotation_matrix: np.ndarray
    metadata: EyeInHandMetadata


def _as_bool(value: Any, field_name: str) -> bool:
    """要求输入为布尔值，不接受数字或字符串."""
    if not isinstance(value, bool):
        raise EyeInHandConfigError(f'{field_name} 必须是布尔值')
    return value


def _as_nonempty_string(value: Any, field_name: str) -> str:
    """要求输入为非空字符串并去除首尾空白."""
    if not isinstance(value, str) or not value.strip():
        raise EyeInHandConfigError(
            f'{field_name} 必须是非空字符串'
        )
    return value.strip()


def _parse_metadata(document: dict[str, Any]) -> EyeInHandMetadata:
    """解析可选的 metadata；缺失时标记为未验证."""
    if 'metadata' not in document:
        return EyeInHandMetadata(
            calibration_type=None,
            quality_passed=None,
            provisional=None,
            acceptance_status='unknown',
            known_failed_checks=(),
            metadata_present=False,
        )
    raw = document['metadata']
    if not isinstance(raw, dict):
        raise EyeInHandConfigError('metadata 必须是映射')
    calibration_type = raw.get('calibration_type')
    if calibration_type is not None:
        calibration_type = _as_nonempty_string(
            calibration_type,
            'metadata.calibration_type',
        )
        if calibration_type != CALIBRATION_TYPE:
            raise EyeInHandConfigError(
                'metadata.calibration_type 必须为 '
                f'{CALIBRATION_TYPE!r}'
            )
    quality_passed = raw.get('quality_passed')
    if quality_passed is not None:
        quality_passed = _as_bool(
            quality_passed,
            'metadata.quality_passed',
        )
    provisional = raw.get('provisional')
    if provisional is not None:
        provisional = _as_bool(
            provisional,
            'metadata.provisional',
        )
    acceptance_status = _as_nonempty_string(
        raw.get('acceptance_status', 'unknown'),
        'metadata.acceptance_status',
    )
    failed_checks_raw = raw.get('known_failed_checks', [])
    if not isinstance(failed_checks_raw, (list, tuple)):
        raise EyeInHandConfigError(
            'metadata.known_failed_checks 必须是字符串列表'
        )
    failed_checks = [
        _as_nonempty_string(
            item,
            f'metadata.known_failed_checks[{index}]',
        )
        for index, item in enumerate(failed_checks_raw)
    ]
    return EyeInHandMetadata(
        calibration_type=calibration_type,
        quality_passed=quality_passed,
        provisional=provisional,
        acceptance_status=acceptance_status,
        known_failed_checks=tuple(failed_checks),
        metadata_present=True,
    )


def parse_eye_in_hand_mapping(document: Any) -> EyeInHandConfig:
    """从 YAML 映射解析并校验 eye-in-hand 配置."""
    try:
        transform = parse_rigid_transform_mapping(
            document,
            expected_parent=PARENT_FRAME,
            expected_child=CHILD_FRAME,
        )
    except TransformConfigError as exc:
        raise EyeInHandConfigError(str(exc)) from exc
    metadata = _parse_metadata(document)
    return EyeInHandConfig(
        parent_frame=transform.parent_frame,
        child_frame=transform.child_frame,
        translation_m=transform.translation_m,
        rotation_matrix=transform.rotation_matrix,
        metadata=metadata,
    )


def load_eye_in_hand_config(path: str | Path) -> EyeInHandConfig:
    """读取并校验站点 eye_in_hand.yaml."""
    config_path = Path(path).expanduser()
    try:
        content = config_path.read_text(encoding='utf-8')
    except OSError as exc:
        raise EyeInHandConfigError(
            f'无法读取站点配置 {config_path}: {exc}'
        ) from exc
    try:
        document = yaml.safe_load(content)
    except yaml.YAMLError as exc:
        raise EyeInHandConfigError(
            f'站点配置不是合法 YAML {config_path}: {exc}'
        ) from exc
    return parse_eye_in_hand_mapping(document)


def quality_warning(config: EyeInHandConfig) -> str | None:
    """在标定缺少质量信息、未通过或为临时结果时返回警告文本."""
    metadata = config.metadata
    if not metadata.metadata_present:
        return (
            'eye-in-hand 配置缺少 metadata，无法确认标定质量与验收状态；'
            '仅可用于离线或临时验证'
        )
    if metadata.quality_passed is True and metadata.provisional is not True:
        return None
    quality_text = (
        'unknown'
        if metadata.quality_passed is None
        else str(metadata.quality_passed).lower()
    )
    provisional_text = (
        'unknown'
        if metadata.provisional is None
        else str(metadata.provisional).lower()
    )
    failed_checks = ', '.join(metadata.known_failed_checks) or 'none'
    return (
        'eye-in-hand 标定未通过质量门槛或为临时结果: '
        f'quality_passed={quality_text}, '
        f'provisional={provisional_text}, '
        f'acceptance_status={metadata.acceptance_status}, '
        f'known_failed_checks=[{failed_checks}]；'
        '仅用于第一版低速、小范围、低风险验证'
    )


__all__ = [
    'CALIBRATION_TYPE',
    'CHILD_FRAME',
    'EyeInHandConfig',
    'EyeInHandConfigError',
    'EyeInHandMetadata',
    'PARENT_FRAME',
    'load_eye_in_hand_config',
    'parse_eye_in_hand_mapping',
    'quality_warning',
]
