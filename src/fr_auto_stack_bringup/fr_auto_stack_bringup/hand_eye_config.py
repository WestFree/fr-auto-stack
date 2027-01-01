"""
旧 eye-to-hand 手眼站点配置的读取、校验与转换.

本模块仅保留历史 eye-to-hand（base_link → camera）兼容接口；
当前 eye-in-hand 链路应使用 eye_in_hand_config。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from fr_auto_stack_bringup.transform_config import (
    ROTATION_TOLERANCE,
    TransformConfigError,
    parse_rigid_transform_mapping,
    quaternion_to_rotation_matrix,
    rotation_matrix_to_quaternion,
    validate_rotation_matrix,
)


PARENT_FRAME = 'base_link'
CHILD_FRAME = 'camera_color_optical_frame'


class HandEyeConfigError(TransformConfigError):
    """表示站点手眼配置缺失或内容非法."""


@dataclass(frozen=True)
class HandEyeConfig:
    """保存相机光学坐标系到机器人基座的静态变换."""

    parent_frame: str
    child_frame: str
    translation_m: np.ndarray
    rotation_matrix: np.ndarray


def parse_hand_eye_mapping(document: Any) -> HandEyeConfig:
    """从 YAML 映射解析并校验旧 eye-to-hand 配置."""
    try:
        transform = parse_rigid_transform_mapping(
            document,
            expected_parent=PARENT_FRAME,
            expected_child=CHILD_FRAME,
        )
    except TransformConfigError as exc:
        raise HandEyeConfigError(str(exc)) from exc
    return HandEyeConfig(
        parent_frame=transform.parent_frame,
        child_frame=transform.child_frame,
        translation_m=transform.translation_m,
        rotation_matrix=transform.rotation_matrix,
    )


def load_hand_eye_config(path: str | Path) -> HandEyeConfig:
    """读取并校验旧 eye-to-hand 站点 hand_eye.yaml."""
    config_path = Path(path).expanduser()
    try:
        content = config_path.read_text(encoding='utf-8')
    except OSError as exc:
        raise HandEyeConfigError(
            f'无法读取站点配置 {config_path}: {exc}'
        ) from exc
    try:
        document = yaml.safe_load(content)
    except yaml.YAMLError as exc:
        raise HandEyeConfigError(
            f'站点配置不是合法 YAML {config_path}: {exc}'
        ) from exc
    return parse_hand_eye_mapping(document)


__all__ = [
    'CHILD_FRAME',
    'HandEyeConfig',
    'HandEyeConfigError',
    'PARENT_FRAME',
    'ROTATION_TOLERANCE',
    'load_hand_eye_config',
    'parse_hand_eye_mapping',
    'quaternion_to_rotation_matrix',
    'rotation_matrix_to_quaternion',
    'validate_rotation_matrix',
]
