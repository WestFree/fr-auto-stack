"""静态刚体变换配置的通用校验与四元数转换."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import numpy as np


ROTATION_TOLERANCE = 1e-5


class TransformConfigError(ValueError):
    """表示静态刚体变换配置缺失或内容非法."""


@dataclass(frozen=True)
class RigidTransformConfig:
    """保存父子 frame 之间的固定刚体变换."""

    parent_frame: str
    child_frame: str
    translation_m: np.ndarray
    rotation_matrix: np.ndarray


def as_finite_float(value: Any, field_name: str) -> float:
    """把输入转换为有限浮点数，拒绝布尔值与 NaN/Inf."""
    if isinstance(value, bool):
        raise TransformConfigError(f'{field_name} 不能是布尔值')
    try:
        converted = float(value)
    except (TypeError, ValueError) as exc:
        raise TransformConfigError(
            f'{field_name} 不是合法数值: {value!r}'
        ) from exc
    if not math.isfinite(converted):
        raise TransformConfigError(f'{field_name} 必须是有限数值')
    return converted


def as_vector3(value: Any, field_name: str) -> np.ndarray:
    """校验并转换长度为 3 的有限向量."""
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise TransformConfigError(f'{field_name} 必须是 3 个数的列表')
    return np.array(
        [
            as_finite_float(item, f'{field_name}[{index}]')
            for index, item in enumerate(value)
        ],
        dtype=float,
    )


def validate_rotation_matrix(
    matrix: np.ndarray,
    field_name: str = 'rotation_matrix',
    tolerance: float = ROTATION_TOLERANCE,
) -> None:
    """检查矩阵为正交矩阵且行列式为 +1."""
    array = np.asarray(matrix, dtype=float)
    if array.shape != (3, 3) or not np.all(np.isfinite(array)):
        raise TransformConfigError(f'{field_name} 必须是有限的 3×3 矩阵')
    identity_error = float(
        np.max(np.abs(array.T @ array - np.eye(3)))
    )
    if identity_error > tolerance:
        raise TransformConfigError(
            f'{field_name} 不是正交矩阵（最大误差 {identity_error:.3e}）'
        )
    determinant = float(np.linalg.det(array))
    if abs(determinant - 1.0) > tolerance:
        raise TransformConfigError(
            f'{field_name} 行列式必须为 +1，当前为 {determinant:.8f}'
        )


def as_rotation_matrix(value: Any, field_name: str) -> np.ndarray:
    """校验并转换 3×3 旋转矩阵."""
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise TransformConfigError(f'{field_name} 必须是 3 行矩阵')
    rows = []
    for row_index, row in enumerate(value):
        if not isinstance(row, (list, tuple)) or len(row) != 3:
            raise TransformConfigError(
                f'{field_name}[{row_index}] 必须是 3 个数'
            )
        rows.append(
            [
                as_finite_float(
                    item,
                    f'{field_name}[{row_index}][{column_index}]',
                )
                for column_index, item in enumerate(row)
            ]
        )
    matrix = np.array(rows, dtype=float)
    validate_rotation_matrix(matrix, field_name)
    return matrix


def rotation_matrix_to_quaternion(
    matrix: np.ndarray,
) -> tuple[float, float, float, float]:
    """把合法旋转矩阵转换为单位四元数 (x, y, z, w)."""
    validate_rotation_matrix(matrix)
    rotation = np.asarray(matrix, dtype=float)
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (rotation[2, 1] - rotation[1, 2]) / scale
        y = (rotation[0, 2] - rotation[2, 0]) / scale
        z = (rotation[1, 0] - rotation[0, 1]) / scale
    elif (
        rotation[0, 0] > rotation[1, 1]
        and rotation[0, 0] > rotation[2, 2]
    ):
        scale = math.sqrt(
            1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]
        ) * 2.0
        w = (rotation[2, 1] - rotation[1, 2]) / scale
        x = 0.25 * scale
        y = (rotation[0, 1] + rotation[1, 0]) / scale
        z = (rotation[0, 2] + rotation[2, 0]) / scale
    elif rotation[1, 1] > rotation[2, 2]:
        scale = math.sqrt(
            1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]
        ) * 2.0
        w = (rotation[0, 2] - rotation[2, 0]) / scale
        x = (rotation[0, 1] + rotation[1, 0]) / scale
        y = 0.25 * scale
        z = (rotation[1, 2] + rotation[2, 1]) / scale
    else:
        scale = math.sqrt(
            1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]
        ) * 2.0
        w = (rotation[1, 0] - rotation[0, 1]) / scale
        x = (rotation[0, 2] + rotation[2, 0]) / scale
        y = (rotation[1, 2] + rotation[2, 1]) / scale
        z = 0.25 * scale
    quaternion = np.array([x, y, z, w], dtype=float)
    norm = float(np.linalg.norm(quaternion))
    if norm <= 0.0 or not math.isfinite(norm):
        raise TransformConfigError('旋转矩阵转换出的四元数非法')
    quaternion /= norm
    if quaternion[3] < 0.0:
        quaternion = -quaternion
    return tuple(float(value) for value in quaternion)


def quaternion_to_rotation_matrix(
    quaternion: tuple[float, float, float, float],
) -> np.ndarray:
    """把四元数 (x, y, z, w) 还原为旋转矩阵，供校验测试使用."""
    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0 or not math.isfinite(norm):
        raise TransformConfigError('四元数必须是非零有限值')
    x, y, z, w = (value / norm for value in (x, y, z, w))
    return np.array(
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ],
        dtype=float,
    )


def parse_rigid_transform_mapping(
    document: Any,
    *,
    expected_parent: str,
    expected_child: str,
) -> RigidTransformConfig:
    """从 YAML 映射解析并校验父子 frame 与刚体变换."""
    if not isinstance(document, dict):
        raise TransformConfigError('配置文件根节点必须是映射')
    if 'parent_frame' not in document:
        raise TransformConfigError('缺少 parent_frame')
    if 'child_frame' not in document:
        raise TransformConfigError('缺少 child_frame')
    parent_frame = document['parent_frame']
    child_frame = document['child_frame']
    if parent_frame != expected_parent:
        raise TransformConfigError(
            f'parent_frame 必须为 {expected_parent!r}'
        )
    if child_frame != expected_child:
        raise TransformConfigError(
            f'child_frame 必须为 {expected_child!r}'
        )
    if 'translation_m' not in document:
        raise TransformConfigError('缺少 translation_m')
    if 'rotation_matrix' not in document:
        raise TransformConfigError('缺少 rotation_matrix')
    translation = as_vector3(
        document['translation_m'],
        'translation_m',
    )
    rotation = as_rotation_matrix(
        document['rotation_matrix'],
        'rotation_matrix',
    )
    return RigidTransformConfig(
        parent_frame=parent_frame,
        child_frame=child_frame,
        translation_m=translation,
        rotation_matrix=rotation,
    )
