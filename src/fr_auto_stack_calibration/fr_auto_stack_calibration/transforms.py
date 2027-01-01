"""手眼标定使用的刚体变换与旋转工具."""

from __future__ import annotations

import math

import numpy as np


ROTATION_TOLERANCE = 1e-6


def validate_rotation_matrix(
    rotation: np.ndarray,
    name: str = 'rotation_matrix',
    tolerance: float = ROTATION_TOLERANCE,
) -> np.ndarray:
    """校验矩阵为正交矩阵且行列式为 +1."""
    matrix = np.asarray(rotation, dtype=float)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError(f'{name} 必须是有限的 3×3 矩阵')
    error = float(np.max(np.abs(matrix.T @ matrix - np.eye(3))))
    if error > tolerance:
        raise ValueError(f'{name} 不是正交矩阵，最大误差 {error:.3e}')
    determinant = float(np.linalg.det(matrix))
    if abs(determinant - 1.0) > tolerance:
        raise ValueError(
            f'{name} 行列式必须为 +1，当前为 {determinant:.8f}'
        )
    return matrix


def validate_transform(
    transform: np.ndarray,
    name: str = 'transform',
) -> np.ndarray:
    """校验 4×4 齐次变换矩阵的旋转、平移和最后一行."""
    matrix = np.asarray(transform, dtype=float)
    if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
        raise ValueError(f'{name} 必须是有限的 4×4 矩阵')
    if not np.allclose(
        matrix[3],
        np.array([0.0, 0.0, 0.0, 1.0]),
        atol=1e-9,
        rtol=0.0,
    ):
        raise ValueError(f'{name} 最后一行必须为 [0, 0, 0, 1]')
    validate_rotation_matrix(matrix[:3, :3], f'{name} 的旋转部分')
    return matrix


def make_transform(
    rotation: np.ndarray,
    translation_m: np.ndarray,
) -> np.ndarray:
    """由旋转矩阵和平移向量构造 4×4 齐次变换."""
    rotation_matrix = validate_rotation_matrix(rotation)
    translation = np.asarray(translation_m, dtype=float).reshape(-1)
    if translation.shape != (3,) or not np.all(np.isfinite(translation)):
        raise ValueError('translation_m 必须是 3 个有限数值')
    transform = np.eye(4)
    transform[:3, :3] = rotation_matrix
    transform[:3, 3] = translation
    return transform


def invert_transform(transform: np.ndarray) -> np.ndarray:
    """求刚体齐次变换的逆."""
    matrix = validate_transform(transform)
    rotation = matrix[:3, :3]
    translation = matrix[:3, 3]
    inverse = np.eye(4)
    inverse[:3, :3] = rotation.T
    inverse[:3, 3] = -(rotation.T @ translation)
    return inverse


def project_to_rotation(matrix: np.ndarray) -> np.ndarray:
    """用 SVD 把近旋转矩阵投影到 SO(3)."""
    array = np.asarray(matrix, dtype=float)
    if array.shape != (3, 3) or not np.all(np.isfinite(array)):
        raise ValueError('待投影矩阵必须是有限的 3×3 矩阵')
    left, singular_values, right_transpose = np.linalg.svd(array)
    if singular_values[1] <= 0.0:
        raise ValueError('待投影矩阵退化，无法确定旋转')
    correction = np.eye(3)
    correction[2, 2] = np.sign(
        np.linalg.det(left @ right_transpose)
    )
    projected = left @ correction @ right_transpose
    return validate_rotation_matrix(projected, 'projected_rotation')


def euler_rpy_deg_to_matrix(
    rx_deg: float,
    ry_deg: float,
    rz_deg: float,
) -> np.ndarray:
    """按 Rz·Ry·Rx 约定把角度转换为旋转矩阵."""
    roll, pitch, yaw = np.radians(
        np.array([rx_deg, ry_deg, rz_deg], dtype=float)
    )
    cos_r, sin_r = math.cos(roll), math.sin(roll)
    cos_p, sin_p = math.cos(pitch), math.sin(pitch)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    rotation_x = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, cos_r, -sin_r],
            [0.0, sin_r, cos_r],
        ]
    )
    rotation_y = np.array(
        [
            [cos_p, 0.0, sin_p],
            [0.0, 1.0, 0.0],
            [-sin_p, 0.0, cos_p],
        ]
    )
    rotation_z = np.array(
        [
            [cos_y, -sin_y, 0.0],
            [sin_y, cos_y, 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    return rotation_z @ rotation_y @ rotation_x


def rotation_angle_deg(
    rotation_a: np.ndarray,
    rotation_b: np.ndarray,
) -> float:
    """计算两个姿态之间的最小旋转角，单位为度."""
    matrix_a = validate_rotation_matrix(rotation_a, 'rotation_a')
    matrix_b = validate_rotation_matrix(rotation_b, 'rotation_b')
    relative = matrix_a.T @ matrix_b
    cosine = (float(np.trace(relative)) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def rotation_axis_angle(
    rotation: np.ndarray,
) -> tuple[np.ndarray | None, float]:
    """返回旋转轴和以弧度表示的旋转角."""
    matrix = validate_rotation_matrix(rotation)
    cosine = (float(np.trace(matrix)) - 1.0) / 2.0
    angle = float(np.arccos(np.clip(cosine, -1.0, 1.0)))
    sine = math.sin(angle)
    if abs(sine) < 1e-9:
        return None, angle
    axis = np.array(
        [
            matrix[2, 1] - matrix[1, 2],
            matrix[0, 2] - matrix[2, 0],
            matrix[1, 0] - matrix[0, 1],
        ],
        dtype=float,
    ) / (2.0 * sine)
    norm = float(np.linalg.norm(axis))
    if norm <= 0.0 or not math.isfinite(norm):
        return None, angle
    return axis / norm, angle


def transform_difference(
    transform_a: np.ndarray,
    transform_b: np.ndarray,
) -> tuple[float, float]:
    """返回两个齐次变换的平移差（米）和旋转差（度）."""
    matrix_a = validate_transform(transform_a, 'transform_a')
    matrix_b = validate_transform(transform_b, 'transform_b')
    translation_delta_m = float(
        np.linalg.norm(matrix_a[:3, 3] - matrix_b[:3, 3])
    )
    rotation_delta_deg = rotation_angle_deg(
        matrix_a[:3, :3],
        matrix_b[:3, :3],
    )
    return translation_delta_m, rotation_delta_deg
