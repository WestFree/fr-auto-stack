"""arm_control --pose 输出解析和控制器法兰位姿转换."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import numpy as np

from fr_auto_stack_calibration.transforms import (
    euler_rpy_deg_to_matrix,
    make_transform,
    rotation_angle_deg,
    validate_rotation_matrix,
)


class RobotPoseError(ValueError):
    """表示控制器位姿文本缺失或格式非法."""


@dataclass(frozen=True)
class RobotPose:
    """保存毫米/角度原始值和转换后的刚体变换."""

    raw_xyz_mm_rpy_deg: tuple[float, float, float, float, float, float]
    position_m: np.ndarray
    rotation_matrix: np.ndarray

    def as_transform(self) -> np.ndarray:
        """返回 T_base_flange."""
        return make_transform(self.rotation_matrix, self.position_m)


def parse_pose_line(line: str) -> RobotPose:
    """解析单行 'POSE x y z rx ry rz'."""
    parts = line.strip().split()
    if len(parts) != 7 or parts[0] != 'POSE':
        raise RobotPoseError(f'不是合法 POSE 行: {line!r}')
    values: list[float] = []
    for token in parts[1:]:
        try:
            value = float(token)
        except ValueError as exc:
            raise RobotPoseError(f'POSE 含非数值字段: {token!r}') from exc
        if not math.isfinite(value):
            raise RobotPoseError('POSE 含 NaN 或 Inf')
        values.append(value)
    x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg = values
    position_m = np.array(
        [x_mm, y_mm, z_mm],
        dtype=float,
    ) / 1000.0
    rotation = euler_rpy_deg_to_matrix(rx_deg, ry_deg, rz_deg)
    validate_rotation_matrix(rotation)
    return RobotPose(
        raw_xyz_mm_rpy_deg=tuple(values),
        position_m=position_m,
        rotation_matrix=rotation,
    )


def parse_arm_pose_output(lines: Iterable[str]) -> RobotPose:
    """从 arm_control 输出中取最后一条有效 POSE 行."""
    parsed: RobotPose | None = None
    for line in lines:
        stripped = line.strip()
        if stripped.startswith('POSE '):
            parsed = parse_pose_line(stripped)
    if parsed is None:
        raise RobotPoseError('输出中没有 POSE 行')
    return parsed


def pose_difference(
    pose_a: RobotPose,
    pose_b: RobotPose,
) -> tuple[float, float]:
    """返回两个机器人位姿的位置差（米）和姿态差（度）."""
    position_delta_m = float(
        np.linalg.norm(pose_a.position_m - pose_b.position_m)
    )
    rotation_delta_deg = rotation_angle_deg(
        pose_a.rotation_matrix,
        pose_b.rotation_matrix,
    )
    return position_delta_m, rotation_delta_deg
