"""刚体变换和旋转辅助函数单元测试."""

import math

import numpy as np
import pytest

from fr_auto_stack_calibration.transforms import (
    euler_rpy_deg_to_matrix,
    invert_transform,
    make_transform,
    project_to_rotation,
    rotation_angle_deg,
    rotation_axis_angle,
    transform_difference,
    validate_rotation_matrix,
    validate_transform,
)


def test_euler_rpy_uses_rz_ry_rx_order():
    """纯 yaw 90 度应把 x 轴旋转到 y 轴."""
    rotation = euler_rpy_deg_to_matrix(0.0, 0.0, 90.0)

    vector = rotation @ np.array([1.0, 0.0, 0.0])
    assert vector == pytest.approx([0.0, 1.0, 0.0], abs=1e-9)
    validate_rotation_matrix(rotation)


def test_invert_transform_restores_identity():
    """变换与逆变换相乘应得到单位矩阵."""
    transform = make_transform(
        euler_rpy_deg_to_matrix(10.0, -20.0, 35.0),
        np.array([0.4, -0.2, 1.1]),
    )

    product = transform @ invert_transform(transform)

    assert product == pytest.approx(np.eye(4), abs=1e-9)


def test_project_to_rotation_handles_small_numerical_noise():
    """近旋转矩阵投影后仍应为正交矩阵."""
    noisy = euler_rpy_deg_to_matrix(5.0, 10.0, 15.0)
    noisy[0, 1] += 1e-4

    projected = project_to_rotation(noisy)

    assert projected.T @ projected == pytest.approx(
        np.eye(3),
        abs=1e-9,
    )
    assert np.linalg.det(projected) == pytest.approx(1.0, abs=1e-9)


def test_validate_rejects_reflection_and_non_orthogonal_matrix():
    """镜像矩阵和缩放矩阵都必须被拒绝."""
    with pytest.raises(ValueError):
        validate_rotation_matrix(np.diag([1.0, 1.0, -1.0]))
    with pytest.raises(ValueError):
        validate_rotation_matrix(np.diag([1.0, 1.0, 2.0]))


def test_transform_validation_rejects_bad_last_row():
    """齐次变换最后一行必须为 [0, 0, 0, 1]."""
    transform = np.eye(4)
    transform[3, 0] = 0.1

    with pytest.raises(ValueError):
        validate_transform(transform)


def test_rotation_angle_axis_and_transform_difference():
    """应能恢复绕 z 轴的 20 度旋转和已知平移差."""
    first = make_transform(np.eye(3), np.array([0.0, 0.0, 0.0]))
    second = make_transform(
        euler_rpy_deg_to_matrix(0.0, 0.0, 20.0),
        np.array([0.003, 0.004, 0.0]),
    )

    angle = rotation_angle_deg(first[:3, :3], second[:3, :3])
    axis, angle_rad = rotation_axis_angle(second[:3, :3])
    translation_delta, rotation_delta = transform_difference(
        first,
        second,
    )

    assert angle == pytest.approx(20.0, abs=1e-6)
    assert angle_rad == pytest.approx(math.radians(20.0), abs=1e-9)
    assert axis == pytest.approx([0.0, 0.0, 1.0], abs=1e-9)
    assert translation_delta == pytest.approx(0.005, abs=1e-9)
    assert rotation_delta == pytest.approx(20.0, abs=1e-6)
