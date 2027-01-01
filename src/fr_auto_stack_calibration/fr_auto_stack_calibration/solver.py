"""手眼标定求解、质量检查和样本覆盖诊断."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import cv2
import numpy as np

from fr_auto_stack_calibration.session_io import SessionSample
from fr_auto_stack_calibration.transforms import (
    invert_transform,
    make_transform,
    project_to_rotation,
    rotation_angle_deg,
    rotation_axis_angle,
    transform_difference,
)


class CalibrationError(RuntimeError):
    """表示无法完成手眼标定求解."""


@dataclass(frozen=True)
class QualityThresholds:
    """保存步骤 016 约定的标定通过门槛."""

    min_samples: int = 20
    max_pnp_error_px: float = 1.0
    max_translation_rms_m: float = 0.005
    max_translation_error_m: float = 0.010
    max_rotation_rms_deg: float = 0.5
    max_rotation_error_deg: float = 1.0
    max_method_translation_spread_m: float = 0.010
    max_method_rotation_spread_deg: float = 1.0
    max_loo_translation_drift_m: float = 0.005
    max_loo_rotation_drift_deg: float = 1.0


@dataclass(frozen=True)
class MethodSolution:
    """保存一种 calibrateHandEye 方法的解和逐样本残差."""

    name: str
    T_flange_board: np.ndarray
    T_base_camera: np.ndarray
    translation_errors_m: tuple[float, ...]
    rotation_errors_deg: tuple[float, ...]
    translation_rms_m: float
    translation_max_m: float
    rotation_rms_deg: float
    rotation_max_deg: float


@dataclass(frozen=True)
class StabilityReport:
    """保存留一重算相对完整解的最大漂移."""

    max_translation_drift_m: float
    max_rotation_drift_deg: float
    solved_subsets: int
    failed_subsets: int


@dataclass(frozen=True)
class CoverageReport:
    """保存机器人位姿运动覆盖的诊断结果."""

    translation_span_m: tuple[float, float, float]
    max_translation_distance_m: float
    max_rotation_deg: float
    axis_eigen_ratios: tuple[float, float, float]


@dataclass(frozen=True)
class CalibrationReport:
    """汇总求解结果、覆盖、各项检查和失败说明."""

    sample_count: int
    max_pnp_error_px: float
    selected: MethodSolution
    methods: tuple[MethodSolution, ...]
    method_translation_spread_m: float
    method_rotation_spread_deg: float
    stability: StabilityReport
    coverage: CoverageReport
    checks: dict[str, bool]
    messages: tuple[str, ...]
    passed: bool


_METHOD_NAMES: tuple[tuple[str, str], ...] = (
    ('TSAI', 'CALIB_HAND_EYE_TSAI'),
    ('PARK', 'CALIB_HAND_EYE_PARK'),
    ('HORAUD', 'CALIB_HAND_EYE_HORAUD'),
    ('DANIILIDIS', 'CALIB_HAND_EYE_DANIILIDIS'),
    ('ANDREFF', 'CALIB_HAND_EYE_ANDREFF'),
)


def _method_id(constant_name: str) -> int:
    """获取当前 OpenCV 提供的算法常量."""
    value = getattr(cv2, constant_name, None)
    if value is None:
        raise CalibrationError(
            f'当前 OpenCV 不支持 {constant_name}'
        )
    return int(value)


def _rebuild_base_camera(
    samples: Iterable[SessionSample],
    T_flange_board: np.ndarray,
) -> np.ndarray:
    """由 A_i·X·B_i 逐样本重建并平均 T_base_camera."""
    rotation_accumulator = np.zeros((3, 3), dtype=float)
    translation_accumulator = np.zeros(3, dtype=float)
    count = 0
    for sample in samples:
        T_base_flange = sample.T_base_flange
        T_board_cam = invert_transform(sample.T_cam_board)
        rotation_accumulator += (
            T_base_flange[:3, :3]
            @ T_flange_board[:3, :3]
            @ T_board_cam[:3, :3]
        )
        translation_accumulator += (
            T_base_flange[:3, 3]
            + T_base_flange[:3, :3]
            @ (
                T_flange_board[:3, 3]
                + T_flange_board[:3, :3] @ T_board_cam[:3, 3]
            )
        )
        count += 1
    if count == 0:
        raise CalibrationError('没有可用于重建的样本')
    rotation = project_to_rotation(rotation_accumulator)
    translation = translation_accumulator / float(count)
    return make_transform(rotation, translation)


def _sample_residuals(
    samples: Iterable[SessionSample],
    T_base_camera: np.ndarray,
    T_flange_board: np.ndarray,
) -> tuple[list[float], list[float]]:
    """比较机械臂侧与相机侧的标定板在基座下的位姿."""
    translation_errors: list[float] = []
    rotation_errors: list[float] = []
    for sample in samples:
        board_from_arm = sample.T_base_flange @ T_flange_board
        board_from_camera = T_base_camera @ sample.T_cam_board
        translation_error, rotation_error = transform_difference(
            board_from_arm,
            board_from_camera,
        )
        translation_errors.append(translation_error)
        rotation_errors.append(rotation_error)
    return translation_errors, rotation_errors


def solve_with_method(
    samples: tuple[SessionSample, ...],
    name: str,
    constant_name: str,
) -> MethodSolution:
    """用指定 OpenCV 方法求解完整的手眼结果."""
    if len(samples) < 3:
        raise CalibrationError('至少需要 3 个样本才能求解')
    rotation_gripper_to_base = [
        sample.T_base_flange[:3, :3].reshape(3, 3)
        for sample in samples
    ]
    translation_gripper_to_base = [
        sample.T_base_flange[:3, 3].reshape(3, 1)
        for sample in samples
    ]
    rotation_board_to_camera = [
        invert_transform(sample.T_cam_board)[:3, :3].reshape(3, 3)
        for sample in samples
    ]
    translation_board_to_camera = [
        invert_transform(sample.T_cam_board)[:3, 3].reshape(3, 1)
        for sample in samples
    ]
    try:
        rotation_x, translation_x = cv2.calibrateHandEye(
            rotation_gripper_to_base,
            translation_gripper_to_base,
            rotation_board_to_camera,
            translation_board_to_camera,
            method=_method_id(constant_name),
        )
    except cv2.error as exc:
        raise CalibrationError(
            f'{name} 求解失败: {exc}'
        ) from exc
    rotation_x = project_to_rotation(
        np.asarray(rotation_x, dtype=float).reshape(3, 3)
    )
    translation_x = np.asarray(
        translation_x,
        dtype=float,
    ).reshape(3)
    T_flange_board = make_transform(rotation_x, translation_x)
    T_base_camera = _rebuild_base_camera(samples, T_flange_board)
    translation_errors, rotation_errors = _sample_residuals(
        samples,
        T_base_camera,
        T_flange_board,
    )
    translation_array = np.asarray(translation_errors, dtype=float)
    rotation_array = np.asarray(rotation_errors, dtype=float)
    return MethodSolution(
        name=name,
        T_flange_board=T_flange_board,
        T_base_camera=T_base_camera,
        translation_errors_m=tuple(translation_errors),
        rotation_errors_deg=tuple(rotation_errors),
        translation_rms_m=float(
            np.sqrt(np.mean(translation_array ** 2))
        ),
        translation_max_m=float(np.max(translation_array)),
        rotation_rms_deg=float(np.sqrt(np.mean(rotation_array ** 2))),
        rotation_max_deg=float(np.max(rotation_array)),
    )


def _method_spread(
    solutions: Iterable[MethodSolution],
) -> tuple[float, float]:
    """返回不同算法结果之间的最大平移差和旋转差."""
    items = list(solutions)
    max_translation = 0.0
    max_rotation = 0.0
    for index, first in enumerate(items):
        for second in items[index + 1:]:
            translation_delta, rotation_delta = transform_difference(
                first.T_base_camera,
                second.T_base_camera,
            )
            max_translation = max(max_translation, translation_delta)
            max_rotation = max(max_rotation, rotation_delta)
    return max_translation, max_rotation


def _leave_one_out(
    samples: tuple[SessionSample, ...],
    full_solution: MethodSolution,
    constant_name: str,
) -> StabilityReport:
    """按选定算法逐次去掉一个样本并比较结果漂移."""
    if len(samples) <= 3:
        return StabilityReport(
            max_translation_drift_m=math.inf,
            max_rotation_drift_deg=math.inf,
            solved_subsets=0,
            failed_subsets=len(samples),
        )
    max_translation = 0.0
    max_rotation = 0.0
    solved = 0
    failed = 0
    for excluded_index in range(len(samples)):
        subset = tuple(
            sample
            for index, sample in enumerate(samples)
            if index != excluded_index
        )
        try:
            subset_solution = solve_with_method(
                subset,
                full_solution.name,
                constant_name,
            )
        except CalibrationError:
            failed += 1
            continue
        translation_delta, rotation_delta = transform_difference(
            full_solution.T_base_camera,
            subset_solution.T_base_camera,
        )
        max_translation = max(max_translation, translation_delta)
        max_rotation = max(max_rotation, rotation_delta)
        solved += 1
    return StabilityReport(
        max_translation_drift_m=max_translation,
        max_rotation_drift_deg=max_rotation,
        solved_subsets=solved,
        failed_subsets=failed,
    )


def _coverage(samples: tuple[SessionSample, ...]) -> CoverageReport:
    """统计机器人位姿平移跨度和旋转轴多样性."""
    positions = np.asarray(
        [sample.T_base_flange[:3, 3] for sample in samples],
        dtype=float,
    )
    rotations = [
        sample.T_base_flange[:3, :3] for sample in samples
    ]
    spans = positions.max(axis=0) - positions.min(axis=0)
    max_distance = 0.0
    max_rotation = 0.0
    axes: list[np.ndarray] = []
    for first_index in range(len(samples)):
        for second_index in range(first_index + 1, len(samples)):
            max_distance = max(
                max_distance,
                float(
                    np.linalg.norm(
                        positions[first_index] - positions[second_index]
                    )
                ),
            )
            angle_deg = rotation_angle_deg(
                rotations[first_index],
                rotations[second_index],
            )
            max_rotation = max(max_rotation, angle_deg)
            relative_rotation = (
                rotations[second_index] @ rotations[first_index].T
            )
            axis, _ = rotation_axis_angle(relative_rotation)
            if axis is not None and angle_deg >= 2.0:
                axes.append(axis)
    if axes:
        scatter = np.zeros((3, 3), dtype=float)
        for axis in axes:
            scatter += np.outer(axis, axis)
        eigenvalues = np.linalg.eigvalsh(scatter)
        eigenvalues = np.sort(eigenvalues)[::-1] / float(len(axes))
        axis_ratios = tuple(float(value) for value in eigenvalues)
    else:
        axis_ratios = (0.0, 0.0, 0.0)
    return CoverageReport(
        translation_span_m=tuple(float(value) for value in spans),
        max_translation_distance_m=max_distance,
        max_rotation_deg=max_rotation,
        axis_eigen_ratios=axis_ratios,
    )


def solve_hand_eye(
    samples: Iterable[SessionSample],
    thresholds: QualityThresholds | None = None,
) -> CalibrationReport:
    """运行五种算法、留一检查并按步骤 016 门槛判定."""
    records = tuple(samples)
    limits = thresholds or QualityThresholds()
    if len(records) < 3:
        raise CalibrationError('至少需要 3 个有效样本')

    solution_pairs: list[tuple[MethodSolution, str]] = []
    for name, constant_name in _METHOD_NAMES:
        solution_pairs.append(
            (
                solve_with_method(records, name, constant_name),
                constant_name,
            )
        )
    solutions = tuple(item[0] for item in solution_pairs)
    selected_index = min(
        range(len(solutions)),
        key=lambda index: (
            solutions[index].translation_rms_m,
            solutions[index].rotation_rms_deg,
            index,
        ),
    )
    selected = solutions[selected_index]
    selected_constant = solution_pairs[selected_index][1]
    spread_translation, spread_rotation = _method_spread(solutions)
    stability = _leave_one_out(
        records,
        selected,
        selected_constant,
    )
    coverage = _coverage(records)
    max_pnp_error = max(
        sample.pnp_reprojection_error_px for sample in records
    )

    checks = {
        'sample_count': len(records) >= limits.min_samples,
        'pnp_reprojection': max_pnp_error <= limits.max_pnp_error_px,
        'translation_rms': (
            selected.translation_rms_m <= limits.max_translation_rms_m
        ),
        'translation_max': (
            selected.translation_max_m <= limits.max_translation_error_m
        ),
        'rotation_rms': (
            selected.rotation_rms_deg <= limits.max_rotation_rms_deg
        ),
        'rotation_max': (
            selected.rotation_max_deg <= limits.max_rotation_error_deg
        ),
        'method_translation_spread': (
            spread_translation <= limits.max_method_translation_spread_m
        ),
        'method_rotation_spread': (
            spread_rotation <= limits.max_method_rotation_spread_deg
        ),
        'loo_solved': stability.failed_subsets == 0,
        'loo_translation_drift': (
            stability.max_translation_drift_m
            <= limits.max_loo_translation_drift_m
        ),
        'loo_rotation_drift': (
            stability.max_rotation_drift_deg
            <= limits.max_loo_rotation_drift_deg
        ),
    }
    messages: list[str] = []
    if not checks['sample_count']:
        messages.append(
            f'有效样本数 {len(records)} 少于 {limits.min_samples}'
        )
    if not checks['pnp_reprojection']:
        messages.append(
            f'最大 PnP 重投影误差 {max_pnp_error:.3f}px 超过 '
            f'{limits.max_pnp_error_px:.3f}px'
        )
    if not checks['translation_rms']:
        messages.append(
            f'平移残差 RMS {selected.translation_rms_m * 1000:.2f}mm '
            f'超过 {limits.max_translation_rms_m * 1000:.2f}mm'
        )
    if not checks['translation_max']:
        messages.append(
            f'平移残差最大值 {selected.translation_max_m * 1000:.2f}mm '
            f'超过 {limits.max_translation_error_m * 1000:.2f}mm'
        )
    if not checks['rotation_rms']:
        messages.append(
            f'旋转残差 RMS {selected.rotation_rms_deg:.3f}° 超过 '
            f'{limits.max_rotation_rms_deg:.3f}°'
        )
    if not checks['rotation_max']:
        messages.append(
            f'旋转残差最大值 {selected.rotation_max_deg:.3f}° 超过 '
            f'{limits.max_rotation_error_deg:.3f}°'
        )
    if not checks['method_translation_spread']:
        messages.append(
            f'算法间平移差 {spread_translation * 1000:.2f}mm 超过 '
            f'{limits.max_method_translation_spread_m * 1000:.2f}mm'
        )
    if not checks['method_rotation_spread']:
        messages.append(
            f'算法间旋转差 {spread_rotation:.3f}° 超过 '
            f'{limits.max_method_rotation_spread_deg:.3f}°'
        )
    if not checks['loo_solved']:
        messages.append(
            f'留一重算有 {stability.failed_subsets} 组失败'
        )
    if not checks['loo_translation_drift']:
        messages.append(
            f'留一平移漂移 '
            f'{stability.max_translation_drift_m * 1000:.2f}mm '
            f'超过 {limits.max_loo_translation_drift_m * 1000:.2f}mm'
        )
    if not checks['loo_rotation_drift']:
        messages.append(
            f'留一旋转漂移 '
            f'{stability.max_rotation_drift_deg:.3f}° 超过 '
            f'{limits.max_loo_rotation_drift_deg:.3f}°'
        )
    return CalibrationReport(
        sample_count=len(records),
        max_pnp_error_px=max_pnp_error,
        selected=selected,
        methods=solutions,
        method_translation_spread_m=spread_translation,
        method_rotation_spread_deg=spread_rotation,
        stability=stability,
        coverage=coverage,
        checks=checks,
        messages=tuple(messages),
        passed=all(checks.values()),
    )
