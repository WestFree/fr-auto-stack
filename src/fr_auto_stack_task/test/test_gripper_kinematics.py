"""验证夹爪末端模型和笛卡尔关节路径规划。"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from fr_auto_stack_task.fr5_kinematics import (
    FR5Model,
    TOP_DOWN,
    plan_cartesian_joint_path,
)


URDF_PATH = Path(__file__).resolve().parents[1] / 'urdf/fairino5_v6.urdf'
INITIAL_SEED = np.array(
    [0.0, -1.8, 1.8, -1.8, -1.5, 0.0],
    dtype=float,
)


def _solve_flange(
    model: FR5Model,
    position_m: np.ndarray,
) -> np.ndarray:
    """求解一个竖直向下的法兰目标。"""
    return model.solve(
        position_m,
        INITIAL_SEED,
        target_orientation=TOP_DOWN,
    )


def test_gripper_tip_offset_replaces_suction_cup_length() -> None:
    """夹爪模型应使用 0.175 m 显式偏置，而不是 URDF 吸盘长度。"""
    model = FR5Model(
        URDF_PATH,
        terminal_link='flange',
        tip_offset=np.array([0.0, 0.0, 0.175]),
    )
    angles = model.solve(
        np.array([0.40, -0.20, 0.25]),
        INITIAL_SEED,
        target_orientation=TOP_DOWN,
    )
    points, orientation = model.forward(angles)
    flange_position, flange_orientation = model.forward_terminal(angles)
    assert points[-1] == pytest.approx(
        [0.40, -0.20, 0.25],
        abs=1e-5,
    )
    assert flange_position[2] == pytest.approx(0.425, abs=1e-5)
    assert (TOP_DOWN.inv() * orientation).magnitude() < 1e-5
    assert (TOP_DOWN.inv() * flange_orientation).magnitude() < 1e-5
    assert model.tip_offset[2] == pytest.approx(0.175)


def test_plan_cartesian_joint_path_reaches_target() -> None:
    """笛卡尔规划应保持连续关节采样并精确到达目标法兰位姿。"""
    model = FR5Model(
        URDF_PATH,
        terminal_link='flange',
        tip_offset=np.zeros(3),
    )
    start_angles = _solve_flange(
        model,
        np.array([0.40, -0.20, 0.425]),
    )
    start_position, start_orientation = model.forward_terminal(
        start_angles,
    )
    target_position = np.array([0.40, 0.20, 0.425])
    target_orientation = TOP_DOWN
    samples = plan_cartesian_joint_path(
        model,
        start_position,
        start_orientation,
        target_position,
        target_orientation,
        start_angles,
    )
    final_position, final_orientation = model.forward_terminal(
        samples[-1],
    )
    assert len(samples) == 27
    assert final_position == pytest.approx(target_position, abs=1e-5)
    assert (
        target_orientation.inv() * final_orientation
    ).magnitude() < 1e-5
    joint_deltas = [
        np.max(np.abs(samples[index] - samples[index - 1]))
        for index in range(1, len(samples))
    ]
    assert max(joint_deltas) <= 0.20


def test_plan_cartesian_joint_path_rejects_invalid_step() -> None:
    """非正的最大采样间距应被拒绝。"""
    model = FR5Model(
        URDF_PATH,
        terminal_link='flange',
        tip_offset=np.zeros(3),
    )
    angles = _solve_flange(model, np.array([0.40, -0.20, 0.425]))
    position, orientation = model.forward_terminal(angles)
    with pytest.raises(ValueError):
        plan_cartesian_joint_path(
            model,
            position,
            orientation,
            position,
            orientation,
            angles,
            max_step_m=0.0,
        )


def test_solve_falls_back_when_primary_seed_is_far_configuration() -> None:
    """高位关节种子无法直接收敛时，多起点 IK 仍应找到可达解。"""
    model = FR5Model(
        Path(__file__).resolve().parents[1] / 'urdf/fairino5_v6_gripper.urdf',
        terminal_link='flange',
        tip_offset=np.zeros(3),
    )
    target_position = np.array([0.40, -0.20, 0.575])
    target_orientation = Rotation.from_matrix(
        TOP_DOWN.as_matrix(),
    )
    seed = np.deg2rad(
        [120.0, -110.0, 100.0, -110.0, -90.0, -50.0],
    )
    angles = model.solve(
        target_position,
        seed,
        target_orientation=target_orientation,
    )
    position, orientation = model.forward_terminal(angles)
    assert position == pytest.approx(target_position, abs=1e-5)
    assert (target_orientation.inv() * orientation).magnitude() < 1e-5
