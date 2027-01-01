"""arm_control POSE 文本解析测试."""

import numpy as np
import pytest

from fr_auto_stack_calibration.robot_pose import (
    RobotPoseError,
    parse_arm_pose_output,
    parse_pose_line,
    pose_difference,
)


def test_parse_pose_line_converts_units_and_rpy():
    """毫米转米，角度转弧度，并按 Rz·Ry·Rx 构造矩阵."""
    pose = parse_pose_line('POSE 100 -200 300 0 0 90')

    assert pose.raw_xyz_mm_rpy_deg == pytest.approx(
        (100.0, -200.0, 300.0, 0.0, 0.0, 90.0)
    )
    assert pose.position_m == pytest.approx([0.1, -0.2, 0.3])
    rotated_x = pose.rotation_matrix @ np.array([1.0, 0.0, 0.0])
    assert rotated_x == pytest.approx([0.0, 1.0, 0.0], abs=1e-9)


def test_parse_arm_pose_output_uses_latest_pose_line():
    """从多行日志中应取最后一条 POSE 行."""
    lines = [
        '[fairino] 连接成功',
        'POSE 0 0 0 0 0 0',
        'END',
        'POSE 100 200 300 10 20 30',
        'END',
    ]

    pose = parse_arm_pose_output(lines)

    assert pose.position_m == pytest.approx([0.1, 0.2, 0.3])


@pytest.mark.parametrize(
    'line',
    [
        '',
        'POSE 1 2 3',
        'POSE 1 2 3 4 5 nan',
        'READY',
        'POSE a b c d e f',
    ],
)
def test_invalid_pose_lines_are_rejected(line):
    """缺字段、NaN 或非 POSE 行都应报错."""
    with pytest.raises(RobotPoseError):
        parse_pose_line(line)


def test_pose_difference_detects_translation_and_rotation():
    """应计算两个位姿的平移差和旋转角."""
    first = parse_pose_line('POSE 0 0 0 0 0 0')
    second = parse_pose_line('POSE 3 4 0 0 0 20')

    translation_delta, rotation_delta = pose_difference(first, second)

    assert translation_delta == pytest.approx(0.005)
    assert rotation_delta == pytest.approx(20.0, abs=1e-6)
