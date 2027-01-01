# 排样核心单元测试：不导入 ROS、相机或机械臂模块。

import ast
import math
from pathlib import Path

import pytest

from fr_auto_stack_packing import planner
from fr_auto_stack_packing.planner import (
    INVALID_GOAL,
    MAX_ITEM_COUNT,
    OK,
    PACKING_FAILED,
    PackingRequest,
    Pose3D,
    Size3D,
    plan_packing,
)


def _identity_pose(x=0.0, y=0.0, z=0.0):
    return Pose3D(x=x, y=y, z=z)


def test_interface_example_matches_contract():
    result = plan_packing(
        PackingRequest(
            tray_pose=_identity_pose(0.6, 0.0, 0.8),
            tray_size=Size3D(0.8, 0.6, 0.02),
            item_size=Size3D(0.355, 0.3, 0.26),
            item_count=2,
            min_gap_m=0.02,
        )
    )

    assert result.success is True
    assert result.error_code == OK
    assert len(result.placements) == 2
    assert [item.index for item in result.placements] == [0, 1]
    assert all(item.rotated is False for item in result.placements)

    first, second = result.placements
    assert first.pose.x == pytest.approx(0.8125)
    assert first.pose.y == pytest.approx(0.3)
    assert first.pose.z == pytest.approx(1.06)
    assert second.pose.x == pytest.approx(1.1875)
    assert second.pose.y == pytest.approx(0.3)
    assert second.pose.z == pytest.approx(1.06)
    assert first.pose.qw == pytest.approx(1.0)
    assert second.pose.qw == pytest.approx(1.0)


def test_rotates_ninety_degrees_when_needed():
    result = plan_packing(
        PackingRequest(
            tray_pose=_identity_pose(),
            tray_size=Size3D(0.6, 0.5, 0.01),
            item_size=Size3D(0.3, 0.11, 0.15),
            item_count=5,
            min_gap_m=0.01,
        )
    )

    assert result.success is True
    assert result.error_code == OK
    assert len(result.placements) == 5
    assert all(item.rotated is True for item in result.placements)
    expected_x = [0.06, 0.18, 0.30, 0.42, 0.54]
    for item, x_value in zip(result.placements, expected_x):
        assert item.pose.x == pytest.approx(x_value)
        assert item.pose.y == pytest.approx(0.25)
        assert item.pose.z == pytest.approx(0.15)
        assert item.pose.qz == pytest.approx(math.sqrt(0.5))
        assert item.pose.qw == pytest.approx(math.sqrt(0.5))


def test_keeps_original_orientation_when_it_fits():
    result = plan_packing(
        PackingRequest(
            tray_pose=_identity_pose(),
            tray_size=Size3D(0.6, 0.4, 0.01),
            item_size=Size3D(0.2, 0.1, 0.05),
            item_count=3,
            min_gap_m=0.01,
        )
    )

    assert result.success is True
    assert all(item.rotated is False for item in result.placements)


def test_exact_fit_and_zero_gap():
    result = plan_packing(
        PackingRequest(
            tray_pose=_identity_pose(),
            tray_size=Size3D(0.4, 0.2, 0.0),
            item_size=Size3D(0.2, 0.1, 0.05),
            item_count=4,
            min_gap_m=0.0,
        )
    )

    assert result.success is True
    expected = [
        (0.1, 0.05),
        (0.3, 0.05),
        (0.1, 0.15),
        (0.3, 0.15),
    ]
    actual = [(item.pose.x, item.pose.y) for item in result.placements]
    for point, expected_point in zip(actual, expected):
        assert point == pytest.approx(expected_point)


def test_partial_grid_is_centered_as_used_block():
    result = plan_packing(
        PackingRequest(
            tray_pose=_identity_pose(),
            tray_size=Size3D(0.8, 0.6, 0.02),
            item_size=Size3D(0.2, 0.2, 0.1),
            item_count=3,
            min_gap_m=0.02,
        )
    )

    assert result.success is True
    expected_x = [0.18, 0.4, 0.62]
    for item, x_value in zip(result.placements, expected_x):
        assert item.pose.x == pytest.approx(x_value)
        assert item.pose.y == pytest.approx(0.3)


def test_applies_tray_pose_and_rotation():
    quarter_turn = math.sqrt(0.5)
    result = plan_packing(
        PackingRequest(
            tray_pose=Pose3D(
                x=0.6,
                y=-0.2,
                z=0.8,
                qz=quarter_turn,
                qw=quarter_turn,
            ),
            tray_size=Size3D(0.8, 0.6, 0.02),
            item_size=Size3D(0.355, 0.3, 0.26),
            item_count=2,
            min_gap_m=0.02,
        )
    )

    assert result.success is True
    assert result.placements[0].pose.x == pytest.approx(0.3)
    assert result.placements[0].pose.y == pytest.approx(0.0125)
    assert result.placements[0].pose.z == pytest.approx(1.06)
    assert result.placements[1].pose.x == pytest.approx(0.3)
    assert result.placements[1].pose.y == pytest.approx(0.3875)
    assert result.placements[0].pose.qz == pytest.approx(quarter_turn)
    assert result.placements[0].pose.qw == pytest.approx(quarter_turn)


def test_returns_packing_failed_when_capacity_is_too_small():
    result = plan_packing(
        PackingRequest(
            tray_pose=_identity_pose(),
            tray_size=Size3D(0.4, 0.3, 0.01),
            item_size=Size3D(0.3, 0.2, 0.1),
            item_count=3,
            min_gap_m=0.01,
        )
    )

    assert result.success is False
    assert result.error_code == PACKING_FAILED
    assert result.placements == ()


def test_returns_packing_failed_when_item_is_larger_than_tray():
    result = plan_packing(
        PackingRequest(
            tray_pose=_identity_pose(),
            tray_size=Size3D(0.2, 0.1, 0.01),
            item_size=Size3D(0.3, 0.2, 0.1),
            item_count=1,
            min_gap_m=0.0,
        )
    )

    assert result.success is False
    assert result.error_code == PACKING_FAILED
    assert result.placements == ()


def _base_request(**overrides):
    values = {
        'tray_pose': _identity_pose(),
        'tray_size': Size3D(0.8, 0.6, 0.02),
        'item_size': Size3D(0.3, 0.2, 0.1),
        'item_count': 2,
        'min_gap_m': 0.02,
    }
    values.update(overrides)
    return PackingRequest(**values)


@pytest.mark.parametrize(
    'request_obj',
    [
        _base_request(tray_size=Size3D(0.3, 0.4, 0.02)),
        _base_request(tray_size=Size3D(0.8, 0.6, -0.01)),
        _base_request(item_size=Size3D(0.2, 0.3, 0.1)),
        _base_request(item_size=Size3D(0.3, 0.2, 0.0)),
        _base_request(item_count=0),
        _base_request(item_count=-1),
        _base_request(item_count=1.5),
        _base_request(item_count=True),
        _base_request(item_count=MAX_ITEM_COUNT + 1),
        _base_request(min_gap_m=-0.001),
        _base_request(tray_size=Size3D(float('nan'), 0.6, 0.02)),
        _base_request(item_size=Size3D(0.3, float('inf'), 0.1)),
        _base_request(tray_pose=Pose3D(qx=0.0, qy=0.0, qz=0.0, qw=0.0)),
        _base_request(
            tray_pose=Pose3D(qx=float('nan'), qy=0.0, qz=0.0, qw=1.0)
        ),
    ],
)
def test_invalid_inputs_return_invalid_goal_without_partial_placements(
    request_obj,
):
    result = plan_packing(request_obj)
    assert result.success is False
    assert result.error_code == INVALID_GOAL
    assert result.placements == ()


def test_non_unit_quaternion_is_normalized():
    result = plan_packing(
        PackingRequest(
            tray_pose=Pose3D(x=0.6, y=0.0, z=0.8, qw=2.0),
            tray_size=Size3D(0.8, 0.6, 0.02),
            item_size=Size3D(0.355, 0.3, 0.26),
            item_count=2,
            min_gap_m=0.02,
        )
    )

    assert result.success is True
    assert result.placements[0].pose.x == pytest.approx(0.8125)
    assert result.placements[0].pose.qw == pytest.approx(1.0)
    assert result.placements[0].pose.qz == pytest.approx(0.0)


def test_result_is_deterministic_and_within_bounds_with_spacing():
    request = PackingRequest(
        tray_pose=_identity_pose(),
        tray_size=Size3D(0.6, 0.5, 0.01),
        item_size=Size3D(0.2, 0.15, 0.1),
        item_count=5,
        min_gap_m=0.02,
    )
    first = plan_packing(request)
    second = plan_packing(request)
    assert first == second
    assert first.success is True
    assert [item.index for item in first.placements] == list(range(5))

    for item in first.placements:
        assert 0.1 - 1e-9 <= item.pose.x <= 0.5 + 1e-9
        assert 0.075 - 1e-9 <= item.pose.y <= 0.425 + 1e-9

    for left_index, left in enumerate(first.placements):
        for right in first.placements[left_index + 1:]:
            overlap_x = (
                min(left.pose.x + 0.1, right.pose.x + 0.1)
                - max(left.pose.x - 0.1, right.pose.x - 0.1)
            )
            overlap_y = (
                min(left.pose.y + 0.075, right.pose.y + 0.075)
                - max(left.pose.y - 0.075, right.pose.y - 0.075)
            )
            assert not (overlap_x > 1e-9 and overlap_y > 1e-9)


def test_core_does_not_import_ros_or_camera_modules():
    source = Path(planner.__file__).read_text(encoding='utf-8')
    tree = ast.parse(source)
    imported_roots = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imported_roots.add(alias.name.split('.')[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported_roots.add(node.module.split('.')[0])

    assert imported_roots.isdisjoint(
        {
            'rclpy',
            'geometry_msgs',
            'std_msgs',
            'sensor_msgs',
            'tf2_ros',
            'cv2',
            'fr_auto_stack_interfaces',
        }
    )
