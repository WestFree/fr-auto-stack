"""验证视觉检测快照到夹爪目标的规划与安全边界."""

from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from fr_auto_stack_task.gripper_interface import FakeGripperBackend
from fr_auto_stack_task.gripper_pick_place_demo import (
    placeholder_flange_tcp_transform,
)
from fr_auto_stack_task.gripper_task import (
    EXECUTION_PHASES,
    RecordingMotionBackend,
    RigidTransform,
    TaskParameters,
    run_pick_place,
    top_down_rotation,
)
from fr_auto_stack_task.vision_target_planner import (
    DetectionArraySnapshot,
    DetectionSnapshot,
    VisionTargetConfig,
    VisionTargetError,
    load_detection_snapshot_json,
    plan_pick_place_targets,
    snapshot_from_detected_object_array,
)


NOW_S = 1_800_000_000.0
VALID_PLACE = (0.40, 0.20, 0.25)


def _sleep_zero(_: float) -> None:
    """测试中跳过夹爪占位等待."""


def _object(**overrides: object) -> DetectionSnapshot:
    """构造合法单瓶检测对象并允许测试覆盖字段."""
    values = {
        'frame_id': 'base_link',
        'stamp_s': NOW_S - 0.1,
        'object_id': 'bottle-0',
        'class_name': 'bottle',
        'position_m': (0.40, -0.20, 0.28),
        'orientation_xyzw': (0.0, 0.0, 0.0, 1.0),
        'size_m': (0.23, 0.06, 0.06),
        'confidence': 0.99,
    }
    values.update(overrides)
    return DetectionSnapshot(**values)


def _snapshot(
    objects: (
        tuple[DetectionSnapshot, ...]
        | list[DetectionSnapshot]
        | None
    ) = None,
    **overrides: object,
) -> DetectionArraySnapshot:
    """构造合法检测数组快照."""
    values = {
        'frame_id': 'base_link',
        'stamp_s': NOW_S - 0.1,
        'objects': (_object(),) if objects is None else tuple(objects),
    }
    values.update(overrides)
    return DetectionArraySnapshot(**values)


def _assert_rejected(
    snapshot: DetectionArraySnapshot,
    expected_code: str,
    *,
    place_position_m: object = VALID_PLACE,
    config: VisionTargetConfig | None = None,
) -> VisionTargetError:
    """断言规划失败且返回指定错误码."""
    with pytest.raises(VisionTargetError) as info:
        plan_pick_place_targets(
            snapshot,
            now_s=NOW_S,
            place_position_m=place_position_m,
            config=config,
        )
    assert info.value.code == expected_code
    return info.value


def test_synthetic_bottle_axis_and_independent_place_pose() -> None:
    """按合成瓶轴观测生成抓放目标。"""
    grasp = (180.0, 0.0, 95.0)
    place = (180.0, 0.0, 0.0)
    snapshot = _snapshot((_object(
        position_m=(0.40, -0.20, 0.28), confidence=0.9,
        orientation_xyzw=tuple(Rotation.from_euler('z', -41.3, degrees=True).as_quat()),
    ),))
    plan = plan_pick_place_targets(
        snapshot, now_s=NOW_S, place_position_m=VALID_PLACE,
        config=VisionTargetConfig(
            min_confidence=0.70, workspace_radius_m=0.98, min_safe_z_m=-0.505,
            grasp_orientation_rpy_deg=grasp, place_orientation_rpy_deg=place,
            bottle_axis_grasp_height_m=0.011, closing_axis_tool_deg=46.6,
        ),
    )
    assert plan.grasp_tcp_base.translation == pytest.approx((0.40, -0.20, 0.291))
    flange = plan.grasp_tcp_base.compose(RigidTransform.from_translation(0, 0, -0.200))
    assert flange.translation == pytest.approx((0.40, -0.20, 0.491), abs=1e-6)
    assert plan.place_tcp_base.rotation == pytest.approx(
        Rotation.from_euler('xyz', place, degrees=True).as_matrix(),
    )


@pytest.mark.parametrize('delta_deg', [30.0, -55.0])
def test_grasp_yaw_tracks_observed_bottle_axis(delta_deg: float) -> None:
    """开启跟随后，抓取姿态绕基座 Z 轴同步旋转，放置姿态保持独立."""
    grasp = (180.0, 0.0, 95.0)
    place = (180.0, 0.0, 0.0)
    reference_yaw = -41.3
    snapshot = _snapshot((_object(
        position_m=(0.40, -0.20, 0.28), confidence=0.9,
        orientation_xyzw=tuple(Rotation.from_euler(
            'z', reference_yaw + delta_deg, degrees=True,
        ).as_quat()),
    ),))
    plan = plan_pick_place_targets(
        snapshot, now_s=NOW_S, place_position_m=VALID_PLACE,
        config=VisionTargetConfig(
            min_confidence=0.70, workspace_radius_m=0.98, min_safe_z_m=-0.505,
            grasp_orientation_rpy_deg=grasp, place_orientation_rpy_deg=place,
            grasp_yaw_tracks_bottle_axis=True,
            grasp_reference_axis_yaw_deg=reference_yaw,
            bottle_axis_grasp_height_m=0.011, closing_axis_tool_deg=46.6,
            max_grasp_axis_error_deg=5.0,
        ),
    )
    reference_rotation = Rotation.from_euler(
        'xyz', grasp, degrees=True,
    ).as_matrix()
    expected_rotation = (
        Rotation.from_euler('z', delta_deg, degrees=True).as_matrix()
        @ reference_rotation
    )
    assert plan.grasp_tcp_base.rotation == pytest.approx(expected_rotation, abs=1e-9)
    assert plan.grasp_tcp_base.translation == pytest.approx(
        (0.40, -0.20, 0.291),
    )
    assert plan.place_tcp_base.rotation == pytest.approx(
        Rotation.from_euler('xyz', place, degrees=True).as_matrix(),
    )
    assert plan.fixed_orientation is False


def test_tracking_uses_undirected_bottle_axis() -> None:
    """瓶轴反向 180° 表示同一直线，不应驱动法兰额外旋转半圈."""
    grasp = (180.0, 0.0, 95.0)
    reference_yaw = -41.3
    snapshot = _snapshot((_object(
        position_m=(0.40, -0.20, 0.28), confidence=0.9,
        orientation_xyzw=tuple(Rotation.from_euler(
            'z', reference_yaw + 180.0, degrees=True,
        ).as_quat()),
    ),))
    plan = plan_pick_place_targets(
        snapshot, now_s=NOW_S, place_position_m=VALID_PLACE,
        config=VisionTargetConfig(
            min_confidence=0.70, workspace_radius_m=0.98, min_safe_z_m=-0.505,
            grasp_orientation_rpy_deg=grasp,
            place_orientation_rpy_deg=(180.0, 0.0, 0.0),
            grasp_yaw_tracks_bottle_axis=True,
            grasp_reference_axis_yaw_deg=reference_yaw,
            bottle_axis_grasp_height_m=0.011, closing_axis_tool_deg=46.6,
        ),
    )
    assert plan.grasp_tcp_base.rotation == pytest.approx(
        Rotation.from_euler('xyz', grasp, degrees=True).as_matrix(),
        abs=1e-9,
    )


def test_fixed_orientation_rejects_off_axis_bottle() -> None:
    """未开启跟随模式时，瓶轴偏转超过容差仍必须拒绝."""
    config = VisionTargetConfig(
        min_confidence=0.70, workspace_radius_m=0.98, min_safe_z_m=-0.505,
        grasp_orientation_rpy_deg=(180.0, 0.0, 95.0),
        bottle_axis_grasp_height_m=0.011, closing_axis_tool_deg=46.6,
        max_grasp_axis_error_deg=15.0,
    )
    snapshot = _snapshot((_object(
        position_m=(0.40, -0.20, 0.28), confidence=0.9,
        orientation_xyzw=tuple(Rotation.from_euler(
            'z', -41.3 + 30.0, degrees=True,
        ).as_quat()),
    ),))
    _assert_rejected(
        snapshot, 'BOTTLE_AXIS_INVALID',
        place_position_m=VALID_PLACE,
        config=config,
    )


def test_tracking_requires_bottle_axis_height() -> None:
    """没有瓶轴高度配置时不能开启跟随模式."""
    with pytest.raises(VisionTargetError) as info:
        VisionTargetConfig(grasp_yaw_tracks_bottle_axis=True)
    assert info.value.code == 'CONFIG_INVALID'


def test_valid_bottle_snapshot_generates_fixed_orientation_targets() -> None:
    """合法单瓶检测应按瓶身半径下移并生成固定朝向抓取/放置点."""
    plan = plan_pick_place_targets(
        _snapshot(),
        now_s=NOW_S,
        place_position_m=VALID_PLACE,
    )

    assert plan.grasp_tcp_base.position_m == pytest.approx(
        [0.40, -0.20, 0.25],
        abs=1e-9,
    )
    assert np.allclose(
        plan.grasp_tcp_base.rotation,
        top_down_rotation(),
        atol=1e-12,
    )
    assert plan.place_tcp_base.position_m == pytest.approx(
        VALID_PLACE,
        abs=1e-9,
    )
    assert np.allclose(
        plan.place_tcp_base.rotation,
        top_down_rotation(),
        atol=1e-12,
    )
    assert plan.selected_object_id == 'bottle-0'
    assert plan.class_name == 'bottle'
    assert plan.confidence == pytest.approx(0.99)
    assert plan.source_frame_id == 'base_link'
    assert plan.detection_age_s == pytest.approx(0.1)
    assert plan.detection_position_base_m == pytest.approx(
        (0.40, -0.20, 0.28),
    )
    assert plan.grasp_offset_base_m == pytest.approx((0.0, 0.0, -0.03))
    assert plan.bottle_diameter_m == pytest.approx(0.060)
    assert plan.grasp_depth_below_detection_m == pytest.approx(0.030)
    assert plan.place_source == 'caller_configuration'
    assert plan.fixed_orientation is True
    assert plan.yaw_mount_placeholder is True
    assert plan.transform_placeholder is True
    assert plan.timing_placeholder is True
    payload = plan.to_dict()
    assert payload['selected_object_id'] == 'bottle-0'
    assert payload['grasp_tcp_base']['translation_m'] == pytest.approx(
        [0.40, -0.20, 0.25],
    )


def test_config_can_override_grasp_depth_or_derive_from_diameter() -> None:
    """抓取深度默认取直径一半，显式参数可以覆盖."""
    wider_bottle = VisionTargetConfig(bottle_diameter_m=0.080)
    wider_plan = plan_pick_place_targets(
        _snapshot(),
        now_s=NOW_S,
        place_position_m=VALID_PLACE,
        config=wider_bottle,
    )
    assert wider_plan.grasp_depth_below_detection_m == pytest.approx(0.040)
    assert wider_plan.grasp_tcp_base.position_m[2] == pytest.approx(0.240)

    explicit = VisionTargetConfig(grasp_depth_below_detection_m=0.020)
    explicit_plan = plan_pick_place_targets(
        _snapshot(),
        now_s=NOW_S,
        place_position_m=VALID_PLACE,
        config=explicit,
    )
    assert explicit_plan.grasp_depth_below_detection_m == pytest.approx(0.020)
    assert explicit_plan.grasp_tcp_base.position_m[2] == pytest.approx(0.260)


def test_empty_and_multiple_targets_are_rejected() -> None:
    """没有目标或多于一个目标都必须在运动前拒绝."""
    _assert_rejected(_snapshot(objects=()), 'NO_TARGET')
    second = _object(object_id='bottle-1')
    _assert_rejected(
        _snapshot(objects=(_object(), second)),
        'MULTIPLE_TARGETS',
    )


def test_class_confidence_and_frame_are_rejected() -> None:
    """错误类别、低置信度和错误坐标系必须返回明确错误码."""
    _assert_rejected(
        _snapshot(objects=(_object(class_name='carton'),)),
        'CLASS_MISMATCH',
    )
    _assert_rejected(
        _snapshot(objects=(_object(confidence=0.899),)),
        'LOW_CONFIDENCE',
    )
    _assert_rejected(
        _snapshot(
            frame_id='camera_color_optical_frame',
            objects=(
                _object(frame_id='camera_color_optical_frame'),
            ),
        ),
        'FRAME_MISMATCH',
    )


def test_object_header_must_match_array_header() -> None:
    """单个目标头与数组头的坐标系或时间戳不一致必须拒绝."""
    _assert_rejected(
        _snapshot(objects=(_object(frame_id='camera_link'),)),
        'HEADER_MISMATCH',
    )
    _assert_rejected(
        _snapshot(objects=(_object(stamp_s=NOW_S - 0.2),)),
        'HEADER_MISMATCH',
    )


@pytest.mark.parametrize(
    ('overrides', 'expected_code'),
    [
        ({'position_m': (float('nan'), 0.0, 0.2)},
         'DETECTION_SCHEMA_INVALID'),
        ({'position_m': (0.1, float('inf'), 0.2)},
         'DETECTION_SCHEMA_INVALID'),
        ({'orientation_xyzw': (0.0, 0.0, 0.0, 0.0)},
         'DETECTION_SCHEMA_INVALID'),
        ({'size_m': (0.23, 0.0, 0.06)},
         'DETECTION_SCHEMA_INVALID'),
        ({'size_m': (0.23, 0.06, float('inf'))},
         'DETECTION_SCHEMA_INVALID'),
        ({'confidence': float('nan')},
         'DETECTION_SCHEMA_INVALID'),
        ({'stamp_s': 0.0}, 'TIMESTAMP_INVALID'),
    ],
)
def test_invalid_numeric_fields_are_rejected(
    overrides: dict[str, object],
    expected_code: str,
) -> None:
    """非有限数值、零四元数、非正尺寸和零时间戳必须拒绝."""
    object_overrides = dict(overrides)
    array_stamp = overrides.get('stamp_s', NOW_S - 0.1)
    object_stamp = object_overrides.pop('stamp_s', array_stamp)
    _assert_rejected(
        _snapshot(
            stamp_s=array_stamp,
            objects=(
                _object(stamp_s=object_stamp, **object_overrides),
            ),
        ),
        expected_code,
    )


def test_stale_and_future_timestamps_are_rejected() -> None:
    """过期和明显超前于当前时间的检测必须拒绝."""
    stale = _snapshot(
        stamp_s=NOW_S - 1.1,
        objects=(_object(stamp_s=NOW_S - 1.1),),
    )
    _assert_rejected(stale, 'TARGET_STALE')

    future = _snapshot(
        stamp_s=NOW_S + 0.1,
        objects=(_object(stamp_s=NOW_S + 0.1),),
    )
    _assert_rejected(future, 'TARGET_FUTURE')


def test_workspace_and_safety_height_checks() -> None:
    """检测、抓取和放置目标均受工作空间与最低安全高度约束."""
    far = _snapshot(objects=(_object(position_m=(0.90, 0.0, 0.30)),))
    _assert_rejected(far, 'OUT_OF_WORKSPACE')

    low_detection = _snapshot(
        objects=(_object(position_m=(0.10, 0.0, 0.06)),),
    )
    _assert_rejected(low_detection, 'BELOW_SAFE_Z')

    _assert_rejected(
        _snapshot(),
        'OUT_OF_WORKSPACE',
        place_position_m=(0.90, 0.0, 0.25),
    )
    _assert_rejected(
        _snapshot(),
        'BELOW_SAFE_Z',
        place_position_m=(0.40, 0.20, 0.04),
    )
    _assert_rejected(
        _snapshot(),
        'PLACE_INVALID',
        place_position_m=(0.40, float('nan'), 0.25),
    )


def test_axis_grasp_safety_uses_tcp_not_detection_height() -> None:
    """瓶轴中心略低于门槛但实际 TCP 高于门槛时应允许规划."""
    snapshot = _snapshot((_object(
        position_m=(0.45, -0.25, -0.5054768267920932),
        orientation_xyzw=tuple(
            Rotation.from_euler('z', -41.3, degrees=True).as_quat(),
        ),
        size_m=(0.23, 0.06, 0.06),
        confidence=0.95,
    ),))
    plan = plan_pick_place_targets(
        snapshot,
        now_s=NOW_S,
        place_position_m=VALID_PLACE,
        config=VisionTargetConfig(
            min_confidence=0.70,
            workspace_radius_m=0.98,
            min_safe_z_m=-0.505,
            grasp_orientation_rpy_deg=(180.0, 0.0, 95.0),
            grasp_yaw_tracks_bottle_axis=True,
            grasp_reference_axis_yaw_deg=-41.3,
            place_orientation_rpy_deg=(180.0, 0.0, 0.0),
            bottle_axis_grasp_height_m=0.011,
            closing_axis_tool_deg=46.6,
            max_grasp_axis_error_deg=15.0,
        ),
    )
    assert plan.grasp_tcp_base.translation[2] > -0.505


def test_invalid_config_is_rejected() -> None:
    """非法配置应在规划开始前明确失败."""
    with pytest.raises(VisionTargetError) as info:
        VisionTargetConfig(min_confidence=1.1)
    assert info.value.code == 'CONFIG_INVALID'

    with pytest.raises(VisionTargetError) as info:
        VisionTargetConfig(bottle_diameter_m=-0.01)
    assert info.value.code == 'CONFIG_INVALID'


def test_rejected_detection_invokes_no_gripper_or_motion() -> None:
    """规划失败时夹爪与运动后端保持完全未调用."""
    gripper = FakeGripperBackend(
        open_time_s=0.0,
        close_time_s=0.0,
        sleep_fn=_sleep_zero,
    )
    motion = RecordingMotionBackend()
    with pytest.raises(VisionTargetError):
        plan_pick_place_targets(
            _snapshot(objects=(_object(confidence=0.5),)),
            now_s=NOW_S,
            place_position_m=VALID_PLACE,
        )
    assert gripper.events == ()
    assert motion.moves == ()


def test_valid_plan_runs_offline_eight_phase_task() -> None:
    """合法规划结果可直接驱动 8 阶段离线状态机与夹爪序列."""
    plan = plan_pick_place_targets(
        _snapshot(),
        now_s=NOW_S,
        place_position_m=VALID_PLACE,
    )
    gripper = FakeGripperBackend(
        open_time_s=0.0,
        close_time_s=0.0,
        sleep_fn=_sleep_zero,
    )
    motion = RecordingMotionBackend()
    result = run_pick_place(
        plan.grasp_tcp_base,
        plan.place_tcp_base,
        placeholder_flange_tcp_transform(),
        TaskParameters(),
        gripper,
        motion,
        transform_placeholder=True,
    )

    assert result.success is True
    assert result.status == 'completed'
    assert result.executed_phases == EXECUTION_PHASES
    assert [event.command for event in result.gripper_events] == [
        'open',
        'close',
        'open',
    ]
    assert result.simulated_placed_count == 1
    assert result.real_placed_count == 0
    assert result.transform_placeholder is True
    assert result.timing_placeholder is True
    descent_move = next(
        move for move in motion.moves
        if move.phase == 'descending_to_grasp'
    )
    expected_flange = plan.grasp_tcp_base.compose(
        placeholder_flange_tcp_transform().inverse(),
    )
    assert descent_move.target_flange_pose.position_m == pytest.approx(
        expected_flange.position_m,
        abs=1e-9,
    )


def test_snapshot_json_round_trip_and_invalid_json_rejected(
    tmp_path: Path,
) -> None:
    """离线快照 JSON 应可读取，损坏或缺失字段的文件应被拒绝."""
    snapshot_path = tmp_path / 'snapshot.json'
    snapshot_path.write_text(
        json.dumps(_snapshot().to_dict(), ensure_ascii=False),
        encoding='utf-8',
    )
    loaded = load_detection_snapshot_json(snapshot_path)
    assert loaded.frame_id == 'base_link'
    assert loaded.objects[0].object_id == 'bottle-0'

    broken_path = tmp_path / 'broken.json'
    broken_path.write_text('{bad json', encoding='utf-8')
    with pytest.raises(VisionTargetError) as info:
        load_detection_snapshot_json(broken_path)
    assert info.value.code == 'SNAPSHOT_JSON_INVALID'

    missing_path = tmp_path / 'missing.json'
    missing_path.write_text(
        json.dumps({'frame_id': 'base_link', 'stamp_s': NOW_S}),
        encoding='utf-8',
    )
    with pytest.raises(VisionTargetError) as info:
        load_detection_snapshot_json(missing_path)
    assert info.value.code == 'SNAPSHOT_JSON_INVALID'

    missing_file = tmp_path / 'does-not-exist.json'
    with pytest.raises(VisionTargetError) as info:
        load_detection_snapshot_json(missing_file)
    assert info.value.code == 'SNAPSHOT_JSON_INVALID'


def test_snapshot_from_ros_message_like_object() -> None:
    """ROS 消息属性适配应保留头部、位姿、尺寸和置信度字段."""
    ros_stamp = SimpleNamespace(sec=1_800_000_000, nanosec=100_000_000)
    header = SimpleNamespace(frame_id='base_link', stamp=ros_stamp)
    position = SimpleNamespace(x=0.40, y=-0.20, z=0.28)
    orientation = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    size = SimpleNamespace(x=0.23, y=0.06, z=0.06)
    object_message = SimpleNamespace(
        header=header,
        object_id='bottle-0',
        class_name='bottle',
        pose=SimpleNamespace(
            position=position,
            orientation=orientation,
        ),
        size=size,
        confidence=0.99,
    )
    array_message = SimpleNamespace(
        header=header,
        objects=(object_message,),
    )

    snapshot = snapshot_from_detected_object_array(array_message)
    assert snapshot.frame_id == 'base_link'
    assert snapshot.stamp_s == pytest.approx(NOW_S + 0.1)
    assert snapshot.objects[0].position_m == pytest.approx(
        (0.40, -0.20, 0.28),
    )
    plan = plan_pick_place_targets(
        snapshot,
        now_s=NOW_S + 0.15,
        place_position_m=VALID_PLACE,
    )
    assert plan.grasp_tcp_base.position_m == pytest.approx(
        [0.40, -0.20, 0.25],
    )


def test_snapshot_from_ros_message_rejects_invalid_stamp() -> None:
    """ROS Time 纳秒越界或缺失字段应被识别为输入错误."""
    bad_stamp = SimpleNamespace(sec=1_800_000_000, nanosec=1_000_000_000)
    array_message = SimpleNamespace(
        header=SimpleNamespace(frame_id='base_link', stamp=bad_stamp),
        objects=(),
    )
    with pytest.raises(VisionTargetError) as info:
        snapshot_from_detected_object_array(array_message)
    assert info.value.code == 'DETECTION_SCHEMA_INVALID'

    with pytest.raises(VisionTargetError) as info:
        snapshot_from_detected_object_array(SimpleNamespace())
    assert info.value.code == 'DETECTION_SCHEMA_INVALID'


def test_upright_bottle_plans_top_down_grasp_and_raised_place() -> None:
    """直立瓶按瓶顶下压深度抓取，并按瓶高抬高放置点。"""
    grasp = (180.0, 0.0, 95.0)
    place = (180.0, 0.0, 0.0)
    place_xyz = VALID_PLACE
    upright_quat = tuple(
        Rotation.from_euler('y', -90.0, degrees=True).as_quat(),
    )
    snapshot = _snapshot((_object(
        position_m=(-0.42, 0.70, -0.425),
        orientation_xyzw=upright_quat,
        size_m=(0.06, 0.06, 0.22),
        confidence=0.93,
    ),))
    config = VisionTargetConfig(
        min_confidence=0.70,
        workspace_radius_m=0.98,
        min_safe_z_m=-0.505,
        grasp_orientation_rpy_deg=grasp,
        place_orientation_rpy_deg=place,
        bottle_axis_grasp_height_m=0.011,
        bottle_upright_grasp_depth_m=0.065,
        closing_axis_tool_deg=46.6,
        grasp_yaw_tracks_bottle_axis=True,
        grasp_reference_axis_yaw_deg=-41.3,
    )
    plan = plan_pick_place_targets(
        snapshot, now_s=NOW_S, place_position_m=place_xyz, config=config,
    )
    assert plan.bottle_upright is True
    assert plan.observed_axis_yaw_rad is None
    # TCP 位于瓶顶（-0.425 + 0.11 = -0.315）下方 65 mm。
    assert plan.grasp_tcp_base.translation == pytest.approx(
        (-0.42, 0.70, -0.380),
    )
    assert plan.grasp_tcp_base.rotation == pytest.approx(
        Rotation.from_euler('xyz', grasp, degrees=True).as_matrix(),
    )
    # 放置点抬高 (0.22 - 0.065) - (0.03 + 0.011) = 0.114 m。
    assert plan.place_tcp_base.translation == pytest.approx(
        (place_xyz[0], place_xyz[1], place_xyz[2] + 0.114),
    )


def test_upright_bottle_requires_horizontal_closing_axis() -> None:
    """直立瓶夹指不水平时拒绝抓取，避免侧向夹空。"""
    upright_quat = tuple(
        Rotation.from_euler('y', -90.0, degrees=True).as_quat(),
    )
    snapshot = _snapshot((_object(
        position_m=(-0.42, 0.70, -0.425),
        orientation_xyzw=upright_quat,
        size_m=(0.06, 0.06, 0.22),
        confidence=0.93,
    ),))
    config = VisionTargetConfig(
        min_confidence=0.70,
        workspace_radius_m=0.98,
        min_safe_z_m=-0.505,
        grasp_orientation_rpy_deg=(0.0, 90.0, 0.0),
        bottle_axis_grasp_height_m=0.011,
        closing_axis_tool_deg=0.0,
    )
    error = _assert_rejected(snapshot, 'BOTTLE_AXIS_INVALID', config=config)
    assert '直立瓶' in error.message
