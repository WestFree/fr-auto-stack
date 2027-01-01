"""现场采集记录参数装载、目标整理和差值计算测试."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from fr_auto_stack_task.gripper_task import RigidTransform
from fr_auto_stack_task.site_record import (
    TASK_NODE_NAME,
    canonical_targets,
    compare_targets,
    load_ros_parameters,
    reference_targets,
    session_config_from_parameters,
)
from fr_auto_stack_task.vision_target_planner import (
    DetectionArraySnapshot,
    DetectionSnapshot,
    plan_pick_place_targets,
)


ROOT = Path(__file__).resolve().parents[3]
SITE_TASK_CONFIG = ROOT / 'config/site/single_bottle_task.yaml'
OBSERVATION_FIXTURE = (
    Path(__file__).resolve().parents[1]
    / 'test'
    / 'data'
    / 'fr5_site_bottle_observation.json'
)


def _site_session():
    """读取当前站点任务配置；文件缺失时跳过."""
    if not SITE_TASK_CONFIG.is_file():
        pytest.skip('站点任务配置不在当前工作区')
    params = load_ros_parameters(SITE_TASK_CONFIG, TASK_NODE_NAME)
    return session_config_from_parameters(params)


def test_site_task_loader_preserves_axis_tracking_and_place_pose() -> None:
    """站点参数应保留瓶轴偏航跟随、独立放置姿态和预抓开关."""
    session = _site_session()
    vision = session.vision_config()
    assert vision.grasp_yaw_tracks_bottle_axis is True
    assert vision.grasp_reference_axis_yaw_deg is not None
    assert vision.bottle_axis_grasp_height_m is not None
    assert vision.place_orientation_rpy_deg is not None
    assert len(vision.place_orientation_rpy_deg) == 3
    assert len(session.place_position_m) == 3
    assert session.hover_trial_above_detection_m == pytest.approx(0.0)


def test_session_loader_accepts_empty_orientation_and_axis_sentinel(tmp_path) -> None:
    """模板中的空姿态数组和 -1 瓶轴哨兵应转换为 None."""
    config = tmp_path / 'task.yaml'
    config.write_text(
        'fr_auto_stack_task_node:\n'
        '  ros__parameters:\n'
        '    place_position_m: [0.4, 0.2, 0.25]\n'
        '    grasp_orientation_rpy_deg: []\n'
        '    place_orientation_rpy_deg: []\n'
        '    bottle_axis_grasp_height_m: -1.0\n',
        encoding='utf-8',
    )
    session = session_config_from_parameters(
        load_ros_parameters(config, TASK_NODE_NAME),
    )
    vision = session.vision_config()
    assert vision.grasp_orientation_rpy_deg is None
    assert vision.place_orientation_rpy_deg is None
    assert vision.bottle_axis_grasp_height_m is None


def test_canonical_targets_keep_independent_place_orientation() -> None:
    """正式规划结果应能整理出抓取、法兰和独立放置姿态字段."""
    session = _site_session()
    observation = json.loads(OBSERVATION_FIXTURE.read_text(encoding='utf-8'))
    yaw_rad = np.deg2rad(observation['observation']['axis_yaw_deg'])
    quaternion = Rotation.from_euler('z', yaw_rad).as_quat()
    snapshot = DetectionArraySnapshot(
        frame_id='base_link',
        stamp_s=100.0,
        objects=(
            DetectionSnapshot(
                frame_id='base_link',
                stamp_s=100.0,
                object_id='bottle-0',
                class_name='bottle',
                position_m=tuple(observation['observation']['position_m']),
                orientation_xyzw=tuple(quaternion),
                size_m=(0.23, 0.06, 0.06),
                confidence=observation['observation']['confidence'],
            ),
        ),
    )
    plan = plan_pick_place_targets(
        snapshot,
        now_s=100.1,
        place_position_m=session.place_position_m,
        config=session.vision_config(),
    )
    targets = canonical_targets(
        plan,
        RigidTransform.from_translation(0.0, 0.0, 0.200),
    )
    assert targets['grasp_tcp_m'] == pytest.approx(
        plan.grasp_tcp_base.translation,
        abs=1e-6,
    )
    assert len(targets['grasp_flange_m']) == 3
    assert targets['place_tcp_m'] == pytest.approx(
        session.place_position_m,
        abs=1e-6,
    )
    assert targets['bottle_axis_yaw_deg'] == pytest.approx(
        observation['observation']['axis_yaw_deg'],
    )
    assert targets['grasp_rpy_deg'] == pytest.approx(
        Rotation.from_matrix(
            plan.grasp_tcp_base.rotation,
        ).as_euler('xyz', degrees=True),
        abs=1e-5,
    )
    assert targets['place_rpy_deg'] == pytest.approx(
        session.vision_config().place_orientation_rpy_deg,
        abs=1e-5,
    )


def test_reference_parser_reads_visual_plan_and_observation_formats() -> None:
    """参考解析应兼容 visual_plan.json 与现场观测样本."""
    observation = json.loads(OBSERVATION_FIXTURE.read_text(encoding='utf-8'))
    parsed_observation = reference_targets(observation)
    assert parsed_observation['grasp_tcp_m'] == pytest.approx(
        observation['grasp_tcp_m'],
    )
    assert parsed_observation['place_tcp_m'] == pytest.approx(
        observation['place_tcp_m'],
    )
    assert parsed_observation['bottle_axis_yaw_deg'] == pytest.approx(-41.3)

    parsed_visual = reference_targets({
        'bottle_axis_point_m': observation['observation']['position_m'],
        'tcp_grasp_m': observation['grasp_tcp_m'],
        'flange_grasp_mm_deg': [
            *[value * 1000.0 for value in observation['grasp_flange_m']],
            *observation['grasp_rpy_deg'],
        ],
    })
    assert parsed_visual['grasp_flange_m'] == pytest.approx(
        observation['grasp_flange_m'],
    )
    assert parsed_visual['grasp_rpy_deg'] == pytest.approx(
        observation['grasp_rpy_deg'],
    )


def test_compare_targets_reports_mm_and_rotation_delta() -> None:
    """位移按毫米、姿态按旋转矩阵夹角输出."""
    reference = {
        'grasp_tcp_m': [0.0, 0.0, 0.0],
        'grasp_rpy_deg': [0.0, 0.0, 0.0],
        'bottle_axis_center_m': [0.0, 0.0, 0.0],
        'bottle_axis_yaw_deg': 0.0,
    }
    computed = {
        'grasp_tcp_m': [0.01, 0.0, 0.0],
        'grasp_rpy_deg': [0.0, 0.0, 3.0],
        'bottle_axis_center_m': [0.0, 0.0, 0.002],
        'bottle_axis_yaw_deg': 2.0,
    }
    diff = compare_targets(computed, reference)
    assert diff['grasp_tcp_m']['norm_mm'] == pytest.approx(10.0)
    assert diff['grasp_tcp_m']['orientation_delta_deg'] == pytest.approx(3.0)
    assert diff['bottle_axis_center_m']['norm_mm'] == pytest.approx(2.0)
    assert diff['bottle_axis_center_m']['yaw_delta_deg'] == pytest.approx(2.0)


def test_compare_targets_uses_directed_axis_equivalence() -> None:
    """瓶轴反向 180° 不应被误报为巨大方向差."""
    computed = {
        'bottle_axis_center_m': [0.0, 0.0, 0.0],
        'bottle_axis_yaw_deg': 138.7,
    }
    reference = {
        'bottle_axis_center_m': [0.0, 0.0, 0.0],
        'bottle_axis_yaw_deg': -41.3,
    }
    diff = compare_targets(computed, reference)
    assert diff['bottle_axis_center_m']['yaw_delta_deg'] == pytest.approx(0.0, abs=1e-6)
