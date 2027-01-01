"""验证步骤 029 的夹爪版 FR5 URDF 代理模型。"""

from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from fr_auto_stack_task.fr5_kinematics import FR5Model, TOP_DOWN


URDF_DIR = Path(__file__).resolve().parents[1] / 'urdf'
GRIPPER_URDF_PATH = URDF_DIR / 'fairino5_v6_gripper.urdf'
SUCTION_URDF_PATH = URDF_DIR / 'fairino5_v6.urdf'
SITE_CALIBRATED_URDF_PATH = (
    Path(__file__).resolve().parents[3]
    / 'config'
    / 'site'
    / 'fairino5_v6_gripper_calibrated.urdf'
)
SITE_CONTROL_URDF_PATH = (
    Path(__file__).resolve().parents[3]
    / 'config'
    / 'site'
    / 'fairino5_v6_gripper_control.urdf'
)
SITE_TASK_PATH = (
    Path(__file__).resolve().parents[3]
    / 'config'
    / 'site'
    / 'single_bottle_task.yaml'
)
INITIAL_SEED = np.array(
    [0.0, -1.8, 1.8, -1.8, -1.5, 0.0],
    dtype=float,
)

EXPECTED_GRIPPER_LINKS = {
    'gripper_adapter',
    'gripper_body',
    'gripper_left_linkage',
    'gripper_right_linkage',
    'gripper_left_upper_finger',
    'gripper_left_lower_finger',
    'gripper_right_upper_finger',
    'gripper_right_lower_finger',
    'gripper_tcp',
}

MOUNTED_LINKS = {
    'gripper_adapter': np.array([0.0, 0.0, 0.0]),
    'gripper_body': np.array([0.0, 0.0, 0.0775]),
    'gripper_left_linkage': np.array([-0.078, 0.0, 0.1125]),
    'gripper_right_linkage': np.array([0.078, 0.0, 0.1125]),
    'gripper_left_upper_finger': np.array([-0.0745, 0.024, 0.165]),
    'gripper_left_lower_finger': np.array([-0.0745, -0.024, 0.165]),
    'gripper_right_upper_finger': np.array([0.0745, 0.024, 0.165]),
    'gripper_right_lower_finger': np.array([0.0745, -0.024, 0.165]),
}


def _floats(text: str) -> np.ndarray:
    """把 URDF 的空格分隔数值转换为数组。"""
    return np.fromstring(text, sep=' ', dtype=float)


def _origin(
    parent: ET.Element,
    tag: str = 'origin',
) -> tuple[np.ndarray, np.ndarray]:
    """读取元素下 origin 的平移和 rpy。"""
    element = parent.find(tag)
    if element is None:
        return np.zeros(3), np.zeros(3)
    return (
        _floats(element.attrib.get('xyz', '0 0 0')),
        _floats(element.attrib.get('rpy', '0 0 0')),
    )


def _joint_for_child(
    robot: ET.Element,
    link_name: str,
) -> ET.Element | None:
    """按 child link 名称查找关节。"""
    for joint in robot.findall('joint'):
        child = joint.find('child')
        if child is not None and child.attrib.get('link') == link_name:
            return joint
    return None


def _box_corners(
    robot: ET.Element,
    link_name: str,
    visual_index: int,
) -> np.ndarray:
    """返回指定 link 中某个盒子在 flange 坐标系下的八个角点。"""
    link = robot.find(f"link[@name='{link_name}']")
    assert link is not None
    joint = _joint_for_child(robot, link_name)
    assert joint is not None
    joint_xyz, joint_rpy = _origin(joint)

    visual = link.findall('visual')[visual_index]
    visual_xyz, visual_rpy = _origin(visual)

    box = visual.find('geometry/box')
    assert box is not None
    half_extent = _floats(box.attrib['size']) / 2.0
    local = np.array([
        [sx, sy, sz]
        for sx in (-1.0, 1.0)
        for sy in (-1.0, 1.0)
        for sz in (-1.0, 1.0)
    ]) * half_extent
    local = Rotation.from_euler('xyz', visual_rpy).apply(local) + visual_xyz
    return Rotation.from_euler('xyz', joint_rpy).apply(local) + joint_xyz


def test_gripper_urdf_structure_and_tcp_joint() -> None:
    """新 URDF 应只包含夹爪代理，且 TCP 固定关节符合步骤 026。"""
    robot = ET.parse(GRIPPER_URDF_PATH).getroot()
    links = {item.attrib['name'] for item in robot.findall('link')}
    joints = {item.attrib['name']: item for item in robot.findall('joint')}

    assert 'suction_cup' not in links
    assert 'suction_cup_fixed' not in joints
    assert EXPECTED_GRIPPER_LINKS.issubset(links)

    for link_name in EXPECTED_GRIPPER_LINKS:
        joint = _joint_for_child(robot, link_name)
        assert joint is not None
        assert joint.attrib['type'] == 'fixed'
        assert joint.find('parent').attrib['link'] == 'flange'

    tcp_joint = joints['gripper_tcp_fixed']
    tcp_xyz, tcp_rpy = _origin(tcp_joint)
    assert tcp_xyz == pytest.approx([0.0, 0.0, 0.175], abs=1e-9)
    assert tcp_rpy == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)

    original_robot = ET.parse(SUCTION_URDF_PATH).getroot()
    original_links = {
        item.attrib['name'] for item in original_robot.findall('link')
    }
    assert 'suction_cup' in original_links


def test_gripper_proxy_geometry_matches_step_026_baseline() -> None:
    """张开净距、指长、外廓和 TCP 深度应与当前基线一致。"""
    robot = ET.parse(GRIPPER_URDF_PATH).getroot()
    mount_yaw = _mount_yaw_rad(robot)
    open_axis = Rotation.from_euler('z', mount_yaw).apply([1.0, 0.0, 0.0])

    left_pad = _box_corners(robot, 'gripper_left_upper_finger', 1)
    right_pad = _box_corners(robot, 'gripper_right_upper_finger', 1)
    left_pad_projection = left_pad @ open_axis
    right_pad_projection = right_pad @ open_axis

    open_gap_m = (
        right_pad_projection.min() - left_pad_projection.max()
    )
    finger = _box_corners(
        robot,
        'gripper_left_upper_finger',
        0,
    )
    tcp_joint = robot.find("joint[@name='gripper_tcp_fixed']")
    tcp_z_m = _origin(tcp_joint)[0][2]

    assert open_gap_m == pytest.approx(0.110, abs=1e-9)
    assert finger[:, 2].ptp() == pytest.approx(0.070, abs=1e-9)
    assert finger[:, 2].max() == pytest.approx(0.200, abs=1e-9)
    assert (finger[:, 2].max() - tcp_z_m) == pytest.approx(0.025, abs=1e-9)
    assert right_pad_projection.min() > 0.0 > left_pad_projection.max()

    left_cap = _box_corners(
        robot,
        'gripper_left_upper_finger',
        2,
    )
    right_cap = _box_corners(
        robot,
        'gripper_right_upper_finger',
        2,
    )
    left_cap_projection = left_cap @ open_axis
    right_cap_projection = right_cap @ open_axis
    assert left_cap[:, 2].max() == pytest.approx(0.200, abs=1e-9)
    assert (
        right_cap_projection.min() - left_cap_projection.max()
    ) == pytest.approx(
        0.110,
        abs=1e-9,
    )
    assert left_cap_projection.min() < left_pad_projection.min()

    linkage = _box_corners(
        robot,
        'gripper_right_linkage',
        0,
    )
    linkage_projection = linkage @ open_axis
    assert linkage_projection.max() * 2.0 <= 0.200
    assert linkage_projection.min() > 0.0


def _mount_yaw_rad(robot: ET.Element) -> float:
    """读取夹爪几何绕 flange +Z 的安装偏航角。"""
    joint = _joint_for_child(robot, 'gripper_left_upper_finger')
    assert joint is not None
    _, rpy = _origin(joint)
    assert rpy[:2] == pytest.approx([0.0, 0.0], abs=1e-9)
    return float(rpy[2])


def test_all_current_urdfs_apply_configured_gripper_mount_yaw() -> None:
    """当前三份夹爪 URDF 都应按任务配置的偏航角旋转物理夹爪。"""
    if not all(path.is_file() for path in (
        SITE_TASK_PATH,
        SITE_CALIBRATED_URDF_PATH,
        SITE_CONTROL_URDF_PATH,
    )):
        pytest.skip('站点配置不在当前工作区')
    task = yaml.safe_load(SITE_TASK_PATH.read_text(encoding='utf-8'))
    params = task['fr_auto_stack_task_node']['ros__parameters']
    expected_yaw = math.radians(float(params['closing_axis_tool_deg']))
    for path in (
        GRIPPER_URDF_PATH,
        SITE_CALIBRATED_URDF_PATH,
        SITE_CONTROL_URDF_PATH,
    ):
        robot = ET.parse(path).getroot()
        assert _mount_yaw_rad(robot) == pytest.approx(expected_yaw, abs=1e-9)
        rotation = Rotation.from_euler('z', expected_yaw).as_matrix()
        for link_name, original_xyz in MOUNTED_LINKS.items():
            joint = _joint_for_child(robot, link_name)
            assert joint is not None
            xyz, rpy = _origin(joint)
            assert xyz == pytest.approx(rotation @ original_xyz, abs=1e-9)
            assert rpy == pytest.approx([0.0, 0.0, expected_yaw], abs=1e-9)
        tcp_joint = robot.find("joint[@name='gripper_tcp_fixed']")
        assert tcp_joint is not None
        _, tcp_rpy = _origin(tcp_joint)
        assert tcp_rpy == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)


def test_fr5_model_reaches_gripper_tcp_in_new_urdf() -> None:
    """FR5 运动学链应能直接使用新 URDF 的 gripper_tcp 作为末端点。"""
    target = np.array([0.40, -0.20, 0.25])
    model = FR5Model(
        GRIPPER_URDF_PATH,
        terminal_link='gripper_tcp',
        tip_offset=np.zeros(3),
    )
    angles = model.solve(
        target,
        INITIAL_SEED,
        target_orientation=TOP_DOWN,
    )
    tcp_position, tcp_orientation = model.forward_terminal(angles)
    assert tcp_position == pytest.approx(target, abs=1e-5)
    assert (TOP_DOWN.inv() * tcp_orientation).magnitude() < 1e-5
