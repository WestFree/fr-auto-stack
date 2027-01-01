"""验证站点场景解析和 RViz 预览标记只使用已测几何。"""

from __future__ import annotations

from pathlib import Path

import pytest
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker

from fr_auto_stack_task.site_preview import build_scene_markers
from fr_auto_stack_task.site_scene import scene_object_specs, scene_objects


ROOT = Path(__file__).resolve().parents[3]
SITE_SCENE = ROOT / 'config' / 'site' / 'single_bottle_scene.yaml'


def test_site_scene_preview_shows_measured_objects_only() -> None:
    """预览应显示已测桌子、箱子、底座和托盘."""
    if not SITE_SCENE.is_file():
        pytest.skip('站点场景配置不在当前工作区')
    specs, incomplete = scene_object_specs(
        SITE_SCENE, allow_incomplete=True,
    )
    assert [spec['id'] for spec in specs] == [
        'workbench', 'obstacle_5', 'base_pedestal', 'pallet',
    ]
    assert incomplete == []
    by_id = {spec['id']: spec for spec in specs}
    workbench = by_id['workbench']
    assert workbench['shape'] == 'box'
    assert workbench['center_m'] == pytest.approx([
        0.802668, -0.649858, -0.295,
    ])
    assert workbench['size_m'] == pytest.approx([1.0, 1.0, 0.75])
    assert workbench['rpy_rad'] == pytest.approx([
        0.0, 0.0, -0.7853981633974483,
    ])
    obstacle = by_id['obstacle_5']
    assert obstacle['shape'] == 'box'
    assert obstacle['center_m'] == pytest.approx([
        -0.695610, 0.563181, -0.385,
    ])
    assert obstacle['size_m'] == pytest.approx([0.35, 0.25, 0.30])
    assert obstacle['rpy_rad'] == pytest.approx([
        0.0, 0.0, -0.6805804011904664,
    ])
    pedestal = by_id['base_pedestal']
    assert pedestal['shape'] == 'cylinder'
    assert pedestal['center_m'] == pytest.approx([0.0, 0.0, -0.335])
    assert pedestal['radius_m'] == pytest.approx(0.09)
    assert pedestal['height_m'] == pytest.approx(0.67)
    assert pedestal['rpy_rad'] == pytest.approx([0.0, 0.0, 0.0])
    pallet = by_id['pallet']
    assert pallet['shape'] == 'box'
    assert pallet['center_m'] == pytest.approx([
        -0.695610, 0.563181, -0.6025,
    ])
    assert pallet['size_m'] == pytest.approx([0.90, 0.90, 0.135])
    assert pallet['rpy_rad'] == pytest.approx([
        0.0, 0.0, -0.7853981633974483,
    ])

    objects = scene_objects(SITE_SCENE)
    assert [item.id for item in objects] == [
        'workbench', 'obstacle_5', 'base_pedestal', 'pallet',
    ]

    markers, incomplete, floor_z = build_scene_markers(SITE_SCENE)
    namespaces = {marker.ns for marker in markers.markers}
    assert {'site_boxes', 'site_box_outlines', 'site_labels'} <= namespaces
    assert {'floor_plane', 'floor_grid', 'base_axes'} <= namespaces
    assert incomplete == []
    assert floor_z == pytest.approx(-0.67)
    labels = [
        marker.text for marker in markers.markers
        if marker.ns == 'site_labels'
    ]
    assert labels == ['workbench', 'obstacle_5', 'base_pedestal', 'pallet']
    workbench_fill = next(
        marker for marker in markers.markers
        if marker.ns == 'site_boxes' and marker.id == 0
    )
    assert workbench_fill.type == Marker.CUBE
    assert workbench_fill.pose.position.x == pytest.approx(0.802668)
    assert workbench_fill.pose.position.y == pytest.approx(-0.649858)
    assert workbench_fill.pose.position.z == pytest.approx(-0.295)
    assert workbench_fill.scale.x == pytest.approx(1.0)
    assert workbench_fill.scale.y == pytest.approx(1.0)
    assert workbench_fill.scale.z == pytest.approx(0.75)
    obstacle_fill = next(
        marker for marker in markers.markers
        if marker.ns == 'site_boxes' and marker.id == 1
    )
    assert obstacle_fill.type == Marker.CUBE
    assert obstacle_fill.pose.position.x == pytest.approx(-0.695610)
    assert obstacle_fill.pose.position.y == pytest.approx(0.563181)
    assert obstacle_fill.pose.position.z == pytest.approx(-0.385)
    assert obstacle_fill.scale.x == pytest.approx(0.35)
    assert obstacle_fill.scale.y == pytest.approx(0.25)
    assert obstacle_fill.scale.z == pytest.approx(0.30)
    fill = next(
        marker for marker in markers.markers
        if marker.ns == 'site_boxes' and marker.id == 2
    )
    assert fill.type == Marker.CYLINDER
    assert fill.scale.x == pytest.approx(0.18)
    assert fill.scale.y == pytest.approx(0.18)
    assert fill.scale.z == pytest.approx(0.67)
    pallet_fill = next(
        marker for marker in markers.markers
        if marker.ns == 'site_boxes' and marker.id == 3
    )
    assert pallet_fill.type == Marker.CUBE
    assert pallet_fill.pose.position.x == pytest.approx(-0.695610)
    assert pallet_fill.pose.position.y == pytest.approx(0.563181)
    assert pallet_fill.pose.position.z == pytest.approx(-0.6025)
    assert pallet_fill.scale.x == pytest.approx(0.90)
    assert pallet_fill.scale.y == pytest.approx(0.90)
    assert pallet_fill.scale.z == pytest.approx(0.135)
    assert pallet_fill.pose.orientation.x == pytest.approx(0.0)
    assert pallet_fill.pose.orientation.y == pytest.approx(0.0)
    assert pallet_fill.pose.orientation.z == pytest.approx(
        -0.3826834323650898,
    )
    assert pallet_fill.pose.orientation.w == pytest.approx(
        0.9238795325112867,
    )


def test_complete_tmp_scene_builds_moveit_objects_and_markers(
    tmp_path,
) -> None:
    """填齐测量值后正式场景对象和预览标记应同时生成."""
    scene = tmp_path / 'scene.yaml'
    scene.write_text(
        'boxes:\n'
        '  - id: base_pedestal\n'
        '    shape: cylinder\n'
        '    center_m: [0.0, 0.0, -0.335]\n'
        '    radius_m: 0.09\n'
        '    height_m: 0.67\n'
        '    rpy_rad: [0.0, 0.0, 0.0]\n'
        '  - id: workbench\n'
        '    shape: box\n'
        '    center_m: [-0.40, 0.25, -0.52]\n'
        '    size_m: [0.60, 0.80, 0.03]\n'
        '    rpy_rad: [0.0, 0.0, 0.10]\n',
        encoding='utf-8',
    )
    specs, incomplete = scene_object_specs(scene, allow_incomplete=True)
    assert [spec['id'] for spec in specs] == ['base_pedestal', 'workbench']
    assert incomplete == []
    objects = scene_objects(scene)
    assert [item.id for item in objects] == [
        'base_pedestal', 'workbench',
    ]
    assert objects[0].primitives[0].type == SolidPrimitive.CYLINDER
    assert objects[0].primitives[0].dimensions == pytest.approx([0.67, 0.09])
    assert objects[1].primitives[0].type == SolidPrimitive.BOX
    markers, incomplete, floor_z = build_scene_markers(scene)
    assert len(markers.markers) >= 10
    assert incomplete == []
    assert floor_z == pytest.approx(-0.67)
