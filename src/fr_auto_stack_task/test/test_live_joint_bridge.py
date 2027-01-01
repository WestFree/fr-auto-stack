"""验证只读关节流桥接节点的数据解析。"""

from __future__ import annotations

import math

import pytest

from fr_auto_stack_task.live_joint_bridge import parse_joint_line


def test_parse_joint_line_converts_degrees_to_radians() -> None:
    """有效六关节角应从度转换为弧度。"""
    angles = parse_joint_line(
        '{"ok":true,"joints_deg":[0,-90,180,45.5,1,2]}',
    )
    assert angles == pytest.approx([
        0.0,
        -math.pi / 2.0,
        math.pi,
        math.radians(45.5),
        math.radians(1.0),
        math.radians(2.0),
    ])


@pytest.mark.parametrize(
    'line',
    [
        '',
        'not json',
        '[]',
        '{"ok":false,"stage":"rpc","code":1}',
        '{"ok":true}',
        '{"ok":true,"joints_deg":[0,1,2,3,4]}',
        '{"ok":true,"joints_deg":[0,1,2,3,4,true]}',
        '{"ok":true,"joints_deg":[0,1,2,3,4,"5"]}',
        '{"ok":true,"joints_deg":[0,1,2,3,4,null]}',
        '{"ok":true,"joints_deg":[0,1,2,3,4,NaN]}',
        '{"ok":true,"joints_deg":[0,1,2,3,4,Infinity]}',
    ],
)
def test_parse_joint_line_rejects_invalid_data(line: str) -> None:
    """错误响应和非法关节角不得发布到 /joint_states。"""
    assert parse_joint_line(line) is None
