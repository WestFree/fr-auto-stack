"""验证瓶轴深度几何：横放、直立、贴边裁剪与兜底。"""

import numpy as np
import pytest

from fr_auto_stack_vision.bottle_geometry import (
    estimate_bottle_axis,
    estimate_bottle_axis_free,
)


@pytest.fixture
def table_depth():
    """构造俯视台面与横瓶的对齐光学深度。"""
    depth = np.full((240, 320), 0.600, dtype=np.float32)
    depth[100:140, 77:243] = 0.527
    return depth


def _axis(depth, bbox):
    return estimate_bottle_axis(depth, bbox, (450.0, 450.0, 160.0, 120.0),
                                [1, 0, 0, 0], [0, 0, 0.05], np.array([0, 0, -0.55]),
                                0.045, (0.1, 1.8), 10)


def _free_axis(depth, bbox, axis_height=0.045):
    return estimate_bottle_axis_free(
        depth, bbox, (450.0, 450.0, 160.0, 120.0),
        [1, 0, 0, 0], [0, 0, 0.05], axis_height, (0.1, 1.8), 10,
    )


def test_horizontal_bottle_axis_relative_to_negative_table(table_depth):
    """瓶轴高度随基座系台面变化，长边沿 X。"""
    result = _axis(table_depth, (70, 93, 250, 148))
    assert result.center_m == pytest.approx([0.0, 0.0, -0.505], abs=0.002)
    assert result.yaw_rad == pytest.approx(0.0, abs=0.01)
    assert result.size_m[0] > 3 * result.size_m[1]


def test_clipped_bottle_is_accepted_in_fixed_table_mode(table_depth):
    """固定台面模式允许检测框贴边；缺少台面时仍拒绝。"""
    result = _axis(table_depth, (0, 93, 250, 148))
    assert result.center_m[2] == pytest.approx(-0.505, abs=0.003)
    with pytest.raises(ValueError, match='台面'):
        _axis(np.full_like(table_depth, 0.527), (70, 93, 250, 148))


@pytest.mark.parametrize(
    ('surface_depth', 'expected_z'),
    [(0.600, -0.505), (0.300, -0.205)],
)
def test_free_bottle_axis_follows_local_support_height(
    surface_depth,
    expected_z,
):
    """不依赖固定台面高度：支撑面升高后瓶轴高度随之升高。"""
    depth = np.full((240, 320), surface_depth, dtype=np.float32)
    depth[100:140, 77:243] = surface_depth - 0.073
    result = _free_axis(depth, (70, 93, 250, 148))
    assert result.center_m == pytest.approx([0.0, 0.0, expected_z], abs=0.002)
    assert result.yaw_rad == pytest.approx(0.0, abs=0.01)
    assert result.size_m[0] > 3 * result.size_m[1]


def test_free_bottle_axis_tracks_off_center_position():
    """瓶体在视野内任意位置时瓶轴中心随之平移。"""
    depth = np.full((240, 320), 0.600, dtype=np.float32)
    depth[60:100, 150:300] = 0.527
    result = _free_axis(depth, (142, 53, 308, 108))
    expected_x = ((150 + 300 - 1) / 2 - 160.0) * 0.527 / 450.0
    # 相机绕 X 轴翻转 180°，基座系 y 与光学系符号相反。
    expected_y = -((60 + 100 - 1) / 2 - 120.0) * 0.527 / 450.0
    assert result.center_m == pytest.approx(
        [expected_x, expected_y, -0.505], abs=0.003,
    )
    assert result.yaw_rad == pytest.approx(0.0, abs=0.02)


def test_free_bottle_axis_rejects_flat_scene_without_bottle():
    """周围没有高出支撑面的前景时拒绝发布目标。"""
    depth = np.full((240, 320), 0.600, dtype=np.float32)
    with pytest.raises(ValueError, match='深度不足'):
        _free_axis(depth, (70, 93, 250, 148))


def test_free_bottle_axis_accepts_clipped_bbox():
    """检测框贴边时仍输出可抓取目标。"""
    depth = np.full((240, 320), 0.600, dtype=np.float32)
    depth[100:140, 77:243] = 0.527
    result = _free_axis(depth, (0, 93, 150, 240))
    assert np.all(np.isfinite(result.center_m))
    assert all(np.isfinite(value) and value > 0 for value in result.size_m)
    assert not result.upright


def _upright_depth():
    """合成俯视相机下的直立圆柱瓶深度（半径 30 mm，高 200 mm）。"""
    rows, cols = 240, 320
    fx = fy = 450.0
    cx, cy = 160.0, 120.0
    depth = np.full((rows, cols), 0.600, dtype=np.float32)
    radius = 0.030
    camera_z = 0.05  # z_base = 0.05 - depth
    table_z = -0.55
    top_z = -0.35
    v, u = np.mgrid[0:rows, 0:cols]
    a = (u - cx) / fx
    b = (v - cy) / fy
    horizontal = np.sqrt(a * a + b * b)
    safe = horizontal > 1e-9
    side_t = np.where(safe, radius / np.maximum(horizontal, 1e-9), np.inf)
    side_z = camera_z - side_t
    side = safe & (side_z >= table_z) & (side_z <= top_z)
    depth[side] = side_t[side]
    cap_t = camera_z - top_z
    cap = (cap_t * a) ** 2 + (cap_t * b) ** 2 <= radius ** 2
    depth[cap] = cap_t
    return depth


def test_free_bottle_axis_estimates_upright_cylinder():
    """直立瓶按圆柱轴线、瓶高和直径输出，并标记 upright。"""
    depth = _upright_depth()
    result = _free_axis(depth, (120, 80, 200, 160), axis_height=0.030)
    assert result.upright
    assert result.center_m == pytest.approx([0.0, 0.0, -0.45], abs=0.01)
    assert result.size_m == pytest.approx(
        (0.060, 0.060, 0.20), abs=0.02,
    )


def test_lying_bottle_on_raised_box_is_not_classified_upright():
    """平放瓶即使支撑面被识别成更低的地面，也按长条占地判为横放。"""
    depth = np.full((240, 320), 0.700, dtype=np.float32)
    depth[87:153, 92:268] = 0.600
    depth[95:145, 101:259] = 0.540
    result = _free_axis(depth, (99, 93, 261, 147), axis_height=0.030)
    assert not result.upright
