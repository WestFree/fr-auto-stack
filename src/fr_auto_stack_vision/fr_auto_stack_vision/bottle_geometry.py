"""从对齐深度估计瓶子的抓取几何，兼容横放、直立和局部裁切观测。"""

from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class BottleAxis:
    """基座坐标系中的瓶体中心、长轴方向和尺寸。"""

    center_m: np.ndarray
    yaw_rad: float
    size_m: tuple[float, float, float]
    upright: bool = False


_RAISED_MIN_M = 0.010
_PLANE_TOLERANCE_M = 0.006
_PLANE_SLOPE_LIMIT = 0.22
_PLANE_MIN_POINTS = 50
_DEPTH_CONTRAST_M = 0.010
_MIN_FOREGROUND_POINTS = 20
_UPRIGHT_MIN_SPAN_M = 0.10
_UPRIGHT_MAX_FOOTPRINT_M = 0.13
_MAX_BOTTLE_HEIGHT_M = 0.32


def _validated_bbox(bbox, rows, cols, border_px):
    """校验检测框并裁剪到画面内；允许贴边或部分出画。"""
    del border_px
    x1, y1, x2, y2 = (float(value) for value in bbox)
    if not np.all(np.isfinite(bbox)):
        raise ValueError('瓶体检测框包含非有限数值')
    x1 = min(max(x1, 0.0), float(cols))
    x2 = min(max(x2, 0.0), float(cols))
    y1 = min(max(y1, 0.0), float(rows))
    y2 = min(max(y2, 0.0), float(rows))
    if x2 - x1 < 8.0 or y2 - y1 < 8.0:
        raise ValueError('瓶体检测框尺寸过小')
    return x1, y1, x2, y2


def _sample_points(depth, xs, ys, intrinsics, rotation, translation,
                   depth_range):
    """把像素坐标转换为基座坐标系下的有效深度点。"""
    z = np.asarray(depth[ys, xs], dtype=float)
    valid = np.isfinite(z) & (z >= depth_range[0]) & (z <= depth_range[1])
    xs = xs[valid]
    ys = ys[valid]
    z = z[valid]
    fx, fy, cx, cy = intrinsics
    optical = np.column_stack(((xs - cx) * z / fx, (ys - cy) * z / fy, z))
    base = rotation.apply(optical) + translation
    return z, base


def _fit_axis_xy(foreground_xy):
    """由瓶体前景点的水平坐标估计中心、长轴方向与长宽。"""
    origin = np.median(foreground_xy, axis=0)
    centered = foreground_xy - origin
    eigenvalues, axes = np.linalg.eigh(np.cov(centered.T))
    if eigenvalues[0] <= 0.0 or eigenvalues[1] < 2.0 * eigenvalues[0]:
        raise ValueError('瓶体长轴方向不明确')
    axes = axes[:, ::-1]
    projections = centered @ axes
    limits = np.percentile(projections, [5, 95], axis=0)
    length, width = limits[1] - limits[0]
    if not 0.04 <= length <= 0.40 or not 0.015 <= width <= 0.16:
        raise ValueError('估计的瓶体外形超出工位目标范围')
    center_xy = origin + axes @ np.mean(limits, axis=0)
    yaw = math.remainder(math.atan2(axes[1, 0], axes[0, 0]), math.pi)
    return center_xy, yaw, length, width


def _fit_plane_candidates(points, rng):
    """用确定性 RANSAC 在框外点中寻找近水平支撑面候选。"""
    points = np.asarray(points, dtype=float)
    count = len(points)
    if count < _PLANE_MIN_POINTS:
        return []
    minimum_inliers = max(_PLANE_MIN_POINTS, count // 5)
    candidates = []
    for _ in range(120):
        sample = points[rng.choice(count, size=3, replace=False)]
        design = np.column_stack((sample[:, :2], np.ones(3)))
        if abs(float(np.linalg.det(design))) < 1e-8:
            continue
        plane = np.linalg.solve(design, sample[:, 2])
        if not np.all(np.isfinite(plane)):
            continue
        if math.hypot(float(plane[0]), float(plane[1])) > _PLANE_SLOPE_LIMIT:
            continue
        residual = np.abs(
            points[:, 2] - (points[:, :2] @ plane[:2] + plane[2])
        )
        inlier_count = int(
            np.count_nonzero(residual <= _PLANE_TOLERANCE_M)
        )
        if inlier_count < minimum_inliers:
            continue
        duplicate = False
        for index, (existing_count, existing) in enumerate(candidates):
            if (np.linalg.norm(plane[:2] - existing[:2]) < 0.03
                    and abs(plane[2] - existing[2]) < 0.015):
                if inlier_count > existing_count:
                    candidates[index] = (inlier_count, plane)
                duplicate = True
                break
        if duplicate:
            continue
        if len(candidates) < 6:
            candidates.append((inlier_count, plane))
        else:
            worst = min(
                range(len(candidates)),
                key=lambda index: candidates[index][0],
            )
            if inlier_count > candidates[worst][0]:
                candidates[worst] = (inlier_count, plane)
    refined = []
    for _, plane in candidates:
        for _ in range(3):
            residual = np.abs(
                points[:, 2] - (points[:, :2] @ plane[:2] + plane[2])
            )
            mask = residual <= _PLANE_TOLERANCE_M
            if int(np.count_nonzero(mask)) < _PLANE_MIN_POINTS:
                break
            design = np.column_stack((
                points[mask, :2], np.ones(int(mask.sum())),
            ))
            solution, _, rank, _ = np.linalg.lstsq(
                design, points[mask, 2], rcond=None,
            )
            if rank != 3 or not np.all(np.isfinite(solution)):
                break
            plane = solution
        residual = np.abs(
            points[:, 2] - (points[:, :2] @ plane[:2] + plane[2])
        )
        inliers = int(np.count_nonzero(residual <= _PLANE_TOLERANCE_M))
        if inliers < minimum_inliers:
            continue
        if math.hypot(float(plane[0]), float(plane[1])) > _PLANE_SLOPE_LIMIT:
            continue
        refined.append((inliers, plane))
    refined.sort(key=lambda item: item[0], reverse=True)
    return [plane for _, plane in refined]


def estimate_bottle_axis_free(
    depth,
    bbox,
    intrinsics,
    rotation_xyzw,
    translation_m,
    axis_height_m,
    depth_range,
    border_px,
):
    """不依赖固定台面高度，在任意支撑面上估计瓶体抓取几何。

    先在检测框外邻域拟合近水平的局部支撑面（可为地面、托盘、桌面等任意
    高度），再取框内高出支撑面的瓶体点；若框外没有可用平面，则按框内外
    深度差分割前景。竖直跨度较大时按直立瓶估计圆柱轴线与瓶高，否则按
    横放瓶估计水平长轴；任何一种拟合失败都退回视角包围盒，保证只要有
    有效深度就输出可抓取目标。
    """
    depth = np.asarray(depth, dtype=float)
    rows, cols = depth.shape
    x1, y1, x2, y2 = _validated_bbox(bbox, rows, cols, border_px)
    rotation = Rotation.from_quat(rotation_xyzw)
    translation = np.asarray(translation_m, dtype=float)
    depth_range = (float(depth_range[0]), float(depth_range[1]))

    margin = max(12, int(max(x2 - x1, y2 - y1) * 0.25))
    margin_v, margin_u = np.mgrid[
        max(0, int(y1) - margin):min(rows, math.ceil(y2) + margin):2,
        max(0, int(x1) - margin):min(cols, math.ceil(x2) + margin):2,
    ]
    ring = (
        (margin_u < x1) | (margin_u >= x2)
        | (margin_v < y1) | (margin_v >= y2)
    )
    margin_depth, margin_base = _sample_points(
        depth, margin_u[ring], margin_v[ring], intrinsics,
        rotation, translation, depth_range,
    )

    inside_v, inside_u = np.mgrid[
        int(y1):int(math.ceil(y2)), int(x1):int(math.ceil(x2))
    ]
    inside_depth, inside_base = _sample_points(
        depth, inside_u.ravel(), inside_v.ravel(), intrinsics,
        rotation, translation, depth_range,
    )
    if len(inside_base) < _MIN_FOREGROUND_POINTS:
        raise ValueError('瓶体深度不足')

    foreground = None
    plane = None
    for candidate in _fit_plane_candidates(
        margin_base, np.random.default_rng(0),
    ):
        relative_z = inside_base[:, 2] - (
            inside_base[:, :2] @ candidate[:2] + candidate[2]
        )
        mask = (
            (relative_z > _RAISED_MIN_M)
            & (relative_z < _MAX_BOTTLE_HEIGHT_M)
        )
        if int(np.count_nonzero(mask)) >= _MIN_FOREGROUND_POINTS:
            foreground = inside_base[mask]
            plane = candidate
            break

    support_z = None
    if foreground is None:
        if len(margin_depth) >= _MIN_FOREGROUND_POINTS:
            background_depth = float(np.median(margin_depth))
            mask = inside_depth < background_depth - _DEPTH_CONTRAST_M
            if int(np.count_nonzero(mask)) >= _MIN_FOREGROUND_POINTS:
                foreground = inside_base[mask]
                background = inside_base[~mask]
                if len(background) >= _MIN_FOREGROUND_POINTS:
                    support_z = float(np.median(background[:, 2]))
        if foreground is None:
            raise ValueError('瓶体深度不足')

    # 以相机光心到前景质心的水平方向作为观察方向，便于修正圆柱表面
    # 深度点偏向相机一侧的偏差。
    camera_xy = np.asarray(translation[:2], dtype=float)
    centroid_xy = np.median(foreground[:, :2], axis=0)
    view = centroid_xy - camera_xy
    view_norm = float(np.linalg.norm(view))
    view_dir = view / view_norm if view_norm > 1e-6 else np.array([1.0, 0.0])
    lateral = np.array([-view_dir[1], view_dir[0]])

    z_high = float(np.percentile(foreground[:, 2], 98))
    if plane is not None:
        relative = foreground[:, 2] - (
            foreground[:, :2] @ plane[:2] + plane[2]
        )
        top_above_support = float(np.percentile(relative, 98))
    elif support_z is not None:
        top_above_support = z_high - float(support_z)
    else:
        top_above_support = z_high - float(
            np.percentile(foreground[:, 2], 2)
        )

    along = foreground[:, :2] @ view_dir
    across = foreground[:, :2] @ lateral
    along_span = float(np.percentile(along, 98) - np.percentile(along, 2))
    across_span = float(np.percentile(across, 98) - np.percentile(across, 2))
    if (
        top_above_support > _UPRIGHT_MIN_SPAN_M
        and max(along_span, across_span) <= _UPRIGHT_MAX_FOOTPRINT_M
    ):
        # 直立瓶：横向轮廓宽度对应直径，沿观察方向的最远轮廓线对应轴线。
        along_lo, along_hi = np.percentile(along, [2, 98])
        across_lo, across_hi = np.percentile(across, [2, 98])
        radius = float(axis_height_m)
        axis_along = min(float(along_lo) + radius, float(along_hi))
        axis_across = 0.5 * (float(across_lo) + float(across_hi))
        axis_xy = axis_along * view_dir + axis_across * lateral
        if plane is not None:
            bottom_z = float(
                axis_xy[0] * plane[0] + axis_xy[1] * plane[1] + plane[2]
            )
        elif support_z is not None:
            bottom_z = float(support_z)
        else:
            bottom_z = float(np.percentile(foreground[:, 2], 2))
        height = float(np.clip(
            z_high - bottom_z, 0.06, _MAX_BOTTLE_HEIGHT_M,
        ))
        diameter = 2.0 * radius
        return BottleAxis(
            center_m=np.r_[axis_xy, bottom_z + 0.5 * height],
            yaw_rad=0.0,
            size_m=(diameter, diameter, height),
            upright=True,
        )

    try:
        center_xy, yaw, length, width = _fit_axis_xy(foreground[:, :2])
    except ValueError:
        along_lo, along_hi = np.percentile(along, [5, 95])
        across_lo, across_hi = np.percentile(across, [5, 95])
        along_span = float(along_hi - along_lo)
        across_span = float(across_hi - across_lo)
        if along_span >= across_span:
            yaw = math.atan2(view_dir[1], view_dir[0])
            length, width = along_span, across_span
        else:
            yaw = math.atan2(lateral[1], lateral[0])
            length, width = across_span, along_span
        length = float(np.clip(length, 0.04, 0.40))
        width = float(np.clip(width, 0.015, 0.16))
        center_xy = (
            0.5 * (float(along_lo) + float(along_hi)) * view_dir
            + 0.5 * (float(across_lo) + float(across_hi)) * lateral
        )
    if plane is not None:
        center_z = float(
            center_xy[0] * plane[0] + center_xy[1] * plane[1]
            + plane[2] + axis_height_m
        )
    elif support_z is not None:
        center_z = float(support_z + axis_height_m)
    else:
        center_z = float(
            z_high - axis_height_m
        )
    return BottleAxis(
        center_m=np.r_[center_xy, center_z],
        yaw_rad=yaw,
        size_m=(float(length), float(width), float(2.0 * axis_height_m)),
        upright=False,
    )


def estimate_bottle_axis(depth, bbox, intrinsics, rotation_xyzw, translation_m,
                         table_plane, axis_height_m, depth_range, border_px):
    """固定台面模式：用框外台面点拟合给定平面，再估计瓶轴。"""
    depth = np.asarray(depth, dtype=float)
    rows, cols = depth.shape
    x1, y1, x2, y2 = _validated_bbox(bbox, rows, cols, border_px)
    margin = max(12, int(max(x2 - x1, y2 - y1) * 0.25))
    v, u = np.mgrid[max(0, int(y1) - margin):min(rows, math.ceil(y2) + margin):2,
                    max(0, int(x1) - margin):min(cols, math.ceil(x2) + margin):2]
    z = depth[v, u]
    valid = np.isfinite(z) & (z >= depth_range[0]) & (z <= depth_range[1])
    u, v, z = u[valid], v[valid], z[valid]
    fx, fy, cx, cy = intrinsics
    optical = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))
    base = Rotation.from_quat(rotation_xyzw).apply(optical) + translation_m
    inside = (u >= x1) & (u < x2) & (v >= y1) & (v < y2)
    design = np.column_stack((base[:, :2], np.ones(len(base))))
    table = (~inside) & (np.abs(base[:, 2] - design @ table_plane) <= 0.020)
    if table.sum() < 50:
        raise ValueError('瓶体周围没有足够的可见台面深度')
    plane, _, rank, _ = np.linalg.lstsq(design[table], base[table, 2], rcond=None)
    residual = base[:, 2] - design @ plane
    table &= np.abs(residual) <= 0.008
    if rank != 3 or table.sum() < 50:
        raise ValueError('台面平面拟合不稳定')
    plane, _, rank, _ = np.linalg.lstsq(design[table], base[table, 2], rcond=None)
    if rank != 3 or np.linalg.norm(plane[:2] - table_plane[:2]) > 0.15:
        raise ValueError('拟合台面法向偏离工位参考')
    relative_z = base[:, 2] - design @ plane
    foreground = base[inside & (relative_z > 0.012) & (relative_z < 2 * axis_height_m + 0.015), :2]
    if len(foreground) < 50:
        raise ValueError('瓶体深度不足')
    center_xy, yaw, length, width = _fit_axis_xy(foreground)
    center_z = float(np.r_[center_xy, 1.0] @ plane + axis_height_m)
    return BottleAxis(
        np.r_[center_xy, center_z],
        yaw,
        (float(length), float(width), float(2 * axis_height_m)),
    )
