"""纯 Python 网格排样核心，不依赖 ROS、相机或机械臂."""

from __future__ import annotations

from dataclasses import dataclass
import math


OK = 'OK'
INVALID_GOAL = 'INVALID_GOAL'
PACKING_FAILED = 'PACKING_FAILED'
MAX_ITEM_COUNT = 10000
_EPS = 1e-9


@dataclass(frozen=True)
class Size3D:
    """三维尺寸，单位米."""

    x: float
    y: float
    z: float


@dataclass(frozen=True)
class Pose3D:
    """位置与四元数 (qx, qy, qz, qw)，位置单位米."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0


@dataclass(frozen=True)
class PackingRequest:
    """一次排样请求."""

    tray_pose: Pose3D
    tray_size: Size3D
    item_size: Size3D
    item_count: int
    min_gap_m: float = 0.0


@dataclass(frozen=True)
class PlacementPlan:
    """单个物体的顶面中心目标位姿."""

    index: int
    pose: Pose3D
    rotated: bool


@dataclass(frozen=True)
class PackingResult:
    """结构化排样结果，失败时 placements 必须为空."""

    success: bool
    error_code: str
    message: str
    placements: tuple[PlacementPlan, ...] = ()


def _is_finite_number(value: object) -> bool:
    """检查数值为有限实数且不是布尔值."""
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def _normalize_quaternion(
    qx: float,
    qy: float,
    qz: float,
    qw: float,
) -> tuple[float, float, float, float] | None:
    """归一化非零四元数，非法时返回 None."""
    values = (qx, qy, qz, qw)
    if not all(_is_finite_number(value) for value in values):
        return None
    norm = math.sqrt(sum(float(value) ** 2 for value in values))
    if not math.isfinite(norm) or norm <= 1e-12:
        return None
    return (
        float(qx) / norm,
        float(qy) / norm,
        float(qz) / norm,
        float(qw) / norm,
    )


def _quaternion_multiply(
    left: tuple[float, float, float, float],
    right: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    """按 Hamilton 约定计算两个四元数乘积."""
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def _rotate_vector(
    quaternion: tuple[float, float, float, float],
    vector: tuple[float, float, float],
) -> tuple[float, float, float]:
    """使用单位四元数旋转三维向量."""
    qx, qy, qz, qw = quaternion
    vx, vy, vz = vector
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def _yaw_quaternion(yaw_rad: float) -> tuple[float, float, float, float]:
    """构造绕 +z 轴旋转的四元数."""
    half = 0.5 * yaw_rad
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _grid_capacity(
    tray_x: float,
    tray_y: float,
    item_x: float,
    item_y: float,
    gap: float,
) -> tuple[int, int]:
    """计算给定方向下的最大列数和行数."""
    pitch_x = item_x + gap
    pitch_y = item_y + gap
    if pitch_x <= 0.0 or pitch_y <= 0.0:
        return (0, 0)
    columns = max(0, int(math.floor((tray_x + gap + _EPS) / pitch_x)))
    rows = max(0, int(math.floor((tray_y + gap + _EPS) / pitch_y)))
    return (columns, rows)


def _failure(error_code: str, message: str) -> PackingResult:
    """构造失败结果，确保不携带部分放置目标."""
    return PackingResult(
        success=False,
        error_code=error_code,
        message=message,
        placements=(),
    )


def _validate_request(request: PackingRequest) -> str | None:
    """校验请求，合法时返回 None，否则返回错误说明."""
    tray = request.tray_size
    item = request.item_size
    tray_pose = request.tray_pose

    size_values = (
        tray.x,
        tray.y,
        tray.z,
        item.x,
        item.y,
        item.z,
        request.min_gap_m,
    )
    if not all(_is_finite_number(value) for value in size_values):
        return '尺寸、间距和坐标必须是有限数值'
    if tray.x <= 0.0 or tray.y <= 0.0 or tray.z < 0.0:
        return '托盘尺寸非法：要求 x > 0、y > 0、z >= 0'
    if tray.x + _EPS < tray.y:
        return '托盘尺寸非法：要求 x >= y'
    if item.x <= 0.0 or item.y <= 0.0 or item.z <= 0.0:
        return '箱子尺寸非法：要求 x、y、z 全部大于 0'
    if item.x + _EPS < item.y:
        return '箱子尺寸非法：要求 x >= y'
    if request.min_gap_m < 0.0:
        return '间距非法：min_gap_m 必须大于或等于 0'

    if not isinstance(request.item_count, int) or isinstance(
        request.item_count,
        bool,
    ):
        return '数量非法：item_count 必须是整数'
    if request.item_count <= 0:
        return '数量非法：item_count 必须大于 0'
    if request.item_count > MAX_ITEM_COUNT:
        return f'数量超过安全上限 {MAX_ITEM_COUNT}'

    pose_values = (
        tray_pose.x,
        tray_pose.y,
        tray_pose.z,
        tray_pose.qx,
        tray_pose.qy,
        tray_pose.qz,
        tray_pose.qw,
    )
    if not all(_is_finite_number(value) for value in pose_values):
        return '托盘位姿必须是有限数值'
    quaternion = _normalize_quaternion(
        tray_pose.qx,
        tray_pose.qy,
        tray_pose.qz,
        tray_pose.qw,
    )
    if quaternion is None:
        return '托盘姿态四元数非法：必须为非零有限四元数'
    return None


def plan_packing(request: PackingRequest) -> PackingResult:
    """计算确定性网格排样，返回顶面中心目标位姿."""
    validation_error = _validate_request(request)
    if validation_error is not None:
        return _failure(INVALID_GOAL, validation_error)

    tray = request.tray_size
    item = request.item_size
    gap = float(request.min_gap_m)
    count = request.item_count

    normal_layout = _grid_capacity(
        float(tray.x),
        float(tray.y),
        float(item.x),
        float(item.y),
        gap,
    )
    rotated_layout = _grid_capacity(
        float(tray.x),
        float(tray.y),
        float(item.y),
        float(item.x),
        gap,
    )
    normal_capacity = normal_layout[0] * normal_layout[1]
    rotated_capacity = rotated_layout[0] * rotated_layout[1]

    if normal_capacity >= count:
        columns, rows = normal_layout
        rotated = False
        footprint_x = float(item.x)
        footprint_y = float(item.y)
    elif rotated_capacity >= count and rotated_capacity > normal_capacity:
        columns, rows = rotated_layout
        rotated = True
        footprint_x = float(item.y)
        footprint_y = float(item.x)
    else:
        return _failure(
            PACKING_FAILED,
            f'托盘放不下 {count} 个箱子：原方向容量 {normal_capacity}，'
            f'旋转方向容量 {rotated_capacity}',
        )

    if columns <= 0 or rows <= 0:
        return _failure(PACKING_FAILED, '托盘尺寸不足以容纳一个箱子')

    used_columns = min(columns, count)
    used_rows = (count + used_columns - 1) // used_columns
    if used_columns > columns or used_rows > rows:
        return _failure(PACKING_FAILED, '排样网格容量计算不一致')

    used_width = (
        used_columns * footprint_x + (used_columns - 1) * gap
    )
    used_depth = used_rows * footprint_y + (used_rows - 1) * gap
    offset_x = (float(tray.x) - used_width) * 0.5
    offset_y = (float(tray.y) - used_depth) * 0.5
    if offset_x < 0.0 and offset_x >= -_EPS:
        offset_x = 0.0
    if offset_y < 0.0 and offset_y >= -_EPS:
        offset_y = 0.0
    if offset_x < -_EPS or offset_y < -_EPS:
        return _failure(PACKING_FAILED, '排样结果超出托盘边界')

    tray_pose = request.tray_pose
    tray_quaternion = _normalize_quaternion(
        tray_pose.qx,
        tray_pose.qy,
        tray_pose.qz,
        tray_pose.qw,
    )
    if tray_quaternion is None:
        return _failure(INVALID_GOAL, '托盘姿态四元数非法')

    rotation = _yaw_quaternion(math.pi * 0.5 if rotated else 0.0)
    placement_quaternion = _quaternion_multiply(tray_quaternion, rotation)
    normalized_orientation = _normalize_quaternion(*placement_quaternion)
    if normalized_orientation is None:
        return _failure(INVALID_GOAL, '输出姿态四元数非法')

    placements: list[PlacementPlan] = []
    for index in range(count):
        row = index // used_columns
        column = index % used_columns
        local_x = (
            offset_x
            + column * (footprint_x + gap)
            + footprint_x * 0.5
        )
        local_y = (
            offset_y
            + row * (footprint_y + gap)
            + footprint_y * 0.5
        )

        min_x = local_x - footprint_x * 0.5
        max_x = local_x + footprint_x * 0.5
        min_y = local_y - footprint_y * 0.5
        max_y = local_y + footprint_y * 0.5
        if (
            min_x < -_EPS
            or max_x > float(tray.x) + _EPS
            or min_y < -_EPS
            or max_y > float(tray.y) + _EPS
        ):
            return _failure(PACKING_FAILED, '生成位姿超出托盘边界')

        rotated_point = _rotate_vector(
            tray_quaternion,
            (local_x, local_y, float(item.z)),
        )
        pose = Pose3D(
            x=float(tray_pose.x) + rotated_point[0],
            y=float(tray_pose.y) + rotated_point[1],
            z=float(tray_pose.z) + rotated_point[2],
            qx=normalized_orientation[0],
            qy=normalized_orientation[1],
            qz=normalized_orientation[2],
            qw=normalized_orientation[3],
        )
        placements.append(
            PlacementPlan(
                index=index,
                pose=pose,
                rotated=rotated,
            )
        )

    return PackingResult(
        success=True,
        error_code=OK,
        message=(
            f'已生成 {count} 个放置位姿：'
            f'{used_columns} 列 × {used_rows} 行，'
            f'rotated={rotated}'
        ),
        placements=tuple(placements),
    )
