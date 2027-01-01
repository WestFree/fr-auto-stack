"""感知几何与接口字段校验工具，距离单位为米，角度单位为弧度."""

import copy
import math

from fr_auto_stack_interfaces.msg import DetectedObject, DetectedObjectArray
from geometry_msgs.msg import (
    Point,
    PointStamped,
    Pose,
    Quaternion,
    TransformStamped,
    Vector3,
)
from std_msgs.msg import Header
from tf2_geometry_msgs import do_transform_point


# 这个代码是为了检验输入的数据是否合法，如果不合法的花会直接抛出一个异常
def _require_finite(value, name):
    if not math.isfinite(value):
        raise ValueError(f'{name} 必须是有限数值')


# 验证消息头
def _validate_header(header):
    if not header.frame_id:
        raise ValueError('header.frame_id 不能为空')
    if header.stamp.sec < 0 or not 0 <= header.stamp.nanosec < 1_000_000_000:
        raise ValueError('header.stamp 的时间字段非法')
    if header.stamp.sec == 0 and header.stamp.nanosec == 0:
        raise ValueError('header.stamp 不能为 0')


# 验证位置是否合法
def _validate_position(position, prefix):
    for name, value in (
        (f'{prefix}.x', position.x),
        (f'{prefix}.y', position.y),
        (f'{prefix}.z', position.z),
    ):
        _require_finite(value, name)


# 第2步，归一化四元数
def normalize_quaternion(quaternion: Quaternion) -> Quaternion:
    """返回归一化后的四元数，模长为 0 时抛出 ValueError."""
    values = (
        ("quaternion.x", quaternion.x),
        ("quaternion.y", quaternion.y),
        ("quaternion.z", quaternion.z),
        ("quaternion.w", quaternion.w),
    )
    for name, value in values:
        _require_finite(value, name)
    # 平方和再开根号
    norm = math.sqrt(sum(value * value for _, value in values))
    if norm <= 1e-9:
        raise ValueError("quaternion 的模长不能为 0")

    return Quaternion(
        x=quaternion.x / norm,
        y=quaternion.y / norm,
        z=quaternion.z / norm,
        w=quaternion.w / norm,
    )


# 第2步，把绕 +z 轴的偏航角转换为单位四元数 预期返回一个Quaternion类型的数据
# 更完整地说，如果绕单位轴 (ax, ay, az) 旋转角度 θ：
# x = ax * sin(θ/2), y = ay * sin(θ/2), z = az * sin(θ/2), w = cos(θ/2)
def yaw_to_quaternion(yaw_rad: float) -> Quaternion:
    """把绕 +z 轴的偏航角转换为单位四元数."""
    _require_finite(yaw_rad, "yaw_rad")
    half_yaw = 0.5 * yaw_rad
    return Quaternion(
        x=0.0,
        y=0.0,
        z=math.sin(half_yaw),
        w=math.cos(half_yaw),
    )


# 这里是第一步，像素坐标系下的点和深度，转换为相机光心坐标系下的三维点
def pixel_to_optical_point(
    u: float,
    v: float,
    depth_m: float,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> Point:
    """在 camera_color_optical_frame 中把像素和深度反投影为三维点."""
    for name, value in (
        ("u", u),
        ("v", v),
        ("depth_m", depth_m),
        ("fx", fx),
        ("fy", fy),
        ("cx", cx),
        ("cy", cy),
    ):  # 检查输入的像素坐标和深度是否为有限数值
        _require_finite(value, name)

    if fx <= 0.0 or fy <= 0.0:
        raise ValueError("fx 和 fy 必须大于 0")
    if depth_m <= 0.0:
        raise ValueError("depth_m 必须大于 0")

    return Point(  # 返回值是相机坐标系下的三维点
        x=(u - cx) * depth_m / fx,
        y=(v - cy) * depth_m / fy,
        z=depth_m,
    )


# 这里是第3步，处理坐标系转换的问题
def transform_point(point: Point, transform: TransformStamped) -> Point:
    """使用 TF2 把 child_frame_id 下的点变换到 header.frame_id."""
    if not transform.header.frame_id:
        raise ValueError("transform.header.frame_id 不能为空")
    if not transform.child_frame_id:
        raise ValueError("transform.child_frame_id 不能为空")

    _validate_position(point, "point")
    """
    TransformStamped
    ├── header    header.frame_id = "base_link"    ← 父坐标系
    ├── child_frame_id
    └── transform              ← 一个 Transform 对象
        ├── translation: Vector3(x, y, z)  这是一个平移向量，子坐标系的原点在父坐标系里的位置
        └── rotation: Quaternion(x, y, z, w)   相机的坐标轴方向相对于基座转了多少
    """
    _validate_position(transform.transform.translation, "translation")

    checked = TransformStamped()
    checked.header = transform.header
    checked.child_frame_id = transform.child_frame_id
    checked.transform.translation = transform.transform.translation
    checked.transform.rotation = normalize_quaternion(
        transform.transform.rotation
    )

    transformed = do_transform_point(PointStamped(point=point), checked)
    return transformed.point


def make_top_face_pose(
    position: Point,
    orientation: Quaternion | None = None,
) -> Pose:
    """第4步，组装消息。构造物体顶面中心位姿，默认朝向为单位四元数."""
    _validate_position(position, "position")

    if orientation is None:
        orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

    return Pose(
        position=copy.deepcopy(position),
        orientation=normalize_quaternion(orientation),
    )


def make_detected_object(
    *,
    header: Header,
    object_id: str,
    class_name: str,
    pose: Pose,
    size: Vector3,
    confidence: float,
) -> DetectedObject:
    """第4步，组装消息。按接口契约构造并校验单个 DetectedObject."""
    _validate_header(header)
    if not object_id:
        raise ValueError("object_id 不能为空")
    if not class_name:
        raise ValueError("class_name 不能为空")

    _validate_position(pose.position, "pose.position")
    for name, value in (
        ("size.x", size.x),
        ("size.y", size.y),
        ("size.z", size.z),
    ):
        _require_finite(value, name)
        if value <= 0.0:
            raise ValueError(f"{name} 必须大于 0")

    confidence_value = float(confidence)
    _require_finite(confidence_value, "confidence")
    if not 0.0 <= confidence_value <= 1.0:
        raise ValueError("confidence 必须在 [0.0, 1.0] 之间")

    normalized_pose = Pose(
        position=pose.position,
        orientation=normalize_quaternion(pose.orientation),
    )
    return DetectedObject(
        header=copy.deepcopy(header),
        object_id=object_id,
        class_name=class_name,
        pose=copy.deepcopy(normalized_pose),
        size=copy.deepcopy(size),
        confidence=confidence_value,
    )


def make_detected_object_array(
    header: Header,
    objects: list[DetectedObject],
) -> DetectedObjectArray:
    """第4步，组装消息。构造检测结果数组，并校验对象头和数组头一致且 object_id 唯一."""
    _validate_header(header)
    seen_ids = set()

    for index, object_msg in enumerate(objects):
        if object_msg.header.frame_id != header.frame_id:
            raise ValueError(
                f"objects[{index}].header.frame_id 与数组头不一致"
            )
        if (
            object_msg.header.stamp.sec != header.stamp.sec
            or object_msg.header.stamp.nanosec != header.stamp.nanosec
        ):
            raise ValueError(f"objects[{index}].header.stamp 与数组头不一致")
        if object_msg.object_id in seen_ids:
            raise ValueError(f"object_id 重复: {object_msg.object_id}")
        seen_ids.add(object_msg.object_id)

    return DetectedObjectArray(
        header=copy.deepcopy(header),
        objects=copy.deepcopy(list(objects)),
    )
