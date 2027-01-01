"""纯几何模块的合成数据单元测试."""

import math

import pytest
from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped, Vector3
from std_msgs.msg import Header

from fr_auto_stack_vision.geometry import (
    make_detected_object,
    make_detected_object_array,
    make_top_face_pose,
    normalize_quaternion,
    pixel_to_optical_point,
    transform_point,
    yaw_to_quaternion,
)


def _make_header(frame_id='base_link', sec=12, nanosec=345):
    header = Header()
    header.frame_id = frame_id
    header.stamp.sec = sec
    header.stamp.nanosec = nanosec
    return header


def _make_transform(translation, yaw_rad=0.0):
    transform = TransformStamped()
    transform.header.frame_id = 'base_link'
    transform.header.stamp.sec = 20
    transform.child_frame_id = 'camera_color_optical_frame'
    transform.transform.translation.x = translation[0]
    transform.transform.translation.y = translation[1]
    transform.transform.translation.z = translation[2]
    transform.transform.rotation = yaw_to_quaternion(yaw_rad)
    return transform


def _make_object(header=None, object_id='box-0'):
    if header is None:
        header = _make_header()
    pose = make_top_face_pose(
        Point(x=0.6, y=0.2, z=0.8),
        yaw_to_quaternion(math.pi / 2.0),
    )
    return make_detected_object(
        header=header,
        object_id=object_id,
        class_name='carton',
        pose=pose,
        size=Vector3(x=0.355, y=0.300, z=0.260),
        confidence=0.91,
    )


def test_pixel_to_optical_point_at_principal_point():
    """主点像素在给定深度处反投影到光轴中心."""
    point = pixel_to_optical_point(
        u=320.0,
        v=240.0,
        depth_m=0.5,
        fx=500.0,
        fy=500.0,
        cx=320.0,
        cy=240.0,
    )

    assert point.x == pytest.approx(0.0)
    assert point.y == pytest.approx(0.0)
    assert point.z == pytest.approx(0.5)


def test_pixel_to_optical_point_off_center():
    """非主点像素按光学坐标系约定计算 x 和 y."""
    point = pixel_to_optical_point(
        u=420.0,
        v=190.0,
        depth_m=1.0,
        fx=100.0,
        fy=100.0,
        cx=320.0,
        cy=240.0,
    )

    assert point.x == pytest.approx(1.0)
    assert point.y == pytest.approx(-0.5)
    assert point.z == pytest.approx(1.0)


def test_pixel_to_optical_point_rejects_invalid_values():
    """非法深度、焦距和 NaN 输入必须被拒绝."""
    with pytest.raises(ValueError):
        pixel_to_optical_point(320.0, 240.0, 0.0, 500.0, 500.0, 320.0, 240.0)

    with pytest.raises(ValueError):
        pixel_to_optical_point(320.0, 240.0, 1.0, 0.0, 500.0, 320.0, 240.0)

    with pytest.raises(ValueError):
        pixel_to_optical_point(
            float('nan'),
            240.0,
            1.0,
            500.0,
            500.0,
            320.0,
            240.0,
        )


def test_yaw_to_quaternion_90_degrees():
    """绕 +z 旋转 90 度得到对应的单位四元数."""
    quaternion = yaw_to_quaternion(math.pi / 2.0)

    assert quaternion.x == pytest.approx(0.0, abs=1e-9)
    assert quaternion.y == pytest.approx(0.0, abs=1e-9)
    assert quaternion.z == pytest.approx(math.sqrt(0.5))
    assert quaternion.w == pytest.approx(math.sqrt(0.5))


def test_normalize_quaternion():
    """任意非零四元数会被归一化，零四元数会报错."""
    normalized = normalize_quaternion(Quaternion(x=0.0, y=0.0, z=0.0, w=2.0))
    assert normalized.w == pytest.approx(1.0)

    with pytest.raises(ValueError):
        normalize_quaternion(Quaternion(x=0.0, y=0.0, z=0.0, w=0.0))


def test_transform_point_applies_rotation_then_translation():
    """TF2 点变换应先旋转再平移."""
    transform = _make_transform((0.5, -0.2, 1.0), yaw_rad=math.pi / 2.0)

    result = transform_point(Point(x=1.0, y=0.0, z=0.0), transform)

    assert result.x == pytest.approx(0.5, abs=1e-6)
    assert result.y == pytest.approx(0.8, abs=1e-6)
    assert result.z == pytest.approx(1.0, abs=1e-6)


def test_transform_point_rejects_invalid_transform():
    """变换中的零四元数必须被拒绝."""
    transform = _make_transform((0.0, 0.0, 0.0))
    transform.transform.rotation = Quaternion(x=0.0, y=0.0, z=0.0, w=0.0)

    with pytest.raises(ValueError):
        transform_point(Point(x=1.0, y=0.0, z=0.0), transform)


def test_make_top_face_pose_defaults_and_normalizes():
    """顶面位姿默认单位朝向，并归一化传入四元数."""
    center = Point(x=0.6, y=0.1, z=0.8)

    default_pose = make_top_face_pose(center)
    assert default_pose.position.x == pytest.approx(0.6)
    assert default_pose.position.y == pytest.approx(0.1)
    assert default_pose.position.z == pytest.approx(0.8)
    assert default_pose.orientation.w == pytest.approx(1.0)

    normalized = make_top_face_pose(
        center,
        Quaternion(x=0.0, y=0.0, z=0.0, w=2.0),
    )
    assert normalized.orientation.w == pytest.approx(1.0)


def test_make_detected_object_fields():
    """构造出的 DetectedObject 字段符合接口契约."""
    header = _make_header()
    object_msg = _make_object(header=header)

    assert object_msg.header.frame_id == 'base_link'
    assert object_msg.header.stamp.sec == 12
    assert object_msg.header.stamp.nanosec == 345
    assert object_msg.object_id == 'box-0'
    assert object_msg.class_name == 'carton'
    assert object_msg.pose.position.x == pytest.approx(0.6)
    assert object_msg.pose.position.y == pytest.approx(0.2)
    assert object_msg.pose.position.z == pytest.approx(0.8)
    assert object_msg.pose.orientation.z == pytest.approx(math.sqrt(0.5))
    assert object_msg.pose.orientation.w == pytest.approx(math.sqrt(0.5))
    assert object_msg.size.x == pytest.approx(0.355)
    assert object_msg.size.y == pytest.approx(0.300)
    assert object_msg.size.z == pytest.approx(0.260)
    assert object_msg.confidence == pytest.approx(0.91)


def test_make_detected_object_does_not_alias_input_messages():
    """修改输入消息不会反向改变已构造对象."""
    header = _make_header()
    size = Vector3(x=0.355, y=0.300, z=0.260)
    object_msg = make_detected_object(
        header=header,
        object_id='box-0',
        class_name='carton',
        pose=make_top_face_pose(Point(x=0.6, y=0.2, z=0.8)),
        size=size,
        confidence=0.91,
    )

    header.frame_id = 'camera_link'
    size.x = 9.0

    assert object_msg.header.frame_id == 'base_link'
    assert object_msg.size.x == pytest.approx(0.355)


def test_make_detected_object_rejects_invalid_contract():
    """空坐标系、零时间、非法尺寸和置信度必须被拒绝."""
    header = _make_header()
    pose = Pose(
        position=Point(x=0.6, y=0.2, z=0.8),
        orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    size = Vector3(x=0.355, y=0.300, z=0.260)

    with pytest.raises(ValueError):
        make_detected_object(
            header=_make_header(frame_id=''),
            object_id='box-0',
            class_name='carton',
            pose=pose,
            size=size,
            confidence=0.91,
        )

    zero_stamp = _make_header(sec=0, nanosec=0)
    with pytest.raises(ValueError):
        make_detected_object(
            header=zero_stamp,
            object_id='box-0',
            class_name='carton',
            pose=pose,
            size=size,
            confidence=0.91,
        )

    with pytest.raises(ValueError):
        make_detected_object(
            header=header,
            object_id='box-0',
            class_name='carton',
            pose=pose,
            size=Vector3(x=0.355, y=0.0, z=0.260),
            confidence=0.91,
        )

    with pytest.raises(ValueError):
        make_detected_object(
            header=header,
            object_id='box-0',
            class_name='carton',
            pose=pose,
            size=size,
            confidence=1.01,
        )

    zero_quaternion_pose = Pose(
        position=Point(x=0.6, y=0.2, z=0.8),
        orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=0.0),
    )
    with pytest.raises(ValueError):
        make_detected_object(
            header=header,
            object_id='box-0',
            class_name='carton',
            pose=zero_quaternion_pose,
            size=size,
            confidence=0.91,
        )


def test_make_detected_object_array_accepts_matching_and_empty():
    """头一致的对象和空数组都是合法检测快照."""
    header = _make_header(sec=30)
    object_msg = _make_object(header=header)

    array_msg = make_detected_object_array(header, [object_msg])
    assert array_msg.header.frame_id == 'base_link'
    assert len(array_msg.objects) == 1
    assert array_msg.objects[0].object_id == 'box-0'

    empty_msg = make_detected_object_array(header, [])
    assert list(empty_msg.objects) == []


def test_make_detected_object_array_rejects_mismatched_headers():
    """对象与数组的坐标系或时间戳不一致时必须报错."""
    header = _make_header(sec=30)
    bad_frame = _make_object(header=header)
    bad_frame.header.frame_id = 'camera_link'

    with pytest.raises(ValueError):
        make_detected_object_array(header, [bad_frame])

    bad_stamp = _make_object(header=header)
    bad_stamp.header.stamp.nanosec = 999
    with pytest.raises(ValueError):
        make_detected_object_array(header, [bad_stamp])


def test_make_detected_object_array_rejects_duplicate_ids():
    """同一检测数组中的 object_id 不允许重复."""
    header = _make_header(sec=30)
    object_msg = _make_object(header=header, object_id='box-0')

    with pytest.raises(ValueError):
        make_detected_object_array(header, [object_msg, object_msg])
