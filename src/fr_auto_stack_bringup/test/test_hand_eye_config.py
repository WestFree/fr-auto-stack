"""手眼站点配置解析和静态 TF 消息测试."""

from builtin_interfaces.msg import Time
import numpy as np
import pytest
import yaml

from fr_auto_stack_bringup.hand_eye_config import (
    CHILD_FRAME,
    PARENT_FRAME,
    HandEyeConfig,
    HandEyeConfigError,
    load_hand_eye_config,
    parse_hand_eye_mapping,
    quaternion_to_rotation_matrix,
    rotation_matrix_to_quaternion,
)
from fr_auto_stack_bringup.hand_eye_tf_publisher import (
    make_static_transform,
)


def _rotation_z(angle_rad: float) -> list[list[float]]:
    """构造绕 z 轴旋转的测试矩阵."""
    cosine = float(np.cos(angle_rad))
    sine = float(np.sin(angle_rad))
    return [
        [cosine, -sine, 0.0],
        [sine, cosine, 0.0],
        [0.0, 0.0, 1.0],
    ]


def _valid_mapping() -> dict:
    """返回一份合法的待测配置映射."""
    return {
        'parent_frame': PARENT_FRAME,
        'child_frame': CHILD_FRAME,
        'translation_m': [0.4, -0.2, 1.1],
        'rotation_matrix': _rotation_z(np.pi / 2.0),
    }


def test_parse_valid_mapping_and_quaternion_roundtrip():
    """合法配置应解析，并能在矩阵与四元数之间往返."""
    config = parse_hand_eye_mapping(_valid_mapping())

    assert config.parent_frame == 'base_link'
    assert config.child_frame == 'camera_color_optical_frame'
    assert config.translation_m == pytest.approx([0.4, -0.2, 1.1])

    quaternion = rotation_matrix_to_quaternion(config.rotation_matrix)
    assert quaternion == pytest.approx(
        (0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)),
        abs=1e-9,
    )
    restored = quaternion_to_rotation_matrix(quaternion)
    assert restored == pytest.approx(config.rotation_matrix, abs=1e-9)


@pytest.mark.parametrize(
    'axis, angle',
    [(0, 0.3), (1, -1.2), (2, np.pi / 2.0)],
)
def test_quaternion_roundtrip_for_each_axis(axis, angle):
    """绕三个坐标轴旋转都应正确转换."""
    matrix = np.eye(3)
    cosine = np.cos(angle)
    sine = np.sin(angle)
    if axis == 0:
        matrix[1:, 1:] = [[cosine, -sine], [sine, cosine]]
    elif axis == 1:
        matrix[0, 0] = cosine
        matrix[0, 2] = sine
        matrix[2, 0] = -sine
        matrix[2, 2] = cosine
    else:
        matrix[:2, :2] = [[cosine, -sine], [sine, cosine]]

    quaternion = rotation_matrix_to_quaternion(matrix)
    assert np.linalg.norm(quaternion) == pytest.approx(1.0)
    assert quaternion_to_rotation_matrix(quaternion) == pytest.approx(
        matrix,
        abs=1e-9,
    )


def test_load_yaml_from_file(tmp_path):
    """应从 YAML 文件读取完整配置."""
    path = tmp_path / 'hand_eye.yaml'
    path.write_text(
        yaml.safe_dump(_valid_mapping()),
        encoding='utf-8',
    )

    config = load_hand_eye_config(path)

    assert isinstance(config, HandEyeConfig)
    assert config.rotation_matrix.shape == (3, 3)


def test_rejects_missing_or_malformed_file(tmp_path):
    """缺失文件或非法 YAML 必须报错."""
    with pytest.raises(HandEyeConfigError):
        load_hand_eye_config(tmp_path / 'missing.yaml')

    malformed = tmp_path / 'malformed.yaml'
    malformed.write_text('parent_frame: [unclosed', encoding='utf-8')
    with pytest.raises(HandEyeConfigError):
        load_hand_eye_config(malformed)


@pytest.mark.parametrize(
    'field, value',
    [
        ('parent_frame', 'world'),
        ('child_frame', 'camera_link'),
        ('translation_m', [0.0, 0.0]),
        ('translation_m', [0.0, float('nan'), 0.0]),
        ('rotation_matrix', [[1, 0, 0], [0, 1, 0], [0, 0, 2]]),
        ('rotation_matrix', [[1, 0, 0], [0, 1, 0], [0, 0, -1]]),
        ('rotation_matrix', [[1, 0], [0, 1]]),
    ],
)
def test_rejects_invalid_fields(field, value):
    """错误 frame、长度、NaN、非正交或镜像矩阵都应被拒绝."""
    mapping = _valid_mapping()
    mapping[field] = value

    with pytest.raises(HandEyeConfigError):
        parse_hand_eye_mapping(mapping)


def test_rejects_missing_required_fields_and_non_mapping():
    """缺字段或根节点类型不对应报错."""
    mapping = _valid_mapping()
    mapping.pop('translation_m')
    with pytest.raises(HandEyeConfigError):
        parse_hand_eye_mapping(mapping)

    with pytest.raises(HandEyeConfigError):
        parse_hand_eye_mapping([1, 2, 3])


def test_make_static_transform_direction_and_fields():
    """静态消息的父 frame 应为 base_link，方向不能反转."""
    config = parse_hand_eye_mapping(_valid_mapping())
    stamp = Time(sec=123, nanosec=456)

    message = make_static_transform(config, stamp)

    assert message.header.stamp.sec == 123
    assert message.header.stamp.nanosec == 456
    assert message.header.frame_id == 'base_link'
    assert message.child_frame_id == 'camera_color_optical_frame'
    assert message.transform.translation.x == pytest.approx(0.4)
    assert message.transform.translation.y == pytest.approx(-0.2)
    assert message.transform.translation.z == pytest.approx(1.1)
    assert message.transform.rotation.z == pytest.approx(
        np.sqrt(0.5),
        abs=1e-9,
    )
    assert message.transform.rotation.w == pytest.approx(
        np.sqrt(0.5),
        abs=1e-9,
    )
