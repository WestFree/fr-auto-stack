"""Eye-in-hand 配置校验与静态 TF 消息测试."""

from builtin_interfaces.msg import Time
import numpy as np
import pytest
import yaml

from fr_auto_stack_bringup.eye_in_hand_config import (
    CHILD_FRAME,
    PARENT_FRAME,
    EyeInHandConfig,
    EyeInHandConfigError,
    EyeInHandMetadata,
    load_eye_in_hand_config,
    parse_eye_in_hand_mapping,
    quality_warning,
)
from fr_auto_stack_bringup.eye_in_hand_tf_publisher import (
    make_static_transform,
)
from fr_auto_stack_bringup.transform_config import (
    quaternion_to_rotation_matrix,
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
    """返回一份合法的待测 eye-in-hand 配置映射."""
    return {
        'parent_frame': PARENT_FRAME,
        'child_frame': CHILD_FRAME,
        'translation_m': [0.012, -0.034, 0.056],
        'rotation_matrix': _rotation_z(np.pi / 2.0),
        'metadata': {
            'calibration_type': 'eye_in_hand',
            'quality_passed': False,
            'provisional': True,
            'acceptance_status': 'provisional_accepted_by_owner',
            'known_failed_checks': ['rotation_rms', 'rotation_max'],
        },
    }


def test_parse_valid_mapping_preserves_fields_and_metadata():
    """合法配置应解析，并保留 frame、变换和 metadata 字段."""
    config = parse_eye_in_hand_mapping(_valid_mapping())

    assert isinstance(config, EyeInHandConfig)
    assert config.parent_frame == 'flange'
    assert config.child_frame == 'camera_color_optical_frame'
    assert config.translation_m == pytest.approx(
        [0.012, -0.034, 0.056]
    )
    assert config.rotation_matrix == pytest.approx(
        np.array(_rotation_z(np.pi / 2.0))
    )
    assert isinstance(config.metadata, EyeInHandMetadata)
    assert config.metadata.metadata_present is True
    assert config.metadata.calibration_type == 'eye_in_hand'
    assert config.metadata.quality_passed is False
    assert config.metadata.provisional is True
    assert config.metadata.acceptance_status == (
        'provisional_accepted_by_owner'
    )
    assert config.metadata.known_failed_checks == (
        'rotation_rms',
        'rotation_max',
    )


def test_metadata_missing_marks_unverified_and_warns():
    """缺少 metadata 时仍可解析变换，但必须标记为未验证并告警."""
    mapping = _valid_mapping()
    mapping.pop('metadata')

    config = parse_eye_in_hand_mapping(mapping)

    assert config.metadata.metadata_present is False
    assert config.metadata.quality_passed is None
    assert config.metadata.provisional is None
    assert config.metadata.acceptance_status == 'unknown'
    assert config.metadata.known_failed_checks == ()
    assert quality_warning(config) is not None


@pytest.mark.parametrize(
    'quality_passed, provisional, expect_warning',
    [
        (True, False, False),
        (True, None, False),
        (False, True, True),
        (True, True, True),
        (False, False, True),
        (None, None, True),
    ],
)
def test_quality_warning_rules(
    quality_passed,
    provisional,
    expect_warning,
):
    """仅当质量通过且非临时结果时不产生警告."""
    metadata = {
        'calibration_type': 'eye_in_hand',
        'acceptance_status': 'status_for_test',
        'known_failed_checks': ['rotation_rms'],
    }
    if quality_passed is not None:
        metadata['quality_passed'] = quality_passed
    if provisional is not None:
        metadata['provisional'] = provisional
    mapping = _valid_mapping()
    mapping['metadata'] = metadata

    warning = quality_warning(parse_eye_in_hand_mapping(mapping))

    if expect_warning:
        assert warning is not None
        assert 'status_for_test' in warning
        assert 'rotation_rms' in warning
    else:
        assert warning is None


def test_load_yaml_from_file(tmp_path):
    """应从 YAML 文件读取完整配置."""
    path = tmp_path / 'eye_in_hand.yaml'
    path.write_text(
        yaml.safe_dump(_valid_mapping()),
        encoding='utf-8',
    )

    config = load_eye_in_hand_config(path)

    assert isinstance(config, EyeInHandConfig)
    assert config.rotation_matrix.shape == (3, 3)


def test_rejects_missing_or_malformed_file(tmp_path):
    """缺失文件或非法 YAML 必须报错."""
    with pytest.raises(EyeInHandConfigError):
        load_eye_in_hand_config(tmp_path / 'missing.yaml')

    malformed = tmp_path / 'malformed.yaml'
    malformed.write_text(
        'parent_frame: [unclosed',
        encoding='utf-8',
    )
    with pytest.raises(EyeInHandConfigError):
        load_eye_in_hand_config(malformed)


@pytest.mark.parametrize(
    'field, value',
    [
        ('parent_frame', 'base_link'),
        ('child_frame', 'camera_link'),
        ('parent_frame', None),
        ('child_frame', None),
    ],
)
def test_rejects_wrong_frames(field, value):
    """错误的父子 frame 必须被拒绝，不得混用旧 eye-to-hand 帧名."""
    mapping = _valid_mapping()
    mapping[field] = value

    with pytest.raises(EyeInHandConfigError):
        parse_eye_in_hand_mapping(mapping)


@pytest.mark.parametrize(
    'field, value',
    [
        ('translation_m', [0.0, 0.0]),
        ('translation_m', [0.0, float('nan'), 0.0]),
        ('translation_m', [0.0, 0.0, float('inf')]),
        ('translation_m', [0.0, True, 0.0]),
        ('rotation_matrix', [[1, 0, 0], [0, 1, 0], [0, 0, 2]]),
        ('rotation_matrix', [[1, 0, 0], [0, 1, 0], [0, 0, -1]]),
        ('rotation_matrix', [[1, 0], [0, 1]]),
    ],
)
def test_rejects_invalid_transform_fields(field, value):
    """错误长度、非有限值、非正交或镜像矩阵都应被拒绝."""
    mapping = _valid_mapping()
    mapping[field] = value

    with pytest.raises(EyeInHandConfigError):
        parse_eye_in_hand_mapping(mapping)


@pytest.mark.parametrize(
    'metadata',
    [
        ['not', 'mapping'],
        {'calibration_type': 'hand_eye'},
        {'calibration_type': ''},
        {'quality_passed': 'true'},
        {'provisional': 1},
        {'acceptance_status': 123},
        {'acceptance_status': ''},
        {'known_failed_checks': 'rotation_rms'},
        {'known_failed_checks': [1]},
        {'known_failed_checks': ['']},
    ],
)
def test_rejects_invalid_metadata(metadata):
    """非法 metadata 类型或取值必须被拒绝."""
    mapping = _valid_mapping()
    mapping['metadata'] = metadata

    with pytest.raises(EyeInHandConfigError):
        parse_eye_in_hand_mapping(mapping)


@pytest.mark.parametrize(
    'missing_field',
    [
        'parent_frame',
        'child_frame',
        'translation_m',
        'rotation_matrix',
    ],
)
def test_rejects_missing_required_fields(missing_field):
    """缺少必需字段时报错."""
    mapping = _valid_mapping()
    mapping.pop(missing_field)

    with pytest.raises(EyeInHandConfigError):
        parse_eye_in_hand_mapping(mapping)


def test_rejects_non_mapping_document():
    """根节点不是映射时必须拒绝."""
    with pytest.raises(EyeInHandConfigError):
        parse_eye_in_hand_mapping([1, 2, 3])


def test_make_static_transform_direction_and_fields():
    """静态消息必须为 flange 父帧、相机光学子帧，且四元数正确."""
    config = parse_eye_in_hand_mapping(_valid_mapping())
    stamp = Time(sec=123, nanosec=456)

    message = make_static_transform(config, stamp)

    assert message.header.stamp.sec == 123
    assert message.header.stamp.nanosec == 456
    assert message.header.frame_id == 'flange'
    assert message.child_frame_id == 'camera_color_optical_frame'
    assert message.transform.translation.x == pytest.approx(0.012)
    assert message.transform.translation.y == pytest.approx(-0.034)
    assert message.transform.translation.z == pytest.approx(0.056)
    assert message.transform.rotation.x == pytest.approx(0.0)
    assert message.transform.rotation.y == pytest.approx(0.0)
    assert message.transform.rotation.z == pytest.approx(
        np.sqrt(0.5),
        abs=1e-9,
    )
    assert message.transform.rotation.w == pytest.approx(
        np.sqrt(0.5),
        abs=1e-9,
    )
    restored = quaternion_to_rotation_matrix(
        (
            message.transform.rotation.x,
            message.transform.rotation.y,
            message.transform.rotation.z,
            message.transform.rotation.w,
        )
    )
    assert restored == pytest.approx(
        config.rotation_matrix,
        abs=1e-9,
    )
