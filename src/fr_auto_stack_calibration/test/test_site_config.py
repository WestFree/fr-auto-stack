"""标定站点配置读取与连接前字段测试."""

import yaml
import pytest

from fr_auto_stack_calibration.site_config import (
    CalibrationConfigError,
    load_calibration_site_config,
    validate_robot_connection_fields,
)


def _site_mapping() -> dict:
    """返回一份可用于离线预览的站点配置."""
    return {
        'camera': {
            'image_topic': '/camera/camera/color/image_raw',
            'camera_info_topic': (
                '/camera/camera/color/camera_info'
            ),
            'frame_id': 'camera_color_optical_frame',
            'encoding': 'bgr8',
        },
        'board': {
            'dictionary': 'DICT_5X5_100',
            'squares_x': 10,
            'squares_y': 7,
            'square_length_m': 0.0225,
            'marker_length_m': 0.016,
            'min_charuco_corners': 20,
            'max_reprojection_error_px': 1.0,
            'legacy_pattern': False,
        },
        'robot': {
            'arm_control_command': '',
            'arm_brand': 'fairino',
            'arm_ip': '',
            'use_drag_teach': True,
            'startup_timeout_sec': 10.0,
            'pose_timeout_sec': 3.0,
            'stationary_wait_sec': 0.3,
            'max_position_delta_m': 0.001,
            'max_rotation_delta_deg': 0.2,
        },
    }


def _write_site_file(tmp_path, mapping):
    """写入临时站点 YAML."""
    path = tmp_path / 'hand_eye_calibration.yaml'
    path.write_text(
        yaml.safe_dump(mapping),
        encoding='utf-8',
    )
    return path


def test_load_valid_site_config(tmp_path):
    """合法站点文件应返回完整三层配置."""
    path = _write_site_file(tmp_path, _site_mapping())

    config = load_calibration_site_config(path)

    assert config.camera.frame_id == 'camera_color_optical_frame'
    assert config.board.squares_x == 10
    assert config.robot.arm_brand == 'fairino'
    with pytest.raises(CalibrationConfigError):
        validate_robot_connection_fields(config)


def test_connection_fields_require_command_and_ip(tmp_path):
    """填写命令和 IP 后，连接前字段检查才应通过."""
    mapping = _site_mapping()
    mapping['robot']['arm_control_command'] = '/tmp/fake.sh'
    mapping['robot']['arm_ip'] = '192.0.2.10'
    config = load_calibration_site_config(
        _write_site_file(tmp_path, mapping)
    )

    validate_robot_connection_fields(config)


def test_incorrect_optical_frame_is_rejected(tmp_path):
    """不能把标定图像误配置成 camera_link."""
    mapping = _site_mapping()
    mapping['camera']['frame_id'] = 'camera_link'

    with pytest.raises(CalibrationConfigError):
        load_calibration_site_config(
            _write_site_file(tmp_path, mapping)
        )


def test_invalid_timeout_is_rejected(tmp_path):
    """零或负超时应被拒绝."""
    mapping = _site_mapping()
    mapping['robot']['pose_timeout_sec'] = 0.0

    with pytest.raises(CalibrationConfigError):
        load_calibration_site_config(
            _write_site_file(tmp_path, mapping)
        )
