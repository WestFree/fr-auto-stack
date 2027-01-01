"""标定板配置解析和合成图像 PnP 测试."""

import numpy as np
import pytest

from fr_auto_stack_calibration.board import (
    BoardConfig,
    BoardConfigError,
    board_tilt_deg,
    create_charuco_board,
    detect_board_pose,
    parse_board_config,
)


def _board_mapping() -> dict:
    """返回小型 5×7 测试板配置."""
    return {
        'dictionary': 'DICT_5X5_100',
        'squares_x': 5,
        'squares_y': 7,
        'square_length_m': 0.04,
        'marker_length_m': 0.02,
        'min_charuco_corners': 12,
        'max_reprojection_error_px': 1.0,
        'legacy_pattern': False,
    }


def _render_board(config: BoardConfig) -> np.ndarray:
    """兼容新旧 OpenCV 绘制测试标定板."""
    board = create_charuco_board(config)
    width, height = 640, 800
    if hasattr(board, 'generateImage'):
        return board.generateImage(
            (width, height),
            marginSize=40,
        )
    return board.draw((width, height), marginSize=40)


def test_parse_board_config_accepts_valid_values():
    """合法标定板参数应通过校验."""
    config = parse_board_config(_board_mapping())

    assert config.squares_x == 5
    assert config.squares_y == 7
    assert config.max_charuco_corners == 24
    assert config.to_dict()['dictionary'] == 'DICT_5X5_100'


@pytest.mark.parametrize(
    'field, value',
    [
        ('dictionary', 'NOT_A_DICT'),
        ('squares_x', 1),
        ('squares_y', 1.5),
        ('square_length_m', 0.0),
        ('marker_length_m', 0.05),
        ('min_charuco_corners', 3),
        ('min_charuco_corners', 100),
        ('max_reprojection_error_px', -1.0),
        ('legacy_pattern', 'yes'),
    ],
)
def test_parse_board_config_rejects_invalid_values(field, value):
    """非法尺寸、字典、角点数和布尔字段应被拒绝."""
    mapping = _board_mapping()
    mapping[field] = value

    with pytest.raises(BoardConfigError):
        parse_board_config(mapping)


def test_synthetic_board_detection_returns_valid_pose():
    """合成正视 Charuco 图应得到合法 PnP 旋转和平移."""
    config = parse_board_config(_board_mapping())
    image = _render_board(config)
    height, width = image.shape[:2]
    camera_matrix = np.array(
        [
            [800.0, 0.0, width / 2.0],
            [0.0, 800.0, height / 2.0],
            [0.0, 0.0, 1.0],
        ]
    )
    distortion = np.zeros(5)

    result = detect_board_pose(
        image,
        camera_matrix,
        distortion,
        config,
    )

    assert result.success, result.reason
    assert result.charuco_corner_count >= 12
    assert result.marker_count >= 8
    assert result.reprojection_error_px is not None
    assert result.reprojection_error_px <= 1.0
    assert result.rotation_matrix is not None
    assert result.translation_m is not None
    assert result.rotation_matrix.T @ result.rotation_matrix == pytest.approx(
        np.eye(3),
        abs=1e-6,
    )
    assert np.linalg.det(result.rotation_matrix) == pytest.approx(
        1.0,
        abs=1e-6,
    )
    assert np.all(np.isfinite(result.translation_m))


def test_legacy_7x10_board_detection_matches_printed_board():
    """现场打印板的 OpenCV 定义应以 7x10 加 legacy 布局识别."""
    mapping = _board_mapping()
    mapping.update(
        {
            'squares_x': 7,
            'squares_y': 10,
            'min_charuco_corners': 20,
            'legacy_pattern': True,
        }
    )
    config = parse_board_config(mapping)
    image = _render_board(config)
    height, width = image.shape[:2]
    camera_matrix = np.array(
        [
            [800.0, 0.0, width / 2.0],
            [0.0, 800.0, height / 2.0],
            [0.0, 0.0, 1.0],
        ]
    )

    result = detect_board_pose(
        image,
        camera_matrix,
        np.zeros(5),
        config,
    )

    assert result.success, result.reason
    assert result.marker_count == 35
    assert result.charuco_corner_count == 54


def test_blank_image_is_rejected_without_pose():
    """空白图必须返回角点不足，不会产生伪位姿."""
    config = parse_board_config(_board_mapping())
    camera_matrix = np.eye(3)
    camera_matrix[0, 0] = 800.0
    camera_matrix[1, 1] = 800.0

    result = detect_board_pose(
        np.full((480, 640), 255, dtype=np.uint8),
        camera_matrix,
        np.zeros(5),
        config,
    )

    assert not result.success
    assert result.rotation_matrix is None
    assert result.translation_m is None


def test_detection_rejects_invalid_camera_matrix():
    """非法相机内参应在检测前抛出明确错误."""
    config = parse_board_config(_board_mapping())
    image = np.zeros((100, 100), dtype=np.uint8)

    with pytest.raises(BoardConfigError):
        detect_board_pose(
            image,
            np.zeros((3, 3)),
            np.zeros(5),
            config,
        )


def test_board_tilt_deg_identity_and_rotations():
    """板面法线与光轴夹角应按旋转矩阵正确计算."""
    assert board_tilt_deg(np.eye(3)) == pytest.approx(0.0)
    angle = np.radians(30.0)
    rotation_x = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, np.cos(angle), -np.sin(angle)],
            [0.0, np.sin(angle), np.cos(angle)],
        ]
    )
    assert board_tilt_deg(rotation_x) == pytest.approx(30.0)
    rotation_z = np.array(
        [
            [np.cos(angle), -np.sin(angle), 0.0],
            [np.sin(angle), np.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    assert board_tilt_deg(rotation_z) == pytest.approx(0.0)


def test_board_tilt_deg_rejects_invalid_matrix():
    """非法旋转矩阵应被明确拒绝."""
    with pytest.raises(BoardConfigError):
        board_tilt_deg(np.zeros((3, 3)))
    with pytest.raises(BoardConfigError):
        board_tilt_deg(np.eye(2))
