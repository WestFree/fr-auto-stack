"""Charuco 标定板配置、兼容检测和 PnP 位姿估计."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any

import cv2
import numpy as np


class BoardConfigError(ValueError):
    """表示标定板参数或相机内参非法."""


@dataclass(frozen=True)
class BoardConfig:
    """保存标定板布局、实体尺寸和单帧有效门槛."""

    dictionary: str
    squares_x: int
    squares_y: int
    square_length_m: float
    marker_length_m: float
    min_charuco_corners: int = 20
    max_reprojection_error_px: float = 1.0
    legacy_pattern: bool = False

    @property
    def max_charuco_corners(self) -> int:
        """返回理论内角点总数."""
        return max(0, self.squares_x - 1) * max(0, self.squares_y - 1)

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 session.json 的普通字典."""
        return asdict(self)


@dataclass(frozen=True)
class BoardPoseResult:
    """保存单帧 Charuco 检测和 PnP 结果."""

    success: bool
    reason: str
    marker_count: int
    charuco_corner_count: int
    reprojection_error_px: float | None
    rotation_matrix: np.ndarray | None
    translation_m: np.ndarray | None
    rvec: np.ndarray | None
    tvec: np.ndarray | None


def _positive_float(value: Any, name: str) -> float:
    """转换并校验正有限浮点数."""
    if isinstance(value, bool):
        raise BoardConfigError(f'{name} 不能是布尔值')
    try:
        converted = float(value)
    except (TypeError, ValueError) as exc:
        raise BoardConfigError(f'{name} 不是合法数值: {value!r}') from exc
    if not math.isfinite(converted) or converted <= 0.0:
        raise BoardConfigError(f'{name} 必须大于 0')
    return converted


def _positive_int(value: Any, name: str) -> int:
    """转换并校验正整数."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise BoardConfigError(f'{name} 必须是整数')
    if value <= 0:
        raise BoardConfigError(f'{name} 必须大于 0')
    return value


def parse_board_config(mapping: Any) -> BoardConfig:
    """从 YAML 映射解析并校验标定板参数."""
    if not isinstance(mapping, dict):
        raise BoardConfigError('board 配置必须是映射')
    dictionary = mapping.get('dictionary')
    if not isinstance(dictionary, str) or not dictionary:
        raise BoardConfigError('board.dictionary 必须是非空字符串')
    squares_x = _positive_int(mapping.get('squares_x'), 'board.squares_x')
    squares_y = _positive_int(mapping.get('squares_y'), 'board.squares_y')
    if squares_x < 2 or squares_y < 2:
        raise BoardConfigError('board 的方格行数和列数至少为 2')
    square_length_m = _positive_float(
        mapping.get('square_length_m'),
        'board.square_length_m',
    )
    marker_length_m = _positive_float(
        mapping.get('marker_length_m'),
        'board.marker_length_m',
    )
    if marker_length_m >= square_length_m:
        raise BoardConfigError(
            'board.marker_length_m 必须小于 board.square_length_m'
        )
    min_corners = mapping.get('min_charuco_corners', 20)
    if isinstance(min_corners, bool) or not isinstance(min_corners, int):
        raise BoardConfigError('board.min_charuco_corners 必须是整数')
    max_corners = (squares_x - 1) * (squares_y - 1)
    if min_corners < 6 or min_corners > max_corners:
        raise BoardConfigError(
            'board.min_charuco_corners 必须在 6 到 '
            f'{max_corners} 之间'
        )
    max_error = _positive_float(
        mapping.get('max_reprojection_error_px', 1.0),
        'board.max_reprojection_error_px',
    )
    legacy_pattern = mapping.get('legacy_pattern', False)
    if not isinstance(legacy_pattern, bool):
        raise BoardConfigError('board.legacy_pattern 必须是布尔值')
    config = BoardConfig(
        dictionary=dictionary,
        squares_x=squares_x,
        squares_y=squares_y,
        square_length_m=square_length_m,
        marker_length_m=marker_length_m,
        min_charuco_corners=min_corners,
        max_reprojection_error_px=max_error,
        legacy_pattern=legacy_pattern,
    )
    _get_dictionary(config.dictionary)
    return config


def _get_dictionary(dictionary_name: str) -> Any:
    """按名称获取 ArUco 预定义字典."""
    if not dictionary_name.startswith('DICT_'):
        raise BoardConfigError(f'未知 ArUco 字典: {dictionary_name}')
    dictionary_id = getattr(cv2.aruco, dictionary_name, None)
    if dictionary_id is None:
        raise BoardConfigError(f'当前 OpenCV 不支持字典: {dictionary_name}')
    try:
        return cv2.aruco.getPredefinedDictionary(dictionary_id)
    except cv2.error as exc:
        raise BoardConfigError(
            f'无法创建 ArUco 字典 {dictionary_name}: {exc}'
        ) from exc


def create_charuco_board(config: BoardConfig) -> Any:
    """兼容新旧 OpenCV 创建 CharucoBoard 对象."""
    dictionary = _get_dictionary(config.dictionary)
    if hasattr(cv2.aruco, 'CharucoBoard'):
        board = cv2.aruco.CharucoBoard(
            (config.squares_x, config.squares_y),
            config.square_length_m,
            config.marker_length_m,
            dictionary,
        )
        if config.legacy_pattern and hasattr(board, 'setLegacyPattern'):
            board.setLegacyPattern(True)
        return board
    return cv2.aruco.CharucoBoard_create(
        config.squares_x,
        config.squares_y,
        config.square_length_m,
        config.marker_length_m,
        dictionary,
    )


def _make_detector_parameters() -> Any:
    """兼容新旧 OpenCV 创建带亚像素细化的检测参数."""
    if hasattr(cv2.aruco, 'DetectorParameters'):
        parameters = cv2.aruco.DetectorParameters()
    else:
        parameters = cv2.aruco.DetectorParameters_create()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return parameters


def _chessboard_corners(board: Any) -> np.ndarray:
    """读取标定板三维角点，兼容 OpenCV 4.5 和 4.11."""
    if hasattr(board, 'getChessboardCorners'):
        corners = board.getChessboardCorners()
    else:
        corners = board.chessboardCorners
    return np.asarray(corners, dtype=np.float64).reshape(-1, 3)


def board_tilt_deg(rotation_matrix: np.ndarray) -> float:
    """返回标定板法线与相机光轴的夹角（度）."""
    rotation = np.asarray(rotation_matrix, dtype=float)
    if rotation.shape != (3, 3) or not np.all(np.isfinite(rotation)):
        raise BoardConfigError(
            'rotation_matrix 必须是有限的 3×3 矩阵'
        )
    normal = rotation[:, 2]
    norm = float(np.linalg.norm(normal))
    if norm <= 1e-9:
        raise BoardConfigError('rotation_matrix 的 Z 轴长度为 0')
    cosine = abs(float(normal[2]) / norm)
    cosine = min(1.0, max(-1.0, cosine))
    return float(math.degrees(math.acos(cosine)))


def _detect_charuco(
    gray: np.ndarray,
    board: Any,
    dictionary: Any,
    parameters: Any,
) -> tuple[np.ndarray, np.ndarray, int]:
    """检测 Charuco 角点并返回角点、编号和 marker 数量."""
    if hasattr(cv2.aruco, 'CharucoDetector'):
        detector = cv2.aruco.CharucoDetector(board)
        if hasattr(detector, 'setDetectorParameters'):
            detector.setDetectorParameters(parameters)
        corners, ids, _, marker_ids = detector.detectBoard(gray)
        marker_count = 0 if marker_ids is None else int(len(marker_ids))
    else:
        marker_corners, marker_ids, _ = cv2.aruco.detectMarkers(
            gray,
            dictionary,
            parameters=parameters,
        )
        marker_count = 0 if marker_ids is None else int(len(marker_ids))
        if marker_count == 0:
            return np.empty((0, 2)), np.empty((0,), dtype=int), 0
        _, corners, ids = cv2.aruco.interpolateCornersCharuco(
            marker_corners,
            marker_ids,
            gray,
            board,
        )
    if corners is None or ids is None:
        return np.empty((0, 2)), np.empty((0,), dtype=int), marker_count
    points = np.asarray(corners, dtype=np.float64).reshape(-1, 2)
    identifiers = np.asarray(ids, dtype=int).reshape(-1)
    return points, identifiers, marker_count


def detect_board_pose(
    image: np.ndarray,
    camera_matrix: np.ndarray,
    distortion_coefficients: np.ndarray,
    config: BoardConfig,
) -> BoardPoseResult:
    """检测标定板并用 PnP 计算 T_cam_board."""
    if image is None or image.size == 0:
        return BoardPoseResult(
            False, '图像为空', 0, 0, None, None, None, None, None
        )
    camera = np.asarray(camera_matrix, dtype=np.float64)
    if camera.shape != (3, 3) or not np.all(np.isfinite(camera)):
        raise BoardConfigError('camera_matrix 必须是有限的 3×3 矩阵')
    if camera[0, 0] <= 0.0 or camera[1, 1] <= 0.0:
        raise BoardConfigError('相机焦距必须大于 0')
    distortion = np.asarray(
        distortion_coefficients,
        dtype=np.float64,
    ).reshape(-1, 1)
    if distortion.size == 0:
        distortion = np.zeros((5, 1), dtype=np.float64)
    if not np.all(np.isfinite(distortion)):
        raise BoardConfigError('distortion_coefficients 必须是有限数值')

    if image.ndim == 3:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    elif image.ndim == 2:
        gray = image
    else:
        return BoardPoseResult(
            False,
            '图像维度必须为灰度或三通道彩色',
            0,
            0,
            None,
            None,
            None,
            None,
            None,
        )

    board = create_charuco_board(config)
    dictionary = _get_dictionary(config.dictionary)
    parameters = _make_detector_parameters()
    corners, ids, marker_count = _detect_charuco(
        gray,
        board,
        dictionary,
        parameters,
    )
    corner_count = int(len(ids))
    if corner_count < config.min_charuco_corners:
        return BoardPoseResult(
            False,
            f'Charuco 角点不足: {corner_count}/'
            f'{config.min_charuco_corners}',
            marker_count,
            corner_count,
            None,
            None,
            None,
            None,
            None,
        )

    board_points = _chessboard_corners(board)
    if corner_count > 0 and int(np.max(ids)) >= len(board_points):
        return BoardPoseResult(
            False,
            '检测到的 Charuco 编号超出标定板范围',
            marker_count,
            corner_count,
            None,
            None,
            None,
            None,
            None,
        )
    object_points = board_points[ids].astype(np.float64)
    image_points = corners.astype(np.float64)
    try:
        solved, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            camera,
            distortion,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
    except cv2.error as exc:
        return BoardPoseResult(
            False,
            f'solvePnP 失败: {exc}',
            marker_count,
            corner_count,
            None,
            None,
            None,
            None,
            None,
        )
    if not solved:
        return BoardPoseResult(
            False,
            'solvePnP 未得到有效解',
            marker_count,
            corner_count,
            None,
            None,
            None,
            None,
            None,
        )

    projected, _ = cv2.projectPoints(
        object_points,
        rvec,
        tvec,
        camera,
        distortion,
    )
    residuals = (
        projected.reshape(-1, 2) - image_points
    )
    reprojection_error = float(
        np.mean(np.linalg.norm(residuals, axis=1))
    )
    rotation, _ = cv2.Rodrigues(rvec)
    rotation = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    translation = np.asarray(tvec, dtype=np.float64).reshape(3)
    if (
        not np.all(np.isfinite(rotation))
        or not np.all(np.isfinite(translation))
        or not math.isfinite(reprojection_error)
    ):
        return BoardPoseResult(
            False,
            'PnP 结果包含非有限数值',
            marker_count,
            corner_count,
            None,
            None,
            None,
            None,
            None,
        )
    success = reprojection_error <= config.max_reprojection_error_px
    reason = ''
    if not success:
        reason = (
            f'重投影误差 {reprojection_error:.3f}px 超过 '
            f'{config.max_reprojection_error_px:.3f}px'
        )
    return BoardPoseResult(
        success=success,
        reason=reason,
        marker_count=marker_count,
        charuco_corner_count=corner_count,
        reprojection_error_px=reprojection_error,
        rotation_matrix=rotation,
        translation_m=translation,
        rvec=np.asarray(rvec, dtype=np.float64).reshape(3, 1),
        tvec=np.asarray(tvec, dtype=np.float64).reshape(3, 1),
    )
