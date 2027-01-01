"""手眼标定工具的站点配置读取和字段校验."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import yaml

from fr_auto_stack_calibration.board import (
    BoardConfig,
    BoardConfigError,
    parse_board_config,
)


EXPECTED_CAMERA_FRAME = 'camera_color_optical_frame'


class CalibrationConfigError(ValueError):
    """表示标定站点配置缺失或内容非法."""


@dataclass(frozen=True)
class CameraConfig:
    """保存标定图像和内参的 ROS 2 话题."""

    image_topic: str
    camera_info_topic: str
    frame_id: str
    encoding: str


@dataclass(frozen=True)
class RobotConfig:
    """保存读取法兰位姿所需的外部命令参数."""

    arm_control_command: str
    arm_brand: str
    arm_ip: str
    use_drag_teach: bool
    startup_timeout_sec: float
    pose_timeout_sec: float
    stationary_wait_sec: float
    max_position_delta_m: float
    max_rotation_delta_deg: float


@dataclass(frozen=True)
class CalibrationSiteConfig:
    """组合相机、标定板和机器人连接参数."""

    camera: CameraConfig
    board: BoardConfig
    robot: RobotConfig


def _require_mapping(value: Any, name: str) -> dict[str, Any]:
    """要求输入为字典."""
    if not isinstance(value, dict):
        raise CalibrationConfigError(f'{name} 必须是映射')
    return value


def _nonempty_string(value: Any, name: str) -> str:
    """要求输入为非空字符串."""
    if not isinstance(value, str) or not value.strip():
        raise CalibrationConfigError(f'{name} 必须是非空字符串')
    return value.strip()


def _finite_float(value: Any, name: str) -> float:
    """要求输入为有限浮点数."""
    if isinstance(value, bool):
        raise CalibrationConfigError(f'{name} 不能是布尔值')
    try:
        converted = float(value)
    except (TypeError, ValueError) as exc:
        raise CalibrationConfigError(
            f'{name} 不是合法数值: {value!r}'
        ) from exc
    if not math.isfinite(converted):
        raise CalibrationConfigError(f'{name} 必须是有限数值')
    return converted


def _positive_float(value: Any, name: str) -> float:
    """要求输入为正有限浮点数."""
    converted = _finite_float(value, name)
    if converted <= 0.0:
        raise CalibrationConfigError(f'{name} 必须大于 0')
    return converted


def _nonnegative_float(value: Any, name: str) -> float:
    """要求输入为非负有限浮点数."""
    converted = _finite_float(value, name)
    if converted < 0.0:
        raise CalibrationConfigError(f'{name} 不能小于 0')
    return converted


def _parse_camera(value: Any) -> CameraConfig:
    """解析相机话题配置."""
    mapping = _require_mapping(value, 'camera')
    image_topic = _nonempty_string(
        mapping.get('image_topic'),
        'camera.image_topic',
    )
    camera_info_topic = _nonempty_string(
        mapping.get('camera_info_topic'),
        'camera.camera_info_topic',
    )
    frame_id = _nonempty_string(
        mapping.get('frame_id'),
        'camera.frame_id',
    )
    if frame_id != EXPECTED_CAMERA_FRAME:
        raise CalibrationConfigError(
            'camera.frame_id 必须为 '
            f'{EXPECTED_CAMERA_FRAME!r}，不能使用 camera_link'
        )
    encoding = _nonempty_string(
        mapping.get('encoding', 'bgr8'),
        'camera.encoding',
    )
    return CameraConfig(
        image_topic=image_topic,
        camera_info_topic=camera_info_topic,
        frame_id=frame_id,
        encoding=encoding,
    )


def _parse_robot(value: Any) -> RobotConfig:
    """解析机器人连接和静止判断配置."""
    mapping = _require_mapping(value, 'robot')
    command = mapping.get('arm_control_command', '')
    if not isinstance(command, str):
        raise CalibrationConfigError(
            'robot.arm_control_command 必须是字符串'
        )
    brand = _nonempty_string(
        mapping.get('arm_brand', 'fairino'),
        'robot.arm_brand',
    )
    ip_address = mapping.get('arm_ip', '')
    if not isinstance(ip_address, str):
        raise CalibrationConfigError('robot.arm_ip 必须是字符串')
    use_drag_teach = mapping.get('use_drag_teach', True)
    if not isinstance(use_drag_teach, bool):
        raise CalibrationConfigError(
            'robot.use_drag_teach 必须是布尔值'
        )
    return RobotConfig(
        arm_control_command=command.strip(),
        arm_brand=brand,
        arm_ip=ip_address.strip(),
        use_drag_teach=use_drag_teach,
        startup_timeout_sec=_positive_float(
            mapping.get('startup_timeout_sec', 10.0),
            'robot.startup_timeout_sec',
        ),
        pose_timeout_sec=_positive_float(
            mapping.get('pose_timeout_sec', 3.0),
            'robot.pose_timeout_sec',
        ),
        stationary_wait_sec=_nonnegative_float(
            mapping.get('stationary_wait_sec', 0.3),
            'robot.stationary_wait_sec',
        ),
        max_position_delta_m=_positive_float(
            mapping.get('max_position_delta_m', 0.001),
            'robot.max_position_delta_m',
        ),
        max_rotation_delta_deg=_positive_float(
            mapping.get('max_rotation_delta_deg', 0.2),
            'robot.max_rotation_delta_deg',
        ),
    )


def load_calibration_site_config(
    path: str | Path,
) -> CalibrationSiteConfig:
    """读取并校验标定站点 YAML."""
    config_path = Path(path).expanduser()
    try:
        content = config_path.read_text(encoding='utf-8')
    except OSError as exc:
        raise CalibrationConfigError(
            f'无法读取标定站点配置 {config_path}: {exc}'
        ) from exc
    try:
        document = yaml.safe_load(content)
    except yaml.YAMLError as exc:
        raise CalibrationConfigError(
            f'标定站点配置不是合法 YAML: {exc}'
        ) from exc
    mapping = _require_mapping(document, '根节点')
    camera = _parse_camera(mapping.get('camera'))
    try:
        board = parse_board_config(mapping.get('board'))
    except BoardConfigError as exc:
        raise CalibrationConfigError(str(exc)) from exc
    robot = _parse_robot(mapping.get('robot'))
    return CalibrationSiteConfig(
        camera=camera,
        board=board,
        robot=robot,
    )


def validate_robot_connection_fields(
    config: CalibrationSiteConfig,
) -> None:
    """在真正连接机器人前检查命令与地址已填写."""
    if not config.robot.arm_control_command:
        raise CalibrationConfigError(
            'robot.arm_control_command 为空，不能连接机械臂'
        )
    if not config.robot.arm_ip:
        raise CalibrationConfigError(
            'robot.arm_ip 为空，不能连接机械臂'
        )
