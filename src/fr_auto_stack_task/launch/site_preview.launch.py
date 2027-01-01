"""RViz 预览：离线滑块姿态，或只读显示 FR5 当前关节角。"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _site_root() -> Path:
    """优先把当前工作目录当作仓库根目录，兼容从上一级启动。"""
    cwd = Path.cwd()
    if (cwd / 'config' / 'site').is_dir():
        return cwd
    nested = cwd / 'fr_auto_stack'
    if (nested / 'config' / 'site').is_dir():
        return nested
    return cwd


def _default_site_file(name: str) -> str:
    """给常用站点文件提供基于当前目录的默认路径。"""
    return str(_site_root() / 'config' / 'site' / name)


def _fairino_description_prefix() -> str:
    """返回备用工作区中的 fairino_description 安装前缀，不存在时为空."""
    candidates = [
        _site_root().parent
        / 'fr_auto_stack_backup1'
        / 'fr_auto_stack_backup'
        / 'install'
        / 'fairino_description',
    ]
    for candidate in candidates:
        package_xml = (
            candidate / 'share' / 'fairino_description' / 'package.xml'
        )
        if package_xml.is_file():
            return str(candidate)
    return ''


def _default_reader_command() -> str:
    """返回项目内只读关节流启动器的路径。"""
    candidates = [
        _site_root()
        / 'tools'
        / 'fr5_joint_stream'
        / 'fr5-joint-stream',
        Path(__file__).resolve().parents[3]
        / 'tools'
        / 'fr5_joint_stream'
        / 'fr5-joint-stream',
    ]
    for candidate in candidates:
        if candidate.is_file():
            return str(candidate)
    return str(candidates[0])


def _parse_bool(value: str, name: str) -> bool:
    """解析 launch 布尔参数。"""
    normalized = value.strip().lower()
    if normalized in ('1', 'true', 'yes', 'on'):
        return True
    if normalized in ('0', 'false', 'no', 'off'):
        return False
    raise ValueError(f'{name} 必须为 true 或 false，收到：{value}')


def _load_joint_zeros(pose_path: str) -> dict[str, float]:
    """从已记录的姿态 JSON 中读取六关节角，供滑块作为初始位置。"""
    path = Path(pose_path)
    if not pose_path or not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}
    joints = data.get('joints_deg') or data.get('joints_mean_deg')
    if joints is None and isinstance(data.get('flange_fk'), dict):
        joints = data['flange_fk'].get('joint_angles_deg')
    if not isinstance(joints, list) or len(joints) != 6:
        return {}
    try:
        angles = [float(value) for value in joints]
    except (TypeError, ValueError):
        return {}
    return {
        f'j{index + 1}': math.radians(value)
        for index, value in enumerate(angles)
    }


def _launch(context):
    scene_yaml = str(Path(
        LaunchConfiguration('scene_yaml').perform(context),
    ).expanduser().resolve())
    urdf_path = Path(
        LaunchConfiguration('kinematics_urdf').perform(context),
    ).expanduser().resolve()
    pose_json = LaunchConfiguration('pose_json').perform(context)
    rviz_config = Path(
        LaunchConfiguration('rviz_config').perform(context),
    ).expanduser().resolve()
    live = _parse_bool(
        LaunchConfiguration('live').perform(context), 'live',
    )
    use_rviz = _parse_bool(
        LaunchConfiguration('use_rviz').perform(context), 'use_rviz',
    )
    reader_command = str(
        Path(
            LaunchConfiguration('reader_command').perform(context),
        ).expanduser().resolve(),
    )
    robot_ip = str(
        LaunchConfiguration('robot_ip').perform(context),
    ).strip()
    reader_rate_hz = float(
        LaunchConfiguration('reader_rate_hz').perform(context),
    )
    retry_delay_s = float(
        LaunchConfiguration('retry_delay_s').perform(context),
    )
    try:
        robot_description = urdf_path.read_text(encoding='utf-8')
    except OSError as exc:
        raise ValueError(f'无法读取机器人 URDF：{urdf_path}') from exc

    if live and not Path(reader_command).is_file():
        raise FileNotFoundError(
            f'实时预览的只读关节读取器不存在：{reader_command}',
        )
    actions = []
    fairino_prefix = _fairino_description_prefix()
    if fairino_prefix:
        current_prefix = os.environ.get('AMENT_PREFIX_PATH', '')
        actions.append(SetEnvironmentVariable(
            'AMENT_PREFIX_PATH',
            (
                f'{fairino_prefix}:{current_prefix}'
                if current_prefix else fairino_prefix
            ),
        ))
    actions.extend([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': ParameterValue(
                    robot_description, value_type=str,
                ),
            }],
            output='screen',
        ),
        Node(
            package='fr_auto_stack_task',
            executable='site_preview',
            parameters=[{
                'scene_yaml': scene_yaml,
                'floor_z_m': float(
                    LaunchConfiguration('floor_z_m').perform(context),
                ),
            }],
            output='screen',
        ),
    ])
    if use_rviz:
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(rviz_config)],
            output='screen',
        ))
    if live:
        actions.append(Node(
            package='fr_auto_stack_task',
            executable='live_joint_bridge',
            parameters=[{
                'reader_command': reader_command,
                'robot_ip': robot_ip,
                'reader_rate_hz': reader_rate_hz,
                'retry_delay_s': retry_delay_s,
            }],
            output='screen',
        ))
    else:
        zeros = _load_joint_zeros(pose_json)
        joint_gui_parameters = [{'zeros': zeros}] if zeros else []
        actions.append(Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            parameters=joint_gui_parameters,
            output='screen',
        ))
    return actions


def generate_launch_description():
    """提供离线场景预览的启动参数。"""
    default_rviz = str(
        Path(get_package_share_directory('fr_auto_stack_task'))
        / 'rviz' / 'site_preview.rviz'
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'scene_yaml',
            default_value=_default_site_file('single_bottle_scene.yaml'),
            description='站点场景唯一数据源 YAML',
        ),
        DeclareLaunchArgument(
            'kinematics_urdf',
            default_value=_default_site_file(
                'fairino5_v6_gripper_calibrated.urdf',
            ),
            description='站点纯模型 URDF',
        ),
        DeclareLaunchArgument(
            'pose_json',
            default_value=_default_site_file(
                'static_033/p1_first_attempt_20261229.json',
            ),
            description='用于初始化关节滑块和机械臂姿态的现场记录 JSON',
        ),
        DeclareLaunchArgument(
            'floor_z_m',
            default_value='-0.67',
            description='场景中没有底座时使用的默认地面高度',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz,
            description='RViz 显示配置',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='false 时只启动发布节点，不打开 RViz 窗口',
        ),
        DeclareLaunchArgument(
            'live',
            default_value='false',
            description='true 时只读显示 FR5 当前关节角；false 时使用离线滑块',
        ),
        DeclareLaunchArgument(
            'reader_command',
            default_value=_default_reader_command(),
            description='项目内只读关节流可执行文件',
        ),
        DeclareLaunchArgument(
            'robot_ip',
            default_value='127.0.0.1',
            description='FR5 控制器 IP（仅实时模式使用）',
        ),
        DeclareLaunchArgument(
            'reader_rate_hz',
            default_value='10.0',
            description='实时关节读取频率，范围 1–50 Hz',
        ),
        DeclareLaunchArgument(
            'retry_delay_s',
            default_value='1.0',
            description='读取器断开后的重试间隔（秒）',
        ),
        OpaqueFunction(function=_launch),
    ])
