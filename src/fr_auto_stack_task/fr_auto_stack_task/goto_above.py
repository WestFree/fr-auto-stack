"""最小闭环：把 base_link 目标点上方的吸盘位姿交给 arm_control 执行."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import shlex
import subprocess
import sys
from typing import Sequence

import yaml


SUCTION_DOWN_RPY_DEG = (180.0, 0.0, -90.0)
DEFAULT_CLEARANCE_M = 0.10
DEFAULT_SUCTION_LENGTH_M = 0.188
DEFAULT_SITE_CONFIG = Path('config/site/hand_eye_calibration.yaml')
ARM_FAILURE_MARKERS = (
    '连接失败',
    '运动指令失败',
    '等待到位超时',
    'MoveJ 失败',
    'MoveL 失败',
)

Matrix3 = tuple[
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
]


class GotoAboveError(ValueError):
    """最小定位流程的输入、配置或执行失败."""


@dataclass(frozen=True)
class Point3D:
    """以米表示的 base_link 坐标点."""

    x_m: float
    y_m: float
    z_m: float


@dataclass(frozen=True)
class ArmPose:
    """arm_control 使用的法兰位姿，位置为米、欧拉角为度."""

    x_m: float
    y_m: float
    z_m: float
    rx_deg: float
    ry_deg: float
    rz_deg: float


@dataclass(frozen=True)
class ArmControlConfig:
    """读取自站点配置的机械臂外部命令参数."""

    command: str
    brand: str
    ip_address: str


def _matmul(left: Matrix3, right: Matrix3) -> Matrix3:
    """计算两个 3x3 矩阵的乘积."""
    return tuple(
        tuple(
            sum(left[row][index] * right[index][column] for index in range(3))
            for column in range(3)
        )
        for row in range(3)
    )


def _matvec(
    matrix: Matrix3,
    vector: tuple[float, float, float],
) -> tuple[float, float, float]:
    """计算 3x3 矩阵与三维向量的乘积."""
    return tuple(
        sum(matrix[row][index] * vector[index] for index in range(3))
        for row in range(3)
    )


def rotation_from_rpy_deg(
    rx_deg: float,
    ry_deg: float,
    rz_deg: float,
) -> Matrix3:
    """按 Rz(rz)·Ry(ry)·Rx(rx) 约定生成旋转矩阵."""
    rx = math.radians(rx_deg)
    ry = math.radians(ry_deg)
    rz = math.radians(rz_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    rotation_x = ((1.0, 0.0, 0.0), (0.0, cx, -sx), (0.0, sx, cx))
    rotation_y = ((cy, 0.0, sy), (0.0, 1.0, 0.0), (-sy, 0.0, cy))
    rotation_z = ((cz, -sz, 0.0), (sz, cz, 0.0), (0.0, 0.0, 1.0))
    return _matmul(rotation_z, _matmul(rotation_y, rotation_x))


SUCTION_DOWN_ROTATION = rotation_from_rpy_deg(*SUCTION_DOWN_RPY_DEG)


def _require_finite(value: float, name: str) -> float:
    """拒绝非有限数值."""
    converted = float(value)
    if not math.isfinite(converted):
        raise GotoAboveError(f'{name} 必须是有限数值')
    return converted


def compute_above_pose(
    target: Point3D,
    clearance_m: float = DEFAULT_CLEARANCE_M,
    suction_length_m: float = DEFAULT_SUCTION_LENGTH_M,
) -> ArmPose:
    """计算吸盘尖端位于目标点上方 clearance_m 时的法兰位姿."""
    target_x = _require_finite(target.x_m, 'target.x')
    target_y = _require_finite(target.y_m, 'target.y')
    target_z = _require_finite(target.z_m, 'target.z')
    clearance = _require_finite(clearance_m, 'clearance')
    suction_length = _require_finite(suction_length_m, 'suction_length')
    if clearance < 0.0:
        raise GotoAboveError('clearance 不能小于 0')
    if suction_length <= 0.0:
        raise GotoAboveError('suction_length 必须大于 0')

    tip_above_x = target_x
    tip_above_y = target_y
    tip_above_z = target_z + clearance

    tool_offset_x, tool_offset_y, tool_offset_z = _matvec(
        SUCTION_DOWN_ROTATION,
        (0.0, 0.0, suction_length),
    )
    rx_deg, ry_deg, rz_deg = SUCTION_DOWN_RPY_DEG
    return ArmPose(
        x_m=tip_above_x - tool_offset_x,
        y_m=tip_above_y - tool_offset_y,
        z_m=tip_above_z - tool_offset_z,
        rx_deg=rx_deg,
        ry_deg=ry_deg,
        rz_deg=rz_deg,
    )


def load_arm_control_config(
    site_config: Path,
    command_override: str | None = None,
    brand_override: str | None = None,
    ip_override: str | None = None,
) -> ArmControlConfig:
    """从站点 YAML 的 robot 段读取 arm_control 参数."""
    try:
        content = Path(site_config).read_text(encoding='utf-8')
        document = yaml.safe_load(content)
    except OSError as exc:
        raise GotoAboveError(f'无法读取站点配置 {site_config}: {exc}') from exc
    except yaml.YAMLError as exc:
        raise GotoAboveError(f'站点配置不是合法 YAML: {exc}') from exc
    if not isinstance(document, dict):
        raise GotoAboveError('站点配置根节点必须是映射')
    robot = document.get('robot')
    if not isinstance(robot, dict):
        raise GotoAboveError('站点配置缺少 robot 段')

    command = command_override
    if command is None:
        command = robot.get('arm_control_command')
    brand = brand_override
    if brand is None:
        brand = robot.get('arm_brand')
    ip_address = ip_override
    if ip_address is None:
        ip_address = robot.get('arm_ip')

    if not isinstance(command, str) or not command.strip():
        raise GotoAboveError('robot.arm_control_command 为空')
    if not isinstance(brand, str) or not brand.strip():
        raise GotoAboveError('robot.arm_brand 为空')
    if not isinstance(ip_address, str) or not ip_address.strip():
        raise GotoAboveError('robot.arm_ip 为空')
    return ArmControlConfig(
        command=command.strip(),
        brand=brand.strip(),
        ip_address=ip_address.strip(),
    )


def build_arm_control_argv(
    config: ArmControlConfig,
    pose: ArmPose,
) -> list[str]:
    """构造一次低速 MoveJ 的外部命令，位置转换为毫米、角度保持度."""
    return [
        config.command,
        config.brand,
        config.ip_address,
        f'{pose.x_m * 1000.0:.3f}',
        f'{pose.y_m * 1000.0:.3f}',
        f'{pose.z_m * 1000.0:.3f}',
        f'{pose.rx_deg:.3f}',
        f'{pose.ry_deg:.3f}',
        f'{pose.rz_deg:.3f}',
        '--joint',
    ]


def _run_process(argv: list[str], timeout_sec: float) -> tuple[int, str]:
    """启动外部控制命令并返回退出码和合并输出."""
    try:
        completed = subprocess.run(
            argv,
            capture_output=True,
            text=True,
            timeout=timeout_sec,
            check=False,
        )
    except OSError as exc:
        raise GotoAboveError(f'无法启动 arm_control: {exc}') from exc
    except subprocess.TimeoutExpired as exc:
        raise GotoAboveError(f'arm_control 执行超时: {exc}') from exc
    output = '\n'.join(
        part for part in (completed.stdout, completed.stderr) if part
    ).strip()
    if output:
        print(output, flush=True)
    return completed.returncode, output


def run_arm_control(
    config: ArmControlConfig,
    pose: ArmPose,
    timeout_sec: float = 60.0,
    runner=_run_process,
) -> str:
    """执行一次机械臂定位并检查输出是否真正到位."""
    argv = build_arm_control_argv(config, pose)
    returncode, output = runner(argv, timeout_sec)
    if returncode != 0:
        raise GotoAboveError(
            f'arm_control 返回码 {returncode}: {output or "无输出"}'
        )
    for marker in ARM_FAILURE_MARKERS:
        if marker in output:
            raise GotoAboveError(f'arm_control 报告失败: {marker}')
    if '[到位后位姿]' not in output:
        raise GotoAboveError('arm_control 未报告到位位姿')
    return output


def _parse_args(argv: Sequence[str] | None) -> argparse.Namespace:
    """解析最小定位命令参数."""
    parser = argparse.ArgumentParser(
        description='定位到 base_link 给定坐标点的上方（默认仅干跑）',
    )
    parser.add_argument('--x', type=float, required=True, help='目标点 x，单位米')
    parser.add_argument('--y', type=float, required=True, help='目标点 y，单位米')
    parser.add_argument('--z', type=float, required=True, help='目标点 z，单位米')
    parser.add_argument(
        '--clearance',
        type=float,
        default=DEFAULT_CLEARANCE_M,
        help='吸盘尖端相对目标点的上方距离，单位米',
    )
    parser.add_argument(
        '--suction-length',
        type=float,
        default=DEFAULT_SUCTION_LENGTH_M,
        help='法兰面到吸盘尖端的长度，单位米',
    )
    parser.add_argument(
        '--site-config',
        type=Path,
        default=DEFAULT_SITE_CONFIG,
        help='包含 robot 段的站点配置 YAML',
    )
    parser.add_argument('--arm-control', help='覆盖站点配置中的 arm_control 命令')
    parser.add_argument('--arm-brand', help='覆盖站点配置中的机械臂品牌')
    parser.add_argument('--arm-ip', help='覆盖站点配置中的控制器 IP')
    parser.add_argument(
        '--timeout',
        type=float,
        default=60.0,
        help='外部 arm_control 执行超时，单位秒',
    )
    parser.add_argument(
        '--execute',
        action='store_true',
        help='真正连接机械臂并执行一次低速 MoveJ；不传时只干跑',
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    """运行最小定位入口."""
    args = _parse_args(argv)
    try:
        target = Point3D(args.x, args.y, args.z)
        pose = compute_above_pose(
            target,
            clearance_m=args.clearance,
            suction_length_m=args.suction_length,
        )
        config = load_arm_control_config(
            args.site_config,
            command_override=args.arm_control,
            brand_override=args.arm_brand,
            ip_override=args.arm_ip,
        )
        command_argv = build_arm_control_argv(config, pose)
    except GotoAboveError as exc:
        print(f'错误: {exc}', file=sys.stderr)
        return 2

    print(
        '目标点(base_link): '
        f'({target.x_m:.3f}, {target.y_m:.3f}, {target.z_m:.3f}) m'
    )
    print(
        '法兰目标: '
        f'({pose.x_m:.3f}, {pose.y_m:.3f}, {pose.z_m:.3f}) m, '
        f'RPY=({pose.rx_deg:.1f}, {pose.ry_deg:.1f}, {pose.rz_deg:.1f}) deg'
    )
    print(
        'arm_control 命令: '
        + ' '.join(shlex.quote(part) for part in command_argv)
    )
    if not args.execute:
        print('未传 --execute：仅干跑，未连接机械臂。')
        return 0

    print('即将连接机械臂并使能，执行一次低速 MoveJ。请确认现场清场、急停可触及。')
    try:
        run_arm_control(config, pose, timeout_sec=args.timeout)
    except GotoAboveError as exc:
        print(f'错误: {exc}', file=sys.stderr)
        return 1
    print('定位到目标上方完成。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
