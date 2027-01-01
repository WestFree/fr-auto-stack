"""验证最小定位流程的坐标换算、命令构造和失败检测."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from fr_auto_stack_task.goto_above import (
    ArmControlConfig,
    ArmPose,
    GotoAboveError,
    Point3D,
    SUCTION_DOWN_ROTATION,
    build_arm_control_argv,
    compute_above_pose,
    load_arm_control_config,
    main,
    run_arm_control,
)


def test_above_pose_matches_example() -> None:
    """给定顶面点应抬高安全距离和吸盘长度."""
    pose = compute_above_pose(Point3D(0.50, -0.20, 0.30))
    assert pose.x_m == pytest.approx(0.50)
    assert pose.y_m == pytest.approx(-0.20)
    assert pose.z_m == pytest.approx(0.588)
    assert pose.rx_deg == pytest.approx(180.0)
    assert pose.ry_deg == pytest.approx(0.0)
    assert pose.rz_deg == pytest.approx(-90.0)


def test_suction_orientation_points_down() -> None:
    """法兰局部 +z 轴应指向 base_link 的 -z 方向."""
    tool_z_x = SUCTION_DOWN_ROTATION[0][2]
    tool_z_y = SUCTION_DOWN_ROTATION[1][2]
    tool_z_z = SUCTION_DOWN_ROTATION[2][2]
    assert tool_z_x == pytest.approx(0.0, abs=1e-12)
    assert tool_z_y == pytest.approx(0.0, abs=1e-12)
    assert tool_z_z == pytest.approx(-1.0)


def test_zero_clearance_and_custom_value() -> None:
    """可显式指定安全高度和吸盘长度."""
    zero_clearance = compute_above_pose(
        Point3D(0.1, 0.2, 0.3),
        clearance_m=0.0,
        suction_length_m=0.188,
    )
    assert zero_clearance.z_m == pytest.approx(0.488)
    custom = compute_above_pose(
        Point3D(0.1, 0.2, 0.3),
        clearance_m=0.05,
        suction_length_m=0.20,
    )
    assert custom.z_m == pytest.approx(0.55)


def test_rejects_invalid_numeric_inputs() -> None:
    """非法数值应直接拒绝."""
    with pytest.raises(GotoAboveError):
        compute_above_pose(Point3D(math.nan, 0.0, 0.0))
    with pytest.raises(GotoAboveError):
        compute_above_pose(Point3D(0.0, 0.0, 0.0), clearance_m=-0.01)
    with pytest.raises(GotoAboveError):
        compute_above_pose(Point3D(0.0, 0.0, 0.0), suction_length_m=0.0)


def test_build_arm_control_command_units() -> None:
    """位置应由米转为毫米并使用角度值."""
    config = ArmControlConfig(
        command='/opt/arm/run_arm_control.sh',
        brand='fairino',
        ip_address='127.0.0.1',
    )
    pose = ArmPose(0.5, -0.2, 0.588, 180.0, 0.0, -90.0)
    argv = build_arm_control_argv(config, pose)
    assert argv == [
        '/opt/arm/run_arm_control.sh',
        'fairino',
        '127.0.0.1',
        '500.000',
        '-200.000',
        '588.000',
        '180.000',
        '0.000',
        '-90.000',
        '--joint',
    ]


def test_load_arm_control_config(tmp_path: Path) -> None:
    """读取 robot 段并支持命令行覆盖."""
    config_path = tmp_path / 'site.yaml'
    config_path.write_text(
        'robot:\n'
        '  arm_control_command: /opt/arm/run.sh\n'
        '  arm_brand: fairino\n'
        '  arm_ip: 127.0.0.1\n',
        encoding='utf-8',
    )
    config = load_arm_control_config(config_path)
    assert config.command == '/opt/arm/run.sh'
    assert config.brand == 'fairino'
    assert config.ip_address == '127.0.0.1'

    override = load_arm_control_config(
        config_path,
        command_override='/tmp/fake.sh',
        ip_override='127.0.0.1',
    )
    assert override.command == '/tmp/fake.sh'
    assert override.ip_address == '127.0.0.1'


def test_load_arm_control_config_rejects_missing_fields(
    tmp_path: Path,
) -> None:
    """缺少必填字段时应报错."""
    config_path = tmp_path / 'site.yaml'
    config_path.write_text(
        'robot:\n'
        '  arm_control_command: /opt/arm/run.sh\n'
        '  arm_brand: fairino\n',
        encoding='utf-8',
    )
    with pytest.raises(GotoAboveError):
        load_arm_control_config(config_path)


def test_run_arm_control_checks_failure_and_arrival() -> None:
    """外部命令返回 0 时仍需检查失败标记和到位记录."""
    config = ArmControlConfig('run.sh', 'fairino', '127.0.0.1')
    pose = ArmPose(0.5, -0.2, 0.588, 180.0, 0.0, -90.0)

    def success_runner(argv, timeout_sec):
        assert argv[-1] == '--joint'
        assert timeout_sec == 10.0
        return 0, '[到位后位姿]: (500.0, -200.0, 588.0, 180.0, 0.0, -90.0)'

    output = run_arm_control(
        config,
        pose,
        timeout_sec=10.0,
        runner=success_runner,
    )
    assert '[到位后位姿]' in output

    def failure_runner(argv, timeout_sec):
        return 0, '[到位后位姿]\n运动指令失败'

    with pytest.raises(GotoAboveError, match='运动指令失败'):
        run_arm_control(config, pose, runner=failure_runner)

    def missing_arrival_runner(argv, timeout_sec):
        return 0, 'READY'

    with pytest.raises(GotoAboveError, match='未报告到位位姿'):
        run_arm_control(config, pose, runner=missing_arrival_runner)


def test_dry_run_does_not_call_robot(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """默认干跑只打印计算和命令."""
    config_path = tmp_path / 'site.yaml'
    config_path.write_text(
        'robot:\n'
        '  arm_control_command: /opt/arm/run.sh\n'
        '  arm_brand: fairino\n'
        '  arm_ip: 127.0.0.1\n',
        encoding='utf-8',
    )
    result = main(
        [
            '--x', '0.50',
            '--y', '-0.20',
            '--z', '0.30',
            '--site-config', str(config_path),
        ]
    )
    captured = capsys.readouterr().out
    assert result == 0
    assert '588.000' in captured
    assert '--joint' in captured
    assert '未连接机械臂' in captured
