"""外部 arm_control 进程协议测试，使用假脚本且不连接硬件."""

import stat

import pytest

from fr_auto_stack_calibration.robot_client import (
    RobotClientError,
    RobotPoseClient,
)


def _write_fake_server(tmp_path):
    """创建模拟 READY/POSE/END 协议的假 arm_control."""
    script = tmp_path / 'fake_arm_control.py'
    script.write_text(
        '#!/usr/bin/env python3\n'
        'import sys\n'
        'print("fake connecting", flush=True)\n'
        'print("拖动示教: ✅ 已开启(可手拖)", flush=True)\n'
        'print("READY", flush=True)\n'
        'for line in sys.stdin:\n'
        '    if line.strip() == "--pose":\n'
        '        print("POSE 100 -200 300 0 0 90", flush=True)\n'
        '        print("END", flush=True)\n',
        encoding='utf-8',
    )
    script.chmod(script.stat().st_mode | stat.S_IXUSR)
    return script


def test_client_starts_reads_pose_and_closes(tmp_path):
    """假进程应完成 READY、POSE、END 并正常回收."""
    script = _write_fake_server(tmp_path)
    client = RobotPoseClient(
        command=str(script),
        brand='fairino',
        ip_address='192.0.2.1',
        use_drag_teach=True,
        startup_timeout_sec=2.0,
        pose_timeout_sec=2.0,
    )

    client.start()
    try:
        assert client.is_running
        pose = client.read_pose()
        assert pose.position_m == pytest.approx([0.1, -0.2, 0.3])
    finally:
        client.close()

    assert not client.is_running


def test_client_reports_missing_executable():
    """无法启动外部命令时应抛出明确异常."""
    client = RobotPoseClient(
        command='/nonexistent/arm_control',
        brand='fairino',
        ip_address='192.0.2.1',
        startup_timeout_sec=1.0,
        pose_timeout_sec=1.0,
    )

    with pytest.raises(RobotClientError):
        client.start()


def test_client_rejects_unconfirmed_drag_teach(tmp_path):
    """开启拖动示教失败时即使收到 READY 也必须拒绝启动."""
    script = tmp_path / 'fake_failed_drag_teach.py'
    script.write_text(
        '#!/usr/bin/env python3\n'
        'print("拖动示教: ❌ 失败", flush=True)\n'
        'print("READY", flush=True)\n'
        'for line in sys.stdin:\n'
        '    pass\n',
        encoding='utf-8',
    )
    script.chmod(script.stat().st_mode | stat.S_IXUSR)
    client = RobotPoseClient(
        command=str(script),
        brand='fairino',
        ip_address='192.0.2.1',
        use_drag_teach=True,
        startup_timeout_sec=2.0,
        pose_timeout_sec=2.0,
    )

    with pytest.raises(RobotClientError, match='拖动示教'):
        client.start()

    assert not client.is_running
