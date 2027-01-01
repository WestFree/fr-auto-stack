"""验证夹爪接口、刚体变换和离线搬运状态机。"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from fr_auto_stack_task.gripper_interface import (
    FairinoToolDOGripper,
    FakeGripperBackend,
    GripperBackendError,
    GripperCommandState,
)
from fr_auto_stack_task.gripper_pick_place_demo import (
    main as demo_main,
    placeholder_flange_tcp_transform,
)
from fr_auto_stack_task.gripper_task import (
    EXECUTION_PHASES,
    RecordingMotionBackend,
    RigidTransform,
    TaskParameters,
    TaskValidationError,
    build_phase_targets,
    run_pick_place,
    top_down_rotation,
)


def _identity_sleep(_: float) -> None:
    """供测试使用的无等待 sleep。"""


def _grasp_pose() -> RigidTransform:
    """构造离线测试抓取 TCP 位姿。"""
    return RigidTransform.from_position_rotation(
        [0.40, -0.20, 0.25],
        top_down_rotation(),
    )


def _place_pose() -> RigidTransform:
    """构造离线测试放置 TCP 位姿。"""
    return RigidTransform.from_position_rotation(
        [0.40, 0.20, 0.25],
        top_down_rotation(),
    )


class FakeRpc:
    """记录驱动脉冲请求并支持指定调用失败。"""

    def __init__(self, fail_on_call: int | None = None) -> None:
        """初始化假 RPC。"""
        self.calls: list[tuple[int, int]] = []
        self.fail_on_call = fail_on_call

    def pulse(self, channel: int, duration_ms: int) -> int:
        """模拟驱动完成脉冲和输出清零。"""
        self.calls.append((channel, duration_ms))
        if self.fail_on_call == len(self.calls):
            return -1
        return 0


def test_rigid_transform_inverse_compose_and_angle() -> None:
    """逆变换、组合和旋转角应符合刚体变换公式。"""
    cosine = math.cos(math.pi / 2.0)
    sine = math.sin(math.pi / 2.0)
    transform = RigidTransform(
        np.array(
            [
                [cosine, -sine, 0.0],
                [sine, cosine, 0.0],
                [0.0, 0.0, 1.0],
            ],
        ),
        np.array([0.1, 0.2, 0.3]),
    )
    identity = transform.compose(transform.inverse())
    assert np.allclose(identity.rotation, np.eye(3), atol=1e-9)
    assert np.allclose(identity.translation, np.zeros(3), atol=1e-9)
    transformed = transform.apply_point([1.0, 0.0, 0.0])
    assert transformed == pytest.approx([0.1, 1.2, 0.3], abs=1e-9)
    assert transform.rotation_angle_deg(transform) == pytest.approx(
        0.0,
        abs=1e-6,
    )


def test_rigid_transform_rejects_invalid_rotation_or_nan() -> None:
    """非法旋转、镜像矩阵和 NaN 必须被拒绝。"""
    with pytest.raises(TaskValidationError):
        RigidTransform(np.eye(3) * 2.0, np.zeros(3))
    with pytest.raises(TaskValidationError):
        RigidTransform(np.diag([1.0, 1.0, -1.0]), np.zeros(3))
    with pytest.raises(TaskValidationError):
        RigidTransform(np.eye(3), np.array([math.nan, 0.0, 0.0]))


def test_fake_gripper_events_and_failure_modes() -> None:
    """假夹爪应记录开合事件，并支持返回 False 与抛异常两种失败。"""
    gripper = FakeGripperBackend(
        open_time_s=0.0,
        close_time_s=0.0,
        timing_placeholder=True,
        sleep_fn=_identity_sleep,
    )
    assert gripper.open()
    assert gripper.close()
    assert gripper.open()
    assert [event.command for event in gripper.events] == [
        'open',
        'close',
        'open',
    ]
    assert gripper.commanded_state() == GripperCommandState.OPEN
    assert gripper.timing_placeholder()

    failing = FakeGripperBackend(
        open_time_s=0.0,
        close_time_s=0.0,
        sleep_fn=_identity_sleep,
        fail_on_command='close',
    )
    assert failing.open()
    assert not failing.close()
    assert failing.commanded_state() == GripperCommandState.FAULT

    raising = FakeGripperBackend(
        open_time_s=0.0,
        close_time_s=0.0,
        sleep_fn=_identity_sleep,
        fail_on_command='open',
        fail_mode='raise',
    )
    with pytest.raises(GripperBackendError):
        raising.open()


def test_fairino_tool_do_pulse_and_settle() -> None:
    """按方向发送标定脉宽，驱动完成清零后另行等待机械稳定。"""
    rpc = FakeRpc()
    waits = []
    gripper = FairinoToolDOGripper(
        rpc,
        open_time_s=0.2,
        close_time_s=0.3,
        open_pulse_ms=17,
        close_pulse_ms=29,
        sleep_fn=lambda seconds: waits.append((len(rpc.calls), seconds)),
    )
    assert gripper.open()
    assert gripper.close()
    assert gripper.open()
    assert rpc.calls == [(0, 17), (1, 29), (0, 17)]
    assert waits == [(1, 0.2), (2, 0.3), (3, 0.2)]
    assert gripper.commanded_state() == GripperCommandState.OPEN


def test_fairino_pulse_failure_does_not_reenergize_previous_direction() -> None:
    """换向失败时只记录故障，夹爪后端不再补发上一次动作。"""
    rpc = FakeRpc(fail_on_call=2)
    gripper = FairinoToolDOGripper(
        rpc,
        open_time_s=0.0,
        close_time_s=0.0,
        open_pulse_ms=17,
        close_pulse_ms=29,
        sleep_fn=_identity_sleep,
    )
    assert gripper.close()
    assert not gripper.open()
    assert rpc.calls == [(1, 29), (0, 17)]
    assert gripper.commanded_state() == GripperCommandState.FAULT


def test_fairino_rejects_uncalibrated_pulse() -> None:
    """脉宽留空时无法构造真实夹爪后端。"""
    rpc = FakeRpc()
    with pytest.raises(ValueError, match='脉宽'):
        FairinoToolDOGripper(rpc, 0.0, 0.0, open_pulse_ms=0, close_pulse_ms=29)
    assert not rpc.calls


def test_run_pick_place_success_sequence_and_counts() -> None:
    """成功流程应严格完成 8 阶段，夹爪事件为 open-close-open。"""
    gripper = FakeGripperBackend(
        open_time_s=0.0,
        close_time_s=0.0,
        sleep_fn=_identity_sleep,
    )
    motion = RecordingMotionBackend()
    result = run_pick_place(
        _grasp_pose(),
        _place_pose(),
        placeholder_flange_tcp_transform(),
        TaskParameters(),
        gripper,
        motion,
        transform_placeholder=True,
    )
    assert result.success
    assert result.status == 'completed'
    assert result.executed_phases == EXECUTION_PHASES
    assert [event.command for event in result.gripper_events] == [
        'open',
        'close',
        'open',
    ]
    assert [event.phase for event in result.gripper_events] == [
        'idle',
        'closing_gripper',
        'opening_gripper',
    ]
    assert result.final_commanded_state == 'open'
    assert result.confirmed_state == 'unconfirmed'
    assert result.simulated_placed_count == 1
    assert result.real_placed_count == 0
    assert result.transform_placeholder is True
    assert result.timing_placeholder is True
    assert len(result.records) == 9
    assert [record.phase for record in result.records[1:]] == list(
        EXECUTION_PHASES,
    )
    assert [move.phase for move in motion.moves] == [
        'approaching_above',
        'descending_to_grasp',
        'lifting',
        'transporting',
        'descending_to_place',
        'retreating',
    ]
    approach = motion.moves[0].target_flange_pose
    assert approach.position_m == pytest.approx(
        [0.40, -0.20, 0.525],
        abs=1e-9,
    )


def test_tcp_to_flange_uses_rotation_and_translation() -> None:
    """TCP 到法兰转换必须同时考虑旋转和平移。"""
    angle = math.pi / 2.0
    transform_flange_tcp = RigidTransform(
        np.array(
            [
                [math.cos(angle), -math.sin(angle), 0.0],
                [math.sin(angle), math.cos(angle), 0.0],
                [0.0, 0.0, 1.0],
            ],
        ),
        np.array([0.0, 0.0, 0.175]),
    )
    motion = RecordingMotionBackend()
    result = run_pick_place(
        _grasp_pose(),
        _place_pose(),
        transform_flange_tcp,
        TaskParameters(),
        FakeGripperBackend(
            open_time_s=0.0,
            close_time_s=0.0,
            sleep_fn=_identity_sleep,
        ),
        motion,
    )
    assert result.success
    expected = _grasp_pose().compose(transform_flange_tcp.inverse())
    actual = motion.moves[1].target_flange_pose
    assert np.allclose(actual.rotation, expected.rotation, atol=1e-9)
    assert np.allclose(actual.translation, expected.translation, atol=1e-9)


@pytest.mark.parametrize(
    'failed_phase',
    EXECUTION_PHASES,
)
def test_each_phase_failure_aborts_and_follows_safety_policy(
    failed_phase: str,
) -> None:
    """8 个阶段逐一注入失败，均应停止且不自动张开已闭合夹爪。"""
    if failed_phase == 'closing_gripper':
        gripper = FakeGripperBackend(
            open_time_s=0.0,
            close_time_s=0.0,
            sleep_fn=_identity_sleep,
            fail_on_command='close',
        )
    elif failed_phase == 'opening_gripper':
        gripper = FakeGripperBackend(
            open_time_s=0.0,
            close_time_s=0.0,
            sleep_fn=_identity_sleep,
            fail_on_command='open',
            fail_on_command_index=2,
        )
    else:
        gripper = FakeGripperBackend(
            open_time_s=0.0,
            close_time_s=0.0,
            sleep_fn=_identity_sleep,
        )
    motion = RecordingMotionBackend(
        fail_at_phase=(
            failed_phase
            if failed_phase not in ('closing_gripper', 'opening_gripper')
            else None
        ),
    )
    result = run_pick_place(
        _grasp_pose(),
        _place_pose(),
        placeholder_flange_tcp_transform(),
        TaskParameters(),
        gripper,
        motion,
    )
    failed_index = EXECUTION_PHASES.index(failed_phase)
    assert not result.success
    assert result.status == 'aborted'
    assert result.failed_phase == failed_phase
    assert result.executed_phases == EXECUTION_PHASES[:failed_index]
    assert result.simulated_placed_count == 0
    assert result.real_placed_count == 0
    assert result.confirmed_state == 'unconfirmed'
    record_phases = [record.phase for record in result.records]
    assert record_phases[-1] == failed_phase
    assert all(
        phase not in record_phases
        for phase in EXECUTION_PHASES[failed_index + 1:]
    )
    if failed_phase in (
        'lifting',
        'transporting',
        'descending_to_place',
    ):
        assert result.final_commanded_state == 'closed'
        commands = [event.command for event in result.gripper_events]
        assert commands == ['open', 'close']
    elif failed_phase == 'closing_gripper':
        assert result.final_commanded_state == 'fault'
    elif failed_phase == 'opening_gripper':
        assert result.final_commanded_state == 'fault'
    else:
        assert result.final_commanded_state == 'open'


def test_gripper_timeout_is_mapped_to_explicit_error_code() -> None:
    """夹爪等待超时应映射为 GRIPPER_TIMEOUT 并中止后续阶段。"""
    gripper = FakeGripperBackend(
        open_time_s=0.0,
        close_time_s=0.0,
        sleep_fn=_identity_sleep,
        fail_on_command='close',
        fail_mode='timeout',
    )
    result = run_pick_place(
        _grasp_pose(),
        _place_pose(),
        placeholder_flange_tcp_transform(),
        TaskParameters(),
        gripper,
        RecordingMotionBackend(),
    )
    assert not result.success
    assert result.status == 'aborted'
    assert result.failed_phase == 'closing_gripper'
    assert result.error_code == 'GRIPPER_TIMEOUT'
    assert result.final_commanded_state == 'fault'
    assert result.executed_phases == EXECUTION_PHASES[:2]


def test_cancel_after_close_does_not_reopen() -> None:
    """闭合后收到取消请求应保持闭合，不能自动张开。"""
    cancel_state = {'cancel': False}

    class CancelAfterCloseGripper(FakeGripperBackend):
        """在闭合成功后触发取消标志的测试夹爪。"""

        def close(self) -> bool:
            """闭合后通知任务取消。"""
            result = super().close()
            cancel_state['cancel'] = True
            return result

    gripper = CancelAfterCloseGripper(
        open_time_s=0.0,
        close_time_s=0.0,
        sleep_fn=_identity_sleep,
    )
    result = run_pick_place(
        _grasp_pose(),
        _place_pose(),
        placeholder_flange_tcp_transform(),
        TaskParameters(),
        gripper,
        RecordingMotionBackend(),
        cancel_requested=lambda: cancel_state['cancel'],
    )
    assert not result.success
    assert result.error_code == 'TASK_CANCELLED'
    assert result.failed_phase == 'lifting'
    assert result.final_commanded_state == 'closed'
    assert [event.command for event in result.gripper_events] == [
        'open',
        'close',
    ]


def test_invalid_targets_rejected_before_any_action() -> None:
    """NaN、超出工作空间和低于安全高度的目标应在动作前被拒绝。"""
    with pytest.raises(TaskValidationError):
        RigidTransform.from_position_rotation(
            [math.nan, 0.0, 0.25],
            top_down_rotation(),
        )
    invalid_cases = [
        (
            RigidTransform.from_position_rotation(
                [0.40, -0.20, 0.01],
                top_down_rotation(),
            ),
            _place_pose(),
        ),
        (
            _grasp_pose(),
            RigidTransform.from_position_rotation(
                [0.40, 0.20, 0.01],
                top_down_rotation(),
            ),
        ),
        (
            RigidTransform.from_position_rotation(
                [1.00, 0.0, 0.25],
                top_down_rotation(),
            ),
            _place_pose(),
        ),
    ]
    for bad_grasp_pose, bad_place_pose in invalid_cases:
        motion = RecordingMotionBackend()
        gripper = FakeGripperBackend(
            open_time_s=0.0,
            close_time_s=0.0,
            sleep_fn=_identity_sleep,
        )
        with pytest.raises(TaskValidationError):
            run_pick_place(
                bad_grasp_pose,
                bad_place_pose,
                placeholder_flange_tcp_transform(),
                TaskParameters(),
                gripper,
                motion,
            )
        assert motion.moves == ()
        assert gripper.events == ()


def test_motion_failure_codes_are_mapped() -> None:
    """运动后端异常应映射为明确错误码。"""
    for mode, code in (
        ('unreachable', 'UNREACHABLE'),
        ('invalid', 'INVALID_TARGET'),
        ('timeout', 'MOTION_TIMEOUT'),
    ):
        result = run_pick_place(
            _grasp_pose(),
            _place_pose(),
            placeholder_flange_tcp_transform(),
            TaskParameters(),
            FakeGripperBackend(
                open_time_s=0.0,
                close_time_s=0.0,
                sleep_fn=_identity_sleep,
            ),
            RecordingMotionBackend(
                fail_at_phase='approaching_above',
                failure_mode=mode,
            ),
        )
        assert not result.success
        assert result.error_code == code


def test_demo_cli_failure_writes_placeholder_flags(
    tmp_path: Path,
) -> None:
    """离线演练命令行应支持阶段失败注入并写出占位标记。"""
    output = tmp_path / 'demo.json'
    code = demo_main(
        [
            '--open-time', '0',
            '--close-time', '0',
            '--fail-at', 'lifting',
            '--output', str(output),
        ],
    )
    assert code == 1
    payload = json.loads(output.read_text(encoding='utf-8'))
    assert payload['status'] == 'aborted'
    assert payload['failed_phase'] == 'lifting'
    assert payload['transform_placeholder'] is True
    assert payload['timing_placeholder'] is True
    assert payload['final_commanded_state'] == 'closed'
    assert [event['command'] for event in payload['gripper_events']] == [
        'open',
        'close',
    ]


def test_retreat_moves_up_and_inward_toward_base() -> None:
    """退避目标同时包含抬升与朝基座方向的水平收回."""
    grasp = RigidTransform.from_position_rotation(
        [0.40, 0.20, 0.25], top_down_rotation(),
    )
    place = RigidTransform.from_position_rotation(
        [0.40, 0.30, 0.25], top_down_rotation(),
    )
    targets = build_phase_targets(
        grasp, place,
        TaskParameters(retreat_height_m=0.20, retreat_inward_m=0.10),
    )
    retreat = targets['retreating'].translation
    assert retreat == pytest.approx(
        place.translation + np.array([-0.08, -0.06, 0.20]),
    )
    assert targets['retreating'].rotation == pytest.approx(place.rotation)
    with pytest.raises(TaskValidationError):
        TaskParameters(retreat_inward_m=-0.01)
