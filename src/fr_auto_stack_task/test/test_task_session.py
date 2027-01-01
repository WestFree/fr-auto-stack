"""验证纯 Python 任务会话的校验、反馈、取消和错误码映射."""

from __future__ import annotations

import json
import threading

import pytest

from fr_auto_stack_task.gripper_interface import FakeGripperBackend
from fr_auto_stack_task.gripper_task import (
    EXECUTION_PHASES,
    HOVER_TRIAL_PHASES,
    RecordingMotionBackend,
    top_down_rotation,
)
from fr_auto_stack_task.task_session import (
    ERROR_CANCELLED,
    ERROR_EXECUTION_FAILED,
    ERROR_INTERNAL_ERROR,
    ERROR_INVALID_GOAL,
    ERROR_INVALID_OBSERVATION,
    ERROR_NO_OBJECTS,
    ERROR_PLANNING_FAILED,
    ERROR_STALE_DETECTION,
    ERROR_TIMEOUT,
    ERROR_WORKSPACE_VIOLATION,
    TASK_OK,
    TaskSessionConfig,
    TaskSessionError,
    map_task_error,
    map_vision_error,
    plan_targets,
    run_dry_run,
    run_fake_task,
    validate_goal_request,
)
from fr_auto_stack_task.vision_target_planner import (
    DetectionArraySnapshot,
    DetectionSnapshot,
    VisionTargetError,
)


NOW_S = 1_800_000_000.0


def _no_sleep(_: float) -> None:
    """测试中跳过等待."""


def _object(**overrides: object) -> DetectionSnapshot:
    """构造合法单瓶检测对象并允许测试覆盖字段."""
    values = {
        'frame_id': 'base_link',
        'stamp_s': NOW_S - 0.1,
        'object_id': 'bottle-0',
        'class_name': 'bottle',
        'position_m': (0.40, -0.20, 0.28),
        'orientation_xyzw': (0.0, 0.0, 0.0, 1.0),
        'size_m': (0.23, 0.06, 0.06),
        'confidence': 0.99,
    }
    values.update(overrides)
    return DetectionSnapshot(**values)


def _snapshot(
    objects: tuple[DetectionSnapshot, ...] | None = None,
    **overrides: object,
) -> DetectionArraySnapshot:
    """构造合法检测数组快照."""
    values = {
        'frame_id': 'base_link',
        'stamp_s': NOW_S - 0.1,
        'objects': (_object(),) if objects is None else objects,
    }
    values.update(overrides)
    return DetectionArraySnapshot(**values)


def _fast_config(**overrides: object) -> TaskSessionConfig:
    """构造测试用的零等待配置."""
    values = {
        'gripper_open_time_s': 0.0,
        'gripper_close_time_s': 0.0,
        'fake_phase_delay_s': 0.0,
    }
    values.update(overrides)
    return TaskSessionConfig(**values)


def _error_code(snapshot: DetectionArraySnapshot, **kwargs: object) -> str:
    """运行 dry-run 并返回错误码."""
    outcome = run_dry_run(
        snapshot,
        now_s=kwargs.pop('now_s', NOW_S),
        config=kwargs.pop('config', _fast_config()),
        **kwargs,
    )
    assert not outcome.success
    assert outcome.placed_count == 0
    return outcome.error_code


def test_validate_goal_request_accepts_only_single_target() -> None:
    """第一版只接受 target_count=1 和布尔 dry_run."""
    goal = validate_goal_request(1, True)
    assert goal.target_count == 1
    assert goal.dry_run is True
    assert goal.to_dict() == {'target_count': 1, 'dry_run': True}

    for target_count, dry_run in (
        (0, True),
        (2, True),
        (True, True),
        (1.0, True),
        ('1', True),
        (1, 1),
        (1, 'true'),
    ):
        with pytest.raises(TaskSessionError) as info:
            validate_goal_request(target_count, dry_run)
        assert info.value.code == ERROR_INVALID_GOAL


def test_vision_and_task_error_codes_are_mapped() -> None:
    """视觉和状态机错误码应映射为接口约定的 Result 错误码."""
    cases = (
        ('NO_TARGET', ERROR_NO_OBJECTS),
        ('TARGET_STALE', ERROR_STALE_DETECTION),
        ('OUT_OF_WORKSPACE', ERROR_WORKSPACE_VIOLATION),
        ('BELOW_SAFE_Z', ERROR_WORKSPACE_VIOLATION),
        ('LOW_CONFIDENCE', ERROR_INVALID_OBSERVATION),
        ('FRAME_MISMATCH', ERROR_INVALID_OBSERVATION),
        ('MULTIPLE_TARGETS', ERROR_INVALID_OBSERVATION),
        ('DETECTION_SCHEMA_INVALID', ERROR_INVALID_OBSERVATION),
        ('CONFIG_INVALID', ERROR_PLANNING_FAILED),
    )
    for source, expected in cases:
        code, message = map_vision_error(
            VisionTargetError(source, '测试消息'),
        )
        assert code == expected
        assert message == '测试消息'

    task_cases = (
        (None, TASK_OK),
        ('TASK_CANCELLED', ERROR_CANCELLED),
        ('MOTION_TIMEOUT', ERROR_TIMEOUT),
        ('GRIPPER_TIMEOUT', ERROR_TIMEOUT),
        ('UNREACHABLE', ERROR_PLANNING_FAILED),
        ('INVALID_TARGET', ERROR_PLANNING_FAILED),
        ('MOTION_FAILED', ERROR_EXECUTION_FAILED),
        ('GRIPPER_FAULT', ERROR_EXECUTION_FAILED),
        ('SOMETHING_ELSE', ERROR_INTERNAL_ERROR),
    )
    for source, expected in task_cases:
        assert map_task_error(source) == expected


def test_session_config_rejects_invalid_parameters() -> None:
    """非法会话参数应在构造配置时拒绝."""
    invalid_kwargs = (
        {'min_confidence': 1.1},
        {'min_confidence': float('nan')},
        {'approach_height_m': 0.0},
        {'lift_height_m': -0.1},
        {'retreat_height_m': float('inf')},
        {'retreat_inward_m': -0.01},
        {'workspace_radius_m': 0.0},
        {'min_safe_z_m': float('nan')},
        {'grasp_depth_below_detection_m': 0.0},
        {'bottle_diameter_m': float('-inf')},
        {'max_detection_age_s': 0.0},
        {'motion_timeout_s': 0.0},
        {'gripper_open_time_s': -1.0},
        {'fake_phase_delay_s': -0.1},
        {'place_position_m': (0.40, 0.20)},
        {'place_position_m': (0.40, 0.20, float('nan'))},
        {'place_position_m': 'abc'},
        {'target_class': '   '},
    )
    for kwargs in invalid_kwargs:
        with pytest.raises(TaskSessionError) as info:
            TaskSessionConfig(**kwargs)
        assert info.value.code == 'CONFIG_INVALID'


def test_config_properties_keep_expected_defaults() -> None:
    """会话配置应转换为步骤 027/031 所需参数结构."""
    config = TaskSessionConfig()
    vision = config.vision_config()
    params = config.task_parameters()
    assert vision.expected_frame == 'base_link'
    assert vision.target_class == 'bottle'
    assert vision.min_confidence == pytest.approx(0.9)
    assert vision.effective_grasp_depth_m == pytest.approx(0.030)
    assert params.approach_height_m == pytest.approx(0.10)
    assert params.workspace_radius_m == pytest.approx(0.85)
    assert json.loads(json.dumps(config.to_dict()))['place_position_m'] == [
        0.40,
        0.20,
        0.25,
    ]


def test_dry_run_success_emits_feedback_without_actions() -> None:
    """dry-run 只校验和规划，Feedback 顺序固定且无执行后端结果."""
    feedback = []
    outcome = run_dry_run(
        _snapshot(),
        now_s=NOW_S,
        config=_fast_config(),
        feedback_callback=feedback.append,
    )
    assert outcome.success is True
    assert outcome.placed_count == 1
    assert outcome.simulated_placed_count == 0
    assert outcome.real_placed_count == 0
    assert outcome.error_code == TASK_OK
    assert outcome.task_result is None
    assert outcome.plan is not None
    assert outcome.plan.grasp_tcp_base.position_m == pytest.approx(
        [0.40, -0.20, 0.25],
    )
    assert outcome.plan.grasp_tcp_base.rotation == pytest.approx(
        top_down_rotation(),
    )
    assert outcome.plan.place_tcp_base.position_m == pytest.approx(
        [0.40, 0.20, 0.25],
    )
    phases = [event.phase for event in outcome.feedback_events]
    assert phases == ['validating', 'planning', 'dry_run_complete']
    assert phases == [event.phase for event in feedback]
    assert [event.progress for event in outcome.feedback_events] == [
        0.0,
        0.0,
        1.0,
    ]
    for event in outcome.feedback_events:
        assert event.current_index == 0
        assert event.total == 1
    assert 'real_placed_count=0' in outcome.message
    payload = outcome.to_dict()
    assert payload['success'] is True
    assert payload['plan']['selected_object_id'] == 'bottle-0'
    assert json.loads(json.dumps(payload))['error_code'] == TASK_OK


@pytest.mark.parametrize(
    ('snapshot', 'expected_code'),
    (
        (
            _snapshot(
                stamp_s=NOW_S - 5.0,
                objects=(_object(stamp_s=NOW_S - 5.0),),
            ),
            ERROR_STALE_DETECTION,
        ),
        (_snapshot(objects=()), ERROR_NO_OBJECTS),
        (
            _snapshot(objects=(_object(), _object(object_id='bottle-1'))),
            ERROR_INVALID_OBSERVATION,
        ),
        (
            _snapshot(objects=(_object(class_name='carton'),)),
            ERROR_INVALID_OBSERVATION,
        ),
        (
            _snapshot(objects=(_object(confidence=0.5),)),
            ERROR_INVALID_OBSERVATION,
        ),
        (
            _snapshot(frame_id='camera_color_optical_frame'),
            ERROR_INVALID_OBSERVATION,
        ),
        (
            _snapshot(
                objects=(_object(position_m=(float('nan'), 0.0, 0.28)),),
            ),
            ERROR_INVALID_OBSERVATION,
        ),
        (
            _snapshot(objects=(_object(position_m=(0.90, 0.0, 0.30)),)),
            ERROR_WORKSPACE_VIOLATION,
        ),
        (
            _snapshot(objects=(_object(position_m=(0.40, 0.0, 0.04)),)),
            ERROR_WORKSPACE_VIOLATION,
        ),
    ),
)
def test_dry_run_rejects_invalid_observation(
    snapshot: DetectionArraySnapshot,
    expected_code: str,
) -> None:
    """非法视觉观测应映射到约定错误码且不产生成功阶段 Feedback."""
    feedback = []
    outcome = run_dry_run(
        snapshot,
        now_s=NOW_S,
        config=_fast_config(),
        feedback_callback=feedback.append,
    )
    assert outcome.success is False
    assert outcome.error_code == expected_code
    assert outcome.placed_count == 0
    assert outcome.task_result is None
    assert all(
        event.phase not in ('dry_run_complete', 'planning')
        for event in outcome.feedback_events
    )


def test_workspace_violation_from_phase_targets_is_mapped() -> None:
    """规划通过但接近高度越界时应返回 WORKSPACE_VIOLATION."""
    config = _fast_config(
        workspace_radius_m=0.65,
        place_position_m=(0.10, 0.0, 0.30),
    )
    snapshot = _snapshot(
        objects=(_object(position_m=(0.60, 0.0, 0.20)),),
    )
    feedback = []
    outcome = run_dry_run(
        snapshot,
        now_s=NOW_S,
        config=config,
        feedback_callback=feedback.append,
    )
    assert outcome.error_code == ERROR_WORKSPACE_VIOLATION
    assert [event.phase for event in outcome.feedback_events] == [
        'validating',
        'planning',
    ]
    assert outcome.placed_count == 0
    assert outcome.plan is None


def test_plan_targets_returns_plan_and_raises_session_error() -> None:
    """公开规划入口应返回计划或在失败时抛出带错误码的异常."""
    plan = plan_targets(_snapshot(), now_s=NOW_S, config=_fast_config())
    assert plan.selected_object_id == 'bottle-0'
    with pytest.raises(TaskSessionError) as info:
        plan_targets(_snapshot(objects=()), now_s=NOW_S)
    assert info.value.code == ERROR_NO_OBJECTS


def test_hover_trial_uses_observed_top_and_does_not_count_a_placement() -> None:
    """悬空试夹在检测瓶顶上方闭合、张开，只执行原位试夹及退避。"""
    snapshot = _snapshot(objects=(_object(position_m=(0.42, -0.18, 0.29)),))
    config = _fast_config(
        place_position_m=(0.40, 0.20, 0.25), hover_trial_above_detection_m=0.10,
        approach_height_m=0.04, retreat_height_m=0.04,
    )
    outcome = run_fake_task(snapshot, now_s=NOW_S, config=config, sleep_fn=_no_sleep)
    assert outcome.success and outcome.placed_count == 0
    assert outcome.plan.grasp_tcp_base.translation == pytest.approx((0.42, -0.18, 0.39))
    assert outcome.plan.place_tcp_base.translation == pytest.approx((0.42, -0.18, 0.39))
    assert outcome.task_result.executed_phases == HOVER_TRIAL_PHASES
    assert outcome.task_result.simulated_placed_count == 0
    commands = [event.command for event in outcome.task_result.gripper_events]
    assert commands == ['open', 'close', 'open']
    assert outcome.feedback_events[-1].progress == 1.0


def test_hover_trial_transfers_with_gripper_closed_and_opens_at_place() -> None:
    """空载转运保持闭合，到独立的放置点才张开。"""
    snapshot = _snapshot(objects=(_object(position_m=(0.42, -0.18, 0.29)),))
    release = (0.40, 0.20, 0.41)
    config = _fast_config(
        place_position_m=release, hover_trial_above_detection_m=0.10,
        hover_trial_transfer_to_place=True,
    )
    outcome = run_fake_task(snapshot, now_s=NOW_S, config=config, sleep_fn=_no_sleep)
    assert outcome.success and outcome.placed_count == 0
    assert outcome.task_result.executed_phases == EXECUTION_PHASES
    records = {record.phase: record for record in outcome.task_result.records}
    close = records['closing_gripper']
    opened = records['opening_gripper']
    assert close.actual_tcp_pose.translation == pytest.approx((0.42, -0.18, 0.39))
    assert records['transporting'].commanded_state == 'closed'
    assert opened.actual_tcp_pose.translation == pytest.approx(release)
    assert opened.commanded_state == 'open'
    assert outcome.feedback_events[-1].progress == 1.0
    assert '空载转运到放置点后张开' in outcome.message


def test_hover_trial_rejects_release_below_hover_height() -> None:
    """松爪点低于悬空安全高度时，预检和执行均拒绝。"""
    snapshot = _snapshot(objects=(_object(position_m=(0.42, -0.18, 0.29)),))
    config = _fast_config(
        place_position_m=(0.40, 0.20, 0.38), hover_trial_above_detection_m=0.10,
        hover_trial_transfer_to_place=True,
    )
    dry_run = run_dry_run(snapshot, now_s=NOW_S, config=config)
    assert dry_run.error_code == ERROR_WORKSPACE_VIOLATION
    assert 'place_tcp_base' in dry_run.message
    assert run_fake_task(snapshot, now_s=NOW_S, config=config).task_result is None


def test_fake_task_runs_all_phases_and_gripper_sequence() -> None:
    """假执行应完成 8 阶段、夹爪 open->close->open 并保留占位标记."""
    feedback = []
    outcome = run_fake_task(
        _snapshot(),
        now_s=NOW_S,
        config=_fast_config(),
        feedback_callback=feedback.append,
        sleep_fn=_no_sleep,
    )
    assert outcome.success is True
    assert outcome.placed_count == 1
    assert outcome.simulated_placed_count == 1
    assert outcome.real_placed_count == 0
    assert outcome.error_code == TASK_OK
    assert outcome.transform_placeholder is True
    assert outcome.timing_placeholder is True
    assert 'fake backend' in outcome.message
    assert 'real_placed_count=0' in outcome.message
    assert outcome.task_result is not None
    assert outcome.task_result.success is True
    assert outcome.task_result.executed_phases == EXECUTION_PHASES
    assert [
        event.command for event in outcome.task_result.gripper_events
    ] == ['open', 'close', 'open']
    assert outcome.task_result.simulated_placed_count == 1
    assert outcome.task_result.real_placed_count == 0
    assert outcome.task_result.transform_placeholder is True
    assert outcome.task_result.timing_placeholder is True
    phases = [event.phase for event in outcome.feedback_events]
    assert phases[:3] == ['validating', 'planning', 'approaching_above']
    assert phases[2:10] == list(EXECUTION_PHASES)
    assert phases[-2:] == ['retreating', 'retreating']
    assert phases == [event.phase for event in feedback]
    progress = [event.progress for event in outcome.feedback_events]
    assert progress[0] == 0.0
    assert progress[-1] == 1.0
    assert all(
        later >= earlier
        for earlier, later in zip(progress, progress[1:])
    )
    for event in outcome.feedback_events:
        assert event.current_index == 0
        assert event.total == 1
        assert 0.0 <= event.progress <= 1.0


def test_fake_task_invalid_observation_stops_before_actions() -> None:
    """非法观测在假执行前被拒绝，不产生夹爪或运动结果."""
    outcome = run_fake_task(
        _snapshot(objects=(_object(confidence=0.2),)),
        now_s=NOW_S,
        config=_fast_config(),
        sleep_fn=_no_sleep,
    )
    assert outcome.success is False
    assert outcome.error_code == ERROR_INVALID_OBSERVATION
    assert outcome.placed_count == 0
    assert outcome.simulated_placed_count == 0
    assert outcome.task_result is None
    assert [event.phase for event in outcome.feedback_events] == [
        'validating',
    ]


def test_fake_task_motion_failure_maps_to_timeout() -> None:
    """运动超时应映射为 TIMEOUT，且失败后不发送后续阶段 Feedback."""
    motion = RecordingMotionBackend(
        fail_at_phase='lifting',
        failure_mode='timeout',
    )
    outcome = run_fake_task(
        _snapshot(),
        now_s=NOW_S,
        config=_fast_config(),
        motion_backend=motion,
        sleep_fn=_no_sleep,
    )
    assert outcome.success is False
    assert outcome.error_code == ERROR_TIMEOUT
    assert outcome.placed_count == 0
    assert outcome.real_placed_count == 0
    assert outcome.task_result is not None
    assert outcome.task_result.error_code == 'MOTION_TIMEOUT'
    assert outcome.task_result.failed_phase == 'lifting'
    assert outcome.task_result.executed_phases == (
        'approaching_above',
        'descending_to_grasp',
        'closing_gripper',
    )
    phases = [event.phase for event in outcome.feedback_events]
    assert phases[-1] == 'lifting'
    assert 'transporting' not in phases
    assert outcome.task_result.final_commanded_state == 'closed'
    assert '未自动张开' in outcome.message


def test_fake_task_gripper_fault_maps_to_execution_failed() -> None:
    """夹爪闭合失败应映射为 EXECUTION_FAILED."""
    gripper = FakeGripperBackend(
        open_time_s=0.0,
        close_time_s=0.0,
        sleep_fn=_no_sleep,
        fail_on_command='close',
        fail_mode='return_false',
    )
    outcome = run_fake_task(
        _snapshot(),
        now_s=NOW_S,
        config=_fast_config(),
        gripper=gripper,
        sleep_fn=_no_sleep,
    )
    assert outcome.success is False
    assert outcome.error_code == ERROR_EXECUTION_FAILED
    assert outcome.placed_count == 0
    assert outcome.task_result is not None
    assert outcome.task_result.error_code == 'GRIPPER_FAULT'
    assert outcome.task_result.failed_phase == 'closing_gripper'
    phases = [event.phase for event in outcome.feedback_events]
    assert phases[-1] == 'closing_gripper'
    assert 'lifting' not in phases


def test_fake_task_cancel_before_start_has_no_feedback() -> None:
    """取消在规划前生效时不应产生任何阶段 Feedback."""
    outcome = run_fake_task(
        _snapshot(),
        now_s=NOW_S,
        config=_fast_config(),
        cancel_requested=lambda: True,
        sleep_fn=_no_sleep,
    )
    assert outcome.success is False
    assert outcome.error_code == ERROR_CANCELLED
    assert outcome.placed_count == 0
    assert outcome.task_result is None
    assert outcome.feedback_events == ()


def test_fake_task_cancel_after_close_does_not_reopen() -> None:
    """闭合后取消必须保持夹爪闭合且不再发送后续阶段 Feedback."""
    cancel_event = threading.Event()

    def on_feedback(feedback: object) -> None:
        """进入闭合阶段时请求取消."""
        if getattr(feedback, 'phase', None) == 'closing_gripper':
            cancel_event.set()

    outcome = run_fake_task(
        _snapshot(),
        now_s=NOW_S,
        config=_fast_config(),
        cancel_requested=cancel_event.is_set,
        feedback_callback=on_feedback,
        sleep_fn=_no_sleep,
    )
    assert outcome.success is False
    assert outcome.error_code == ERROR_CANCELLED
    assert outcome.placed_count == 0
    assert outcome.simulated_placed_count == 0
    assert outcome.task_result is not None
    assert outcome.task_result.error_code == 'TASK_CANCELLED'
    assert outcome.task_result.failed_phase == 'lifting'
    assert outcome.task_result.final_commanded_state == 'closed'
    assert [
        event.command for event in outcome.task_result.gripper_events
    ] == ['open', 'close']
    phases = [event.phase for event in outcome.feedback_events]
    assert phases[-1] == 'closing_gripper'
    assert 'lifting' not in phases
    assert '不自动张开' in outcome.message


def test_fake_task_cancel_during_phase_delay_is_checked() -> None:
    """阶段入口延迟应在小段间检查取消标志."""
    cancel_event = threading.Event()
    sleeps: list[float] = []

    def on_feedback(feedback: object) -> None:
        """进入下降抓取阶段时请求取消."""
        if getattr(feedback, 'phase', None) == 'descending_to_grasp':
            cancel_event.set()

    def record_sleep(seconds: float) -> None:
        """记录每次小段等待时长."""
        sleeps.append(seconds)

    outcome = run_fake_task(
        _snapshot(),
        now_s=NOW_S,
        config=_fast_config(fake_phase_delay_s=0.05),
        cancel_requested=cancel_event.is_set,
        feedback_callback=on_feedback,
        sleep_fn=record_sleep,
        delay_slice_s=0.01,
    )
    assert outcome.error_code == ERROR_CANCELLED
    assert outcome.task_result is not None
    assert outcome.task_result.failed_phase == 'closing_gripper'
    assert outcome.task_result.final_commanded_state == 'open'
    phases = [event.phase for event in outcome.feedback_events]
    assert phases[-1] == 'descending_to_grasp'
    assert 'closing_gripper' not in phases
    assert all(0.0 < value <= 0.01 for value in sleeps)


def test_feedback_callback_exception_does_not_break_task() -> None:
    """Feedback 外部回调异常应被隔离，不影响任务完成."""
    calls = []

    def bad_callback(feedback: object) -> None:
        """记录后抛出异常."""
        calls.append(feedback)
        raise RuntimeError('模拟回调故障')

    outcome = run_fake_task(
        _snapshot(),
        now_s=NOW_S,
        config=_fast_config(),
        feedback_callback=bad_callback,
        sleep_fn=_no_sleep,
    )
    assert outcome.success is True
    assert outcome.placed_count == 1
    assert len(calls) == len(outcome.feedback_events)


def test_fake_task_rejects_invalid_delay_arguments() -> None:
    """非法延迟和回调参数应在调用状态机前拒绝."""
    with pytest.raises(TaskSessionError) as info:
        run_fake_task(
            _snapshot(),
            now_s=NOW_S,
            config=_fast_config(),
            fake_phase_delay_s=-0.1,
        )
    assert info.value.code == 'CONFIG_INVALID'
    with pytest.raises(TaskSessionError) as info:
        run_fake_task(
            _snapshot(),
            now_s=NOW_S,
            config=_fast_config(),
            delay_slice_s=0.0,
        )
    assert info.value.code == 'CONFIG_INVALID'
    with pytest.raises(TaskSessionError) as info:
        run_fake_task(
            _snapshot(),
            now_s=NOW_S,
            config=_fast_config(),
            cancel_requested=123,
        )
    assert info.value.code == 'CONFIG_INVALID'
