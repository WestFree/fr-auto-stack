"""在隔离 ros2_control 假硬件上演练夹爪搬运状态机。"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import time
from uuid import uuid4

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from control_msgs.action import FollowJointTrajectory
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

from .fr5_kinematics import (
    FR5Model,
    JOINT_NAMES,
    plan_cartesian_joint_path,
)
from .gripper_interface import FakeGripperBackend
from .gripper_pick_place_demo import placeholder_flange_tcp_transform
from .gripper_task import (
    EXECUTION_PHASES,
    MotionBackend,
    MotionError,
    MotionTimeoutError,
    MotionUnreachableError,
    RigidTransform,
    TaskParameters,
    TaskResult,
    build_phase_targets,
    run_pick_place,
    top_down_rotation,
)
from .single_carton_sim import (
    CONTROLLER,
    HARDWARE_PLUGIN,
    fake_parameters,
    stop_manager,
    wait_result,
)
from .vision_target_planner import (
    VisionTargetConfig,
    VisionTargetError,
    VisionTargetPlan,
    load_detection_snapshot_json,
    plan_pick_place_targets,
)


ROS_DOMAIN_ID = '104'
JOINT_STEP_S = 0.12
STAGING_CLEARANCE_M = 0.05
POSITION_TOLERANCE_M = 0.001
ORIENTATION_TOLERANCE_DEG = 0.5
INITIAL_JOINT_SEED = np.array(
    [0.0, -1.8, 1.8, -1.8, -1.5, 0.0],
    dtype=float,
)


class MockHardwareMotionBackend(MotionBackend):
    """通过 mock ros2_control 和 JointState 反馈执行法兰位姿目标。"""

    def __init__(
        self,
        model: FR5Model,
        node: rclpy.node.Node,
        action_client: ActionClient,
        joint_state_topic: str,
        transform_flange_tcp: RigidTransform,
        inject_timeout_at: str | None = None,
        max_step_m: float = 0.015,
    ) -> None:
        """初始化假硬件运动后端并订阅模拟关节状态。"""
        self._model = model
        self._node = node
        self._client = action_client
        self._transform_flange_tcp = transform_flange_tcp
        self._inject_timeout_at = inject_timeout_at
        self._max_step_m = float(max_step_m)
        self._current_joints: np.ndarray | None = None
        self._current_flange: RigidTransform | None = None
        self._state_counter = 0
        self._moves: list[dict] = []
        self._subscription = node.create_subscription(
            JointState,
            joint_state_topic,
            self._on_joint_state,
            qos_profile_sensor_data,
        )

    @property
    def moves(self) -> tuple[dict, ...]:
        """返回按顺序记录的运动与到位误差。"""
        return tuple(self._moves)

    def _on_joint_state(self, message: JointState) -> None:
        """从模拟关节反馈计算法兰位姿和当前关节角。"""
        if len(message.name) != len(message.position):
            return
        positions = dict(zip(message.name, message.position))
        if not all(name in positions for name in JOINT_NAMES):
            return
        angles = np.array(
            [positions[name] for name in JOINT_NAMES],
            dtype=float,
        )
        if angles.shape != (6,) or not np.all(np.isfinite(angles)):
            return
        flange_position, flange_orientation = self._model.forward_terminal(
            angles,
        )
        self._current_joints = angles
        self._current_flange = RigidTransform(
            flange_orientation.as_matrix(),
            flange_position,
        )
        self._state_counter += 1

    def wait_for_initial_state(self, timeout_s: float = 5.0) -> None:
        """等待假硬件发布第一帧合法关节状态。"""
        deadline = time.monotonic() + timeout_s
        while self._current_flange is None and time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.05)
        if self._current_flange is None or self._current_joints is None:
            raise MotionTimeoutError('未收到假硬件初始关节反馈')

    def current_flange_pose(self) -> RigidTransform | None:
        """返回最近一次由模拟关节反馈计算的法兰位姿。"""
        return self._current_flange

    def _wait_for_settled_state(
        self,
        previous_counter: int,
        target_flange_pose: RigidTransform,
    ) -> RigidTransform:
        """等待控制器完成后的新关节状态，并确认到达容差范围。"""
        deadline = time.monotonic() + 1.5
        saw_new_state = False
        while time.monotonic() < deadline:
            if self._state_counter <= previous_counter:
                rclpy.spin_once(self._node, timeout_sec=0.05)
                continue
            previous_counter = self._state_counter
            actual_flange = self._current_flange
            if actual_flange is None:
                continue
            saw_new_state = True
            position_error_m = float(
                np.linalg.norm(
                    actual_flange.translation
                    - target_flange_pose.translation,
                ),
            )
            orientation_error_deg = target_flange_pose.rotation_angle_deg(
                actual_flange,
            )
            if (
                position_error_m <= POSITION_TOLERANCE_M
                and orientation_error_deg <= ORIENTATION_TOLERANCE_DEG
            ):
                return actual_flange
        if not saw_new_state or self._current_flange is None:
            raise MotionTimeoutError('轨迹完成后未收到新的模拟关节反馈')
        return self._current_flange

    def _build_goal(
        self,
        samples: list[np.ndarray],
    ) -> FollowJointTrajectory.Goal:
        """把关节采样转换为 FollowJointTrajectory Goal。"""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        for index, angles in enumerate(samples, start=1):
            point = JointTrajectoryPoint()
            point.positions = angles.tolist()
            point.time_from_start = Duration(
                nanoseconds=int(JOINT_STEP_S * 1_000_000_000 * index),
            ).to_msg()
            goal.trajectory.points.append(point)
        return goal

    def move_to_flange(
        self,
        phase: str,
        target_flange_pose: RigidTransform,
        timeout_s: float,
    ) -> RigidTransform:
        """规划并执行一段假硬件轨迹，返回反馈计算的实际位姿。"""
        if phase == self._inject_timeout_at:
            raise MotionTimeoutError(f'注入运动超时：{phase}')
        if self._current_flange is None or self._current_joints is None:
            raise MotionError('假硬件尚未提供当前关节状态')

        start_flange = self._current_flange
        try:
            samples = plan_cartesian_joint_path(
                self._model,
                start_flange.translation,
                Rotation.from_matrix(start_flange.rotation),
                target_flange_pose.translation,
                Rotation.from_matrix(target_flange_pose.rotation),
                self._current_joints,
                max_step_m=self._max_step_m,
            )
        except ValueError as exc:
            raise MotionUnreachableError(str(exc)) from exc

        goal = self._build_goal(samples)
        try:
            handle = wait_result(
                self._node,
                self._client.send_goal_async(goal),
                3.0,
            )
            if not handle.accepted:
                raise MotionUnreachableError(
                    f'{phase}：模拟控制器拒绝目标',
                )
            response = wait_result(
                self._node,
                handle.get_result_async(),
                timeout_s + 5.0,
            )
        except TimeoutError as exc:
            raise MotionTimeoutError(
                f'{phase}：模拟控制器响应超时',
            ) from exc
        if (
            response.status != GoalStatus.STATUS_SUCCEEDED
            or response.result.error_code != 0
        ):
            raise MotionError(
                f'{phase}：{response.result.error_string}',
            )

        actual_flange = self._wait_for_settled_state(
            self._state_counter,
            target_flange_pose,
        )
        position_error_m = float(
            np.linalg.norm(
                actual_flange.translation
                - target_flange_pose.translation,
            ),
        )
        orientation_error_deg = target_flange_pose.rotation_angle_deg(
            actual_flange,
        )
        actual_tcp = actual_flange.compose(self._transform_flange_tcp)
        self._moves.append(
            {
                'phase': phase,
                'joint_goal_points': len(samples),
                'target_flange_pose': target_flange_pose.to_dict(),
                'actual_flange_pose': actual_flange.to_dict(),
                'actual_tcp_pose': actual_tcp.to_dict(),
                'position_error_m': position_error_m,
                'orientation_error_deg': orientation_error_deg,
            },
        )
        if (
            position_error_m > POSITION_TOLERANCE_M
            or orientation_error_deg > ORIENTATION_TOLERANCE_DEG
        ):
            raise MotionError(
                f'{phase}：假硬件到位误差超限，'
                f'位置 {position_error_m * 1000.0:.3f} mm，'
                f'姿态 {orientation_error_deg:.3f}°',
            )
        return actual_flange


def _to_flange_pose(
    target_tcp_pose: RigidTransform,
    transform_flange_tcp: RigidTransform,
) -> RigidTransform:
    """把 base_link 下的 TCP 目标换算为法兰目标。"""
    return target_tcp_pose.compose(transform_flange_tcp.inverse())


def _parse_args(argv: list[str] | None) -> argparse.Namespace:
    """解析假硬件夹爪演练参数。"""
    parser = argparse.ArgumentParser(
        description='FR5 夹爪搬运假硬件演练（不连接真机）',
    )
    parser.add_argument(
        '--urdf',
        type=Path,
        required=True,
        help='本仓库 FR5 v6 纯模型 URDF',
    )
    parser.add_argument(
        '--output',
        type=Path,
        required=True,
        help='结果输出目录',
    )
    parser.add_argument(
        '--grasp',
        nargs=3,
        type=float,
        default=(0.40, -0.20, 0.25),
        metavar=('X', 'Y', 'Z'),
        help=(
            '手工模式抓取时 gripper_tcp 在 base_link 下的位置，单位米；'
            '传入 --detections-json 时忽略'
        ),
    )
    parser.add_argument(
        '--place',
        nargs=3,
        type=float,
        default=(0.40, 0.20, 0.25),
        metavar=('X', 'Y', 'Z'),
        help='放置时 gripper_tcp 在 base_link 下的位置，单位米',
    )
    parser.add_argument(
        '--approach-height',
        type=float,
        default=0.10,
        help='接近高度，单位米',
    )
    parser.add_argument(
        '--lift-height',
        type=float,
        default=0.10,
        help='抬升高度，单位米',
    )
    parser.add_argument(
        '--retreat-height',
        type=float,
        default=0.10,
        help='撤离高度，单位米',
    )
    parser.add_argument(
        '--open-time',
        type=float,
        default=0.5,
        help='夹爪张开占位等待时间，单位秒',
    )
    parser.add_argument(
        '--close-time',
        type=float,
        default=0.5,
        help='夹爪闭合占位等待时间，单位秒',
    )
    parser.add_argument(
        '--max-step',
        type=float,
        default=0.015,
        help='笛卡尔路径最大采样间距，单位米',
    )
    parser.add_argument(
        '--fail-at',
        choices=EXECUTION_PHASES,
        help='在指定阶段注入失败',
    )
    parser.add_argument(
        '--detections-json',
        type=Path,
        help='视觉检测快照 JSON；传入后由目标规划器生成抓取点',
    )
    parser.add_argument(
        '--target-class',
        default='bottle',
        help='视觉模式要求的检测类别，默认 bottle',
    )
    parser.add_argument(
        '--min-confidence',
        type=float,
        default=0.9,
        help='视觉模式要求的最低置信度，默认 0.9',
    )
    parser.add_argument(
        '--max-detection-age',
        type=float,
        default=1.0,
        help='视觉检测快照允许的最大延迟，单位秒',
    )
    parser.add_argument(
        '--bottle-diameter',
        type=float,
        default=0.060,
        help='第一版瓶身直径，单位米，默认 0.060',
    )
    parser.add_argument(
        '--grasp-depth',
        type=float,
        default=None,
        help='抓取点相对检测点向下的距离，单位米；默认取瓶身半径',
    )
    parser.add_argument(
        '--now-s',
        type=float,
        default=None,
        help='视觉快照校验用的当前 Unix 时间，默认使用系统时间',
    )
    return parser.parse_args(argv)


def _build_gripper(
    fail_at: str | None,
    open_time_s: float,
    close_time_s: float,
) -> FakeGripperBackend:
    """创建带占位时间和可选故障注入的假夹爪。"""
    kwargs = {
        'open_time_s': open_time_s,
        'close_time_s': close_time_s,
        'timing_placeholder': True,
    }
    if fail_at == 'closing_gripper':
        return FakeGripperBackend(fail_on_command='close', **kwargs)
    if fail_at == 'opening_gripper':
        return FakeGripperBackend(
            fail_on_command='open',
            fail_on_command_index=2,
            **kwargs,
        )
    return FakeGripperBackend(**kwargs)


def _phase_errors(
    result: TaskResult,
) -> list[dict]:
    """汇总每个已记录阶段的目标/实际 TCP 误差。"""
    records: list[dict] = []
    for record in result.records:
        if record.target_tcp_pose is None and record.actual_tcp_pose is None:
            continue
        if record.target_tcp_pose is None or record.actual_tcp_pose is None:
            position_error_m = None
            orientation_error_deg = None
        else:
            position_error_m = float(
                np.linalg.norm(
                    record.actual_tcp_pose.translation
                    - record.target_tcp_pose.translation,
                ),
            )
            orientation_error_deg = (
                record.target_tcp_pose.rotation_angle_deg(
                    record.actual_tcp_pose,
                )
            )
        records.append(
            {
                'phase': record.phase,
                'result': record.result,
                'position_error_m': position_error_m,
                'orientation_error_deg': orientation_error_deg,
            },
        )
    return records


def _success_acceptance(
    result: TaskResult,
    phase_errors: list[dict],
) -> dict:
    """检查正常演练的验收条件。"""
    position_errors = [
        item['position_error_m']
        for item in phase_errors
        if item['position_error_m'] is not None
    ]
    orientation_errors = [
        item['orientation_error_deg']
        for item in phase_errors
        if item['orientation_error_deg'] is not None
    ]
    max_position_error_m = (
        max(position_errors) if position_errors else float('inf')
    )
    max_orientation_error_deg = (
        max(orientation_errors) if orientation_errors else float('inf')
    )
    gripper_sequence = [
        event.command for event in result.gripper_events
    ]
    checks = {
        'task_success': result.success,
        'all_eight_phases': (
            result.executed_phases == EXECUTION_PHASES
        ),
        'gripper_sequence_open_close_open': (
            gripper_sequence == ['open', 'close', 'open']
        ),
        'position_error_within_1mm': (
            max_position_error_m <= POSITION_TOLERANCE_M
        ),
        'orientation_error_within_0_5deg': (
            max_orientation_error_deg <= ORIENTATION_TOLERANCE_DEG
        ),
        'simulated_placed_one': result.simulated_placed_count == 1,
        'real_placed_zero': result.real_placed_count == 0,
        'transform_marked_placeholder': result.transform_placeholder,
        'timing_marked_placeholder': result.timing_placeholder,
        'confirmed_state_unconfirmed': (
            result.confirmed_state == 'unconfirmed'
        ),
    }
    return {
        'mode': 'success',
        'checks': checks,
        'max_position_error_m': max_position_error_m,
        'max_orientation_error_deg': max_orientation_error_deg,
        'passed': all(checks.values()),
    }


def _failure_acceptance(
    result: TaskResult,
    fail_at: str,
) -> dict:
    """检查失败注入后的中止阶段和安全策略。"""
    expected_phases = EXECUTION_PHASES[:EXECUTION_PHASES.index(fail_at)]
    commands = [event.command for event in result.gripper_events]
    closed_before_failure = fail_at in (
        'lifting',
        'transporting',
        'descending_to_place',
    )
    checks = {
        'task_aborted': result.status == 'aborted' and not result.success,
        'failed_at_expected_phase': result.failed_phase == fail_at,
        'stopped_before_later_phases': (
            result.executed_phases == expected_phases
        ),
        'has_error_code': bool(result.error_code),
        'real_placed_zero': result.real_placed_count == 0,
        'transform_marked_placeholder': result.transform_placeholder,
        'timing_marked_placeholder': result.timing_placeholder,
    }
    if closed_before_failure:
        checks['kept_gripper_closed'] = (
            result.final_commanded_state == 'closed'
            and commands == ['open', 'close']
        )
    if fail_at == 'closing_gripper':
        checks['gripper_fault_reported'] = (
            result.final_commanded_state == 'fault'
            and result.error_code == 'GRIPPER_FAULT'
        )
    if fail_at == 'opening_gripper':
        checks['gripper_fault_reported'] = (
            result.final_commanded_state == 'fault'
            and result.error_code == 'GRIPPER_FAULT'
        )
    return {
        'mode': 'failure_injection',
        'injected_phase': fail_at,
        'checks': checks,
        'passed': all(checks.values()),
    }


def _vision_acceptance_checks(
    result: TaskResult,
    plan: VisionTargetPlan,
) -> dict:
    """检查视觉规划结果确实进入任务状态机并保持占位边界."""
    descent = next(
        (
            record
            for record in result.records
            if record.phase == 'descending_to_grasp'
        ),
        None,
    )
    if (
        descent is None
        or descent.target_tcp_pose is None
        or descent.actual_tcp_pose is None
    ):
        return {
            'vision_target_plan_present': True,
            'grasp_matches_vision_plan': False,
            'fixed_orientation_retained': bool(plan.fixed_orientation),
            'yaw_mount_marked_placeholder': bool(
                plan.yaw_mount_placeholder,
            ),
        }
    target_position_error_m = float(
        np.linalg.norm(
            descent.target_tcp_pose.translation
            - plan.grasp_tcp_base.translation,
        ),
    )
    target_orientation_error_deg = (
        descent.target_tcp_pose.rotation_angle_deg(
            plan.grasp_tcp_base,
        )
    )
    actual_position_error_m = float(
        np.linalg.norm(
            descent.actual_tcp_pose.translation
            - plan.grasp_tcp_base.translation,
        ),
    )
    actual_orientation_error_deg = (
        descent.actual_tcp_pose.rotation_angle_deg(
            plan.grasp_tcp_base,
        )
    )
    return {
        'vision_target_plan_present': True,
        'selected_object_id_nonempty': bool(plan.selected_object_id),
        'grasp_matches_vision_plan': (
            target_position_error_m <= 1e-9
            and target_orientation_error_deg <= 1e-6
        ),
        'actual_grasp_matches_vision_plan': (
            actual_position_error_m <= POSITION_TOLERANCE_M
            and actual_orientation_error_deg
            <= ORIENTATION_TOLERANCE_DEG
        ),
        'fixed_orientation_retained': bool(plan.fixed_orientation),
        'yaw_mount_marked_placeholder': bool(
            plan.yaw_mount_placeholder,
        ),
    }


def _run_sim(
    args: argparse.Namespace,
) -> tuple[dict, bool]:
    """启动隔离假硬件并执行一次夹爪搬运。"""
    transform_flange_tcp = placeholder_flange_tcp_transform()
    rotation = top_down_rotation()
    vision_plan: VisionTargetPlan | None = None
    if args.detections_json is not None:
        snapshot = load_detection_snapshot_json(args.detections_json)
        vision_config = VisionTargetConfig(
            target_class=args.target_class,
            min_confidence=args.min_confidence,
            bottle_diameter_m=args.bottle_diameter,
            grasp_depth_below_detection_m=args.grasp_depth,
            max_detection_age_s=args.max_detection_age,
        )
        now_s = time.time() if args.now_s is None else args.now_s
        vision_plan = plan_pick_place_targets(
            snapshot,
            now_s=now_s,
            place_position_m=args.place,
            config=vision_config,
        )
        grasp_pose = vision_plan.grasp_tcp_base
        place_pose = vision_plan.place_tcp_base
        target_source = 'detections_json'
    else:
        grasp_pose = RigidTransform.from_position_rotation(
            args.grasp,
            rotation,
        )
        place_pose = RigidTransform.from_position_rotation(
            args.place,
            rotation,
        )
        target_source = 'manual_grasp_cli'
    params = TaskParameters(
        approach_height_m=args.approach_height,
        lift_height_m=args.lift_height,
        retreat_height_m=args.retreat_height,
    )
    targets = build_phase_targets(grasp_pose, place_pose, params)

    model = FR5Model(
        args.urdf,
        terminal_link='flange',
        tip_offset=np.zeros(3),
    )
    staging_tcp = targets['approaching_above'].with_offset(
        [0.0, 0.0, STAGING_CLEARANCE_M],
    )
    staging_flange = _to_flange_pose(
        staging_tcp,
        transform_flange_tcp,
    )
    initial_joints = model.solve(
        staging_flange.position_m,
        INITIAL_JOINT_SEED,
        target_orientation=Rotation.from_matrix(
            staging_flange.rotation,
        ),
    )

    args.output.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = ROS_DOMAIN_ID
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    namespace = f'/fr5_gripper_mock_{uuid4().hex[:12]}'
    controller_bin = (
        Path(get_package_prefix('controller_manager'))
        / 'lib/controller_manager'
    )
    motion_fail_phase = (
        args.fail_at
        if args.fail_at not in (
            None,
            'closing_gripper',
            'opening_gripper',
        )
        else None
    )

    controller_returncode: int | None = None
    task_result: TaskResult | None = None
    gripper: FakeGripperBackend | None = None
    backend: MockHardwareMotionBackend | None = None

    with TemporaryDirectory() as temporary, (
        args.output / 'mock_controller.log'
    ).open('w', encoding='utf-8') as log:
        config_path = Path(temporary) / 'mock.yaml'
        os.environ['ROS_LOG_DIR'] = str(Path(temporary) / 'ros_logs')
        config_path.write_text(
            yaml.safe_dump(
                fake_parameters(model, initial_joints, namespace),
            ),
            encoding='utf-8',
        )
        manager = subprocess.Popen(
            [
                str(controller_bin / 'ros2_control_node'),
                '--ros-args',
                '-r',
                f'__ns:={namespace}',
                '--params-file',
                str(config_path),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            for controller in ('joint_state_broadcaster', CONTROLLER):
                subprocess.run(
                    [
                        str(controller_bin / 'spawner'),
                        controller,
                        '-c',
                        f'{namespace}/controller_manager',
                        '--controller-manager-timeout',
                        '8',
                    ],
                    check=True,
                    timeout=15,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                )

            rclpy.init(args=[])
            node = None
            client = None
            try:
                node = rclpy.create_node(
                    'gripper_pick_place_sim',
                    namespace=namespace,
                )
                client = ActionClient(
                    node,
                    FollowJointTrajectory,
                    f'{namespace}/{CONTROLLER}/follow_joint_trajectory',
                )
                if not client.wait_for_server(timeout_sec=5.0):
                    raise TimeoutError(
                        '未找到隔离的模拟轨迹控制器',
                    )
                backend = MockHardwareMotionBackend(
                    model=model,
                    node=node,
                    action_client=client,
                    joint_state_topic=(
                        f'{namespace}/joint_state_broadcaster/joint_states'
                    ),
                    transform_flange_tcp=transform_flange_tcp,
                    inject_timeout_at=motion_fail_phase,
                    max_step_m=args.max_step,
                )
                backend.wait_for_initial_state()
                gripper = _build_gripper(
                    args.fail_at,
                    args.open_time,
                    args.close_time,
                )
                task_result = run_pick_place(
                    grasp_pose,
                    place_pose,
                    transform_flange_tcp,
                    params,
                    gripper,
                    backend,
                    transform_placeholder=True,
                )
            finally:
                if client is not None:
                    client.destroy()
                if node is not None:
                    node.destroy_node()
                rclpy.try_shutdown()
        finally:
            stop_manager(manager)
            controller_returncode = manager.returncode

    if task_result is None or gripper is None or backend is None:
        raise RuntimeError('假硬件演练未产生完整结果')

    phase_errors = _phase_errors(task_result)
    if args.fail_at is None:
        acceptance = _success_acceptance(task_result, phase_errors)
    else:
        acceptance = _failure_acceptance(task_result, args.fail_at)
    acceptance['controller_stopped'] = controller_returncode is not None
    if vision_plan is not None:
        if args.fail_at is None:
            acceptance['checks'].update(
                _vision_acceptance_checks(task_result, vision_plan),
            )
        else:
            acceptance['checks'].update(
                {
                    'vision_target_plan_present': True,
                    'fixed_orientation_retained': bool(
                        vision_plan.fixed_orientation,
                    ),
                    'yaw_mount_marked_placeholder': bool(
                        vision_plan.yaw_mount_placeholder,
                    ),
                },
            )
    acceptance['passed'] = bool(
        all(acceptance['checks'].values())
        and acceptance['controller_stopped'],
    )

    summary = {
        'hardware': HARDWARE_PLUGIN,
        'ros_domain_id': ROS_DOMAIN_ID,
        'ros_localhost_only': True,
        'namespace': namespace,
        'target_source': target_source,
        'vision_target_plan': (
            None if vision_plan is None else vision_plan.to_dict()
        ),
        'transform_flange_gripper_tcp': transform_flange_tcp.to_dict(),
        'transform_placeholder': True,
        'timing_placeholder': True,
        'task': task_result.to_dict(),
        'phase_errors': phase_errors,
        'motion_moves': list(backend.moves),
        'backend_gripper_events': [
            event.to_dict() for event in gripper.events
        ],
        'acceptance': acceptance,
        'process_cleanup': {
            'controller_returncode': controller_returncode,
            'controller_stopped': controller_returncode is not None,
        },
    }
    return summary, bool(task_result.success and acceptance['passed'])


def main(argv: list[str] | None = None) -> int:
    """运行假硬件夹爪搬运演练并保存 JSON 结果。"""
    args = _parse_args(argv)
    try:
        summary, completed = _run_sim(args)
    except VisionTargetError as exc:
        print(f'视觉目标被拒绝：{exc}')
        return 2
    except (
        MotionError,
        TimeoutError,
        ValueError,
        RuntimeError,
        subprocess.SubprocessError,
    ) as exc:
        print(f'假硬件夹爪演练失败：{exc}')
        return 1

    result_path = args.output / 'gripper_sim_result.json'
    result_path.write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8',
    )
    task = summary['task']
    acceptance = summary['acceptance']
    vision_plan = summary.get('vision_target_plan')
    if vision_plan is not None:
        print(
            f"视觉目标：object_id={vision_plan['selected_object_id']}，"
            f"class={vision_plan['class_name']}，"
            f"confidence={vision_plan['confidence']:.4f}，"
            f"target_source={summary['target_source']}，"
            'grasp_tcp_base='
            f"{vision_plan['grasp_tcp_base']['translation_m']}",
        )
    print(
        '假硬件夹爪演练：'
        f"状态={task['status']}，"
        f"完成阶段={len(task['executed_phases'])}/8，"
        f"夹爪序列="
        + ' -> '.join(
            event['command'] for event in task['gripper_events']
        ),
    )
    print(
        f"实时搬运数量={task['real_placed_count']}，"
        f"模拟搬运数量={task['simulated_placed_count']}，"
        f"transform_placeholder={task['transform_placeholder']}，"
        f"timing_placeholder={task['timing_placeholder']}",
    )
    if 'max_position_error_m' in acceptance:
        print(
            f"最大位置误差={acceptance['max_position_error_m'] * 1000.0:.3f} mm，"
            f"最大姿态误差={acceptance['max_orientation_error_deg']:.3f}°，"
            f"验收={'通过' if acceptance['passed'] else '未通过'}",
        )
    else:
        print(
            f"失败注入阶段={acceptance['injected_phase']}，"
            f"安全策略验收={'通过' if acceptance['passed'] else '未通过'}",
        )
    print(f'结果已写入：{result_path}')
    return 0 if completed else 1


if __name__ == '__main__':
    raise SystemExit(main())
