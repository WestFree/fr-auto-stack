"""预检并执行 FR5 的 FollowJointTrajectory 任务，使用实测关节反馈。"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
import math
from pathlib import Path
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
)
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetStateValidity
import numpy as np
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

from .fr5_kinematics import FR5Model, JOINT_NAMES, Joint, plan_cartesian_joint_path
from .gripper_task import (
    MotionBackend,
    MotionCancelledError,
    MotionError,
    MotionTimeoutError,
    MotionUnreachableError,
    RigidTransform,
    TaskParameters,
    TaskValidationError,
    build_phase_targets,
    validate_tcp_pose,
)
from .vision_target_planner import VisionTargetPlan


MIN_ADAPTIVE_APPROACH_M = 0.03
MIN_ADAPTIVE_LIFT_M = 0.05
ADAPTIVE_HEIGHT_STEP_M = 0.01


class TrajectoryUnavailable(MotionError):
    """反馈、控制器或工位场景暂时不可用。"""


def scene_snapshot(objects):
    """生成不含 CDR 对齐填充字节的工位场景稳定快照。

    ROS 序列化缓存中的对齐填充字节不会清零，直接比较字节串会把同一场景
    误判为发生变化，因此这里比较字段内容。
    """
    return tuple(
        (item.id, message_to_ordereddict(item))
        for item in sorted(objects, key=lambda item: item.id)
    )


def wait_for_future(future, timeout_s, check=None):
    """等待由节点执行器处理的 ROS 响应，可在等待中检查取消或反馈。"""
    deadline = time.monotonic() + timeout_s
    while not future.done():
        if check is not None:
            check()
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            raise TimeoutError('ROS 响应超时')
        time.sleep(min(remaining, 0.001))
    return future.result()


@dataclass(frozen=True)
class TrajectorySettings:
    """控制器与关节反馈的端点和到位约束。"""

    action: str
    joint_states: str
    validity_service: str = ''
    planning_group: str = ''
    scene_service: str = '/get_planning_scene'
    required_scene_objects: tuple[str, ...] = ()
    payload_length_m: float = 0.23
    max_state_age_s: float = 0.5
    max_joint_speed_rad_s: float = 0.5
    max_tcp_speed_m_s: float = 0.0
    min_point_period_s: float = 0.12
    position_tolerance_m: float = 0.002
    orientation_tolerance_deg: float = 0.5
    start_tolerance_rad: float = 0.01
    response_timeout_s: float = 2.0
    settle_timeout_s: float = 1.0
    planning_service: str = ''
    ompl_group: str = 'fairino5_v6_group'
    ompl_planning_time_s: float = 2.0
    ompl_response_timeout_s: float = 5.0
    ompl_sample_step_rad: float = 0.05
    min_elbow_bend_rad: float = 0.0
    monitor_scene_changes: bool = False
    lifting_support_objects: tuple[str, ...] = ()
    lifting_support_clearance_m: float = 0.0


def lifting_support_contact_allowed(
    *,
    phase: str,
    tcp_z_m: float,
    max_tcp_z_m: float,
    contacts,
    support_objects,
    payload_id: str = 'single_bottle_payload',
) -> bool:
    """仅允许起瓶抬升初期瓶体与指定支撑面的接触。"""
    supports = set(support_objects)
    if phase != 'lifting' or not supports or not contacts:
        return False
    if tcp_z_m > max_tcp_z_m:
        return False
    for contact in contacts:
        first = str(contact.contact_body_1)
        second = str(contact.contact_body_2)
        if first == payload_id:
            other = second
        elif second == payload_id:
            other = first
        else:
            return False
        if other not in supports:
            return False
    return True


def seed_match_metrics(
    actual_joints: np.ndarray,
    expected_joints: np.ndarray,
    tcp_from_joints: Callable[[np.ndarray], RigidTransform],
    *,
    start_tolerance_rad: float,
    position_tolerance_m: float,
    orientation_tolerance_deg: float,
) -> tuple[bool, float, float, float]:
    """比较实测关节与已检查起点；近奇异位形允许以 TCP 位姿一致佐证。"""
    actual = np.asarray(actual_joints, dtype=float)
    expected = np.asarray(expected_joints, dtype=float)
    joint_delta = float(np.max(np.abs(actual - expected)))
    if joint_delta <= start_tolerance_rad:
        return True, joint_delta, 0.0, 0.0
    actual_tcp = tcp_from_joints(actual)
    expected_tcp = tcp_from_joints(expected)
    position_error = float(np.linalg.norm(
        actual_tcp.translation - expected_tcp.translation,
    ))
    orientation_error = expected_tcp.rotation_angle_deg(actual_tcp)
    relaxed_joint_rad = max(0.05, 5.0 * start_tolerance_rad)
    accepted = (
        joint_delta <= relaxed_joint_rad
        and position_error <= position_tolerance_m
        and orientation_error <= orientation_tolerance_deg
    )
    return accepted, joint_delta, position_error, orientation_error


@dataclass(frozen=True)
class _JointFeedback:
    """记录姿态采样的时间和接收顺序。"""

    positions: np.ndarray
    stamp_s: float
    received_s: float
    sequence: int


@dataclass(frozen=True)
class _Segment:
    """一段已检查的轨迹、其起始关节和预计时间。"""

    seed: np.ndarray
    goal: FollowJointTrajectory.Goal
    duration_s: float


class TrajectoryMotionBackend(MotionBackend):
    """把法兰位姿任务接到标准轨迹控制器与关节反馈。"""

    def __init__(self, node, callback_group, urdf: Path, settings):
        """创建轨迹 Action、关节订阅和可选的工位碰撞服务客户端。"""
        self._node = node
        self._settings = settings
        self._model = FR5Model(urdf, terminal_link='flange', tip_offset=np.zeros(3))
        self.flange_tcp = flange_tcp_from_urdf(self._model)
        self._lock = threading.Lock()
        self._feedback = None
        self._fault = ''
        self._cancel = lambda: False
        self._segments = {}
        self._segment_timeouts = {}
        self._targets = {}
        self._feedback_floor_m = None
        self._planned_scene = None
        self._action = ActionClient(
            node, FollowJointTrajectory, settings.action,
            callback_group=callback_group,
        )
        self._subscription = node.create_subscription(
            JointState, settings.joint_states, self._on_joint_state,
            qos_profile_sensor_data, callback_group=callback_group,
        )
        self._validity = (
            node.create_client(
                GetStateValidity, settings.validity_service,
                callback_group=callback_group,
            ) if settings.validity_service else None
        )
        self._scene = (
            node.create_client(
                GetPlanningScene, settings.scene_service, callback_group=callback_group,
            ) if settings.required_scene_objects else None
        )
        self._plan = (
            node.create_client(
                GetMotionPlan, settings.planning_service,
                callback_group=callback_group,
            ) if settings.planning_service else None
        )

    def close(self):
        """销毁单独注册在执行器中的 ROS Action 客户端。"""
        self._action.destroy()

    def inhibit(self, reason: str) -> None:
        """阻止继续发送轨迹，直到现场确认后重启任务节点。"""
        self._fault = reason
        self._node.get_logger().error(reason)

    def _on_joint_state(self, message):
        """只接受名称唯一、时间有效且位置在关节限位内的六轴反馈。"""
        positions = dict(zip(message.name, message.position))
        if (len(positions) != len(message.name)
                or len(message.name) != len(message.position)
                or not all(name in positions for name in JOINT_NAMES)):
            return
        angles = np.array([positions[name] for name in JOINT_NAMES], dtype=float)
        stamp = message.header.stamp
        stamp_s = stamp.sec + stamp.nanosec * 1e-9
        if (stamp_s <= 0.0 or not np.all(np.isfinite(angles))
                or np.any(angles < self._model.lower)
                or np.any(angles > self._model.upper)):
            return
        with self._lock:
            previous = self._feedback
            if previous is not None and stamp_s <= previous.stamp_s:
                return
            self._feedback = _JointFeedback(
                angles, stamp_s, time.monotonic(),
                1 if previous is None else previous.sequence + 1,
            )

    def _state(self) -> _JointFeedback:
        """取得一帧仍在时效内的关节反馈。"""
        with self._lock:
            state = self._feedback
        if state is None:
            raise TrajectoryUnavailable('缺少合法六轴关节反馈')
        age = self._settings.max_state_age_s
        clock_age = self._node.get_clock().now().nanoseconds * 1e-9 - state.stamp_s
        if time.monotonic() - state.received_s > age or not -0.05 <= clock_age <= age:
            raise TrajectoryUnavailable('六轴关节反馈过期或时钟不一致')
        return state

    def _flange(self, positions: np.ndarray) -> RigidTransform:
        center, orientation = self._model.forward_terminal(positions)
        return RigidTransform(orientation.as_matrix(), center)

    def current_flange_pose(self) -> RigidTransform | None:
        """用最近一帧有效关节位置计算法兰位姿。"""
        try:
            return self._flange(self._state().positions)
        except TrajectoryUnavailable:
            return None

    def _check_cancel(self):
        if self._cancel():
            raise MotionCancelledError('已收到任务取消请求')

    def _check_scene_ready(self):
        if self._scene is None:
            return
        if not self._scene.service_is_ready():
            raise TrajectoryUnavailable('工位场景读取服务不可用')
        request = GetPlanningScene.Request()
        request.components.components = request.components.WORLD_OBJECT_GEOMETRY
        try:
            response = wait_for_future(
                self._scene.call_async(request), self._settings.response_timeout_s,
                self._check_cancel,
            )
        except MotionCancelledError:
            raise
        except Exception as exc:
            raise TrajectoryUnavailable(f'工位场景读取失败：{exc}') from exc
        objects = response.scene.world.collision_objects
        world = {item.id for item in objects if item.primitives or item.meshes or item.planes}
        missing = set(self._settings.required_scene_objects) - world
        if missing:
            raise TrajectoryUnavailable(f'工位场景缺少物体：{", ".join(sorted(missing))}')
        return scene_snapshot(objects)

    def _check_sample(
        self,
        joints,
        transform,
        params,
        phase,
        payload=None,
        *,
        lifting_support_max_z=None,
    ):
        self._check_cancel()
        if abs(joints[2]) < self._settings.min_elbow_bend_rad:
            raise MotionUnreachableError(f'{phase}：J3 接近伸直边界')
        tcp_pose = self._flange(joints).compose(transform)
        try:
            validate_tcp_pose(tcp_pose, phase, params)
        except TaskValidationError as exc:
            raise MotionUnreachableError(str(exc)) from exc
        if self._validity is None:
            return
        request = GetStateValidity.Request()
        request.group_name = self._settings.planning_group
        request.robot_state.is_diff = True
        request.robot_state.joint_state.name = list(JOINT_NAMES)
        request.robot_state.joint_state.position = joints.tolist()
        if payload is not None:
            request.robot_state.attached_collision_objects.append(payload)
        try:
            response = wait_for_future(
                self._validity.call_async(request), self._settings.response_timeout_s,
                self._check_cancel,
            )
        except MotionCancelledError:
            raise
        except Exception as exc:
            raise TrajectoryUnavailable(f'{phase}：工位碰撞检查失败：{exc}') from exc
        if response is None or not response.valid:
            contacts = [] if response is None else list(response.contacts)
            if (
                lifting_support_max_z is not None
                and response is not None
                and lifting_support_contact_allowed(
                    phase=phase,
                    tcp_z_m=float(tcp_pose.translation[2]),
                    max_tcp_z_m=float(lifting_support_max_z),
                    contacts=contacts,
                    support_objects=self._settings.lifting_support_objects,
                )
            ):
                return
            detail = ', '.join(
                f'{c.contact_body_1}/{c.contact_body_2} '
                f'({c.position.x:.3f}, {c.position.y:.3f}, {c.position.z:.3f}) m'
                for c in contacts[:3]
            )
            x, y, z = tcp_pose.translation
            raise MotionUnreachableError(
                f'{phase}：工位状态有效性检查未通过 '
                f'(TCP=({x:.3f}, {y:.3f}, {z:.3f}) m) {detail}',
            )

    def _build_segment(self, seed, samples, transform) -> _Segment:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        elapsed = 0.0
        previous = seed
        tcp_speed = self._settings.max_tcp_speed_m_s
        previous_tcp = self._flange(seed).compose(transform).translation if tcp_speed else None
        for angles in samples:
            interval = max(
                self._settings.min_point_period_s,
                float(np.max(np.abs(angles - previous)))
                / self._settings.max_joint_speed_rad_s,
            )
            if tcp_speed:
                midpoint = self._flange((previous + angles) * 0.5).compose(transform).translation
                target_tcp = self._flange(angles).compose(transform).translation
                longest_half = max(
                    np.linalg.norm(midpoint - previous_tcp),
                    np.linalg.norm(target_tcp - midpoint),
                )
                interval = max(interval, 2.0 * longest_half / tcp_speed)
                previous_tcp = target_tcp
            elapsed += interval
            point = JointTrajectoryPoint()
            point.positions = angles.tolist()
            point.time_from_start = Duration(seconds=elapsed).to_msg()
            goal.trajectory.points.append(point)
            previous = angles
        return _Segment(seed, goal, elapsed)

    def _check_joint_limits(self, joints, phase):
        """确认 OMPL 返回的关节状态在模型限位内。"""
        if (
            not np.all(np.isfinite(joints))
            or np.any(joints < self._model.lower - 1e-9)
            or np.any(joints > self._model.upper + 1e-9)
        ):
            raise MotionUnreachableError(f'{phase}：自由空间路径关节超出限位')

    def _resample_and_check(
        self, seed, goal, waypoints, transform, params, phase, payload,
    ):
        """按小关节步长重采样自由空间路径，逐点检查限位、工作空间和碰撞。"""
        if not waypoints:
            raise MotionUnreachableError(f'{phase}：OMPL 返回空路径')
        if np.max(np.abs(waypoints[0] - seed)) > 1e-3:
            raise MotionUnreachableError(f'{phase}：OMPL 路径起点与当前状态不一致')
        if np.max(np.abs(waypoints[-1] - goal)) > 1e-3:
            raise MotionUnreachableError(f'{phase}：OMPL 路径终点与预检目标不一致')
        waypoints = list(waypoints)
        waypoints[-1] = goal.copy()
        samples = []
        previous = seed.copy()
        step_limit = self._settings.ompl_sample_step_rad
        for waypoint in waypoints[1:]:
            delta = waypoint - previous
            max_delta = float(np.max(np.abs(delta)))
            if max_delta <= 1e-9:
                continue
            step_count = max(1, int(np.ceil(max_delta / step_limit)))
            for index in range(1, step_count + 1):
                sample = previous + (index / step_count) * delta
                self._check_joint_limits(sample, phase)
                self._check_sample(sample, transform, params, phase, payload)
                samples.append(sample)
            previous = waypoint
        if not samples:
            self._check_sample(goal, transform, params, phase, payload)
            samples.append(goal.copy())
        return samples

    def _plan_free_space(
        self, seed, target_tcp, transform, params, phase, payload=None,
    ):
        """用场景节点内的 OMPL 规划当前状态到目标 TCP 上方的自由空间路径。"""
        target_flange = target_tcp.compose(transform.inverse())
        try:
            goal = self._model.solve(
                target_flange.translation,
                seed,
                target_orientation=Rotation.from_matrix(target_flange.rotation),
            )
        except ValueError as exc:
            raise MotionUnreachableError(f'{phase}：{exc}') from exc
        goal = np.asarray(goal, dtype=float)
        self._check_joint_limits(goal, phase)
        self._check_sample(goal, transform, params, phase, payload)
        if self._plan is None:
            return self._resample_and_check(
                seed, goal, [seed.copy(), goal], transform, params, phase, payload,
            )
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = self._settings.ompl_group
        motion.start_state.is_diff = True
        motion.start_state.joint_state.name = list(JOINT_NAMES)
        motion.start_state.joint_state.position = seed.tolist()
        if payload is not None:
            motion.start_state.attached_collision_objects.append(payload)
        constraints = Constraints(name=f'{phase}_goal')
        for name, position in zip(JOINT_NAMES, goal, strict=True):
            constraints.joint_constraints.append(JointConstraint(
                joint_name=name,
                position=float(position),
                tolerance_above=1e-4,
                tolerance_below=1e-4,
                weight=1.0,
            ))
        motion.goal_constraints = [constraints]
        motion.allowed_planning_time = self._settings.ompl_planning_time_s
        motion.num_planning_attempts = 1
        try:
            response = wait_for_future(
                self._plan.call_async(request),
                self._settings.ompl_response_timeout_s,
                self._check_cancel,
            )
        except MotionCancelledError:
            raise
        except TimeoutError as exc:
            raise MotionUnreachableError(f'{phase}：OMPL 规划超时') from exc
        except Exception as exc:
            raise TrajectoryUnavailable(f'{phase}：OMPL 规划服务调用失败：{exc}') from exc
        if response is None:
            raise TrajectoryUnavailable(f'{phase}：OMPL 规划服务无响应')
        plan_response = response.motion_plan_response
        if plan_response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MotionUnreachableError(
                f'{phase}：OMPL 自由空间规划失败'
                f'（error_code={plan_response.error_code.val}）',
            )
        trajectory = plan_response.trajectory.joint_trajectory
        name_to_index = {
            str(name): index
            for index, name in enumerate(trajectory.joint_names)
        }
        if any(name not in name_to_index for name in JOINT_NAMES):
            raise MotionUnreachableError(f'{phase}：OMPL 轨迹缺少 FR5 关节名')
        waypoints = []
        for point in trajectory.points:
            if any(name_to_index[name] >= len(point.positions) for name in JOINT_NAMES):
                raise MotionUnreachableError(f'{phase}：OMPL 轨迹点位姿维度不完整')
            waypoints.append(np.array(
                [point.positions[name_to_index[name]] for name in JOINT_NAMES],
                dtype=float,
            ))
        return self._resample_and_check(
            seed, goal, waypoints, transform, params, phase, payload,
        )

    def _plan_cartesian(
        self, seed, target_tcp, transform, params, phase, payload=None,
        *, lifting_support_max_z=None,
    ):
        """沿确定性笛卡尔直线采样并检查每一小段。"""
        start = self._flange(seed)
        target = target_tcp.compose(transform.inverse())
        try:
            path = plan_cartesian_joint_path(
                self._model, start.translation, Rotation.from_matrix(start.rotation),
                target.translation, Rotation.from_matrix(target.rotation), seed,
                max_step_m=0.005,
            )
        except ValueError as exc:
            raise MotionUnreachableError(f'{phase}：{exc}') from exc
        previous = seed
        samples = []
        for point in path:
            self._check_sample(
                (previous + point) * 0.5, transform, params, phase, payload,
                lifting_support_max_z=lifting_support_max_z,
            )
            self._check_sample(
                point, transform, params, phase, payload,
                lifting_support_max_z=lifting_support_max_z,
            )
            samples.append(point)
            previous = point
        return samples

    def prepare(
        self, plan: VisionTargetPlan, transform: RigidTransform,
        params: TaskParameters, cancel_requested: Callable[[], bool],
        *, require_controller: bool = True,
    ) -> None:
        """预检完整轨迹，失败时保持未发送轨迹和夹爪命令。"""
        self._segments = {}
        self._segment_timeouts = {}
        self._targets = {}
        self._feedback_floor_m = None
        self._cancel = cancel_requested
        self._check_cancel()
        if self._fault:
            raise TrajectoryUnavailable(self._fault)
        if require_controller and not self._action.server_is_ready():
            raise TrajectoryUnavailable(f'轨迹控制器不可用：{self._settings.action}')
        if self._validity is not None and not self._validity.service_is_ready():
            raise TrajectoryUnavailable('工位 MoveIt 状态有效性服务不可用')
        if self._plan is not None and not self._plan.service_is_ready():
            raise TrajectoryUnavailable(
                f'OMPL 自由空间规划服务不可用：{self._settings.planning_service}',
            )
        scene = self._check_scene_ready()
        initial = self._state().positions
        previous = initial
        targets = self._reachable_targets(
            plan.grasp_tcp_base, plan.place_tcp_base, params, initial,
        )
        lifting_support_max_z = (
            plan.grasp_tcp_base.translation[2]
            + self._settings.lifting_support_clearance_m
            if self._settings.lifting_support_objects
            else None
        )
        checked = {}
        self._check_sample(initial, transform, params, '初始姿态')
        payload = None
        for phase, tcp in targets.items():
            if phase == 'closing_gripper':
                if self._validity is not None and not params.hover_trial:
                    payload = self._bottle_collision_body(plan)
                continue
            if phase == 'opening_gripper':
                payload = None
                continue
            self._check_cancel()
            seed = previous
            if phase in ('approaching_above', 'transporting'):
                samples = self._plan_free_space(
                    seed, tcp, transform, params, phase, payload,
                )
            else:
                samples = self._plan_cartesian(
                    seed, tcp, transform, params, phase, payload,
                    lifting_support_max_z=(
                        lifting_support_max_z if phase == 'lifting' else None
                    ),
                )
            if not samples:
                raise MotionUnreachableError(f'{phase}：没有可执行轨迹点')
            previous = samples[-1]
            segment = self._build_segment(seed, samples, transform)
            segment_timeout_s = max(
                params.motion_timeout_s,
                segment.duration_s
                + 2.0 * self._settings.settle_timeout_s
                + max(5.0, 0.1 * segment.duration_s),
            )
            if segment.duration_s + self._settings.settle_timeout_s >= params.motion_timeout_s:
                self._node.get_logger().info(
                    f'{phase}：计划轨迹预计 {segment.duration_s:.1f} s，'
                    f'超过基础超时 {params.motion_timeout_s:.1f} s；'
                    f'执行超时按计划时长放宽到 {segment_timeout_s:.1f} s',
                )
            self._segment_timeouts[phase] = segment_timeout_s
            checked[phase] = segment
        self._check_seed(initial)
        if self._settings.monitor_scene_changes and scene != self._check_scene_ready():
            raise TrajectoryUnavailable('工位场景在预检期间已变化')
        self._planned_scene = scene
        self._segments = checked
        self._targets = targets
        self._feedback_floor_m = params.min_safe_z_m - self._settings.position_tolerance_m

    def planned_targets(self):
        """返回最近一次预检采用的实际 TCP 阶段目标，供状态机记录使用。"""
        return dict(self._targets)

    def _solve_tcp_goal(self, target_tcp: RigidTransform, seed):
        """求解 TCP 目标的 IK；无解时返回 None。"""
        target_flange = target_tcp.compose(self.flange_tcp.inverse())
        try:
            return self._model.solve(
                target_flange.translation,
                seed,
                target_orientation=Rotation.from_matrix(
                    target_flange.rotation,
                ),
            )
        except ValueError:
            return None

    def _largest_reachable_offset(
        self, grasp_tcp: RigidTransform, configured_m: float,
        minimum_m: float, seed,
    ):
        """从配置高度逐级下探，返回仍能求解 IK 的最大竖直偏移。"""
        steps = max(
            1, int(round((configured_m - minimum_m) / ADAPTIVE_HEIGHT_STEP_M)),
        )
        for index in range(steps + 1):
            height = configured_m - ADAPTIVE_HEIGHT_STEP_M * index
            if height < minimum_m - 1e-9:
                break
            target = grasp_tcp.with_offset([0.0, 0.0, height])
            if self._solve_tcp_goal(target, seed) is not None:
                return height
        return None

    def _reachable_targets(self, grasp_tcp, place_tcp, params, seed):
        """生成阶段目标；超出 FR5 可达范围时自动降低接近/抬升高度。"""
        targets = build_phase_targets(grasp_tcp, place_tcp, params)
        if self._solve_tcp_goal(targets['approaching_above'], seed) is None:
            reduced = self._largest_reachable_offset(
                grasp_tcp, params.approach_height_m,
                MIN_ADAPTIVE_APPROACH_M, seed,
            )
            if reduced is None:
                raise MotionUnreachableError(
                    'approaching_above：抓取点上方 '
                    f'{MIN_ADAPTIVE_APPROACH_M:.2f} m 内没有可达接近点',
                )
            self._node.get_logger().warn(
                f'approaching_above：配置接近高度 '
                f'{params.approach_height_m:.2f} m 超出可达范围，'
                f'已调整为 {reduced:.2f} m',
            )
            params = replace(params, approach_height_m=reduced)
            targets = build_phase_targets(grasp_tcp, place_tcp, params)
        lifting = targets.get('lifting')
        if (
            lifting is not None
            and self._solve_tcp_goal(lifting, seed) is None
        ):
            reduced = self._largest_reachable_offset(
                grasp_tcp, params.lift_height_m,
                MIN_ADAPTIVE_LIFT_M, seed,
            )
            if reduced is None:
                raise MotionUnreachableError(
                    'lifting：抓取点上方 '
                    f'{MIN_ADAPTIVE_LIFT_M:.2f} m 内没有可达抬升点',
                )
            self._node.get_logger().warn(
                f'lifting：配置举升高度 {params.lift_height_m:.2f} m '
                f'超出可达范围，已调整为 {reduced:.2f} m',
            )
            params = replace(params, lift_height_m=reduced)
            targets = build_phase_targets(grasp_tcp, place_tcp, params)
        return targets

    def _bottle_collision_body(self, plan):
        """在搬运阶段检查随 gripper_tcp 移动的瓶体碰撞包络。"""
        diameter_m = plan.bottle_diameter_m
        pose = Pose()
        pose.orientation.x = -np.sqrt(0.5)
        pose.orientation.w = np.sqrt(0.5)
        primitive = SolidPrimitive(type=SolidPrimitive.CYLINDER,
                                   dimensions=[self._settings.payload_length_m, diameter_m / 2.0])
        configured_size = [self._settings.payload_length_m, diameter_m, diameter_m]
        observed_size = list(plan.observed_size_m or configured_size)
        offset = None
        if plan.observed_size_m is not None:
            detection_position = np.asarray(plan.detection_position_base_m)
            base_offset = detection_position - plan.grasp_tcp_base.translation
            offset = plan.grasp_tcp_base.rotation.T @ base_offset
        if plan.bottle_upright:
            # 直立瓶长轴与 gripper_tcp 的 +Z 轴平行，按竖直长方体包络检查。
            height = max(self._settings.payload_length_m, observed_size[2])
            width = max(diameter_m, observed_size[0])
            pose.orientation.x = 0.0
            pose.orientation.y = 0.0
            pose.orientation.z = 0.0
            pose.orientation.w = 1.0
            if offset is not None:
                pose.position.x, pose.position.y, pose.position.z = map(float, offset)
            primitive = SolidPrimitive(
                type=SolidPrimitive.BOX,
                dimensions=[float(width), float(width), float(height)],
            )
        elif plan.observed_axis_yaw_rad is not None:
            yaw = plan.observed_axis_yaw_rad
            axis = plan.grasp_tcp_base.rotation.T @ [np.cos(yaw), np.sin(yaw), 0.0]
            x, y, z, w = Rotation.from_euler('z', np.arctan2(axis[1], axis[0])).as_quat()
            pose.orientation.x, pose.orientation.y = float(x), float(y)
            pose.orientation.z, pose.orientation.w = float(z), float(w)
            if offset is not None:
                pose.position.x, pose.position.y, pose.position.z = map(float, offset)
            dimensions = np.maximum(configured_size, observed_size).tolist()
            primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dimensions)
        body = CollisionObject(
            id='single_bottle_payload', operation=CollisionObject.ADD,
            primitives=[primitive],
            primitive_poses=[pose],
        )
        body.header.frame_id = 'gripper_tcp'
        links = [link.attrib['name'] for link in self._model.robot.findall('link')]
        return AttachedCollisionObject(
            link_name='gripper_tcp', object=body,
            touch_links=[name for name in links if name.startswith('gripper_')],
        )

    def _check_seed(self, expected):
        state = self._state().positions
        accepted, joint_delta, position_error, orientation_error = (
            seed_match_metrics(
                state, expected, self._tcp_from_joints,
                start_tolerance_rad=self._settings.start_tolerance_rad,
                position_tolerance_m=self._settings.position_tolerance_m,
                orientation_tolerance_deg=self._settings.orientation_tolerance_deg,
            )
        )
        if accepted:
            if joint_delta > self._settings.start_tolerance_rad:
                self._node.get_logger().info(
                    f'轨迹起点关节最大偏差 {math.degrees(joint_delta):.2f}°，'
                    f'但 TCP 位姿仍在容差内（{position_error * 1000:.2f} mm，'
                    f'{orientation_error:.3f}°），继续执行',
                )
            return
        raise MotionError(
            '当前关节位置偏离已检查轨迹的起点'
            f'（最大关节差 {math.degrees(joint_delta):.2f}°，'
            f'TCP 差 {position_error * 1000:.1f} mm/'
            f'{orientation_error:.2f}°），停止任务',
        )

    def _tcp_from_joints(self, joints: np.ndarray) -> RigidTransform:
        """用同一模型把关节角换算为 TCP 位姿。"""
        return self._flange(np.asarray(joints, dtype=float)).compose(
            self.flange_tcp,
        )

    def _check_motion(self):
        self._check_cancel()
        state = self._state()
        if self._feedback_floor_m is not None:
            tcp = self._flange(state.positions).compose(self.flange_tcp)
            if tcp.translation[2] < self._feedback_floor_m:
                raise MotionError('实测 TCP 低于高度容差，停止轨迹')
        return state

    def _cancel_late_goal(self, future):
        try:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
        except Exception as exc:
            self._node.get_logger().error(f'迟到轨迹取消失败：{exc}')

    def _stop_active(self, handle, result_future, phase):
        """请求控制器取消，等待可验证的终态，失败时锁定后端。"""
        wait_s = self._settings.response_timeout_s
        try:
            stop = handle.cancel_goal_async()
            response = wait_for_future(result_future, wait_s)
            if response is None or response.status not in (
                GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
                GoalStatus.STATUS_SUCCEEDED,
            ):
                raise RuntimeError('控制器未提供终态')
            # GetResult 的终态是最终判据，即使取消响应还在传输中。
            if stop.done():
                stop.result()
        except Exception as exc:
            self.inhibit(f'{phase}：未确认控制器终止，需现场核对：{exc}')
            raise MotionError(self._fault) from exc

    def move_to_flange(self, phase, target_flange_pose, timeout_s):
        """提交已检查的关节轨迹，等待结果并验证新的法兰到位反馈。"""
        self._check_motion()
        if self._settings.monitor_scene_changes:
            if self._planned_scene != self._check_scene_ready():
                raise MotionError('工位场景已变化，停止剩余轨迹')
        segment = self._segments.pop(phase)
        effective_timeout_s = max(
            timeout_s, self._segment_timeouts.pop(phase, timeout_s),
        )
        planned_target = self._targets.get(phase)
        if planned_target is not None:
            target_flange_pose = planned_target.compose(
                self.flange_tcp.inverse(),
            )
        self._check_seed(segment.seed)
        pending = self._action.send_goal_async(segment.goal)
        try:
            handle = wait_for_future(pending, self._settings.response_timeout_s)
        except Exception as exc:
            self.inhibit(f'{phase}：轨迹接受状态未知，需核对控制器')
            pending.add_done_callback(self._cancel_late_goal)
            raise MotionError(self._fault) from exc
        if handle is None or not handle.accepted:
            self._check_cancel()
            raise MotionError(f'{phase}：控制器拒绝轨迹')

        try:
            result_future = handle.get_result_async()
        except Exception as exc:
            self.inhibit(f'{phase}：无法追踪已接受的轨迹，需现场核对')
            handle.cancel_goal_async()
            raise MotionError(self._fault) from exc
        try:
            result = wait_for_future(
                result_future, effective_timeout_s, self._check_motion,
            )
        except (MotionError, TimeoutError) as exc:
            self._stop_active(handle, result_future, phase)
            if isinstance(exc, TimeoutError):
                raise MotionTimeoutError(f'{phase}：执行超时，已确认控制器终态') from exc
            raise
        except Exception as exc:
            self._stop_active(handle, result_future, phase)
            raise MotionError(f'{phase}：获取轨迹结果失败：{exc}') from exc
        self._check_cancel()
        if result is None or result.status not in (
            GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
        ):
            self._stop_active(handle, result_future, phase)
        if (result.status != GoalStatus.STATUS_SUCCEEDED
                or result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            raise MotionError(f'{phase}：控制器未完成轨迹 {result.result.error_string}')
        final_positions = (
            segment.goal.trajectory.points[-1].positions
            if segment.goal.trajectory.points else None
        )
        return self._wait_at_target(
            phase, target_flange_pose, final_positions,
        )

    def _wait_at_target(self, phase, target, expected_joints=None):
        baseline = self._state().sequence
        deadline = time.monotonic() + self._settings.settle_timeout_s
        while time.monotonic() < deadline:
            state = self._check_motion()
            if state.sequence > baseline:
                actual = self._flange(state.positions)
                error_m = float(np.linalg.norm(actual.translation - target.translation))
                error_deg = target.rotation_angle_deg(actual)
                joint_delta = 0.0
                joint_ok = True
                if expected_joints is not None:
                    joint_ok, joint_delta, _, _ = seed_match_metrics(
                        state.positions, expected_joints,
                        self._tcp_from_joints,
                        start_tolerance_rad=self._settings.start_tolerance_rad,
                        position_tolerance_m=self._settings.position_tolerance_m,
                        orientation_tolerance_deg=(
                            self._settings.orientation_tolerance_deg
                        ),
                    )
                if (error_m <= self._settings.position_tolerance_m
                        and error_deg <= self._settings.orientation_tolerance_deg
                        and joint_ok):
                    detail = ''
                    if joint_delta > self._settings.start_tolerance_rad:
                        detail = (
                            f'（关节最大偏差 {math.degrees(joint_delta):.2f}°）'
                        )
                    self._node.get_logger().info(
                        f'{phase}：反馈到位 {error_m * 1000:.3f} mm，'
                        f'{error_deg:.3f}°{detail}',
                    )
                    return actual
            time.sleep(0.02)
        raise MotionTimeoutError(f'{phase}：控制器完成后未收到容差内的到位反馈')


def flange_tcp_from_urdf(model: FR5Model) -> RigidTransform:
    """从 robot_state_publisher 同款 URDF 读取夹爪 TCP 安装变换。"""
    for element in model.robot.findall('joint'):
        if element.find('child').attrib['link'] != 'gripper_tcp':
            continue
        if element.attrib['type'] != 'fixed' or element.find('parent').attrib['link'] != 'flange':
            break
        joint = Joint.from_xml(element)
        return RigidTransform(joint.rotation.as_matrix(), joint.translation)
    raise ValueError('夹爪 URDF 必须定义固定关节 flange → gripper_tcp')
