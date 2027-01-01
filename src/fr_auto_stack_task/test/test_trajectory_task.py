"""验收控制器超时、规划前置检查和真实接口在模拟服务下的行为。"""

import json
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import CollisionObject, MoveItErrorCodes
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetStateValidity
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

from fr_auto_stack_interfaces.action import RunStackTask
from fr_auto_stack_interfaces.msg import DetectedObject, DetectedObjectArray
from fr_auto_stack_task.fr5_kinematics import FR5Model, JOINT_NAMES
from fr_auto_stack_task.gripper_pick_place_sim import INITIAL_JOINT_SEED
from fr_auto_stack_task.gripper_task import RigidTransform, top_down_rotation
from fr_auto_stack_task.task_node import TaskNode, make_detection_qos, make_feedback_qos
from fr_auto_stack_task.task_session import TaskSessionError
from fr_auto_stack_task.trajectory_backend import (
    lifting_support_contact_allowed,
    scene_snapshot,
    seed_match_metrics,
    wait_for_future,
)


class Fixture:
    """隔离测试域中的可控轨迹、关节反馈、场景和工具 DO 服务。"""

    def __init__(self, mode, cancel_supported, scene_valid, real, bridge_type, tool_success,
                 extra_params, bottle_top_m, recorded=None):
        """构建工作站接口的纯 ROS 替身，不启动真机硬件。"""
        model = FR5Model(
            Path(__file__).resolve().parents[1] / 'urdf/fairino5_v6_gripper.urdf',
            terminal_link='flange', tip_offset=np.zeros(3),
        )
        self.joints = model.solve(
            np.array([0.40, -0.20, 0.575]), INITIAL_JOINT_SEED,
            target_orientation=Rotation.from_matrix(top_down_rotation()),
        ).tolist()
        if recorded is not None:
            self.joints = np.deg2rad(recorded['observation_joints_deg']).tolist()
        self.recorded = recorded
        self.bottle_top_m = bottle_top_m
        self.received = []
        self.segment_starts = []
        self.validity_calls = 0
        self.payload_checks = 0
        self.after_approach = 'visible'
        self.cancelled = threading.Event()
        self.release = threading.Event()
        self.tool_calls = []
        self.plan_requests = []
        self.plan_payload_counts = []
        self.node = rclpy.create_node('trajectory_task_fixture')
        group = ReentrantCallbackGroup()
        states = '/bottle_mock/test_joint_states'
        controller = '/bottle_mock/test_arm/follow_joint_trajectory'
        self.position_publisher = self.node.create_publisher(
            JointState, states, qos_profile_sensor_data,
        )
        self.detection_publisher = self.node.create_publisher(
            DetectedObjectArray, '/vision/detected_objects', make_detection_qos(),
        )
        self.node.create_timer(0.04, self._publish, callback_group=group)

        def run(handle):
            self.received.append(handle.request)
            self.segment_starts.append(self.joints[:])
            if mode == 'finish':
                self.joints = list(handle.request.trajectory.points[-1].positions)
                handle.succeed()
                return FollowJointTrajectory.Result()
            while not self.release.wait(0.02):
                if handle.is_cancel_requested:
                    handle.canceled()
                    self.cancelled.set()
                    return FollowJointTrajectory.Result()
            handle.abort()
            return FollowJointTrajectory.Result()

        cancel_response = CancelResponse.ACCEPT if cancel_supported else CancelResponse.REJECT
        self.server = ActionServer(
            self.node, FollowJointTrajectory, controller, run, callback_group=group,
            cancel_callback=lambda _: cancel_response,
        )

        def validity(request, response):
            self.validity_calls += 1
            assert tuple(request.robot_state.joint_state.name) == JOINT_NAMES
            for payload in request.robot_state.attached_collision_objects:
                assert payload.link_name == 'gripper_tcp'
                expected = SolidPrimitive.BOX if self.recorded else SolidPrimitive.CYLINDER
                assert payload.object.primitives[0].type == expected
                self.payload_checks += 1
            response.valid = scene_valid or self.validity_calls < 8
            return response

        self.node.create_service(GetStateValidity, '/verify_scene', validity, callback_group=group)

        def plan(request, response):
            motion = request.motion_plan_request
            self.plan_requests.append(motion)
            self.plan_payload_counts.append(
                len(motion.start_state.attached_collision_objects),
            )
            start_map = dict(zip(
                motion.start_state.joint_state.name,
                motion.start_state.joint_state.position,
            ))
            goal_map = {}
            if motion.goal_constraints:
                goal_map = {
                    item.joint_name: item.position
                    for item in motion.goal_constraints[0].joint_constraints
                }
            if (
                not all(name in start_map for name in JOINT_NAMES)
                or not all(name in goal_map for name in JOINT_NAMES)
            ):
                response.motion_plan_response.error_code.val = (
                    MoveItErrorCodes.INVALID_ROBOT_STATE
                )
                return response
            start = np.array([start_map[name] for name in JOINT_NAMES])
            goal = np.array([goal_map[name] for name in JOINT_NAMES])
            trajectory = response.motion_plan_response.trajectory.joint_trajectory
            trajectory.joint_names = list(JOINT_NAMES)
            for fraction in (0.0, 0.5, 1.0):
                point = JointTrajectoryPoint()
                point.positions = (start + fraction * (goal - start)).tolist()
                point.time_from_start.sec = 0
                point.time_from_start.nanosec = 100_000_000
                trajectory.points.append(point)
            response.motion_plan_response.error_code.val = MoveItErrorCodes.SUCCESS
            return response

        self.node.create_service(GetMotionPlan, '/verify_plan', plan, callback_group=group)
        if bridge_type is not None:
            def scene(_, response):
                response.scene.world.collision_objects = [CollisionObject(
                    id='workbench', primitives=[SolidPrimitive(
                        type=SolidPrimitive.BOX, dimensions=[0.46, 0.90, 0.06],
                    )],
                )]
                return response

            self.node.create_service(
                GetPlanningScene, '/verify_scene_objects', scene, callback_group=group,
            )

            def command(request, response):
                self.tool_calls.append(request.cmd_str)
                response.cmd_res = '0' if tool_success else '501'
                return response

            self.node.create_service(bridge_type, '/verify_tool_do', command, callback_group=group)
        overrides = {
            'execution_backend': 'trajectory_real' if real else 'trajectory_mock',
            'joint_states_topic': states,
            'trajectory_action': controller,
            'state_validity_service': '/verify_scene',
            'planning_service': '/verify_plan',
            'controller_response_timeout_s': 0.8,
            'controller_settle_timeout_s': 0.35,
            'min_point_period_s': 0.03,
            'max_joint_speed_rad_s': 2.0,
            'motion_timeout_s': 2.5,
            'gripper_open_time_s': 0.0,
            'gripper_close_time_s': 0.0,
        }
        if real:
            overrides.update(site_motion_enabled=True, tool_do_service='/verify_tool_do',
                             planning_scene_service='/verify_scene_objects',
                             site_setup_verified=True, motion_timeout_s=10.0,
                             gripper_open_pulse_ms=17, gripper_close_pulse_ms=29)
        overrides.update(extra_params or {})
        parameters = [Parameter(k, value=v) for k, v in overrides.items()]
        self.task = TaskNode(parameter_overrides=parameters)
        self.client = ActionClient(
            self.node, RunStackTask, '/task/run_stack_task',
            feedback_sub_qos_profile=make_feedback_qos(), callback_group=group,
        )
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(self.task)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()

    def _publish(self):
        stamp = self.node.get_clock().now().to_msg()
        state = JointState(name=list(JOINT_NAMES), position=self.joints)
        state.header.stamp = stamp
        self.position_publisher.publish(state)
        frame = DetectedObjectArray()
        frame.header.frame_id = 'base_link'
        frame.header.stamp = stamp
        item = DetectedObject(object_id='bottle-0', class_name='bottle', confidence=0.99)
        item.header = frame.header
        item.pose.orientation.w = 1.0
        item.pose.position.x = 0.40
        item.pose.position.y = -0.20
        item.pose.position.z = self.bottle_top_m
        item.size.x, item.size.y, item.size.z = (0.23, 0.06, 0.06)
        if self.recorded is not None:
            observed = self.recorded['observation']
            x, y, z = observed['position_m']
            item.pose.position.x, item.pose.position.y, item.pose.position.z = x, y, z
            q = Rotation.from_euler('z', observed['axis_yaw_deg'], degrees=True).as_quat()
            item.pose.orientation.z, item.pose.orientation.w = float(q[2]), float(q[3])
            item.confidence = observed['confidence']
        if self.received and self.after_approach == 'shifted':
            item.pose.position.x += 0.03
        if not self.received or self.after_approach != 'lost':
            frame.objects = [item]
        self.detection_publisher.publish(frame)

    def execute(self, *, dry_run=False):
        """运行生产任务 Action 并返回最终结果。"""
        assert self.client.wait_for_server(timeout_sec=3.0)
        time.sleep(0.18)
        request = RunStackTask.Goal(target_count=1, dry_run=dry_run)
        goal = wait_for_future(self.client.send_goal_async(request), 2.0)
        return wait_for_future(goal.get_result_async(), 30.0).result

    def close(self):
        """退出可能故意阻塞的控制器替身并清理执行器。"""
        self.release.set()
        self.executor.shutdown(timeout_sec=5.0)
        self.thread.join(timeout=5.0)
        self.client.destroy()
        self.server.destroy()
        self.task.destroy_node()
        self.node.destroy_node()


@pytest.fixture
def fixture(monkeypatch):
    """各用例自行选择控制器和碰撞返回值。"""
    monkeypatch.setenv('ROS_DOMAIN_ID', '108')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init(args=[])
    instances = []

    def create(mode='finish', allow_cancel=True, scene_valid=True, bridge=None,
               tool_success=True, extra_params=None, bottle_top_m=0.28, recorded=None):
        current = Fixture(
            mode, allow_cancel, scene_valid, bridge is not None, bridge, tool_success,
            extra_params, bottle_top_m, recorded,
        )
        instances.append(current)
        return current

    yield create
    for current in instances:
        current.close()
    rclpy.try_shutdown()


def test_collision_rejects_before_any_motion(fixture):
    """路径后续采样点失效时，控制器仍未收到任何轨迹。"""
    robot = fixture(scene_valid=False)
    result = robot.execute()
    assert result.error_code == 'PLANNING_FAILED'
    assert '工位状态有效性' in result.message
    assert not robot.received and robot.validity_calls == 8


class ContactStub:
    """构造仅带接触物体名称的接触记录。"""

    def __init__(self, first: str, second: str) -> None:
        self.contact_body_1 = first
        self.contact_body_2 = second


def test_lifting_support_contact_only_allows_payload_and_support() -> None:
    """起瓶初期只放行瓶体与指定托盘的接触，其他碰撞仍拒绝."""
    contacts = [ContactStub('pallet', 'single_bottle_payload')]
    common = {
        'tcp_z_m': -0.492,
        'max_tcp_z_m': -0.484,
        'contacts': contacts,
        'support_objects': ('pallet',),
    }
    assert lifting_support_contact_allowed(phase='lifting', **common)
    assert not lifting_support_contact_allowed(phase='transporting', **common)
    assert not lifting_support_contact_allowed(
        phase='lifting',
        **{**common, 'tcp_z_m': -0.483},
    )
    assert not lifting_support_contact_allowed(
        phase='lifting',
        **{**common, 'contacts': [ContactStub('obstacle_5', 'single_bottle_payload')]},
    )
    assert not lifting_support_contact_allowed(
        phase='lifting',
        **{**common, 'contacts': [ContactStub('pallet', 'gripper_body')]},
    )


def test_seed_match_uses_pose_for_near_singular_joint_difference() -> None:
    """肘部近奇异时，TCP 位姿一致的关节差应被接受，大偏差仍拒绝。"""
    model = FR5Model(
        Path(__file__).resolve().parents[1] / 'urdf/fairino5_v6_gripper.urdf',
        terminal_link='gripper_tcp',
        tip_offset=np.zeros(3),
    )

    def tcp_from_joints(joints: np.ndarray) -> RigidTransform:
        position, rotation = model.forward_terminal(joints)
        return RigidTransform(rotation.as_matrix(), position)

    expected = np.deg2rad([
        129.21, -35.31, 11.49, -64.07, -89.81, 126.35,
    ])
    near_null = np.deg2rad([
        129.2176, -34.6358, 10.0898, -63.3356, -89.8103, 126.3576,
    ])
    far = np.deg2rad([
        129.2403, -32.6130, 5.8893, -61.1324, -89.8113, 126.3802,
    ])
    settings = {
        'start_tolerance_rad': 0.01,
        'position_tolerance_m': 0.002,
        'orientation_tolerance_deg': 0.5,
    }
    accepted, joint_delta, position_error, orientation_error = (
        seed_match_metrics(near_null, expected, tcp_from_joints, **settings)
    )
    assert accepted
    assert joint_delta > 0.01
    assert position_error < 0.002
    assert orientation_error < 0.5
    accepted, joint_delta, _, _ = seed_match_metrics(
        far, expected, tcp_from_joints, **settings,
    )
    assert not accepted
    assert joint_delta > 0.05


def test_scene_snapshot_compares_content_and_detects_geometry_changes() -> None:
    """场景快照不应受 CDR 填充字节影响，但必须识别真实几何变化."""
    def pedestal():
        item = CollisionObject(id='base_pedestal')
        item.header.frame_id = 'base_link'
        item.pose.position.z = -0.335
        item.pose.orientation.w = 1.0
        item.primitives = [SolidPrimitive(
            type=SolidPrimitive.CYLINDER, dimensions=[0.67, 0.09],
        )]
        return item

    baseline = scene_snapshot([pedestal()])
    assert scene_snapshot([pedestal()]) == baseline
    moved = pedestal()
    moved.pose.position.z = -0.300
    assert scene_snapshot([moved]) != baseline
    renamed = pedestal()
    renamed.id = 'other_object'
    assert scene_snapshot([renamed]) != baseline


def test_unverified_site_cannot_enable_motion(fixture):
    """显式打开运动时，未确认的站点仍在构造阶段被拒绝。"""
    with pytest.raises(TaskSessionError, match='尚未完成现场验收'):
        TaskNode(parameter_overrides=[
            Parameter('execution_backend', value='trajectory_real'),
            Parameter('site_motion_enabled', value=True),
            Parameter('gripper_open_pulse_ms', value=1),
            Parameter('gripper_close_pulse_ms', value=1),
        ])


def test_formal_dry_run_uses_ompl_free_space_and_cartesian_grasp(fixture):
    """自由空间两段走 OMPL，抓取、抬升、放置和退避保持直线，dry-run 不运动。"""
    robot = fixture(extra_params={'motion_timeout_s': 20.0})
    result = robot.execute(dry_run=True)
    assert result.success and not robot.received, result.message
    backend = robot.task._trajectory
    assert len(backend._segments) == 6
    assert len(robot.plan_requests) == 2
    assert robot.plan_payload_counts == [0, 1]

    def tcp_of(phase):
        point = backend._segments[phase].goal.trajectory.points[-1]
        return backend._flange(np.asarray(point.positions)).compose(backend.flange_tcp)

    grasp = tcp_of('descending_to_grasp')
    approach = tcp_of('approaching_above')
    lift = tcp_of('lifting')
    transport = tcp_of('transporting')
    place = tcp_of('descending_to_place')
    retreat = tcp_of('retreating')
    session = robot.task.config.session
    assert approach.translation == pytest.approx(
        grasp.translation + [0.0, 0.0, session.approach_height_m], abs=1e-5,
    )
    assert lift.translation == pytest.approx(
        grasp.translation + [0.0, 0.0, session.lift_height_m], abs=1e-5,
    )
    assert transport.translation == pytest.approx(
        place.translation + [0.0, 0.0, session.approach_height_m], abs=1e-5,
    )
    assert retreat.translation == pytest.approx(
        place.translation + [0.0, 0.0, session.retreat_height_m], abs=1e-5,
    )
    for phase in ('descending_to_grasp', 'lifting', 'descending_to_place', 'retreating'):
        points = backend._segments[phase].goal.trajectory.points
        assert len(points) >= 1
    for request in robot.plan_requests:
        assert request.group_name == 'fairino5_v6_group'
        assert request.allowed_planning_time > 0.0


def test_recorded_site_frame_and_joint_state_preflight(fixture, tmp_path):
    """同一正式 Action 从实测起点预检连续关节路径和完整放置位姿。"""
    root = Path(__file__).resolve().parents[1]
    data = json.loads((root / 'test/data/fr5_site_bottle_observation.json').read_text())
    urdf = ET.parse(root / 'urdf/fairino5_v6_gripper.urdf')
    origin = urdf.find("joint[@name='gripper_tcp_fixed']/origin")
    origin.set('xyz', ' '.join(map(str, data['flange_to_tcp_m'])))
    model = tmp_path / 'site_fixture.urdf'
    urdf.write(model)
    robot = fixture(recorded=data, extra_params={
        'kinematics_urdf': str(model), 'min_confidence': 0.70,
        'grasp_orientation_rpy_deg': data['grasp_rpy_deg'],
        'place_orientation_rpy_deg': data['place_rpy_deg'],
        'place_position_m': data['place_tcp_m'], 'workspace_radius_m': 0.98,
        'bottle_axis_grasp_height_m': 0.011, 'closing_axis_tool_deg': 46.6,
        'min_safe_z_m': -0.505, 'min_elbow_bend_deg': 3.0,
        'max_tcp_speed_m_s': 0.010, 'max_joint_speed_rad_s': 0.04,
        'approach_height_m': 0.10, 'lift_height_m': 0.10, 'retreat_height_m': 0.04,
        'motion_timeout_s': 90.0,
    })
    result = robot.execute(dry_run=True)
    assert result.success and not robot.received, result.message
    backend = robot.task._trajectory
    assert len(backend._segments) == 6
    assert robot.validity_calls > 100 and robot.payload_checks > 0
    final_point = backend._segments['descending_to_place'].goal.trajectory.points[-1]
    tcp = backend._flange(np.asarray(final_point.positions)).compose(backend.flange_tcp)
    assert tcp.translation == pytest.approx(data['place_tcp_m'], abs=1e-5)
    expected = Rotation.from_euler('xyz', data['place_rpy_deg'], degrees=True).as_matrix()
    assert tcp.rotation == pytest.approx(expected, abs=1e-5)
    executed = robot.execute()
    assert executed.success and executed.placed_count == 1, executed.message
    assert len(robot.received) == 6


def test_recorded_site_rotated_bottle_tracking_preflight(fixture, tmp_path):
    """瓶在台面水平旋转后，抓取姿态跟随并通过 IK 与碰撞预检。"""
    root = Path(__file__).resolve().parents[1]
    data = json.loads((root / 'test/data/fr5_site_bottle_observation.json').read_text())
    delta_deg = 15.0
    data['observation']['axis_yaw_deg'] = -41.3 + delta_deg
    urdf = ET.parse(root / 'urdf/fairino5_v6_gripper.urdf')
    origin = urdf.find("joint[@name='gripper_tcp_fixed']/origin")
    origin.set('xyz', ' '.join(map(str, data['flange_to_tcp_m'])))
    model = tmp_path / 'site_fixture.urdf'
    urdf.write(model)
    robot = fixture(recorded=data, extra_params={
        'kinematics_urdf': str(model), 'min_confidence': 0.70,
        'grasp_orientation_rpy_deg': data['grasp_rpy_deg'],
        'grasp_yaw_tracks_bottle_axis': True,
        'grasp_reference_axis_yaw_deg': -41.3,
        'place_orientation_rpy_deg': data['place_rpy_deg'],
        'place_position_m': data['place_tcp_m'], 'workspace_radius_m': 0.98,
        'bottle_axis_grasp_height_m': 0.011, 'closing_axis_tool_deg': 46.6,
        'min_safe_z_m': -0.505, 'min_elbow_bend_deg': 3.0,
        'max_tcp_speed_m_s': 0.010, 'max_joint_speed_rad_s': 0.04,
        'approach_height_m': 0.10, 'lift_height_m': 0.10, 'retreat_height_m': 0.04,
        'motion_timeout_s': 90.0, 'require_pregrasp_recheck': False,
    })
    result = robot.execute(dry_run=True)
    assert result.success and not robot.received, result.message
    backend = robot.task._trajectory
    assert len(backend._segments) == 6
    assert robot.validity_calls > 100 and robot.payload_checks > 0
    final_point = backend._segments['descending_to_grasp'].goal.trajectory.points[-1]
    tcp = backend._flange(np.asarray(final_point.positions)).compose(backend.flange_tcp)
    reference = Rotation.from_euler(
        'xyz', data['grasp_rpy_deg'], degrees=True,
    ).as_matrix()
    expected = (
        Rotation.from_euler('z', delta_deg, degrees=True).as_matrix()
        @ reference
    )
    assert tcp.rotation == pytest.approx(expected, abs=1e-5)
    assert tcp.translation == pytest.approx(data['grasp_tcp_m'], abs=1e-5)


@pytest.mark.parametrize('after_approach', ['lost', 'shifted'])
def test_pregrasp_rejects_loss_and_drift_before_second_trajectory(fixture, after_approach):
    """预抓后必须重验新帧，丢失或漂移不允许下降。"""
    robot = fixture(extra_params={
        'require_pregrasp_recheck': True, 'pregrasp_recheck_timeout_s': 0.22,
    })
    robot.after_approach = after_approach
    result = robot.execute()
    assert result.error_code == 'INVALID_OBSERVATION', result.message
    assert 'descending_to_grasp' in result.message and len(robot.received) == 1


def test_default_flow_skips_pregrasp_wait(fixture):
    """默认不重验时首帧后直接完成六段轨迹，不在预抓点等待新帧。"""
    robot = fixture()
    robot.after_approach = 'lost'
    result = robot.execute()
    assert result.success and result.placed_count == 1, result.message
    assert len(robot.received) == 6


def test_real_site_can_disable_pregrasp_recheck(fixture):
    """真实站点显式关闭预抓重验时仍可完成配置加载。"""
    bridge = pytest.importorskip('fairino_msgs.srv').RemoteCmdInterface
    robot = fixture(bridge=bridge)
    assert robot.task._pregrasp_recheck is False


def test_hover_trial_emits_three_slow_segments(fixture):
    """悬空试夹只预检和执行三段轨迹，关节采样按慢速配置计时。"""
    robot = fixture(extra_params={
        'hover_trial_above_detection_m': 0.10, 'max_joint_speed_rad_s': 0.08,
        'approach_height_m': 0.04, 'retreat_height_m': 0.04, 'motion_timeout_s': 30.0,
    })
    result = robot.execute()
    assert result.success and result.placed_count == 0, result.message
    assert '5/5 阶段' in result.message and '0.100 m' in result.message
    assert len(robot.received) == 3
    assert robot.payload_checks == 0
    for request, initial in zip(robot.received, robot.segment_starts, strict=True):
        last_positions = np.array(initial)
        last_time = 0.0
        for point in request.trajectory.points:
            stamp = point.time_from_start
            elapsed = stamp.sec + stamp.nanosec * 1e-9
            delta = np.array(point.positions) - last_positions
            velocity = np.max(np.abs(delta)) / (elapsed - last_time)
            assert velocity <= 0.080001
            last_positions, last_time = np.array(point.positions), elapsed


def test_slow_transport_extends_timeout_instead_of_rejecting(fixture):
    """低速跨工位搬运按计划时长放宽执行超时，不再被固定预算拒绝。"""
    robot = fixture(extra_params={
        'motion_timeout_s': 2.5,
        'max_tcp_speed_m_s': 0.002,
        'max_joint_speed_rad_s': 0.04,
        'place_position_m': [0.40, -0.10, 0.40],
        'approach_height_m': 0.04,
        'lift_height_m': 0.04,
        'retreat_height_m': 0.04,
    })
    result = robot.execute(dry_run=True)
    assert result.success, result.message
    backend = robot.task._trajectory
    durations = {
        phase: segment.duration_s
        for phase, segment in backend._segments.items()
    }
    assert len(durations) == 6
    assert max(durations.values()) > 2.5
    for phase, timeout_s in backend._segment_timeouts.items():
        assert timeout_s >= durations[phase]
    executed = robot.execute()
    assert executed.success and executed.placed_count == 1, executed.message
    assert len(robot.received) == 6


def test_hover_trial_rejects_start_below_observed_clearance(fixture):
    """起始 TCP 低于根据观测计算的试夹高度时，任务发送零条轨迹。"""
    robot = fixture(extra_params={'hover_trial_above_detection_m': 0.10}, bottle_top_m=0.32)
    result = robot.execute()
    assert result.error_code == 'PLANNING_FAILED', result.message
    assert '初始姿态' in result.message
    assert not robot.received


def test_hover_trial_transfers_without_attached_bottle(fixture):
    """ROS 轨迹预检覆盖空载转运全程，且没有附着瓶体。"""
    robot = fixture(extra_params={
        'hover_trial_above_detection_m': 0.10, 'hover_trial_transfer_to_place': True,
        'place_position_m': [0.40, -0.10, 0.40], 'max_joint_speed_rad_s': 0.04,
        'max_tcp_speed_m_s': 0.010,
        'approach_height_m': 0.04, 'lift_height_m': 0.04, 'retreat_height_m': 0.04,
        'motion_timeout_s': 90.0,
    })
    result = robot.execute()
    assert result.success and result.placed_count == 0, result.message
    assert '8/8 阶段' in result.message and '空载转运到放置点后张开' in result.message
    assert len(robot.received) == 6
    assert robot.validity_calls > 0 and robot.payload_checks == 0
    backend = robot.task._trajectory
    for request, initial in zip(robot.received, robot.segment_starts, strict=True):
        angles_before = np.array(initial)
        time_before = 0.0
        for point in request.trajectory.points:
            stamp = point.time_from_start
            elapsed = stamp.sec + stamp.nanosec * 1e-9
            angles = np.array(point.positions)
            interval = elapsed - time_before
            assert np.max(np.abs(angles - angles_before)) / interval <= 0.040001
            joint_samples = (angles_before, (angles_before + angles) * 0.5, angles)
            positions = [backend._flange(q).compose(backend.flange_tcp).translation
                         for q in joint_samples]
            distances = np.linalg.norm(np.diff(positions, axis=0), axis=1)
            assert 2.0 * np.max(distances) / interval <= 0.010001
            angles_before, time_before = angles, elapsed


def test_timeout_confirms_controller_cancel(fixture):
    """控制器迟迟没有完成时，任务取消轨迹并等待已取消终态。"""
    robot = fixture(mode='stall')
    result = robot.execute()
    assert result.error_code == 'TIMEOUT', result.message
    assert robot.cancelled.is_set() and len(robot.received) == 1


def test_timeout_without_terminal_latches_backend(fixture):
    """控制器拒绝取消且终态未知时，第二次任务在发送轨迹前被拒绝。"""
    robot = fixture(mode='stall', allow_cancel=False)
    result = robot.execute()
    assert result.error_code == 'EXECUTION_FAILED', result.message
    assert '未确认控制器终止' in result.message
    retry = robot.execute()
    assert retry.error_code == 'ROBOT_NOT_READY', retry.message
    assert len(robot.received) == 1


def test_orderly_shutdown_cancels_active_trajectory(fixture):
    """任务节点接到退出信号时先取消在途轨迹。"""
    robot = fixture(mode='stall')
    assert robot.client.wait_for_server(timeout_sec=3.0)
    time.sleep(0.18)
    goal = wait_for_future(robot.client.send_goal_async(RunStackTask.Goal(target_count=1)), 2.0)
    deadline = time.monotonic() + 4.0
    while not robot.received and time.monotonic() < deadline:
        time.sleep(0.02)
    assert robot.received
    robot.task.begin_shutdown()
    result = wait_for_future(goal.get_result_async(), 4.0).result
    assert result.error_code == 'CANCELLED' and robot.cancelled.is_set(), result.message
    retry = wait_for_future(robot.client.send_goal_async(RunStackTask.Goal(target_count=1)), 2.0)
    assert not retry.accepted


@pytest.mark.parametrize('tool_success', [True, False])
def test_real_profile_with_simulated_fairino_services(fixture, tool_success):
    """在隔离域调用厂商原始服务类型，验证 DO 顺序和故障停机。"""
    bridge = pytest.importorskip('fairino_msgs.srv').RemoteCmdInterface
    robot = fixture(bridge=bridge, tool_success=tool_success)
    result = robot.execute()
    if tool_success:
        assert result.success and result.placed_count == 0, result.message
        assert len(robot.received) == 6
        assert '实物搬运待现场确认' in result.message
        assert robot.payload_checks > 0
        assert robot.tool_calls == ['PulseToolDO(0,17)', 'PulseToolDO(1,29)', 'PulseToolDO(0,17)']
    else:
        assert result.error_code == 'EXECUTION_FAILED' and not robot.received, result.message
        assert robot.tool_calls == ['PulseToolDO(0,17)']
        assert robot.execute().error_code == 'ROBOT_NOT_READY'
