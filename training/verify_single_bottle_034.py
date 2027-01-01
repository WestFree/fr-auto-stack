"""离线验收正式单瓶 Action、ros2_control 假硬件、轨迹终态和 TF。"""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from configure_bottle_scene_035 import apply_boxes
from action_msgs.msg import GoalStatus, GoalStatusArray
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.action.client import qos_profile_action_status_default
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener

from fr_auto_stack_interfaces.action import RunStackTask
from fr_auto_stack_interfaces.msg import DetectedObject, DetectedObjectArray
from fr_auto_stack_task.gripper_task import EXECUTION_PHASES
from fr_auto_stack_task.task_node import make_detection_qos, make_feedback_qos


CONTROLLER = '/bottle_mock/sim_arm_controller/follow_joint_trajectory'
FIXTURE = (0.40, -0.20, 0.28)


def spin_until(node, check, timeout_s, description):
    """在验收节点上持续处理消息，超时附带场景说明。"""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        result = check()
        if result:
            return result
        rclpy.spin_once(node, timeout_sec=0.05)
    raise TimeoutError(description)


def detection(node, point, age_s):
    """创建与生产视觉输出相同的固定单瓶消息。"""
    now = Time(nanoseconds=node.get_clock().now().nanoseconds - int(age_s * 1e9))
    frame = DetectedObjectArray()
    frame.header.frame_id = 'base_link'
    frame.header.stamp = now.to_msg()
    item = DetectedObject()
    item.header = frame.header
    item.object_id = 'bottle-0'
    item.class_name = 'bottle'
    item.pose.position.x, item.pose.position.y, item.pose.position.z = point
    item.pose.orientation.w = 1.0
    item.size.x, item.size.y, item.size.z = (0.23, 0.06, 0.06)
    item.confidence = 0.99
    frame.objects = [item]
    return frame


class Acceptance:
    """启动验收客户端并记录控制器实际收到的 Goal，覆盖零运动断言。"""

    def __init__(self, node):
        """绑定假硬件 launch 固定使用的端点。"""
        self.node = node
        self.trajectories = {}
        self.feedback = []
        self.sub = node.create_subscription(
            GoalStatusArray, CONTROLLER + '/_action/status', self._status,
            qos_profile_action_status_default,
        )
        self.action = ActionClient(
            node, RunStackTask, '/task/run_stack_task',
            feedback_sub_qos_profile=make_feedback_qos(),
        )
        self.feedback_sub = node.create_subscription(
            RunStackTask.Impl.FeedbackMessage, '/task/run_stack_task/_action/feedback',
            lambda msg: self.feedback.append(msg.feedback), make_feedback_qos(),
        )
        self.controller = ActionClient(node, FollowJointTrajectory, CONTROLLER)
        self.publish = node.create_publisher(
            DetectedObjectArray, '/vision/detected_objects', make_detection_qos(),
        )
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def _status(self, message):
        for status in message.status_list:
            self.trajectories[bytes(status.goal_info.goal_id.uuid)] = status.status

    def ready(self):
        """确认两个控制器处于活跃状态、任务入口和 TF 均可用。"""
        assert self.action.wait_for_server(timeout_sec=45.0), '任务 Action 未启动，请查看 launch.log'
        assert self.controller.wait_for_server(timeout_sec=15.0), '轨迹控制器未启动'
        service = self.node.create_client(
            ListControllers, '/bottle_mock/controller_manager/list_controllers',
        )
        assert service.wait_for_service(timeout_sec=8.0), '控制管理器未启动'

        def active():
            future = service.call_async(ListControllers.Request())
            spin_until(self.node, future.done, 2.0, '读取控制器状态超时')
            states = {item.name: item.state for item in future.result().controller}
            names = ('joint_state_broadcaster', 'sim_arm_controller')
            return states if all(states.get(name) == 'active' for name in names) else None

        states = spin_until(self.node, active, 8.0, '两个控制器未同时进入 active')
        spin_until(self.node, lambda: self.publish.get_subscription_count(), 5.0, '任务未订阅视觉')
        spin_until(
            self.node, lambda: self.node.count_publishers('/task/run_stack_task/_action/feedback'),
            5.0, '未收到任务反馈话题',
        )
        return states

    def position(self, link):
        """获取窗口末端 TF 并返回基座系平移。"""
        spin_until(
            self.node, lambda: self.buffer.can_transform('base_link', link, Time()),
            6.0, f'未收到 base_link → {link}',
        )
        translation = self.buffer.lookup_transform('base_link', link, Time()).transform.translation
        return [translation.x, translation.y, translation.z]

    def _publish_detection(self, point, age_s):
        for _ in range(4):
            self.publish.publish(detection(self.node, point, age_s))
            rclpy.spin_once(self.node, timeout_sec=0.05)
        time.sleep(0.08)

    def run(self, *, dry_run=False, point=FIXTURE, age_s=0.0, cancel=False):
        """运行正式任务并返回此 Goal 对应的轨迹状态、阶段与执行结果。"""
        baseline = set(self.trajectories)
        self.feedback = []
        if point is not None:
            self._publish_detection(point, age_s)
        goal = RunStackTask.Goal(target_count=1, dry_run=dry_run)
        future = self.action.send_goal_async(goal)
        spin_until(self.node, future.done, 4.0, '任务 Goal 响应超时')
        handle = future.result()
        assert handle.accepted, '任务 Goal 被拒绝'
        if cancel:
            spin_until(
                self.node,
                lambda: any(state == GoalStatus.STATUS_EXECUTING
                            for key, state in self.trajectories.items() if key not in baseline),
                8.0, '控制器未进入活动轨迹，无法验证在途取消',
            )
            request = handle.cancel_goal_async()
            spin_until(self.node, request.done, 5.0, '任务取消响应超时')
            assert request.result().goals_canceling, '任务未接受取消'
        response = handle.get_result_async()
        spin_until(self.node, response.done, 35.0, '任务结果超时')
        for _ in range(5):
            rclpy.spin_once(self.node, timeout_sec=0.04)
        wrapped = response.result()
        result = wrapped.result
        if result.success:
            spin_until(
                self.node, lambda: any(item.progress == 1.0 for item in self.feedback),
                2.0, '成功任务未发布完成反馈',
            )
        feedback = [[item.phase, item.progress] for item in self.feedback]
        return {
            'action_status': wrapped.status,
            'success': result.success,
            'placed_count': result.placed_count,
            'error_code': result.error_code,
            'message': result.message,
            'feedback': feedback,
            'trajectory_statuses': [state for key, state in self.trajectories.items()
                                    if key not in baseline],
        }

    def close(self):
        """显式释放验收使用的客户端。"""
        self.action.destroy()
        self.controller.destroy()


def verify(acceptance, report, scene):
    """验证正常流程、零轨迹前置拒绝和在途取消。"""
    report['controllers'] = acceptance.ready()
    if scene is not None:
        report['scene_objects'] = apply_boxes(scene)
    report['initial_tcp_m'] = acceptance.position('gripper_tcp')
    report['initial_camera_m'] = acceptance.position('camera_color_optical_frame')
    assert np.allclose(report['initial_tcp_m'], (0.40, -0.20, 0.40), atol=0.001)

    dry = report['dry_run'] = acceptance.run(dry_run=True)
    assert dry['success'] and not dry['trajectory_statuses'], dry
    assert '完整关节轨迹' in dry['message'], dry

    stale = report['stale'] = acceptance.run(age_s=4.0)
    assert stale['error_code'] == 'STALE_DETECTION' and not stale['trajectory_statuses'], stale

    unreachable = report['unreachable'] = acceptance.run(point=(0.0, 0.0, 0.10))
    assert unreachable['error_code'] == 'PLANNING_FAILED', unreachable
    assert not unreachable['trajectory_statuses'], unreachable

    canceled = report['cancel'] = acceptance.run(cancel=True)
    assert canceled['action_status'] == GoalStatus.STATUS_CANCELED, canceled
    assert canceled['error_code'] == 'CANCELLED' and canceled['placed_count'] == 0, canceled
    assert canceled['trajectory_statuses'] == [GoalStatus.STATUS_CANCELED], canceled
    assert 'descending_to_grasp' not in [phase for phase, _ in canceled['feedback']], canceled

    success = report['success'] = acceptance.run()
    assert success['success'] and success['placed_count'] == 1, success
    assert success['trajectory_statuses'] == [GoalStatus.STATUS_SUCCEEDED] * 6, success
    phases = list(dict.fromkeys(
        phase for phase, _ in success['feedback'] if phase in EXECUTION_PHASES
    ))
    assert phases == list(EXECUTION_PHASES), success
    progress = [value for _, value in success['feedback']]
    assert progress == sorted(progress) and progress[-1] == 1.0, success
    assert 'open -> close -> open' in success['message'], success
    assert 'real_placed_count=0' in success['message'], success
    final_tcp = report['final_tcp_m'] = acceptance.position('gripper_tcp')
    assert np.allclose(final_tcp, (0.40, 0.20, 0.35), atol=0.002), final_tcp


def verify_scene_obstacle(acceptance, report, output):
    """注入确定与末端重叠的世界物体，证明实际 MoveIt 阻止了任务。"""
    obstacle = output / 'blocked_scene.yaml'
    obstacle.write_text(
        'boxes:\n  - id: blocking_fixture\n    center_m: [0.40, 0.20, 0.35]\n'
        '    size_m: [0.24, 0.24, 0.20]\n', encoding='utf-8',
    )
    report['blocked_scene_objects'] = apply_boxes(obstacle)
    blocked = report['scene_blocked'] = acceptance.run()
    assert blocked['error_code'] == 'PLANNING_FAILED', blocked
    assert not blocked['trajectory_statuses'], blocked
    assert 'blocking_fixture' in blocked['message'], blocked


def verify_rgb_replay(acceptance, report, args):
    """让生产视觉入口读取真实瓶子照片和明确标注的合成对齐深度。"""
    import cv2

    width, height = 640, 480
    rgb = cv2.imread(str(args.rgb))
    if rgb is None:
        raise ValueError(f'无法读取瓶子回放图片 {args.rgb}')
    rgb = cv2.resize(rgb, (width, height))
    depth = np.full((height, width), args.synthetic_depth_m, dtype='<f4')
    info = CameraInfo(width=width, height=height)
    info.k = [615.0, 0.0, width / 2.0, 0.0, 615.0, height / 2.0, 0.0, 0.0, 1.0]
    color = Image(height=height, width=width, encoding='bgr8', step=width * 3, data=rgb.tobytes())
    aligned = Image(
        height=height, width=width, encoding='32FC1', step=width * 4, data=depth.tobytes(),
    )
    node = acceptance.node
    options = [
        'color_topic:=/bottle_replay/color', 'depth_topic:=/bottle_replay/depth',
        'camera_info_topic:=/bottle_replay/info', 'target_frame:=base_link',
        f'model_path:={args.weights.resolve()}', 'target_class:=bottle', 'device:=cpu',
        'max_targets:=1',
        'detect_rate_hz:=4.0', 'confidence_threshold:=0.9', 'publish_debug_image:=false',
    ]
    command = [args.vision_python, '-m', 'fr_auto_stack_vision.vision_node', '--ros-args']
    for option in options:
        command.extend(['-p', option])
    color_pub = node.create_publisher(Image, '/bottle_replay/color', make_detection_qos())
    depth_pub = node.create_publisher(Image, '/bottle_replay/depth', make_detection_qos())
    info_pub = node.create_publisher(CameraInfo, '/bottle_replay/info', make_detection_qos())
    observations = []
    subscription = node.create_subscription(
        DetectedObjectArray, '/vision/detected_objects', observations.append, make_detection_qos(),
    )
    next_frame = 0.0

    def replay():
        nonlocal next_frame
        current = time.monotonic()
        if current >= next_frame:
            next_frame = current + 0.12
            # TF 来自已经发布的静止关节状态。给图像时间戳留一个 TF 周期。
            stamp = Time(nanoseconds=node.get_clock().now().nanoseconds - 100_000_000).to_msg()
            color.header = aligned.header = info.header = Header(
                frame_id='camera_color_optical_frame', stamp=stamp,
            )
            info_pub.publish(info)
            depth_pub.publish(aligned)
            color_pub.publish(color)
        frames = [frame for frame in observations if frame.header.frame_id == 'base_link'
                  and len(frame.objects) == 1 and frame.objects[0].confidence >= 0.9]
        return frames if len(frames) >= 3 else None

    env = os.environ.copy()
    env.update(
        OMP_NUM_THREADS='2', MKL_NUM_THREADS='2',
        YOLO_CONFIG_DIR=str((args.output / 'ultralytics').resolve()),
        MPLCONFIGDIR=str((args.output / 'matplotlib').resolve()),
    )
    with (args.output / 'vision_replay.log').open('w', encoding='utf-8') as log:
        process = subprocess.Popen(
            command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            observations.clear()
            frames = spin_until(node, replay, 50.0, 'RGB-D 回放未输出 3 帧单瓶基座系定位')
            item = frames[-1].objects[0]
            point = item.pose.position
            report['image_replay'] = {
                'photo': str(args.rgb.resolve()), 'weights': str(args.weights.resolve()),
                'synthetic_depth_m': args.synthetic_depth_m,
                'detected_frames': len(frames), 'class_name': item.class_name,
                'confidence': item.confidence, 'point_base_m': [point.x, point.y, point.z],
            }
            result = acceptance.run(point=None)
            report['image_replay']['task'] = result
            assert result['success'], result
            assert result['trajectory_statuses'] == [GoalStatus.STATUS_SUCCEEDED] * 6, result
        finally:
            stop_launch(process)
            node.destroy_subscription(subscription)


def stop_launch(process):
    """停止且回收本脚本独占的 launch，超时则清理进程组。"""
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    try:
        return process.wait(timeout=10.0)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        return process.wait(timeout=5.0)


def main():
    """启动隔离域中的假硬件验收并写入可复查的结果。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--eye-in-hand', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--domain', type=int, default=107)
    parser.add_argument('--scene', type=Path)
    parser.add_argument('--arm-srdf', type=Path)
    parser.add_argument('--rgb', type=Path)
    parser.add_argument('--weights', type=Path)
    parser.add_argument('--vision-python')
    parser.add_argument('--synthetic-depth-m', type=float, default=0.22)
    args = parser.parse_args()
    replay = (args.rgb, args.weights, args.vision_python)
    if any(replay) and not all(replay):
        parser.error('RGB-D 回放需要同时指定 --rgb、--weights 和 --vision-python')
    if all(replay) and (not args.weights.is_file() or not 0.1 <= args.synthetic_depth_m <= 1.8):
        parser.error('回放需要本地权重和在 0.1–1.8 m 范围内的合成深度')
    args.output.mkdir(parents=True, exist_ok=True)
    os.environ.update(
        ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
        ROS_LOG_DIR=str(args.output.resolve() / 'ros_logs'),
    )
    launch = [
        'ros2', 'launch', 'fr_auto_stack_task', 'single_bottle_mock.launch.py',
        f'eye_in_hand_config:={args.eye_in_hand.resolve()}', f'ros_domain_id:={args.domain}',
    ]
    if args.scene is not None:
        launch.append('check_scene:=true')
    if args.arm_srdf is not None:
        launch.append(f'arm_srdf:={args.arm_srdf.resolve()}')
    report = {'domain': args.domain, 'passed': False}
    with (args.output / 'launch.log').open('w', encoding='utf-8') as log:
        process = subprocess.Popen(
            launch, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        node = None
        acceptance = None
        try:
            rclpy.init(args=[])
            node = rclpy.create_node('verify_single_bottle_034')
            acceptance = Acceptance(node)
            verify(acceptance, report, args.scene)
            if args.rgb is not None:
                verify_rgb_replay(acceptance, report, args)
            if args.scene is not None:
                verify_scene_obstacle(acceptance, report, args.output)
            report['passed'] = True
        except Exception as exc:
            report['error'] = str(exc)
        finally:
            if acceptance is not None:
                acceptance.close()
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
            report['launch_exit_code'] = stop_launch(process)
    path = args.output / 'summary.json'
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f'{path}: passed={report["passed"]}, launch_exit={report["launch_exit_code"]}')
    if not report['passed']:
        print(report.get('error'))
    return 0 if report['passed'] and report['launch_exit_code'] == 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
