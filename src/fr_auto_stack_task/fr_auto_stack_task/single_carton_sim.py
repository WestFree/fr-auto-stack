"""在隔离的 ros2_control 假硬件上演练单箱轨迹。"""

import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import time
from uuid import uuid4
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from control_msgs.action import FollowJointTrajectory
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

from .fr5_kinematics import FR5Model, JOINT_NAMES, TOP_DOWN, coordinates
from .single_carton_demo import Position, build_steps


HARDWARE_PLUGIN = 'mock_components/GenericSystem'
CONTROLLER = 'sim_arm_controller'


def fake_parameters(model: FR5Model, initial: np.ndarray, namespace: str) -> dict:
    """生成只含假硬件的控制器参数。"""
    robot = deepcopy(model.robot)
    control = ET.SubElement(robot, 'ros2_control', name='FR5Mock', type='system')
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = HARDWARE_PLUGIN
    for name, value in zip(JOINT_NAMES, initial, strict=True):
        joint = ET.SubElement(control, 'joint', name=name)
        ET.SubElement(joint, 'command_interface', name='position')
        state = ET.SubElement(joint, 'state_interface', name='position')
        ET.SubElement(state, 'param', name='initial_value').text = str(float(value))
        ET.SubElement(joint, 'state_interface', name='velocity')
    if [item.text for item in robot.iter('plugin')] != [HARDWARE_PLUGIN]:
        raise ValueError('模拟描述只允许 GenericSystem 插件')
    return {
        f'{namespace}/controller_manager': {'ros__parameters': {
            'robot_description': ET.tostring(robot, encoding='unicode'),
            'update_rate': 100,
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
            CONTROLLER: {'type': 'joint_trajectory_controller/JointTrajectoryController'},
        }},
        f'{namespace}/joint_state_broadcaster': {'ros__parameters': {'use_local_topics': True}},
        f'{namespace}/{CONTROLLER}': {'ros__parameters': {
            'joints': list(JOINT_NAMES),
            'command_interfaces': ['position'],
            'state_interfaces': ['position', 'velocity'],
        }},
    }


def wait_result(node, future, timeout: float):
    """等待模拟控制器响应，超时则结束演练。"""
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError('模拟控制器响应超时')
    return future.result()


def execute_path(model, path, namespace):
    """执行分段目标，并从模拟关节反馈计算实际末端位置。"""
    node = rclpy.create_node('demo', namespace=namespace)
    poses = []
    records = []
    tilt_error_deg = float('inf')

    def on_state(message: JointState) -> None:
        nonlocal tilt_error_deg
        positions = dict(zip(message.name, message.position))
        if all(name in positions and np.isfinite(positions[name]) for name in JOINT_NAMES):
            angles = np.array([positions[name] for name in JOINT_NAMES])
            points, orientation = model.forward(angles)
            poses.append(points)
            tilt_error_deg = float(np.rad2deg((TOP_DOWN.inv() * orientation).magnitude()))

    node.create_subscription(
        JointState, f'{namespace}/joint_state_broadcaster/joint_states',
        on_state, qos_profile_sensor_data,
    )
    client = ActionClient(
        node, FollowJointTrajectory, f'{namespace}/{CONTROLLER}/follow_joint_trajectory',
    )
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            raise TimeoutError('未找到隔离的模拟轨迹控制器')
        for step, samples in path:
            if samples:
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = list(JOINT_NAMES)
                for index, angles in enumerate(samples, start=1):
                    point = JointTrajectoryPoint()
                    point.positions = angles.tolist()
                    point.time_from_start = Duration(nanoseconds=120_000_000 * index).to_msg()
                    goal.trajectory.points.append(point)
                handle = wait_result(node, client.send_goal_async(goal), 3.0)
                if not handle.accepted:
                    raise RuntimeError(f'{step.phase}：模拟控制器拒绝目标')
                response = wait_result(node, handle.get_result_async(), len(samples) * 0.12 + 4.0)
                if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
                    raise RuntimeError(f'{step.phase}：{response.result.error_string}')
                previous_size = len(poses)
                deadline = time.monotonic() + 1.0
                while len(poses) == previous_size and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if len(poses) == previous_size:
                    raise RuntimeError(f'{step.phase}：没有收到新的模拟关节状态')
            measured = poses[-1][-1]
            error = float(np.linalg.norm(measured - coordinates(step.position)))
            if error > 0.002:
                raise RuntimeError(f'{step.phase}：仿真末端误差 {error * 1000:.2f} mm')
            if tilt_error_deg > 1.0:
                raise RuntimeError(f'{step.phase}：仿真工具姿态误差 {tilt_error_deg:.2f}°')
            records.append({
                'phase': step.phase, 'tip_m': measured.tolist(), 'error_m': error,
                'orientation_error_deg': tilt_error_deg,
            })
            print(f'{step.phase}: {measured.round(4).tolist()} m，误差 {error * 1000:.2f} mm', flush=True)
    finally:
        client.destroy()
        node.destroy_node()
    return np.array(poses), records


def draw_trace(poses: np.ndarray, folder: Path) -> None:
    """保存从假硬件关节反馈重建的轨迹图。"""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    figure = Figure(figsize=(9, 6))
    figure.subplots_adjust(left=0.05, right=0.97, top=0.9, bottom=0.1, wspace=0.35)
    FigureCanvasAgg(figure)
    arm = figure.add_subplot(121, projection='3d')
    side = figure.add_subplot(122)
    tip = poses[:, -1, :]
    arm.plot(*tip.T, color='tab:blue', label='Measured TCP path')
    for index in np.linspace(0, len(poses) - 1, 5, dtype=int):
        arm.plot(*poses[index].T, marker='.', alpha=0.35, color='tab:gray')
    arm.set(xlabel='X (m)', ylabel='Y (m)', zlabel='Z (m)', title='FR5 virtual joints')
    arm.legend(loc='upper left')
    side.plot(tip[:, 1], tip[:, 2], color='tab:blue')
    side.scatter([-0.20, 0.20], [0.25, 0.25], color='tab:orange', zorder=3)
    side.text(-0.20, 0.23, 'A', ha='center')
    side.text(0.20, 0.23, 'B', ha='center')
    side.set(xlabel='Y (m)', ylabel='Z (m)', title='TCP path in base_link', ylim=(0.21, 0.42))
    side.set_aspect('equal')
    side.grid(alpha=0.4)
    figure.savefig(folder / 'fr5_sim_path.png', dpi=150)


def main() -> int:
    """启动隔离仿真、验证末端位置并清理进程。"""
    parser = argparse.ArgumentParser(description='FR5 固定工位单箱假硬件演练')
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    model = FR5Model(args.urdf)
    steps = build_steps(Position(0.40, -0.20, 0.25), Position(0.40, 0.20, 0.25), 0.10)
    initial, path = model.sample_path(steps)

    args.output.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = '103'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    namespace = f'/fr5_mock_{uuid4().hex[:12]}'
    controller_bin = Path(get_package_prefix('controller_manager')) / 'lib/controller_manager'
    with TemporaryDirectory() as temporary, (args.output / 'mock_controller.log').open('w') as log:
        config = Path(temporary) / 'mock.yaml'
        os.environ['ROS_LOG_DIR'] = str(Path(temporary) / 'ros_logs')
        config.write_text(yaml.safe_dump(fake_parameters(model, initial, namespace)), encoding='utf-8')
        manager = subprocess.Popen(
            [str(controller_bin / 'ros2_control_node'), '--ros-args',
             '-r', f'__ns:={namespace}', '--params-file', str(config)],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            for controller in ('joint_state_broadcaster', CONTROLLER):
                subprocess.run(
                    [str(controller_bin / 'spawner'), controller, '-c',
                     f'{namespace}/controller_manager', '--controller-manager-timeout', '8'],
                    check=True, timeout=15,
                )
            rclpy.init(args=[])
            try:
                poses, records = execute_path(model, path, namespace)
            finally:
                rclpy.try_shutdown()
        finally:
            stop_manager(manager)

    summary = {'hardware': HARDWARE_PLUGIN, 'moved_boxes': 0, 'stages': records}
    (args.output / 'fr5_sim_result.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    draw_trace(poses, args.output)
    print(f'模拟流程完成，实际搬运数量=0，结果目录：{args.output}')
    return 0


def stop_manager(process: subprocess.Popen) -> None:
    """结束本次启动的控制器进程组。"""
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


if __name__ == '__main__':
    raise SystemExit(main())
