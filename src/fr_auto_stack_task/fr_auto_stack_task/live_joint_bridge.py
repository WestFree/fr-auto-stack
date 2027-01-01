"""把 Fairino 只读关节流转换成 ROS 2 JointState 的桥接节点。"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState


DEFAULT_JOINT_NAMES = ('j1', 'j2', 'j3', 'j4', 'j5', 'j6')


def parse_joint_line(line: str) -> list[float] | None:
    """解析读取器的一行 JSON，返回弧度制六关节角，失败返回 None。"""
    try:
        payload = json.loads(line)
    except (TypeError, ValueError):
        return None
    if not isinstance(payload, dict) or payload.get('ok') is not True:
        return None
    values = payload.get('joints_deg')
    if not isinstance(values, list) or len(values) != 6:
        return None
    angles = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        try:
            degrees = float(value)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(degrees):
            return None
        angles.append(math.radians(degrees))
    return angles


class LiveJointBridge(Node):
    """启动只读关节读取器并在 ROS 话题上持续发布当前姿态。"""

    def __init__(self) -> None:
        """读取参数、创建发布器并启动后台关节读取线程。"""
        super().__init__('fr5_live_joint_bridge')
        reader_command = str(
            self.declare_parameter('reader_command', '').value,
        ).strip()
        if not reader_command:
            raise ValueError('必须配置 reader_command 参数')
        reader_path = Path(reader_command).expanduser()
        if not reader_path.is_file():
            raise FileNotFoundError(f'只读关节读取器不存在：{reader_path}')
        if not os.access(reader_path, os.X_OK):
            raise PermissionError(f'只读关节读取器不可执行：{reader_path}')

        self._reader_command = str(reader_path.resolve())
        self._robot_ip = str(
            self.declare_parameter('robot_ip', '127.0.0.1').value,
        ).strip()
        if not self._robot_ip:
            raise ValueError('robot_ip 不能为空')
        self._rate_hz = float(
            self.declare_parameter('reader_rate_hz', 10.0).value,
        )
        if not math.isfinite(self._rate_hz) or not 1.0 <= self._rate_hz <= 50.0:
            raise ValueError('reader_rate_hz 必须在 1 到 50 Hz 之间')
        self._retry_s = float(
            self.declare_parameter('retry_delay_s', 1.0).value,
        )
        if not math.isfinite(self._retry_s) or self._retry_s < 0.0:
            raise ValueError('retry_delay_s 必须是非负有限数值')

        joint_names = self.declare_parameter(
            'joint_names', list(DEFAULT_JOINT_NAMES),
        ).value
        if not isinstance(joint_names, (list, tuple)) or len(joint_names) != 6:
            raise ValueError('joint_names 必须包含 6 个名称')
        self._joint_names = tuple(str(name) for name in joint_names)

        self._publisher = self.create_publisher(JointState, 'joint_states', 10)
        self._process = None
        self._process_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._last_warning_s = 0.0
        self._connected = False
        self._worker = threading.Thread(
            target=self._run, name='fr5-joint-reader', daemon=True,
        )
        self._worker.start()

    def _warn_throttled(self, message: str, interval_s: float = 2.0) -> None:
        """限制重复错误日志频率。"""
        now = time.monotonic()
        if now - self._last_warning_s >= interval_s:
            self.get_logger().warning(message)
            self._last_warning_s = now

    def _drain_stderr(self, stream) -> None:
        """把读取器标准错误转发为节流日志。"""
        if stream is None:
            return
        for line in stream:
            text = str(line).strip()
            if text:
                self._warn_throttled(f'关节读取器：{text}')

    def _publish_joints(self, angles_rad: list[float]) -> None:
        """以当前 ROS 时间戳发布一次六轴关节角。"""
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(self._joint_names)
        message.position = angles_rad
        self._publisher.publish(message)

    def _run(self) -> None:
        """维护只读读取子进程，并把有效关节 JSON 转为 JointState。"""
        command = [
            self._reader_command,
            '--ip', self._robot_ip,
            '--rate-hz', str(self._rate_hz),
        ]
        while not self._stop_event.is_set():
            try:
                process = subprocess.Popen(
                    command,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    bufsize=1,
                )
            except OSError as exc:
                self._warn_throttled(f'无法启动只读关节读取器：{exc}')
                self._stop_event.wait(self._retry_s)
                continue

            with self._process_lock:
                self._process = process
            stderr_thread = threading.Thread(
                target=self._drain_stderr,
                args=(process.stderr,),
                name='fr5-joint-reader-stderr',
                daemon=True,
            )
            stderr_thread.start()
            try:
                if process.stdout is not None:
                    for line in process.stdout:
                        if self._stop_event.is_set():
                            break
                        angles = parse_joint_line(line)
                        if angles is None:
                            self._warn_throttled(
                                f'只读关节读取器返回无效数据：{line.strip()}',
                            )
                            continue
                        self._publish_joints(angles)
                        if not self._connected:
                            self._connected = True
                            self.get_logger().info(
                                f'已连接只读关节流 {self._robot_ip}，'
                                '开始实时更新 /joint_states',
                            )
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                with self._process_lock:
                    self._process = None

            if not self._stop_event.is_set():
                self._connected = False
                self._warn_throttled(
                    f'只读关节读取器已退出（code={process.returncode}），'
                    f'{self._retry_s:.1f} s 后重试',
                )
                self._stop_event.wait(self._retry_s)

    def close(self) -> None:
        """停止读取器并等待后台线程退出。"""
        self._stop_event.set()
        with self._process_lock:
            process = self._process
        if process is not None and process.poll() is None:
            process.terminate()
        self._worker.join(timeout=3.0)
        if process is not None and process.poll() is None:
            process.kill()
            process.wait()


def main(argv=None) -> int:
    """启动实时关节桥接节点。"""
    rclpy.init(args=argv)
    node = None
    try:
        node = LiveJointBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        print(f'实时关节桥启动失败：{exc}', file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
