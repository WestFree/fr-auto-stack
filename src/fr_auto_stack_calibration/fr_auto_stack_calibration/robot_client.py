"""通过外部 arm_control 常驻进程读取法兰位姿."""

from __future__ import annotations

import os
import queue
import subprocess
import threading
import time

from fr_auto_stack_calibration.robot_pose import (
    RobotPose,
    RobotPoseError,
    parse_pose_line,
)


class RobotClientError(RuntimeError):
    """表示机械臂位姿客户端启动、通信或退出失败."""


class RobotPoseClient:
    """管理 arm_control --server 子进程并逐次请求 --pose."""

    def __init__(
        self,
        command: str,
        brand: str,
        ip_address: str,
        use_drag_teach: bool = True,
        startup_timeout_sec: float = 10.0,
        pose_timeout_sec: float = 3.0,
    ) -> None:
        """保存连接参数，构造时不启动子进程."""
        if not command:
            raise RobotClientError('arm_control 命令为空')
        if not brand or not ip_address:
            raise RobotClientError('机械臂品牌或 IP 为空')
        self._command = command
        self._brand = brand
        self._ip_address = ip_address
        self._use_drag_teach = use_drag_teach
        self._startup_timeout_sec = startup_timeout_sec
        self._pose_timeout_sec = pose_timeout_sec
        self._process: subprocess.Popen[str] | None = None
        self._lines: queue.Queue[str | None] = queue.Queue()
        self._reader_thread: threading.Thread | None = None

    @property
    def is_running(self) -> bool:
        """返回子进程是否仍在运行."""
        return self._process is not None and self._process.poll() is None

    def start(self) -> None:
        """启动 arm_control --server，等待 READY 边界."""
        if self._process is not None:
            raise RobotClientError('arm_control 已启动')
        argv = [
            self._command,
            self._brand,
            self._ip_address,
            '--server',
        ]
        if self._use_drag_teach:
            argv.append('--dragteach')
        try:
            self._process = subprocess.Popen(
                argv,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                env=os.environ.copy(),
            )
        except OSError as exc:
            raise RobotClientError(
                f'无法启动 arm_control: {exc}'
            ) from exc
        self._reader_thread = threading.Thread(
            target=self._reader_loop,
            daemon=True,
        )
        self._reader_thread.start()
        startup_lines: list[str] = []
        deadline = time.monotonic() + self._startup_timeout_sec
        try:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise RobotClientError(
                        '等待 arm_control READY 超时；输出: '
                        + ' | '.join(startup_lines[-8:])
                    )
                line = self._get_line(remaining)
                startup_lines.append(line)
                if line.strip() == 'READY':
                    if self._use_drag_teach and not any(
                        '拖动示教: ✅' in item
                        for item in startup_lines
                    ):
                        raise RobotClientError(
                            'arm_control 已启动，但输出未确认'
                            '拖动示教已开启；拒绝继续采集'
                        )
                    return
        except Exception:
            self.close()
            raise

    def _reader_loop(self) -> None:
        """后台读取 arm_control 标准输出，避免管道阻塞."""
        process = self._process
        if process is None or process.stdout is None:
            self._lines.put(None)
            return
        try:
            for line in process.stdout:
                self._lines.put(line.rstrip('\n'))
        finally:
            self._lines.put(None)

    def _get_line(self, timeout_sec: float) -> str:
        """读取一行并附带超时和 EOF 检查."""
        try:
            line = self._lines.get(timeout=max(0.001, timeout_sec))
        except queue.Empty as exc:
            raise RobotClientError('读取 arm_control 输出超时') from exc
        if line is None:
            raise RobotClientError('arm_control 已退出')
        return line

    def read_pose(self) -> RobotPose:
        """发送 --pose 并解析本次返回的法兰位姿."""
        if not self.is_running or self._process is None:
            raise RobotClientError('arm_control 未运行')
        if self._process.stdin is None:
            raise RobotClientError('arm_control 标准输入不可用')
        try:
            self._process.stdin.write('--pose\n')
            self._process.stdin.flush()
        except OSError as exc:
            raise RobotClientError(f'向 arm_control 写入失败: {exc}') from exc
        deadline = time.monotonic() + self._pose_timeout_sec
        output_lines: list[str] = []
        parsed: RobotPose | None = None
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise RobotClientError('等待 POSE 响应超时')
            line = self._get_line(remaining)
            output_lines.append(line)
            if line.strip() == 'END':
                break
            if line.strip().startswith('POSE '):
                try:
                    parsed = parse_pose_line(line)
                except RobotPoseError as exc:
                    raise RobotClientError(str(exc)) from exc
        if parsed is None:
            raise RobotClientError(
                '--pose 响应中没有 POSE 行: ' + ' | '.join(output_lines)
            )
        return parsed

    def close(self) -> None:
        """关闭标准输入并回收 arm_control 子进程."""
        process = self._process
        if process is None:
            return
        if process.stdin is not None:
            try:
                process.stdin.close()
            except OSError:
                pass
        try:
            process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2.0)
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=1.0)
        self._process = None
        self._reader_thread = None
