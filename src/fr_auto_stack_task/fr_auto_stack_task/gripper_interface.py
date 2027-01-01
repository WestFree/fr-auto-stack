"""夹爪控制接口、假夹爪和 Fairino 工具 DO 适配。"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass
from enum import Enum
import math
import time
from typing import Any


class GripperCommandState(Enum):
    """夹爪最近一次成功下发的命令状态。"""

    UNKNOWN = 'unknown'
    OPEN = 'open'
    CLOSED = 'closed'
    FAULT = 'fault'


class GripperBackendError(RuntimeError):
    """表示夹爪指令下发失败或底层适配器异常。"""


class GripperTimeoutError(GripperBackendError):
    """表示夹爪指令在等待稳定时超时。"""


@dataclass(frozen=True)
class GripperEvent:
    """后端记录的夹爪命令事件。"""

    timestamp_s: float
    command: str
    phase: str
    success: bool
    commanded_state: str
    message: str = ''
    placeholder: bool = False

    def to_dict(self) -> dict[str, Any]:
        """转换为可写入 JSON 的字典。"""
        return asdict(self)


class GripperBackend(ABC):
    """任务层依赖的夹爪抽象接口。"""

    @abstractmethod
    def open(self) -> bool:
        """下发张开指令并等待稳定，返回是否成功。"""

    @abstractmethod
    def close(self) -> bool:
        """下发闭合指令并等待稳定，返回是否成功。"""

    @abstractmethod
    def commanded_state(self) -> GripperCommandState:
        """返回最近一次成功下发的命令状态。"""

    @abstractmethod
    def settle_time_s(self) -> tuple[float, float]:
        """返回张开和闭合的等待时间，单位为秒。"""

    def timing_placeholder(self) -> bool:
        """返回当前时间参数是否为占位值。"""
        return False

    def set_context_phase(self, phase: str) -> None:
        """记录调用方当前阶段，供假后端写日志使用。"""
        del phase


def _validate_time(value: float, name: str) -> float:
    """校验非负且有限的时间参数。"""
    if isinstance(value, bool):
        raise ValueError(f'{name} 不能是布尔值')
    try:
        converted = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} 不是合法数值: {value!r}') from exc
    if not math.isfinite(converted) or converted < 0.0:
        raise ValueError(f'{name} 必须是有限且非负的数值')
    return converted


class FakeGripperBackend(GripperBackend):
    """不访问任何硬件的夹爪实现，支持事件记录和故障注入。"""

    def __init__(
        self,
        open_time_s: float = 0.5,
        close_time_s: float = 0.5,
        timing_placeholder: bool = True,
        sleep_fn: Any | None = None,
        clock: Any | None = None,
        fail_on_command: str | None = None,
        fail_on_command_index: int = 1,
        fail_mode: str = 'return_false',
    ) -> None:
        """初始化假夹爪及故障注入参数。"""
        self._open_time_s = _validate_time(open_time_s, 'open_time_s')
        self._close_time_s = _validate_time(close_time_s, 'close_time_s')
        self._timing_placeholder = bool(timing_placeholder)
        self._sleep = time.sleep if sleep_fn is None else sleep_fn
        self._clock = time.monotonic if clock is None else clock
        if fail_on_command not in (None, 'open', 'close'):
            raise ValueError('fail_on_command 只能是 open、close 或 None')
        if fail_mode not in ('return_false', 'raise', 'timeout'):
            raise ValueError(
                'fail_mode 只能是 return_false、raise 或 timeout',
            )
        if int(fail_on_command_index) < 1:
            raise ValueError('fail_on_command_index 必须大于等于 1')
        self._fail_on_command = fail_on_command
        self._fail_on_command_index = int(fail_on_command_index)
        self._fail_mode = fail_mode
        self._state = GripperCommandState.UNKNOWN
        self._phase = 'unknown'
        self._events: list[GripperEvent] = []
        self._command_counts = {'open': 0, 'close': 0}

    @property
    def events(self) -> tuple[GripperEvent, ...]:
        """返回按时间顺序记录的夹爪事件。"""
        return tuple(self._events)

    def commanded_state(self) -> GripperCommandState:
        """返回最近一次命令状态。"""
        return self._state

    def settle_time_s(self) -> tuple[float, float]:
        """返回张开和闭合的占位或配置等待时间。"""
        return self._open_time_s, self._close_time_s

    def timing_placeholder(self) -> bool:
        """返回时间参数是否为占位值。"""
        return self._timing_placeholder

    def set_context_phase(self, phase: str) -> None:
        """记录当前任务阶段。"""
        self._phase = str(phase)

    def _record(
        self,
        command: str,
        success: bool,
        message: str = '',
    ) -> None:
        """追加一条事件记录。"""
        self._events.append(
            GripperEvent(
                timestamp_s=float(self._clock()),
                command=command,
                phase=self._phase,
                success=success,
                commanded_state=self._state.value,
                message=message,
                placeholder=self._timing_placeholder,
            ),
        )

    def _perform(self, command: str) -> bool:
        """执行一次 open 或 close 假动作。"""
        self._command_counts[command] += 1
        count = self._command_counts[command]
        target_state = (
            GripperCommandState.OPEN
            if command == 'open'
            else GripperCommandState.CLOSED
        )
        duration = (
            self._open_time_s if command == 'open' else self._close_time_s
        )
        if (
            self._fail_on_command == command
            and count == self._fail_on_command_index
        ):
            message = f'注入夹爪失败：{command} 第 {count} 次'
            self._state = GripperCommandState.FAULT
            self._record(command, False, message)
            if self._fail_mode == 'raise':
                raise GripperBackendError(message)
            if self._fail_mode == 'timeout':
                raise GripperTimeoutError(message)
            return False
        try:
            if duration > 0.0:
                self._sleep(duration)
        except TimeoutError as exc:
            message = f'夹爪等待超时：{exc}'
            self._state = GripperCommandState.FAULT
            self._record(command, False, message)
            raise GripperTimeoutError(message) from exc
        except Exception as exc:
            message = f'夹爪等待时间异常：{exc}'
            self._state = GripperCommandState.FAULT
            self._record(command, False, message)
            return False
        self._state = target_state
        self._record(command, True)
        return True

    def open(self) -> bool:
        """模拟张开夹爪并等待占位时间。"""
        return self._perform('open')

    def close(self) -> bool:
        """模拟闭合夹爪并等待占位时间。"""
        return self._perform('close')


class FairinoToolDOGripper(GripperBackend):
    """使用驱动内的工具 DO 脉冲控制螺杆夹爪。"""

    def __init__(
        self,
        rpc: Any,
        open_time_s: float,
        close_time_s: float,
        open_pulse_ms: int,
        close_pulse_ms: int,
        timing_placeholder: bool = False,
        sleep_fn: Any | None = None,
        clock: Any | None = None,
    ) -> None:
        """注入 RPC 对象，禁止在此处创建真实连接。"""
        if not callable(getattr(rpc, 'pulse', None)):
            raise ValueError('rpc 必须提供可调用的 pulse 方法')
        for duration in (open_pulse_ms, close_pulse_ms):
            if type(duration) is not int or not 1 <= duration <= 2000:
                raise ValueError('夹爪脉宽必须是 1–2000 ms 的整数')
        self._rpc = rpc
        self._open_pulse_ms = open_pulse_ms
        self._close_pulse_ms = close_pulse_ms
        self._open_time_s = _validate_time(open_time_s, 'open_time_s')
        self._close_time_s = _validate_time(close_time_s, 'close_time_s')
        self._timing_placeholder = bool(timing_placeholder)
        self._sleep = time.sleep if sleep_fn is None else sleep_fn
        self._clock = time.monotonic if clock is None else clock
        self._state = GripperCommandState.UNKNOWN
        self._phase = 'unknown'
        self._events: list[GripperEvent] = []
        self._last_error = ''

    @property
    def events(self) -> tuple[GripperEvent, ...]:
        """返回按时间顺序记录的夹爪事件。"""
        return tuple(self._events)

    @property
    def last_error(self) -> str:
        """返回最近一次错误说明。"""
        return self._last_error

    def commanded_state(self) -> GripperCommandState:
        """返回最近一次成功下发的命令状态。"""
        return self._state

    def settle_time_s(self) -> tuple[float, float]:
        """返回张开和闭合的等待时间。"""
        return self._open_time_s, self._close_time_s

    def timing_placeholder(self) -> bool:
        """返回时间参数是否为占位值。"""
        return self._timing_placeholder

    def set_context_phase(self, phase: str) -> None:
        """记录当前任务阶段。"""
        self._phase = str(phase)

    def _record(
        self,
        command: str,
        success: bool,
        message: str = '',
    ) -> None:
        """追加一条事件记录。"""
        self._events.append(
            GripperEvent(
                timestamp_s=float(self._clock()),
                command=command,
                phase=self._phase,
                success=success,
                commanded_state=self._state.value,
                message=message,
                placeholder=self._timing_placeholder,
            ),
        )

    def _write_target(self, command: str) -> bool:
        """驱动确认脉冲结束、两路清零后，再等待机械稳定。"""
        if command == 'open':
            channel, pulse_ms = 0, self._open_pulse_ms
            duration, target_state = self._open_time_s, GripperCommandState.OPEN
        else:
            channel, pulse_ms = 1, self._close_pulse_ms
            duration, target_state = self._close_time_s, GripperCommandState.CLOSED
        try:
            result = self._rpc.pulse(channel, pulse_ms)
            if result != 0:
                raise GripperBackendError(f'工具 DO 脉冲返回错误码 {result}')
        except Exception as exc:
            self._state = GripperCommandState.FAULT
            self._last_error = str(exc)
            self._record(command, False, self._last_error)
            return False
        try:
            if duration > 0.0:
                self._sleep(duration)
        except TimeoutError as exc:
            self._last_error = f'夹爪等待超时：{exc}'
            self._state = GripperCommandState.FAULT
            self._record(command, False, self._last_error)
            raise GripperTimeoutError(self._last_error) from exc
        except Exception as exc:
            self._last_error = f'夹爪等待时间异常：{exc}'
            self._state = GripperCommandState.FAULT
            self._record(command, False, self._last_error)
            return False
        self._state = target_state
        self._last_error = ''
        self._record(command, True)
        return True

    def open(self) -> bool:
        """发送 DO0 张开脉冲，撤除输出后等待稳定。"""
        return self._write_target('open')

    def close(self) -> bool:
        """发送 DO1 闭合脉冲，撤除输出后等待稳定。"""
        return self._write_target('close')
