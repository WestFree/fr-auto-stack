"""请求 Fairino 驱动在同一 SDK 连接内完成工具 DO 脉冲。"""

from .trajectory_backend import wait_for_future


class FairinoToolDOService:
    """为 FairinoToolDOGripper 提供完成后回读清零的脉冲接口。"""

    def __init__(self, node, callback_group, service_name, timeout_s):
        """在真实模式才加载站点已安装的厂商接口。"""
        from fairino_msgs.srv import RemoteCmdInterface

        self._type = RemoteCmdInterface
        self._client = node.create_client(
            RemoteCmdInterface, service_name, callback_group=callback_group,
        )
        self._timeout_s = timeout_s
        self._uncertain = False

    def ready(self):
        """返回服务可用且无上次写入结果未知的状态。"""
        return not self._uncertain and self._client.service_is_ready()

    def pulse(self, channel, duration_ms):
        """等待驱动完成单路脉冲和两路清零。"""
        if channel not in (0, 1) or type(duration_ms) is not int or not 1 <= duration_ms <= 2000:
            raise ValueError('工具 DO 脉冲必须指定 DO0/DO1 和 1–2000 ms 的整数时长')
        if not self.ready():
            raise RuntimeError('夹爪服务不可用，或先前写入状态未知')
        request = self._type.Request()
        request.cmd_str = f'PulseToolDO({channel},{duration_ms})'
        try:
            response = wait_for_future(
                self._client.call_async(request), self._timeout_s + duration_ms / 1000.0,
            )
            result = int(response.cmd_res)
        except Exception as exc:
            self._uncertain = True
            raise RuntimeError(f'夹爪脉冲或清零结果未知，需现场核对：{exc}') from exc
        if result == -3:
            self._uncertain = True
            raise RuntimeError('驱动未确认两路工具 DO 清零，需现场核对')
        return result
