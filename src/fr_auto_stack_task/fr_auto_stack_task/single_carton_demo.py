"""用日志验证固定工位的单箱任务顺序。"""

import argparse
from collections.abc import Callable
from dataclasses import dataclass
import logging
import math


LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True)
class Position:
    """以米表示的 base_link 坐标。"""

    x: float
    y: float
    z: float

    def __post_init__(self) -> None:
        """校验坐标有效性。"""
        if not all(math.isfinite(value) for value in (self.x, self.y, self.z)):
            raise ValueError('位置坐标必须是有限数值')

    def above(self, offset: float) -> 'Position':
        """返回正上方的目标点。"""
        return Position(self.x, self.y, self.z + offset)

    def __str__(self) -> str:
        """以统一精度显示坐标。"""
        return f'({self.x:.3f}, {self.y:.3f}, {self.z:.3f}) m'


@dataclass(frozen=True)
class TaskStep:
    """单个任务阶段及其参考位置。"""

    phase: str
    position: Position


def build_steps(pick: Position, place: Position, offset: float) -> tuple[TaskStep, ...]:
    """由取放点和上方偏移生成固定顺序。"""
    if not math.isfinite(offset) or offset <= 0.0:
        raise ValueError('上方偏移必须是大于零的有限数值')

    above_pick = pick.above(offset)
    above_place = place.above(offset)
    return (
        TaskStep('moving_to_pick', above_pick),
        TaskStep('descending_to_pick', pick),
        TaskStep('grasping', pick),
        TaskStep('lifting', above_pick),
        TaskStep('moving_to_place', above_place),
        TaskStep('descending_to_place', place),
        TaskStep('releasing', place),
        TaskStep('retreating', above_place),
    )


def run_steps(
    steps: tuple[TaskStep, ...], perform_step: Callable[[TaskStep], bool],
) -> bool:
    """依次执行阶段，遇到首个失败时结束。"""
    for step in steps:
        if not perform_step(step):
            LOGGER.error('流程停止，失败阶段=%s', step.phase)
            return False
    return True


def main() -> int:
    """运行纯日志演练，可在指定阶段注入失败。"""
    parser = argparse.ArgumentParser(description='固定工位单箱搬运日志演练')
    parser.add_argument('--pick', nargs=3, type=float, default=(0.40, -0.20, 0.25))
    parser.add_argument('--place', nargs=3, type=float, default=(0.40, 0.20, 0.25))
    parser.add_argument('--offset', type=float, default=0.10, help='上方偏移，单位为米')
    parser.add_argument('--fail-at', help='注入失败的阶段名，例如 lifting')
    args = parser.parse_args()

    try:
        steps = build_steps(Position(*args.pick), Position(*args.place), args.offset)
    except ValueError as exc:
        parser.error(str(exc))
    if args.fail_at is not None and not any(step.phase == args.fail_at for step in steps):
        parser.error(f'未知阶段：{args.fail_at}')

    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    LOGGER.info('开始日志演练，参考坐标系=base_link，位置单位=米')

    def log_step(step: TaskStep) -> bool:
        """记录虚拟阶段并返回该阶段的模拟结果。"""
        if step.phase == args.fail_at:
            LOGGER.warning('模拟失败：%s，目标位置=%s', step.phase, step.position)
            return False
        LOGGER.info('阶段完成：%s，目标位置=%s', step.phase, step.position)
        return True

    if not run_steps(steps, log_step):
        return 1
    LOGGER.info('流程验证完成，实际搬运数量=0')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
