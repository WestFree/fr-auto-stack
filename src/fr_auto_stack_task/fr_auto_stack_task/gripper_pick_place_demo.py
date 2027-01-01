"""纯离线夹爪搬运日志演练入口。"""

from __future__ import annotations

import argparse
import json
import logging
from pathlib import Path
from typing import Sequence

from .gripper_interface import FakeGripperBackend
from .gripper_task import (
    EXECUTION_PHASES,
    RecordingMotionBackend,
    RigidTransform,
    TaskParameters,
    TaskValidationError,
    run_pick_place,
    top_down_rotation,
)


LOGGER = logging.getLogger(__name__)
DEFAULT_TRANSFORM_TRANSLATION_M = 0.175


def placeholder_flange_tcp_transform() -> RigidTransform:
    """返回步骤 026 已知平移部分的离线占位变换。"""
    return RigidTransform.from_translation(
        0.0,
        0.0,
        DEFAULT_TRANSFORM_TRANSLATION_M,
    )


def _parse_args(argv: Sequence[str] | None) -> argparse.Namespace:
    """解析离线演练参数。"""
    parser = argparse.ArgumentParser(
        description='夹爪搬运离线日志演练（不连接机械臂和相机）',
    )
    parser.add_argument(
        '--grasp',
        nargs=3,
        type=float,
        default=(0.40, -0.20, 0.25),
        metavar=('X', 'Y', 'Z'),
        help='抓取时 gripper_tcp 在 base_link 下的位置，单位米',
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
        help='抓取/放置点上方接近高度，单位米',
    )
    parser.add_argument(
        '--lift-height',
        type=float,
        default=0.10,
        help='闭合后的抬升高度，单位米',
    )
    parser.add_argument(
        '--retreat-height',
        type=float,
        default=0.10,
        help='释放后的撤离高度，单位米',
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
        '--fail-at',
        choices=EXECUTION_PHASES,
        help='在指定阶段注入失败',
    )
    parser.add_argument(
        '--output',
        type=Path,
        help='可选：把完整结果写入 JSON 文件',
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    """运行离线夹爪搬运演练。"""
    args = _parse_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    try:
        rotation = top_down_rotation()
        grasp_pose = RigidTransform.from_position_rotation(
            args.grasp,
            rotation,
        )
        place_pose = RigidTransform.from_position_rotation(
            args.place,
            rotation,
        )
        params = TaskParameters(
            approach_height_m=args.approach_height,
            lift_height_m=args.lift_height,
            retreat_height_m=args.retreat_height,
        )
        transform_flange_tcp = placeholder_flange_tcp_transform()
        gripper_kwargs = {
            'open_time_s': args.open_time,
            'close_time_s': args.close_time,
            'timing_placeholder': True,
        }
        if args.fail_at == 'closing_gripper':
            gripper = FakeGripperBackend(
                fail_on_command='close',
                **gripper_kwargs,
            )
        elif args.fail_at == 'opening_gripper':
            gripper = FakeGripperBackend(
                fail_on_command='open',
                fail_on_command_index=2,
                **gripper_kwargs,
            )
        else:
            gripper = FakeGripperBackend(**gripper_kwargs)
        motion_fail_phase = None
        if args.fail_at not in (None, 'closing_gripper', 'opening_gripper'):
            motion_fail_phase = args.fail_at
        motion_backend = RecordingMotionBackend(
            fail_at_phase=motion_fail_phase,
        )
        result = run_pick_place(
            grasp_pose,
            place_pose,
            transform_flange_tcp,
            params,
            gripper,
            motion_backend,
            transform_placeholder=True,
        )
    except (TaskValidationError, ValueError) as exc:
        LOGGER.error('参数或配置非法：%s', exc)
        return 2

    print(
        '结果：'
        f"状态={result.status}，完成阶段={len(result.executed_phases)}/8，"
        f"失败阶段={result.failed_phase or '无'}，"
        f"错误码={result.error_code or '无'}，"
        f"夹爪命令序列="
        + ' -> '.join(
            [
                f"{event.command}({event.commanded_state})"
                for event in result.gripper_events
            ],
        ),
    )
    print(
        '夹爪最终命令状态='
        f'{result.final_commanded_state}，确认状态={result.confirmed_state}，'
        f'simulated_placed_count={result.simulated_placed_count}，'
        f'real_placed_count={result.real_placed_count}，'
        f'transform_placeholder={result.transform_placeholder}，'
        f'timing_placeholder={result.timing_placeholder}',
    )
    if args.output is not None:
        payload = result.to_dict()
        payload['motion_moves'] = [
            move.to_dict() for move in motion_backend.moves
        ]
        payload['backend_gripper_events'] = [
            event.to_dict() for event in gripper.events
        ]
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2) + '\n',
            encoding='utf-8',
        )
        print(f'结果已写入：{args.output}')
    return 0 if result.success else 1


if __name__ == '__main__':
    raise SystemExit(main())
