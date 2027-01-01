"""离线求解手眼样本并写入不入库的站点配置."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
from typing import Any

import yaml

from fr_auto_stack_calibration.session_io import (
    LoadedSession,
    SessionError,
    load_session,
    utc_now_iso,
)
from fr_auto_stack_calibration.solver import (
    CalibrationError,
    CalibrationReport,
    solve_hand_eye,
)


EXPECTED_PARENT_FRAME = 'base_link'
EXPECTED_CHILD_FRAME = 'camera_color_optical_frame'


def build_hand_eye_document(
    session: LoadedSession,
    report: CalibrationReport,
) -> dict[str, Any]:
    """构造可由 hand_eye_tf_publisher 读取的配置文档."""
    transform = report.selected.T_base_camera
    return {
        'parent_frame': session.parent_frame,
        'child_frame': session.child_frame,
        'translation_m': [
            float(value) for value in transform[:3, 3]
        ],
        'rotation_matrix': [
            [float(value) for value in row]
            for row in transform[:3, :3]
        ],
        'metadata': {
            'method': report.selected.name,
            'sample_count': report.sample_count,
            'translation_rms_m': report.selected.translation_rms_m,
            'translation_max_m': report.selected.translation_max_m,
            'rotation_rms_deg': report.selected.rotation_rms_deg,
            'rotation_max_deg': report.selected.rotation_max_deg,
            'method_translation_spread_m': (
                report.method_translation_spread_m
            ),
            'method_rotation_spread_deg': (
                report.method_rotation_spread_deg
            ),
            'loo_translation_drift_m': (
                report.stability.max_translation_drift_m
            ),
            'loo_rotation_drift_deg': (
                report.stability.max_rotation_drift_deg
            ),
            'created_at': utc_now_iso(),
        },
    }


def write_hand_eye_yaml(
    output_path: str | Path,
    document: dict[str, Any],
) -> None:
    """原子写入站点 hand_eye.yaml."""
    target = Path(output_path).expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(target.name + '.tmp')
    content = yaml.safe_dump(
        document,
        allow_unicode=True,
        sort_keys=False,
    )
    temporary.write_text(content, encoding='utf-8')
    os.replace(temporary, target)


def _print_report(report: CalibrationReport) -> None:
    """在终端打印非敏感的残差和覆盖摘要."""
    selected = report.selected
    coverage = report.coverage
    stability = report.stability
    print(f'有效样本数: {report.sample_count}')
    print(f'最大 PnP 重投影误差: {report.max_pnp_error_px:.3f} px')
    print(f'选定算法: {selected.name}')
    print(
        '样本残差: '
        f'平移 RMS {selected.translation_rms_m * 1000:.2f} mm / '
        f'最大 {selected.translation_max_m * 1000:.2f} mm；'
        f'旋转 RMS {selected.rotation_rms_deg:.3f}° / '
        f'最大 {selected.rotation_max_deg:.3f}°'
    )
    print(
        '算法间差异: '
        f'平移 {report.method_translation_spread_m * 1000:.2f} mm，'
        f'旋转 {report.method_rotation_spread_deg:.3f}°'
    )
    print(
        '留一重算漂移: '
        f'平移 {stability.max_translation_drift_m * 1000:.2f} mm，'
        f'旋转 {stability.max_rotation_drift_deg:.3f}°；'
        f'成功 {stability.solved_subsets} 组 / '
        f'失败 {stability.failed_subsets} 组'
    )
    print(
        '运动覆盖: '
        f'平移跨度 [{coverage.translation_span_m[0]:.3f}, '
        f'{coverage.translation_span_m[1]:.3f}, '
        f'{coverage.translation_span_m[2]:.3f}] m；'
        f'最大相对旋转 {coverage.max_rotation_deg:.1f}°；'
        '轴分布 '
        f'[{coverage.axis_eigen_ratios[0]:.3f}, '
        f'{coverage.axis_eigen_ratios[1]:.3f}, '
        f'{coverage.axis_eigen_ratios[2]:.3f}]'
    )
    print('各项检查:')
    for name, passed in report.checks.items():
        print(f'  {name}: {"通过" if passed else "失败"}')
    if report.messages:
        print('失败原因:')
        for message in report.messages:
            print(f'  - {message}')


def main(argv: list[str] | None = None) -> int:
    """解析参数、求解并仅在全部门槛通过后写入配置."""
    parser = argparse.ArgumentParser(
        description='离线求解 FR Auto Stack 手眼标定'
    )
    parser.add_argument(
        '--session',
        required=True,
        help='标定 session 目录或 session.json 路径',
    )
    parser.add_argument(
        '--output',
        default='',
        help='通过后写入的站点 hand_eye.yaml 路径',
    )
    arguments = parser.parse_args(argv)
    try:
        session = load_session(arguments.session)
        if session.parent_frame != EXPECTED_PARENT_FRAME:
            raise CalibrationError(
                f'parent_frame 必须为 {EXPECTED_PARENT_FRAME}'
            )
        if session.child_frame != EXPECTED_CHILD_FRAME:
            raise CalibrationError(
                f'child_frame 必须为 {EXPECTED_CHILD_FRAME}'
            )
        report = solve_hand_eye(session.samples)
    except (SessionError, CalibrationError) as exc:
        print(f'[ERROR] {exc}', file=sys.stderr)
        return 2
    _print_report(report)
    if not report.passed:
        print(
            '[ERROR] 未达到步骤 016 的通过门槛，不写入站点配置',
            file=sys.stderr,
        )
        return 2
    if arguments.output:
        try:
            document = build_hand_eye_document(session, report)
            write_hand_eye_yaml(arguments.output, document)
        except OSError as exc:
            print(f'[ERROR] 写入站点配置失败: {exc}', file=sys.stderr)
            return 3
        print(f'已写入站点配置: {arguments.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
