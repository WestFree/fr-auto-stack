"""离线求解 eye-in-hand 样本并写入不入库的站点配置."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
from typing import Any

import yaml

from fr_auto_stack_calibration.eye_in_hand_session import (
    LoadedEyeInHandSession,
    EyeInHandSessionError,
    load_eye_in_hand_session,
)
from fr_auto_stack_calibration.eye_in_hand_solver import (
    EyeInHandCalibrationError,
    EyeInHandCalibrationReport,
    solve_eye_in_hand,
)
from fr_auto_stack_calibration.session_io import utc_now_iso


EXPECTED_PARENT_FRAME = 'flange'
EXPECTED_CHILD_FRAME = 'camera_color_optical_frame'


def build_eye_in_hand_document(
    session: LoadedEyeInHandSession,
    report: EyeInHandCalibrationReport,
    provisional: bool = False,
) -> dict[str, Any]:
    """构造 bringup 配置文档；provisional 只对未通过结果生效."""
    transform = report.selected.T_flange_camera
    coverage = report.coverage
    stability = report.stability
    metadata = {
        'calibration_type': 'eye_in_hand',
        'method': report.selected.name,
        'sample_count': report.sample_count,
        'max_pnp_error_px': report.max_pnp_error_px,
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
            stability.max_translation_drift_m
        ),
        'loo_rotation_drift_deg': (
            stability.max_rotation_drift_deg
        ),
        'max_relative_rotation_deg': coverage.max_rotation_deg,
        'axis_eigen_ratios': [
            float(value) for value in coverage.axis_eigen_ratios
        ],
        'quality_passed': report.passed,
        'created_at': utc_now_iso(),
        'source_session': str(session.path),
    }
    if provisional and not report.passed:
        metadata.update({
            'acceptance_status': 'provisional_accepted_by_owner',
            'provisional': True,
            'acceptance_date': utc_now_iso()[:10],
            'accepted_by': 'project_owner',
            'known_failed_checks': [
                name for name, passed in report.checks.items()
                if not passed
            ],
            'known_issues': list(report.messages),
            'note': (
                '本次标定结果未通过步骤 022 质量门槛；项目负责人决定'
                '先临时接受并停止复采，保留失败项，后续条件具备时再复采替换。'
            ),
        })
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
        'metadata': metadata,
    }


def write_eye_in_hand_yaml(
    output_path: str | Path,
    document: dict[str, Any],
) -> None:
    """原子写入站点 eye_in_hand.yaml."""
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


def _print_report(report: EyeInHandCalibrationReport) -> None:
    """在终端打印残差和覆盖摘要."""
    selected = report.selected
    coverage = report.coverage
    stability = report.stability
    print(f'有效样本数: {report.sample_count}')
    print(f'最大 PnP 重投影误差: {report.max_pnp_error_px:.3f} px')
    print(f'选定算法: {selected.name}')
    print(
        '重建板残差: '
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
        description='离线求解 FR Auto Stack eye-in-hand 标定'
    )
    parser.add_argument(
        '--session',
        required=True,
        help='标定 session 目录或 session.json 路径',
    )
    parser.add_argument(
        '--output',
        default='config/site/eye_in_hand.yaml',
        help='通过后写入的站点 eye_in_hand.yaml 路径',
    )
    parser.add_argument(
        '--accept-provisional',
        action='store_true',
        help=(
            '项目负责人明确临时接受未通过门槛的结果；'
            '仍写入 quality_passed=false 和失败项'
        ),
    )
    arguments = parser.parse_args(argv)
    try:
        session = load_eye_in_hand_session(arguments.session)
        if session.parent_frame != EXPECTED_PARENT_FRAME:
            raise EyeInHandCalibrationError(
                f'parent_frame 必须为 {EXPECTED_PARENT_FRAME}'
            )
        if session.child_frame != EXPECTED_CHILD_FRAME:
            raise EyeInHandCalibrationError(
                f'child_frame 必须为 {EXPECTED_CHILD_FRAME}'
            )
        report = solve_eye_in_hand(session.samples)
    except (
        EyeInHandSessionError,
        EyeInHandCalibrationError,
    ) as exc:
        print(f'[ERROR] {exc}', file=sys.stderr)
        return 2
    _print_report(report)
    if not report.passed and not arguments.accept_provisional:
        print(
            '[ERROR] 未达到步骤 022 的通过门槛，不写入站点配置',
            file=sys.stderr,
        )
        return 2
    try:
        document = build_eye_in_hand_document(
            session,
            report,
            provisional=arguments.accept_provisional,
        )
        write_eye_in_hand_yaml(arguments.output, document)
    except OSError as exc:
        print(f'[ERROR] 写入站点配置失败: {exc}', file=sys.stderr)
        return 3
    if not report.passed:
        print(
            '[WARN] 未达到质量门槛，已按 --accept-provisional 写入临时配置'
            '（quality_passed=false）',
            file=sys.stderr,
        )
    print(f'已写入站点配置: {arguments.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
