"""手眼求解、session 读写和命令行输出测试."""

import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from fr_auto_stack_calibration.hand_eye_solve import main as solve_main
from fr_auto_stack_calibration.session_io import (
    SCHEMA_VERSION,
    SessionError,
    SessionSample,
    load_session,
    save_json_atomic,
)
from fr_auto_stack_calibration.solver import (
    CalibrationError,
    solve_hand_eye,
)
from fr_auto_stack_calibration.transforms import (
    euler_rpy_deg_to_matrix,
    invert_transform,
    make_transform,
)


TRUE_BASE_CAMERA = make_transform(
    euler_rpy_deg_to_matrix(4.0, -7.0, 12.0),
    np.array([0.82, -0.15, 1.25]),
)
TRUE_FLANGE_BOARD = make_transform(
    euler_rpy_deg_to_matrix(10.0, 20.0, -15.0),
    np.array([0.03, -0.02, 0.11]),
)


def _synthetic_samples(count: int = 25) -> list[SessionSample]:
    """生成精确满足手眼方程的多样位姿样本."""
    samples: list[SessionSample] = []
    inverse_base_camera = invert_transform(TRUE_BASE_CAMERA)
    for index in range(count):
        rx = 22.0 * np.sin(1.13 * index + 0.2)
        ry = 25.0 * np.cos(0.87 * index + 0.5)
        rz = 32.0 * np.sin(0.61 * index + 0.9)
        T_base_flange = make_transform(
            euler_rpy_deg_to_matrix(rx, ry, rz),
            np.array(
                [
                    0.34 + 0.08 * np.sin(0.7 * index),
                    0.10 * np.cos(0.9 * index + 0.3),
                    0.46 + 0.07 * np.sin(1.1 * index + 0.8),
                ]
            ),
        )
        T_cam_board = (
            inverse_base_camera
            @ T_base_flange
            @ TRUE_FLANGE_BOARD
        )
        samples.append(
            SessionSample(
                sample_id=f'sample_{index:04d}',
                T_base_flange=T_base_flange,
                T_cam_board=T_cam_board,
                pnp_reprojection_error_px=0.18,
            )
        )
    return samples


def _session_document(samples: list[SessionSample]) -> dict:
    """把合成样本转换为 session.json 文档."""
    return {
        'schema_version': SCHEMA_VERSION,
        'created_at': '2026-12-20T00:00:00+00:00',
        'parent_frame': 'base_link',
        'child_frame': 'camera_color_optical_frame',
        'board': {'dictionary': 'DICT_5X5_100'},
        'camera': {},
        'samples': [
            {
                'sample_id': sample.sample_id,
                'image_file': sample.sample_id + '.png',
                'T_base_flange': sample.T_base_flange.tolist(),
                'T_cam_board': sample.T_cam_board.tolist(),
                'pnp_reprojection_error_px': (
                    sample.pnp_reprojection_error_px
                ),
            }
            for sample in samples
        ],
        'rejected': [],
    }


def _write_session(tmp_path: Path, samples: list[SessionSample]) -> Path:
    """写入可供求解器读取的 session 目录."""
    session_dir = tmp_path / 'session'
    session_dir.mkdir()
    save_json_atomic(
        session_dir / 'session.json',
        _session_document(samples),
    )
    return session_dir


def test_solve_hand_eye_recovers_true_transform():
    """五种算法都应恢复合成真值并通过全部门槛."""
    samples = tuple(_synthetic_samples())

    report = solve_hand_eye(samples)

    assert report.passed, report.messages
    assert report.sample_count == 25
    assert report.selected.T_base_camera == pytest.approx(
        TRUE_BASE_CAMERA,
        abs=1e-8,
    )
    assert report.method_translation_spread_m < 1e-8
    assert report.method_rotation_spread_deg < 1e-4
    assert report.stability.max_translation_drift_m < 1e-8
    assert report.stability.max_rotation_drift_deg < 1e-4
    assert report.coverage.max_rotation_deg > 30.0


def test_solve_hand_eye_rejects_too_few_samples():
    """少于 3 个样本无法求解."""
    with pytest.raises(CalibrationError):
        solve_hand_eye(_synthetic_samples(2))


def test_solve_hand_eye_marks_insufficient_sample_count_failed():
    """样本虽能求解但少于 20 时不能通过门槛."""
    report = solve_hand_eye(_synthetic_samples(8))

    assert not report.passed
    assert not report.checks['sample_count']
    assert any('有效样本数' in message for message in report.messages)


def test_session_roundtrip_preserves_transforms(tmp_path):
    """写入后重新读取的变换和误差应与原值一致."""
    samples = _synthetic_samples(3)
    session_dir = _write_session(tmp_path, samples)

    loaded = load_session(session_dir)

    assert len(loaded.samples) == 3
    assert loaded.parent_frame == 'base_link'
    assert loaded.child_frame == 'camera_color_optical_frame'
    assert loaded.samples[1].T_cam_board == pytest.approx(
        samples[1].T_cam_board
    )


def test_session_rejects_unknown_schema(tmp_path):
    """未知 schema 版本应被拒绝."""
    document = _session_document(_synthetic_samples(3))
    document['schema_version'] = 999
    path = tmp_path / 'session.json'
    path.write_text(json.dumps(document), encoding='utf-8')

    with pytest.raises(SessionError):
        load_session(path)


def test_cli_writes_yaml_only_after_quality_passes(tmp_path, capsys):
    """求解通过时应写出可由 bringup 读取的 YAML."""
    session_dir = _write_session(tmp_path, _synthetic_samples(25))
    output = tmp_path / 'site' / 'hand_eye.yaml'

    exit_code = solve_main(
        ['--session', str(session_dir), '--output', str(output)]
    )

    assert exit_code == 0
    output_document = yaml.safe_load(
        output.read_text(encoding='utf-8')
    )
    assert output_document['parent_frame'] == 'base_link'
    assert output_document['child_frame'] == (
        'camera_color_optical_frame'
    )
    assert output_document['translation_m'] == pytest.approx(
        TRUE_BASE_CAMERA[:3, 3],
        abs=1e-8,
    )
    assert output_document['rotation_matrix'] == pytest.approx(
        TRUE_BASE_CAMERA[:3, :3],
        abs=1e-8,
    )
    assert output_document['metadata']['sample_count'] == 25
    assert '选定算法' in capsys.readouterr().out


def test_cli_does_not_write_yaml_when_quality_fails(tmp_path):
    """样本不足时应返回失败且不生成站点配置."""
    session_dir = _write_session(tmp_path, _synthetic_samples(5))
    output = tmp_path / 'hand_eye.yaml'

    exit_code = solve_main(
        ['--session', str(session_dir), '--output', str(output)]
    )

    assert exit_code == 2
    assert not output.exists()
