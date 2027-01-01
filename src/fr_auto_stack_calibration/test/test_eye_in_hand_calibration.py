"""Eye-in-hand session、求解器和命令行输出测试."""

import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from fr_auto_stack_calibration.eye_in_hand_session import (
    EYE_IN_HAND_CALIBRATION_TYPE,
    EYE_IN_HAND_SCHEMA_VERSION,
    EyeInHandSample,
    EyeInHandSessionError,
    load_eye_in_hand_session,
)
from fr_auto_stack_calibration.eye_in_hand_solve import (
    main as eye_in_hand_solve_main,
)
from fr_auto_stack_calibration.eye_in_hand_solver import (
    EyeInHandCalibrationError,
    EyeInHandQualityThresholds,
    solve_eye_in_hand,
)
from fr_auto_stack_calibration.session_io import save_json_atomic
from fr_auto_stack_calibration.transforms import (
    euler_rpy_deg_to_matrix,
    invert_transform,
    make_transform,
)


TRUE_FLANGE_CAMERA = make_transform(
    euler_rpy_deg_to_matrix(8.0, -12.0, 20.0),
    np.array([0.04, -0.03, 0.09]),
)
TRUE_BASE_BOARD = make_transform(
    euler_rpy_deg_to_matrix(60.0, 10.0, 5.0),
    np.array([0.55, 0.05, 0.15]),
)


def _synthetic_samples(count: int = 25) -> list[EyeInHandSample]:
    """生成精确满足 eye-in-hand 方程的多样位姿样本."""
    samples: list[EyeInHandSample] = []
    inverse_flange_camera = invert_transform(TRUE_FLANGE_CAMERA)
    for index in range(count):
        rx = 22.0 * np.sin(1.13 * index + 0.2)
        ry = 25.0 * np.cos(0.87 * index + 0.5)
        rz = 32.0 * np.sin(0.61 * index + 0.9)
        T_base_flange = make_transform(
            euler_rpy_deg_to_matrix(rx, ry, rz),
            np.array(
                [
                    0.40 + 0.08 * np.sin(0.7 * index),
                    0.10 * np.cos(0.9 * index + 0.3),
                    0.55 + 0.07 * np.sin(1.1 * index + 0.8),
                ]
            ),
        )
        T_cam_board = (
            inverse_flange_camera
            @ invert_transform(T_base_flange)
            @ TRUE_BASE_BOARD
        )
        samples.append(
            EyeInHandSample(
                sample_id=f'sample_{index:04d}',
                T_base_flange=T_base_flange,
                T_cam_board=T_cam_board,
                pnp_reprojection_error_px=0.18,
            )
        )
    return samples


def _session_document(samples: list[EyeInHandSample]) -> dict:
    """把合成样本转换为 eye-in-hand session.json 文档."""
    return {
        'schema_version': EYE_IN_HAND_SCHEMA_VERSION,
        'calibration_type': EYE_IN_HAND_CALIBRATION_TYPE,
        'created_at': '2026-12-21T00:00:00+00:00',
        'parent_frame': 'flange',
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


def _write_session(tmp_path: Path, samples: list[EyeInHandSample]) -> Path:
    """写入可供求解器读取的 eye-in-hand session 目录."""
    session_dir = tmp_path / 'eye_in_hand_session'
    session_dir.mkdir()
    save_json_atomic(
        session_dir / 'session.json',
        _session_document(samples),
    )
    return session_dir


def test_solve_eye_in_hand_recovers_true_transform():
    """五种算法都应恢复合成真值并满足固定板位姿方程."""
    samples = tuple(_synthetic_samples())

    report = solve_eye_in_hand(samples)

    assert report.passed, report.messages
    assert report.sample_count == 25
    assert report.selected.T_flange_camera == pytest.approx(
        TRUE_FLANGE_CAMERA,
        abs=1e-8,
    )
    assert report.method_translation_spread_m < 1e-8
    assert report.method_rotation_spread_deg < 1e-4
    assert report.stability.max_translation_drift_m < 1e-8
    assert report.stability.max_rotation_drift_deg < 1e-4
    assert report.coverage.max_rotation_deg > 30.0
    for sample in samples:
        reconstructed = (
            sample.T_base_flange
            @ report.selected.T_flange_camera
            @ sample.T_cam_board
        )
        assert reconstructed == pytest.approx(
            TRUE_BASE_BOARD,
            abs=1e-8,
        )


def test_solve_eye_in_hand_rejects_too_few_samples():
    """少于 3 个样本无法求解."""
    with pytest.raises(EyeInHandCalibrationError):
        solve_eye_in_hand(_synthetic_samples(2))


def test_solve_eye_in_hand_fails_insufficient_sample_count():
    """样本虽能求解但少于 20 时不能通过门槛."""
    report = solve_eye_in_hand(_synthetic_samples(8))

    assert not report.passed
    assert not report.checks['sample_count']
    assert any('有效样本数' in message for message in report.messages)


def test_solve_eye_in_hand_enforces_motion_quality_checks():
    """运动和轴多样性门槛不足时必须判定失败."""
    thresholds = EyeInHandQualityThresholds(
        min_max_rotation_deg=120.0,
        min_axis_diversity=0.99,
    )

    report = solve_eye_in_hand(
        _synthetic_samples(25),
        thresholds=thresholds,
    )

    assert not report.passed
    assert not report.checks['motion_rotation']
    assert not report.checks['motion_axis_diversity']


def test_session_roundtrip_preserves_eye_in_hand_transforms(tmp_path):
    """写入后重新读取的 eye-in-hand 变换应与原值一致."""
    samples = _synthetic_samples(3)
    session_dir = _write_session(tmp_path, samples)

    loaded = load_eye_in_hand_session(session_dir)

    assert len(loaded.samples) == 3
    assert loaded.parent_frame == 'flange'
    assert loaded.child_frame == 'camera_color_optical_frame'
    assert loaded.samples[1].T_cam_board == pytest.approx(
        samples[1].T_cam_board
    )


def test_session_rejects_old_eye_to_hand_document(tmp_path):
    """缺少 calibration_type 的旧 session 不能被当成 eye-in-hand."""
    document = _session_document(_synthetic_samples(3))
    document.pop('calibration_type')
    path = tmp_path / 'session.json'
    path.write_text(json.dumps(document), encoding='utf-8')

    with pytest.raises(EyeInHandSessionError):
        load_eye_in_hand_session(path)


def test_session_rejects_non_orthogonal_transform(tmp_path):
    """非法旋转矩阵必须在 session 读取阶段被拒绝."""
    document = _session_document(_synthetic_samples(3))
    document['samples'][0]['T_cam_board'][0][0] = 2.0
    path = tmp_path / 'session.json'
    path.write_text(json.dumps(document), encoding='utf-8')

    with pytest.raises(EyeInHandSessionError):
        load_eye_in_hand_session(path)


def test_cli_writes_eye_in_hand_yaml_only_after_quality_passes(
    tmp_path,
    capsys,
):
    """求解通过时应写出 flange 到相机的站点 YAML."""
    session_dir = _write_session(tmp_path, _synthetic_samples(25))
    output = tmp_path / 'site' / 'eye_in_hand.yaml'

    exit_code = eye_in_hand_solve_main(
        ['--session', str(session_dir), '--output', str(output)]
    )

    assert exit_code == 0
    output_document = yaml.safe_load(
        output.read_text(encoding='utf-8')
    )
    assert output_document['parent_frame'] == 'flange'
    assert output_document['child_frame'] == (
        'camera_color_optical_frame'
    )
    assert output_document['translation_m'] == pytest.approx(
        TRUE_FLANGE_CAMERA[:3, 3],
        abs=1e-8,
    )
    assert output_document['rotation_matrix'] == pytest.approx(
        TRUE_FLANGE_CAMERA[:3, :3],
        abs=1e-8,
    )
    assert output_document['metadata']['calibration_type'] == (
        'eye_in_hand'
    )
    assert output_document['metadata']['sample_count'] == 25
    assert output_document['metadata']['quality_passed'] is True
    assert '选定算法' in capsys.readouterr().out


def test_cli_does_not_write_yaml_when_quality_fails(tmp_path):
    """样本不足时应返回失败且不生成站点配置."""
    session_dir = _write_session(tmp_path, _synthetic_samples(8))
    output = tmp_path / 'eye_in_hand.yaml'

    exit_code = eye_in_hand_solve_main(
        ['--session', str(session_dir), '--output', str(output)]
    )

    assert exit_code == 2
    assert not output.exists()


def test_cli_provisional_accept_keeps_failed_checks(tmp_path):
    """显式临时接受时必须保留 quality_passed=false 和失败项."""
    session_dir = _write_session(tmp_path, _synthetic_samples(8))
    output = tmp_path / 'eye_in_hand.yaml'

    exit_code = eye_in_hand_solve_main([
        '--session', str(session_dir),
        '--output', str(output),
        '--accept-provisional',
    ])

    assert exit_code == 0
    output_document = yaml.safe_load(
        output.read_text(encoding='utf-8')
    )
    metadata = output_document['metadata']
    assert metadata['quality_passed'] is False
    assert metadata['acceptance_status'] == (
        'provisional_accepted_by_owner'
    )
    assert metadata['provisional'] is True
    assert metadata['known_failed_checks']
    assert 'sample_count' in metadata['known_failed_checks']
    assert metadata['known_issues']


def test_cli_rejects_wrong_parent_frame(tmp_path):
    """旧 base_link 父坐标系 session 不能写入新的 eye-in-hand 配置."""
    document = _session_document(_synthetic_samples(25))
    document['parent_frame'] = 'base_link'
    session_dir = tmp_path / 'wrong_frame_session'
    session_dir.mkdir()
    save_json_atomic(session_dir / 'session.json', document)
    output = tmp_path / 'eye_in_hand.yaml'

    exit_code = eye_in_hand_solve_main(
        ['--session', str(session_dir), '--output', str(output)]
    )

    assert exit_code == 2
    assert not output.exists()
