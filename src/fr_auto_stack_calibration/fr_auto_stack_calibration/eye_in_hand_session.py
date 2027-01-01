"""Eye-in-hand 标定 session JSON 的读取和校验."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from fr_auto_stack_calibration.transforms import validate_transform


EYE_IN_HAND_SCHEMA_VERSION = 1
EYE_IN_HAND_CALIBRATION_TYPE = 'eye_in_hand'


class EyeInHandSessionError(ValueError):
    """表示 eye-in-hand 标定 session 缺失或内容非法."""


@dataclass(frozen=True)
class EyeInHandSample:
    """求解器需要的单帧 eye-in-hand 样本."""

    sample_id: str
    T_base_flange: np.ndarray
    T_cam_board: np.ndarray
    pnp_reprojection_error_px: float


@dataclass(frozen=True)
class LoadedEyeInHandSession:
    """保存 eye-in-hand session 路径、frame 和样本序列."""

    path: Path
    parent_frame: str
    child_frame: str
    samples: tuple[EyeInHandSample, ...]
    raw: dict[str, Any]


def _session_file(path: str | Path) -> Path:
    """允许传入 session 目录或 session.json 文件."""
    candidate = Path(path).expanduser()
    if candidate.is_dir():
        return candidate / 'session.json'
    return candidate


def load_eye_in_hand_session(
    path: str | Path,
) -> LoadedEyeInHandSession:
    """读取并校验 eye-in-hand 标定 session."""
    file_path = _session_file(path)
    if file_path.name == 'session.json':
        session_path = file_path.parent
    else:
        session_path = file_path
    try:
        content = file_path.read_text(encoding='utf-8')
    except OSError as exc:
        raise EyeInHandSessionError(
            f'无法读取 session {file_path}: {exc}'
        ) from exc
    try:
        document = json.loads(content)
    except json.JSONDecodeError as exc:
        raise EyeInHandSessionError(
            f'session JSON 非法: {exc}'
        ) from exc
    if not isinstance(document, dict):
        raise EyeInHandSessionError('session 根节点必须是对象')
    if document.get('schema_version') != EYE_IN_HAND_SCHEMA_VERSION:
        raise EyeInHandSessionError(
            f'schema_version 必须为 {EYE_IN_HAND_SCHEMA_VERSION}'
        )
    calibration_type = document.get('calibration_type')
    if calibration_type != EYE_IN_HAND_CALIBRATION_TYPE:
        raise EyeInHandSessionError(
            'calibration_type 必须为 '
            f'{EYE_IN_HAND_CALIBRATION_TYPE!r}'
        )
    parent_frame = document.get('parent_frame')
    child_frame = document.get('child_frame')
    if not isinstance(parent_frame, str) or not parent_frame:
        raise EyeInHandSessionError('session 缺少 parent_frame')
    if not isinstance(child_frame, str) or not child_frame:
        raise EyeInHandSessionError('session 缺少 child_frame')
    raw_samples = document.get('samples')
    if not isinstance(raw_samples, list):
        raise EyeInHandSessionError('session.samples 必须是列表')

    samples: list[EyeInHandSample] = []
    for index, raw_sample in enumerate(raw_samples):
        if not isinstance(raw_sample, dict):
            raise EyeInHandSessionError(
                f'samples[{index}] 必须是对象'
            )
        try:
            base_flange = validate_transform(
                np.asarray(
                    raw_sample['T_base_flange'],
                    dtype=float,
                ),
                f'samples[{index}].T_base_flange',
            )
            cam_board = validate_transform(
                np.asarray(
                    raw_sample['T_cam_board'],
                    dtype=float,
                ),
                f'samples[{index}].T_cam_board',
            )
            pnp_error = float(
                raw_sample['pnp_reprojection_error_px']
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise EyeInHandSessionError(
                f'samples[{index}] 字段非法: {exc}'
            ) from exc
        if not math.isfinite(pnp_error) or pnp_error < 0.0:
            raise EyeInHandSessionError(
                f'samples[{index}].pnp_reprojection_error_px 非法'
            )
        samples.append(
            EyeInHandSample(
                sample_id=str(
                    raw_sample.get('sample_id', index)
                ),
                T_base_flange=base_flange,
                T_cam_board=cam_board,
                pnp_reprojection_error_px=pnp_error,
            )
        )
    return LoadedEyeInHandSession(
        path=session_path,
        parent_frame=parent_frame,
        child_frame=child_frame,
        samples=tuple(samples),
        raw=document,
    )
