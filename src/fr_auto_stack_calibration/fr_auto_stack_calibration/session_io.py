"""手眼标定 session JSON 的保存和加载."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
from typing import Any

import numpy as np

from fr_auto_stack_calibration.transforms import validate_transform


SCHEMA_VERSION = 1


class SessionError(ValueError):
    """表示标定 session 缺失或内容非法."""


@dataclass(frozen=True)
class SessionSample:
    """求解器需要的单帧样本最小字段."""

    sample_id: str
    T_base_flange: np.ndarray
    T_cam_board: np.ndarray
    pnp_reprojection_error_px: float


@dataclass(frozen=True)
class LoadedSession:
    """保存 session 路径、frame 和样本序列."""

    path: Path
    parent_frame: str
    child_frame: str
    samples: tuple[SessionSample, ...]
    raw: dict[str, Any]


def utc_now_iso() -> str:
    """返回 UTC ISO 8601 时间字符串."""
    return datetime.now(timezone.utc).isoformat()


def save_json_atomic(path: str | Path, data: dict[str, Any]) -> None:
    """以禁止 NaN 的方式原子写入 JSON."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(target.name + '.tmp')
    content = json.dumps(
        data,
        ensure_ascii=False,
        indent=2,
        allow_nan=False,
    )
    temporary.write_text(content + '\n', encoding='utf-8')
    os.replace(temporary, target)


def _session_file(path: str | Path) -> Path:
    """允许传入 session 目录或 session.json 文件."""
    candidate = Path(path).expanduser()
    if candidate.is_dir():
        return candidate / 'session.json'
    return candidate


def load_session(path: str | Path) -> LoadedSession:
    """读取并校验标定 session."""
    file_path = _session_file(path)
    if file_path.name == 'session.json':
        session_path = file_path.parent
    else:
        session_path = file_path
    try:
        content = file_path.read_text(encoding='utf-8')
    except OSError as exc:
        raise SessionError(f'无法读取 session {file_path}: {exc}') from exc
    try:
        document = json.loads(content)
    except json.JSONDecodeError as exc:
        raise SessionError(f'session JSON 非法: {exc}') from exc
    if not isinstance(document, dict):
        raise SessionError('session 根节点必须是对象')
    if document.get('schema_version') != SCHEMA_VERSION:
        raise SessionError(
            f'schema_version 必须为 {SCHEMA_VERSION}'
        )
    parent_frame = document.get('parent_frame')
    child_frame = document.get('child_frame')
    if not isinstance(parent_frame, str) or not parent_frame:
        raise SessionError('session 缺少 parent_frame')
    if not isinstance(child_frame, str) or not child_frame:
        raise SessionError('session 缺少 child_frame')
    raw_samples = document.get('samples')
    if not isinstance(raw_samples, list):
        raise SessionError('session.samples 必须是列表')

    samples: list[SessionSample] = []
    for index, raw_sample in enumerate(raw_samples):
        if not isinstance(raw_sample, dict):
            raise SessionError(f'samples[{index}] 必须是对象')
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
            raise SessionError(
                f'samples[{index}] 字段非法: {exc}'
            ) from exc
        if not math.isfinite(pnp_error) or pnp_error < 0.0:
            raise SessionError(
                f'samples[{index}].pnp_reprojection_error_px 非法'
            )
        samples.append(
            SessionSample(
                sample_id=str(
                    raw_sample.get('sample_id', index)
                ),
                T_base_flange=base_flange,
                T_cam_board=cam_board,
                pnp_reprojection_error_px=pnp_error,
            )
        )
    return LoadedSession(
        path=session_path,
        parent_frame=parent_frame,
        child_frame=child_frame,
        samples=tuple(samples),
        raw=document,
    )
