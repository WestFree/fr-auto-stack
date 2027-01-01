#!/usr/bin/env python3
"""单瓶现场采集与离线回放.

采集模式一次保存原始彩色图、对齐深度、CameraInfo、TF、关节/法兰读数、
权重和配置版本以及 Git SHA；随后直接复用正式视觉和规划模块计算结果。
回放模式只读取已保存记录，无需相机、机械臂或 ROS 图。

运行环境需先 source ROS 2 与当前工作区；推理需使用安装了 ultralytics 的
视觉 Python（例如 $HOME/yolo_venv/bin/python）。
"""

from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime, timezone
import importlib.metadata
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import time
from typing import Any

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from sensor_msgs.msg import JointState
import tf2_ros

from fr_auto_stack_bringup.eye_in_hand_config import load_eye_in_hand_config
from fr_auto_stack_task.fr5_kinematics import FR5Model, JOINT_NAMES
from fr_auto_stack_task.gripper_task import RigidTransform, TaskValidationError
from fr_auto_stack_task.gripper_task import build_phase_targets
from fr_auto_stack_task.site_record import (
    TASK_NODE_NAME,
    VISION_NODE_NAME,
    canonical_targets,
    compare_targets,
    file_sha256,
    load_ros_parameters,
    quat_xyzw_from_matrix,
    reference_targets,
    rpy_deg_from_matrix,
    session_config_from_parameters,
)
from fr_auto_stack_task.trajectory_backend import flange_tcp_from_urdf
from fr_auto_stack_task.vision_target_planner import (
    DetectionArraySnapshot,
    DetectionSnapshot,
    VisionTargetError,
    plan_pick_place_targets,
)
from fr_auto_stack_vision.bottle_geometry import (
    estimate_bottle_axis,
    estimate_bottle_axis_free,
)
from fr_auto_stack_vision.detector import Detection, YoloDetector
from fr_auto_stack_vision.vision_node import (
    DEFAULT_COLOR_TOPIC,
    DEFAULT_DEPTH_TOPIC,
    DEFAULT_INFO_TOPIC,
    make_sensor_qos,
)


REPO_ROOT = Path(__file__).resolve().parents[1]
SCHEMA_VERSION = 1

DEFAULT_VISION_CONFIG = REPO_ROOT / 'config/site/single_bottle_vision.yaml'
DEFAULT_TASK_CONFIG = REPO_ROOT / 'config/site/single_bottle_task.yaml'
DEFAULT_EYE_IN_HAND_CONFIG = REPO_ROOT / 'config/site/eye_in_hand.yaml'
DEFAULT_URDF = REPO_ROOT / 'config/site/fairino5_v6_gripper_calibrated.urdf'


def default_weights_path() -> Path:
    """返回默认瓶模型权重路径."""
    configured = os.environ.get('FR5_BOTTLE_WEIGHTS', '').strip()
    if configured:
        return Path(configured).expanduser()
    return REPO_ROOT.parent / 'fr_auto_stack_training' / 'bottle_yolo26' / 'best.pt'


def iso_time(timestamp: float | None = None) -> str:
    """返回带本地时区的 ISO 时间字符串."""
    moment = (
        datetime.now(timezone.utc).astimezone()
        if timestamp is None
        else datetime.fromtimestamp(timestamp, timezone.utc).astimezone()
    )
    return moment.isoformat(timespec='milliseconds')


def write_json(path: Path, payload: Any) -> None:
    """以 UTF-8 和缩进格式写入 JSON."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + '\n',
        encoding='utf-8',
    )


def stamp_to_nanoseconds(stamp: Any) -> int:
    """把 ROS Time 消息转换为整数纳秒."""
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def stamp_to_seconds(stamp: Any) -> float:
    """把 ROS Time 消息转换为浮点秒."""
    return stamp_to_nanoseconds(stamp) * 1e-9


def _finite_number(value: Any, name: str) -> float:
    """校验有限标量."""
    if isinstance(value, bool):
        raise ValueError(f'{name} 不能是布尔值')
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} 不是合法数值') from exc
    if not math.isfinite(number):
        raise ValueError(f'{name} 必须是有限数值')
    return number


def _vector3(value: Any, name: str) -> list[float]:
    """校验三维数值数组."""
    if isinstance(value, (str, bytes)) or not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f'{name} 必须包含 3 个数值')
    return [_finite_number(item, f'{name}[]') for item in value]


def load_vision_parameters(path: Path) -> dict[str, Any]:
    """读取 site vision YAML 并补齐 vision_node 的默认参数."""
    raw = load_ros_parameters(path, VISION_NODE_NAME)
    parameters = {
        'color_topic': DEFAULT_COLOR_TOPIC,
        'depth_topic': DEFAULT_DEPTH_TOPIC,
        'camera_info_topic': DEFAULT_INFO_TOPIC,
        'output_topic': '/vision/detected_objects',
        'target_frame': 'base_link',
        'target_class': 'bottle',
        'confidence_threshold': 0.6,
        'iou_threshold': 0.7,
        'max_targets': 0,
        'device': 'auto',
        'max_depth_m': 1.8,
        'min_depth_m': 0.1,
        'sensor_qos_reliability': 'reliable',
        'max_sync_diff_sec': 0.25,
        'max_frame_age_sec': 1.0,
        'tf_timeout_sec': 0.05,
        'estimate_bottle_axis': False,
        'bottle_require_table_plane': False,
        'bottle_table_plane': [0.0, 0.0, 0.0],
        'bottle_axis_height_m': 0.030,
        'bottle_border_px': 10,
    }
    parameters.update(raw)
    if not bool(parameters['estimate_bottle_axis']):
        raise ValueError('采集回放需要 vision 配置启用 estimate_bottle_axis')
    if parameters['target_class'] != 'bottle' or parameters['target_frame'] != 'base_link':
        raise ValueError('单瓶采集要求 target_class=bottle 且 target_frame=base_link')
    plane = _vector3(parameters['bottle_table_plane'], 'bottle_table_plane')
    confidence = _finite_number(parameters['confidence_threshold'], 'confidence_threshold')
    iou = _finite_number(parameters['iou_threshold'], 'iou_threshold')
    axis_height = _finite_number(parameters['bottle_axis_height_m'], 'bottle_axis_height_m')
    border = int(parameters['bottle_border_px'])
    if not 0.0 <= confidence <= 1.0 or not 0.0 <= iou <= 1.0 or confidence < 0.60:
        raise ValueError('视觉置信度或 IoU 阈值不合法')
    if not 0.015 <= axis_height <= 0.080 or border < 1:
        raise ValueError('bottle_axis_height_m 或 bottle_border_px 不合法')
    if not plane:
        raise ValueError('bottle_table_plane 不能为空')
    for name in ('min_depth_m', 'max_depth_m', 'max_sync_diff_sec',
                 'max_frame_age_sec', 'tf_timeout_sec'):
        parameters[name] = _finite_number(parameters[name], name)
        if parameters[name] <= 0.0:
            raise ValueError(f'{name} 必须大于 0')
    if parameters['max_depth_m'] <= parameters['min_depth_m']:
        raise ValueError('max_depth_m 必须大于 min_depth_m')
    if parameters['sensor_qos_reliability'] not in ('reliable', 'best_effort'):
        raise ValueError('sensor_qos_reliability 必须是 reliable 或 best_effort')
    parameters.update({
        'bottle_require_table_plane': bool(
            parameters.get('bottle_require_table_plane', False)
        ),
        'bottle_table_plane': plane,
        'confidence_threshold': confidence,
        'iou_threshold': iou,
        'bottle_axis_height_m': axis_height,
        'bottle_border_px': border,
    })
    return parameters


def _git_output(arguments: list[str]) -> str | None:
    """在仓库根目录执行只读 Git 命令."""
    try:
        completed = subprocess.run(
            ['git', '-C', str(REPO_ROOT), *arguments],
            capture_output=True,
            text=True,
            check=False,
            timeout=5.0,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if completed.returncode != 0:
        return None
    return completed.stdout


def collect_versions(
    weights_path: Path,
    config_files: dict[str, Path],
) -> dict[str, Any]:
    """收集权重、配置、脚本和 Git 版本信息."""
    commit = _git_output(['rev-parse', 'HEAD'])
    status_output = _git_output(['status', '--porcelain'])
    diff = None
    if commit:
        try:
            diff = subprocess.run(
                ['git', '-C', str(REPO_ROOT), 'diff', 'HEAD', '--binary'],
                capture_output=True,
                check=False,
                timeout=10.0,
            )
        except (OSError, subprocess.SubprocessError):
            diff = None
    git_status = status_output.splitlines() if status_output is not None else []
    package_versions: dict[str, str | None] = {}
    for package in ('ultralytics', 'torch', 'numpy', 'opencv-python', 'scipy'):
        try:
            package_versions[package] = importlib.metadata.version(package)
        except importlib.metadata.PackageNotFoundError:
            package_versions[package] = None
    config_versions = {}
    for name, path in config_files.items():
        resolved = path.expanduser().resolve()
        stat = resolved.stat()
        config_versions[name] = {
            'source_path': str(resolved),
            'size_bytes': stat.st_size,
            'mtime': iso_time(stat.st_mtime),
            'sha256': file_sha256(resolved),
        }
    weights_resolved = weights_path.expanduser().resolve()
    weights_stat = weights_resolved.stat()
    return {
        'git': {
            'root': str(REPO_ROOT),
            'commit': commit.strip() if commit else None,
            'dirty': bool(git_status),
            'status_porcelain': git_status,
            'status_sha256': _sha256_text('\n'.join(git_status)),
            'diff_head_sha256': (
                None if diff is None else _sha256_bytes(diff.stdout)
            ),
        },
        'python': {
            'executable': sys.executable,
            'version': sys.version.split()[0],
            'packages': package_versions,
        },
        'script': {
            'path': str(Path(__file__).resolve()),
            'sha256': file_sha256(__file__),
        },
        'weights': {
            'path': str(weights_resolved),
            'size_bytes': weights_stat.st_size,
            'mtime': iso_time(weights_stat.st_mtime),
            'sha256': file_sha256(weights_resolved),
        },
        'configs': config_versions,
    }


def _sha256_text(text: str) -> str:
    """计算字符串 UTF-8 的 SHA-256."""
    import hashlib

    return hashlib.sha256(text.encode('utf-8')).hexdigest()


def _sha256_bytes(payload: bytes) -> str:
    """计算字节串的 SHA-256."""
    import hashlib

    return hashlib.sha256(payload).hexdigest()


def _eye_in_hand_record(path: Path) -> dict[str, Any]:
    """读取并序列化 eye-in-hand 外参和验收元数据."""
    config = load_eye_in_hand_config(path)
    metadata = config.metadata
    return {
        'parent_frame': config.parent_frame,
        'child_frame': config.child_frame,
        'translation_m': [float(value) for value in config.translation_m],
        'rotation_matrix': np.asarray(config.rotation_matrix, dtype=float).tolist(),
        'rotation_xyzw': quat_xyzw_from_matrix(config.rotation_matrix),
        'rpy_deg': rpy_deg_from_matrix(config.rotation_matrix),
        'metadata': {
            'calibration_type': metadata.calibration_type,
            'quality_passed': metadata.quality_passed,
            'provisional': metadata.provisional,
            'acceptance_status': metadata.acceptance_status,
            'known_failed_checks': list(metadata.known_failed_checks),
            'metadata_present': metadata.metadata_present,
        },
    }


def _camera_info_record(message: CameraInfo) -> dict[str, Any]:
    """把 CameraInfo 转为可离线重建的 JSON 字段."""
    return {
        'header': {
            'stamp_s': stamp_to_seconds(message.header.stamp),
            'frame_id': str(message.header.frame_id),
        },
        'width': int(message.width),
        'height': int(message.height),
        'distortion_model': str(message.distortion_model),
        'k': [float(value) for value in message.k],
        'd': [float(value) for value in message.d],
        'r': [float(value) for value in message.r],
        'p': [float(value) for value in message.p],
        'binning_x': int(message.binning_x),
        'binning_y': int(message.binning_y),
        'roi': {
            'x_offset': int(message.roi.x_offset),
            'y_offset': int(message.roi.y_offset),
            'height': int(message.roi.height),
            'width': int(message.roi.width),
            'do_rectify': bool(message.roi.do_rectify),
        },
    }


def _transform_record(
    transform: Any,
    source: str,
    stamp_s: float,
) -> dict[str, Any]:
    """把 TransformStamped 或 RigidTransform 转为统一记录字段."""
    if isinstance(transform, RigidTransform):
        translation = np.asarray(transform.translation, dtype=float)
        rotation = np.asarray(transform.rotation, dtype=float)
        frame_id = ''
        child_frame_id = ''
    else:
        translation = np.array([
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ], dtype=float)
        quaternion = transform.transform.rotation
        rotation = Rotation.from_quat([
            quaternion.x, quaternion.y, quaternion.z, quaternion.w,
        ]).as_matrix()
        frame_id = str(transform.header.frame_id)
        child_frame_id = str(transform.child_frame_id)
    return {
        'source': source,
        'stamp_s': float(stamp_s),
        'frame_id': frame_id,
        'child_frame_id': child_frame_id,
        'translation_m': translation.tolist(),
        'rotation_xyzw': quat_xyzw_from_matrix(rotation),
        'rotation_matrix': rotation.tolist(),
        'rpy_deg': rpy_deg_from_matrix(rotation),
    }


def _rigid_from_record(record: dict[str, Any]) -> RigidTransform:
    """从记录字段重建 RigidTransform."""
    quat = np.asarray(record['rotation_xyzw'], dtype=float)
    norm = float(np.linalg.norm(quat))
    if norm <= 1e-9 or not np.all(np.isfinite(quat)):
        raise ValueError('TF 四元数非法')
    rotation = Rotation.from_quat(quat / norm).as_matrix()
    return RigidTransform(
        rotation,
        np.asarray(record['translation_m'], dtype=float),
    )


def _lookup_transform(
    buffer: tf2_ros.Buffer,
    target: str,
    source: str,
    stamp_ns: int,
) -> Any | None:
    """在当前缓存中查找图像时间戳的 TF，不阻塞等待新消息."""
    if target == source:
        return None
    moment = Time(nanoseconds=stamp_ns)
    try:
        if not buffer.can_transform(target, source, moment):
            return None
        return buffer.lookup_transform(
            target,
            source,
            moment,
            timeout=Duration(seconds=0.0),
        )
    except Exception:  # noqa: BLE001
        return None


class SiteCaptureNode(Node):
    """订阅相机、关节和 TF，缓存最近一帧同步数据."""

    def __init__(self, args: argparse.Namespace, vision_params: dict[str, Any]):
        """创建采集订阅器和 TF 监听器."""
        super().__init__('single_bottle_site_capture')
        self.args = args
        self.vision_params = vision_params
        self.bridge = CvBridge()
        self.colors: deque[tuple[int, str, np.ndarray]] = deque(maxlen=12)
        self.depths: deque[dict[str, Any]] = deque(maxlen=12)
        self.camera_infos: deque[dict[str, Any]] = deque(maxlen=12)
        self.joint_states: deque[dict[str, Any]] = deque(maxlen=40)
        self.last_error = ''
        qos_depth = make_sensor_qos(
            depth=5,
            reliability=vision_params['sensor_qos_reliability'],
        )
        self.create_subscription(Image, args.color_topic, self._on_color, qos_depth)
        self.create_subscription(Image, args.depth_topic, self._on_depth, qos_depth)
        self.create_subscription(
            CameraInfo,
            args.camera_info_topic,
            self._on_camera_info,
            qos_depth,
        )
        self.create_subscription(
            JointState,
            args.joint_states_topic,
            self._on_joint_state,
            qos_profile_sensor_data,
        )
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _on_color(self, message: Image) -> None:
        """缓存最近彩色图及 Header."""
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.last_error = f'彩色图转换失败: {exc}'
            return
        stamp_ns = stamp_to_nanoseconds(message.header.stamp)
        self.colors.append((stamp_ns, str(message.header.frame_id), np.asarray(image)))

    def _on_depth(self, message: Image) -> None:
        """缓存最近对齐深度图及编码."""
        try:
            raw = self.bridge.imgmsg_to_cv2(message, desired_encoding='passthrough')
        except CvBridgeError as exc:
            self.last_error = f'深度图转换失败: {exc}'
            return
        array = np.asarray(raw)
        if message.encoding == '16UC1':
            array = array.astype(np.uint16, copy=False)
        elif message.encoding == '32FC1':
            array = array.astype(np.float32, copy=False)
        else:
            self.last_error = f'不支持的深度编码: {message.encoding}'
            return
        self.depths.append({
            'stamp_ns': stamp_to_nanoseconds(message.header.stamp),
            'frame_id': str(message.header.frame_id),
            'encoding': str(message.encoding),
            'width': int(message.width),
            'height': int(message.height),
            'array': array,
        })

    def _on_camera_info(self, message: CameraInfo) -> None:
        """缓存 CameraInfo."""
        record = _camera_info_record(message)
        self.camera_infos.append({
            'stamp_ns': stamp_to_nanoseconds(message.header.stamp),
            'record': record,
        })

    def _on_joint_state(self, message: JointState) -> None:
        """缓存关节反馈原始消息."""
        self.joint_states.append({
            'stamp_ns': stamp_to_nanoseconds(message.header.stamp),
            'names': [str(name) for name in message.name],
            'positions': [float(value) for value in message.position],
        })

    def status_text(self) -> str:
        """返回当前已收到的消息数量，供超时诊断."""
        return (
            f'color={len(self.colors)} depth={len(self.depths)} '
            f'camera_info={len(self.camera_infos)} joints={len(self.joint_states)}'
            + (f' last_error={self.last_error}' if self.last_error else '')
        )


def _ordered_joint_positions(record: dict[str, Any]) -> np.ndarray | None:
    """按 j1–j6 顺序提取六轴位置，缺失时返回 None."""
    names = record['names']
    positions = record['positions']
    if len(names) != len(positions):
        return None
    mapping = dict(zip(names, positions, strict=True))
    if not all(name in mapping for name in JOINT_NAMES):
        return None
    values = np.array([mapping[name] for name in JOINT_NAMES], dtype=float)
    if not np.all(np.isfinite(values)):
        return None
    return values


def _select_synchronized_capture(
    node: SiteCaptureNode,
    *,
    urdf_model: FR5Model,
    eye_config: dict[str, Any],
    flange_tcp: RigidTransform,
    start_ns: int,
    now_ns: int,
) -> dict[str, Any] | None:
    """从缓存中挑选可用于正式视觉计算的一帧同步数据."""
    if not node.colors or not node.depths or not node.camera_infos or not node.joint_states:
        return None
    vision = node.vision_params
    max_sync_ns = int(vision['max_sync_diff_sec'] * 1e9)
    max_age_ns = int(vision['max_frame_age_sec'] * 1e9)
    max_joint_age_ns = int(node.args.max_joint_age_s * 1e9)
    target_frame = vision['target_frame']
    best = None
    for color_stamp_ns, color_frame, color_array in reversed(node.colors):
        if color_stamp_ns < start_ns or now_ns - color_stamp_ns > max_age_ns:
            continue
        depth = min(
            node.depths,
            key=lambda item: abs(item['stamp_ns'] - color_stamp_ns),
        )
        depth_diff_ns = abs(depth['stamp_ns'] - color_stamp_ns)
        if depth_diff_ns > max_sync_ns:
            continue
        camera_info = min(
            node.camera_infos,
            key=lambda item: abs(item['stamp_ns'] - color_stamp_ns),
        )
        info_diff_ns = abs(camera_info['stamp_ns'] - color_stamp_ns)
        if camera_info['stamp_ns'] != 0 and info_diff_ns > max_sync_ns:
            continue
        joint_record = None
        joint_positions = None
        for item in reversed(node.joint_states):
            if now_ns - item['stamp_ns'] > max_joint_age_ns:
                continue
            positions = _ordered_joint_positions(item)
            if positions is not None:
                joint_record = item
                joint_positions = positions
                break
        if joint_record is None or joint_positions is None:
            continue
        if color_array.shape[:2] != depth['array'].shape[:2]:
            node.last_error = '彩色图与对齐深度尺寸不同'
            continue
        fk_position, fk_rotation = urdf_model.forward_terminal(joint_positions)
        fk_rigid = RigidTransform(fk_rotation.as_matrix(), fk_position)
        tf_base_flange = _lookup_transform(
            node.tf_buffer, target_frame, 'flange', color_stamp_ns,
        )
        tf_base_tcp = _lookup_transform(
            node.tf_buffer, target_frame, 'gripper_tcp', color_stamp_ns,
        )
        tf_flange_camera = _lookup_transform(
            node.tf_buffer, eye_config['parent_frame'], color_frame, color_stamp_ns,
        )
        tf_base_camera = _lookup_transform(
            node.tf_buffer, target_frame, color_frame, color_stamp_ns,
        )
        if tf_base_flange is not None:
            base_flange = _rigid_from_record(
                _transform_record(tf_base_flange, 'tf', color_stamp_ns * 1e-9),
            )
            base_flange_record = _transform_record(
                tf_base_flange, 'tf', color_stamp_ns * 1e-9,
            )
        else:
            base_flange = fk_rigid
            base_flange_record = _transform_record(
                fk_rigid, 'fk_from_joint_states', joint_record['stamp_ns'] * 1e-9,
            )
        if tf_flange_camera is not None:
            flange_camera = _rigid_from_record(
                _transform_record(tf_flange_camera, 'tf', color_stamp_ns * 1e-9),
            )
            flange_camera_record = _transform_record(
                tf_flange_camera, 'tf', color_stamp_ns * 1e-9,
            )
        else:
            flange_camera = _rigid_from_record(eye_config)
            flange_camera_record = _transform_record(
                flange_camera, 'eye_in_hand_config', color_stamp_ns * 1e-9,
            )
        if tf_base_camera is not None:
            base_camera = _rigid_from_record(
                _transform_record(tf_base_camera, 'tf', color_stamp_ns * 1e-9),
            )
            base_camera_record = _transform_record(
                tf_base_camera, 'tf', color_stamp_ns * 1e-9,
            )
        else:
            base_camera = base_flange.compose(flange_camera)
            base_camera_record = _transform_record(
                base_camera,
                f"{base_flange_record['source']}+eye_in_hand_config",
                color_stamp_ns * 1e-9,
            )
        if tf_base_tcp is not None:
            tcp_record = _transform_record(
                tf_base_tcp, 'tf', color_stamp_ns * 1e-9,
            )
        else:
            tcp_record = _transform_record(
                base_flange.compose(flange_tcp),
                f"{base_flange_record['source']}+urdf_flange_tcp",
                color_stamp_ns * 1e-9,
            )
        tf_vs_fk = None
        if tf_base_flange is not None:
            tf_rigid = _rigid_from_record(base_flange_record)
            tf_vs_fk = {
                'translation_delta_mm': (
                    (tf_rigid.translation - fk_rigid.translation) * 1000.0
                ).tolist(),
                'translation_norm_mm': float(
                    np.linalg.norm(tf_rigid.translation - fk_rigid.translation) * 1000.0
                ),
                'orientation_delta_deg': float(tf_rigid.rotation_angle_deg(fk_rigid)),
            }
        selected = {
            'color_stamp_ns': color_stamp_ns,
            'color_frame': color_frame,
            'color': color_array,
            'depth': depth,
            'depth_diff_s': depth_diff_ns * 1e-9,
            'camera_info': camera_info['record'],
            'camera_info_diff_s': info_diff_ns * 1e-9,
            'joint_state': {
                'topic': node.args.joint_states_topic,
                'stamp_s': joint_record['stamp_ns'] * 1e-9,
                'age_s': (now_ns - joint_record['stamp_ns']) * 1e-9,
                'names': list(JOINT_NAMES),
                'positions_rad': joint_positions.tolist(),
                'positions_deg': np.rad2deg(joint_positions).tolist(),
                'flange_tf': base_flange_record if tf_base_flange is not None else None,
                'flange_fk': _transform_record(
                    fk_rigid,
                    'fk_from_joint_states',
                    joint_record['stamp_ns'] * 1e-9,
                ),
                'flange_tf_minus_fk': tf_vs_fk,
            },
            'transforms': {
                'target_frame': target_frame,
                'source_frame': color_frame,
                'base_link_to_source': base_camera_record,
                'base_link_to_flange': base_flange_record,
                'flange_to_source': flange_camera_record,
                'base_link_to_gripper_tcp': tcp_record,
                'hand_eye_config': eye_config,
            },
            'frame_age_s': (now_ns - color_stamp_ns) * 1e-9,
        }
        best = selected
        break
    return best


def _collect_capture(
    args: argparse.Namespace,
    vision_params: dict[str, Any],
    *,
    urdf_model: FR5Model,
    eye_config: dict[str, Any],
    flange_tcp: RigidTransform,
) -> dict[str, Any]:
    """等待并返回一帧同步现场数据."""
    rclpy.init(args=[])
    node = SiteCaptureNode(args, vision_params)
    try:
        start_ns = node.get_clock().now().nanoseconds
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            now_ns = node.get_clock().now().nanoseconds
            selected = _select_synchronized_capture(
                node,
                urdf_model=urdf_model,
                eye_config=eye_config,
                flange_tcp=flange_tcp,
                start_ns=start_ns,
                now_ns=now_ns,
            )
            if selected is not None:
                selected['now_ns'] = node.get_clock().now().nanoseconds
                return selected
        raise TimeoutError(
            f'{args.timeout:.1f} s 内未收到同步帧（{node.status_text()}）；'
            '请检查相机、/joint_states、robot_state_publisher 与 eye-in-hand TF'
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def _write_and_analyze_capture(
    args: argparse.Namespace,
    vision_params: dict[str, Any],
    session_config: Any,
    capture: dict[str, Any],
    eye_config: dict[str, Any],
    weights_path: Path,
) -> dict[str, Any]:
    """把采集数据落盘并立即调用正式视觉/规划计算."""
    output_dir = args.output.expanduser().resolve()
    if output_dir.exists() and any(output_dir.iterdir()) and not args.overwrite:
        raise ValueError(f'输出目录非空：{output_dir}；如需覆盖请传 --overwrite')
    raw_dir = output_dir / 'raw'
    config_dir = output_dir / 'configs'
    raw_dir.mkdir(parents=True, exist_ok=True)
    config_dir.mkdir(parents=True, exist_ok=True)

    color_path = raw_dir / 'color.png'
    depth_path = raw_dir / 'aligned_depth.npy'
    if not cv2.imwrite(str(color_path), capture['color']):
        raise OSError(f'彩色图写入失败：{color_path}')
    np.save(depth_path, capture['depth']['array'], allow_pickle=False)
    camera_info_path = raw_dir / 'camera_info.json'
    transforms_path = raw_dir / 'transforms.json'
    joint_state_path = raw_dir / 'joint_state.json'
    write_json(camera_info_path, capture['camera_info'])
    write_json(transforms_path, capture['transforms'])
    write_json(joint_state_path, capture['joint_state'])

    config_files = {
        'vision': args.vision_config.expanduser().resolve(),
        'task': args.task_config.expanduser().resolve(),
        'eye_in_hand': args.eye_in_hand_config.expanduser().resolve(),
        'kinematics_urdf': args.urdf.expanduser().resolve(),
    }
    stored_configs = {
        'vision': 'configs/vision.yaml',
        'task': 'configs/task.yaml',
        'eye_in_hand': 'configs/eye_in_hand.yaml',
        'kinematics_urdf': 'configs/kinematics.urdf',
    }
    for name, source_path in config_files.items():
        shutil.copyfile(source_path, output_dir / stored_configs[name])
    versions = collect_versions(weights_path, config_files)
    for name, stored_path in stored_configs.items():
        versions['configs'][name]['stored_path'] = stored_path

    reference_file = None
    if args.reference is not None:
        reference_path = args.reference.expanduser().resolve()
        reference_payload = json.loads(reference_path.read_text(encoding='utf-8'))
        reference_targets(reference_payload)
        shutil.copyfile(reference_path, output_dir / 'reference.json')
        reference_file = {
            'source_path': str(reference_path),
            'stored_path': 'reference.json',
            'sha256': file_sha256(reference_path),
        }

    capture_stamp_s = capture['color_stamp_ns'] * 1e-9
    manifest = {
        'schema_version': SCHEMA_VERSION,
        'created_at': iso_time(),
        'hostname': socket.gethostname(),
        'topics': {
            'color': args.color_topic,
            'depth': args.depth_topic,
            'camera_info': args.camera_info_topic,
            'joint_states': args.joint_states_topic,
        },
        'files': {
            'color': {
                'path': 'raw/color.png',
                'encoding': 'bgr8_png',
                'width': int(capture['color'].shape[1]),
                'height': int(capture['color'].shape[0]),
                'sha256': file_sha256(color_path),
            },
            'depth': {
                'path': 'raw/aligned_depth.npy',
                'encoding': capture['depth']['encoding'],
                'dtype': str(capture['depth']['array'].dtype),
                'shape': list(capture['depth']['array'].shape),
                'unit': 'mm' if capture['depth']['encoding'] == '16UC1' else 'm',
                'sha256': file_sha256(depth_path),
            },
            'camera_info': {
                'path': 'raw/camera_info.json',
                'sha256': file_sha256(camera_info_path),
            },
            'transforms': {
                'path': 'raw/transforms.json',
                'sha256': file_sha256(transforms_path),
            },
            'joint_state': {
                'path': 'raw/joint_state.json',
                'sha256': file_sha256(joint_state_path),
            },
        },
        'sync': {
            'color_stamp_s': capture_stamp_s,
            'color_frame_id': capture['color_frame'],
            'depth_stamp_s': capture['depth']['stamp_ns'] * 1e-9,
            'depth_frame_id': capture['depth']['frame_id'],
            'camera_info_stamp_s': capture['camera_info']['header']['stamp_s'],
            'color_depth_diff_s': capture['depth_diff_s'],
            'color_camera_info_diff_s': capture['camera_info_diff_s'],
            'frame_age_s': capture['frame_age_s'],
            'joint_state_age_s': capture['joint_state']['age_s'],
        },
        'analysis_context': {
            'now_s': capture['now_ns'] * 1e-9,
            'color_stamp_s': capture_stamp_s,
            'device': args.device or vision_params['device'],
        },
        'parameters': {
            'vision': vision_params,
            'task_session': session_config.to_dict(),
        },
        'versions': versions,
        'reference': reference_file,
    }
    write_json(output_dir / 'capture.json', manifest)
    if args.skip_analysis:
        return {'record_dir': str(output_dir), 'analysis': None}
    analysis = analyze_record(
        output_dir,
        weights_override=None,
        device_override=args.device,
        reference_path=(
            None if reference_file is None else output_dir / 'reference.json'
        ),
        output_path=output_dir / 'analysis.json',
        mode='capture',
    )
    return {'record_dir': str(output_dir), 'analysis': analysis}


def _verify_file_entry(record_dir: Path, entry: dict[str, Any], label: str) -> Path:
    """核对采集文件存在且哈希与清单一致."""
    path = record_dir / entry['path']
    if not path.is_file():
        raise ValueError(f'{label} 文件缺失：{path}')
    actual = file_sha256(path)
    if actual != entry['sha256']:
        raise ValueError(f'{label} 文件哈希不匹配：{path}')
    return path


def _serialize_detection(detection: Detection) -> dict[str, Any]:
    """序列化 YOLO 2D 检测结果."""
    return {
        'class_name': detection.class_name,
        'confidence': float(detection.confidence),
        'bbox_xyxy': [float(value) for value in detection.bbox_xyxy],
    }


def _build_snapshot(
    axis: Any,
    detection: Detection,
    stamp_s: float,
) -> DetectionArraySnapshot:
    """按 vision_node 的输出契约构造正式视觉检测快照."""
    x, y, z = map(float, axis.center_m)
    length, width, height = map(float, axis.size_m)
    half_yaw = 0.5 * float(axis.yaw_rad)
    orientation = (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))
    return DetectionArraySnapshot(
        frame_id='base_link',
        stamp_s=float(stamp_s),
        objects=(
            DetectionSnapshot(
                frame_id='base_link',
                stamp_s=float(stamp_s),
                object_id='bottle-0',
                class_name='bottle',
                position_m=(x, y, z),
                orientation_xyzw=orientation,
                size_m=(length, width, height),
                confidence=float(detection.confidence),
            ),
        ),
    )


def analyze_record(
    record_dir: Path,
    *,
    weights_override: Path | None,
    device_override: str | None,
    reference_path: Path | None,
    output_path: Path | None,
    mode: str,
    write_output: bool = True,
) -> dict[str, Any]:
    """用正式视觉和规划模块重算一条采集记录."""
    record_dir = record_dir.expanduser().resolve()
    manifest_path = record_dir / 'capture.json'
    if not manifest_path.is_file():
        raise ValueError(f'缺少采集清单：{manifest_path}')
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    if manifest.get('schema_version') != SCHEMA_VERSION:
        raise ValueError(f'不支持的采集记录版本：{manifest.get("schema_version")}')
    files = manifest['files']
    color_path = _verify_file_entry(record_dir, files['color'], '彩色图')
    depth_path = _verify_file_entry(record_dir, files['depth'], '深度图')
    camera_info_path = _verify_file_entry(record_dir, files['camera_info'], 'CameraInfo')
    transforms_path = _verify_file_entry(record_dir, files['transforms'], 'TF')
    _verify_file_entry(record_dir, files['joint_state'], '关节读数')
    vision_config_path = record_dir / 'configs/vision.yaml'
    task_config_path = record_dir / 'configs/task.yaml'
    urdf_path = record_dir / 'configs/kinematics.urdf'
    for path in (vision_config_path, task_config_path, urdf_path):
        if not path.is_file():
            raise ValueError(f'采集记录配置缺失：{path}')
    vision_params = load_vision_parameters(vision_config_path)
    task_params = load_ros_parameters(task_config_path, TASK_NODE_NAME)
    session_config = session_config_from_parameters(task_params)
    session_config.vision_config()

    recorded_weights = manifest['versions']['weights']
    weights_path = (
        Path(recorded_weights['path'])
        if weights_override is None
        else weights_override.expanduser().resolve()
    )
    if not weights_path.is_file():
        raise ValueError(
            f'权重文件不存在：{weights_path}；请使用 --weights 指定当前权重'
        )
    used_weights_sha = file_sha256(weights_path)
    weights_match = used_weights_sha == recorded_weights['sha256']
    if not weights_match and weights_override is None:
        raise ValueError(
            '记录权重哈希已变化，拒绝静默回放；确认后用 --weights 显式指定并记录差异'
        )
    if not weights_match and weights_override is not None:
        print(
            f'警告：使用权重 {weights_path} 与记录哈希不一致，'
            '结果会记录 matches_recorded=false',
            file=sys.stderr,
        )

    color = cv2.imread(str(color_path), cv2.IMREAD_COLOR)
    if color is None:
        raise ValueError(f'无法读取彩色图：{color_path}')
    depth_raw = np.load(depth_path, allow_pickle=False)
    camera_info = json.loads(camera_info_path.read_text(encoding='utf-8'))
    transforms = json.loads(transforms_path.read_text(encoding='utf-8'))
    if list(color.shape[:2]) != [
        int(manifest['files']['color']['height']),
        int(manifest['files']['color']['width']),
    ]:
        raise ValueError('彩色图尺寸与采集清单不一致')
    if depth_raw.shape[:2] != color.shape[:2]:
        raise ValueError('深度图与彩色图尺寸不一致')
    depth_encoding = manifest['files']['depth']['encoding']
    if depth_encoding == '16UC1':
        depth_m = depth_raw.astype(np.float32) * 0.001
    elif depth_encoding == '32FC1':
        depth_m = depth_raw.astype(np.float32, copy=False)
    else:
        raise ValueError(f'不支持的深度编码：{depth_encoding}')
    k = camera_info.get('k', [])
    if len(k) < 9:
        raise ValueError('CameraInfo.k 长度不足 9')
    fx, fy, cx, cy = (
        _finite_number(k[0], 'k[0]'),
        _finite_number(k[4], 'k[4]'),
        _finite_number(k[2], 'k[2]'),
        _finite_number(k[5], 'k[5]'),
    )
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError('CameraInfo 焦距必须大于 0')
    base_to_camera_record = transforms['base_link_to_source']
    base_to_camera = _rigid_from_record(base_to_camera_record)
    quat = quat_xyzw_from_matrix(base_to_camera.rotation)
    translation = base_to_camera.translation.tolist()
    stamp_s = _finite_number(
        manifest['analysis_context']['color_stamp_s'],
        'analysis_context.color_stamp_s',
    )
    plan_now_s = _finite_number(
        manifest['analysis_context'].get('now_s', stamp_s + 0.05),
        'analysis_context.now_s',
    )

    device = str(
        device_override
        or manifest.get('analysis_context', {}).get('device')
        or vision_params['device']
    )
    detector = YoloDetector(
        model_path=str(weights_path),
        confidence_threshold=float(vision_params['confidence_threshold']),
        iou_threshold=float(vision_params['iou_threshold']),
        device=device,
        target_classes={str(vision_params['target_class'])},
    )
    detections = detector.detect(color)
    candidates = [
        item for item in detections
        if item.class_name == vision_params['target_class']
        and item.confidence >= float(vision_params['confidence_threshold'])
    ]
    vision_result: dict[str, Any] = {
        'ok': False,
        'error': None,
        'weights': {
            'path': str(weights_path),
            'sha256': used_weights_sha,
            'matches_recorded': bool(weights_match),
            'device': device,
        },
        'detections': [_serialize_detection(item) for item in detections],
        'bottle_axis': None,
        'snapshot': None,
    }
    targets = None
    plan_payload = None

    if not candidates:
        vision_result['error'] = {
            'code': 'NO_TARGET',
            'message': '当前帧没有可抓取的 bottle 目标',
        }
    elif len(candidates) > 1:
        vision_result['error'] = {
            'code': 'MULTIPLE_TARGETS',
            'message': f'当前帧存在 {len(candidates)} 个瓶体候选',
        }
    else:
        detection = candidates[0]
        try:
            depth_range = (
                float(vision_params['min_depth_m']),
                float(vision_params['max_depth_m']),
            )
            if vision_params['bottle_require_table_plane']:
                axis = estimate_bottle_axis(
                    depth_m,
                    detection.bbox_xyxy,
                    (fx, fy, cx, cy),
                    quat,
                    translation,
                    np.asarray(
                        vision_params['bottle_table_plane'], dtype=float,
                    ),
                    float(vision_params['bottle_axis_height_m']),
                    depth_range,
                    int(vision_params['bottle_border_px']),
                )
            else:
                axis = estimate_bottle_axis_free(
                    depth_m,
                    detection.bbox_xyxy,
                    (fx, fy, cx, cy),
                    quat,
                    translation,
                    float(vision_params['bottle_axis_height_m']),
                    depth_range,
                    int(vision_params['bottle_border_px']),
                )
        except (ValueError, np.linalg.LinAlgError) as exc:
            vision_result['error'] = {
                'code': 'VISION_REJECTED',
                'message': str(exc),
            }
        else:
            snapshot = _build_snapshot(axis, detection, stamp_s)
            vision_result.update({
                'ok': True,
                'bottle_axis': {
                    'center_m': [float(value) for value in axis.center_m],
                    'yaw_rad': float(axis.yaw_rad),
                    'yaw_deg': math.degrees(float(axis.yaw_rad)),
                    'size_m': [float(value) for value in axis.size_m],
                },
                'snapshot': snapshot.to_dict(),
            })
            try:
                plan = plan_pick_place_targets(
                    snapshot,
                    now_s=plan_now_s,
                    place_position_m=session_config.place_position_m,
                    config=session_config.vision_config(),
                )
                path_parameters = session_config.task_parameters(plan)
                build_phase_targets(
                    plan.grasp_tcp_base,
                    plan.place_tcp_base,
                    path_parameters,
                )
            except VisionTargetError as exc:
                plan_payload = {
                    'ok': False,
                    'error_code': exc.code,
                    'error': exc.message,
                    'targets': None,
                    'plan': None,
                }
            except TaskValidationError as exc:
                plan_payload = {
                    'ok': False,
                    'error_code': 'TASK_VALIDATION_FAILED',
                    'error': str(exc),
                    'targets': None,
                    'plan': None,
                }
            else:
                model = FR5Model(
                    urdf_path,
                    terminal_link='flange',
                    tip_offset=np.zeros(3),
                )
                flange_tcp = flange_tcp_from_urdf(model)
                targets = canonical_targets(plan, flange_tcp)
                plan_payload = {
                    'ok': True,
                    'error_code': None,
                    'error': None,
                    'targets': targets,
                    'plan': plan.to_dict(),
                    'path_parameters': {
                        'approach_height_m': path_parameters.approach_height_m,
                        'lift_height_m': path_parameters.lift_height_m,
                        'retreat_height_m': path_parameters.retreat_height_m,
                        'motion_timeout_s': path_parameters.motion_timeout_s,
                        'workspace_radius_m': path_parameters.workspace_radius_m,
                        'min_safe_z_m': path_parameters.min_safe_z_m,
                        'hover_trial': path_parameters.hover_trial,
                        'hover_trial_transfer_to_place': (
                            path_parameters.hover_trial_transfer_to_place
                        ),
                    },
                    'flange_to_tcp': {
                        'translation_m': flange_tcp.translation.tolist(),
                        'rotation_xyzw': quat_xyzw_from_matrix(flange_tcp.rotation),
                        'rpy_deg': rpy_deg_from_matrix(flange_tcp.rotation),
                    },
                }
    if plan_payload is None:
        plan_payload = {
            'ok': False,
            'error_code': 'VISION_FAILED',
            'error': '视觉未产出可用目标，未执行规划',
            'targets': None,
            'plan': None,
        }

    reference_file_path = reference_path
    if reference_file_path is None:
        default_reference = record_dir / 'reference.json'
        if default_reference.is_file():
            reference_file_path = default_reference
    reference_summary = None
    diff = None
    diff_error = None
    if reference_file_path is not None:
        reference_file_path = reference_file_path.expanduser().resolve()
        reference_document = json.loads(
            reference_file_path.read_text(encoding='utf-8'),
        )
        reference_target_values = reference_targets(reference_document)
        reference_summary = {
            'path': str(reference_file_path),
            'sha256': file_sha256(reference_file_path),
            'targets': reference_target_values,
        }
        if targets is not None:
            try:
                diff = compare_targets(targets, reference_target_values)
            except ValueError as exc:
                diff_error = str(exc)

    analysis = {
        'schema_version': SCHEMA_VERSION,
        'mode': mode,
        'generated_at': iso_time(),
        'record_dir': str(record_dir),
        'vision': vision_result,
        'plan': plan_payload,
        'reference': reference_summary,
        'diff': diff,
        'diff_error': diff_error,
    }
    if write_output:
        destination = (
            output_path.expanduser().resolve()
            if output_path is not None
            else record_dir / ('analysis.json' if mode == 'capture' else 'replay_analysis.json')
        )
        write_json(destination, analysis)
        analysis['output_path'] = str(destination)
    return analysis


def _build_parser() -> argparse.ArgumentParser:
    """构造 capture/replay 命令行参数."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)

    capture = commands.add_parser('capture', help='采集一帧现场 RGB-D/关节/法兰数据并分析')
    capture.add_argument('--output', type=Path, required=True, help='本次采集记录目录')
    capture.add_argument('--overwrite', action='store_true', help='允许写入非空目录')
    capture.add_argument('--skip-analysis', action='store_true', help='只保存原始记录')
    capture.add_argument('--weights', type=Path, default=None, help='YOLO 权重文件')
    capture.add_argument('--vision-config', type=Path, default=DEFAULT_VISION_CONFIG)
    capture.add_argument('--task-config', type=Path, default=DEFAULT_TASK_CONFIG)
    capture.add_argument(
        '--eye-in-hand-config',
        type=Path,
        default=DEFAULT_EYE_IN_HAND_CONFIG,
    )
    capture.add_argument('--urdf', type=Path, default=DEFAULT_URDF)
    capture.add_argument('--reference', type=Path, default=None,
                         help='记录目标 JSON，用于输出差值')
    capture.add_argument('--color-topic', default=DEFAULT_COLOR_TOPIC)
    capture.add_argument('--depth-topic', default=DEFAULT_DEPTH_TOPIC)
    capture.add_argument('--camera-info-topic', default=DEFAULT_INFO_TOPIC)
    capture.add_argument('--joint-states-topic', default='/joint_states')
    capture.add_argument('--timeout', type=float, default=20.0)
    capture.add_argument('--max-joint-age-s', type=float, default=0.5)
    capture.add_argument('--device', default=None, help='覆盖视觉配置中的推理设备')

    replay = commands.add_parser('replay', help='离线回放一条采集记录')
    replay.add_argument('record', type=Path, help='采集记录目录，包含 capture.json')
    replay.add_argument('--weights', type=Path, default=None, help='权重路径覆盖')
    replay.add_argument('--reference', type=Path, default=None, help='参考目标 JSON')
    replay.add_argument('--device', default=None, help='覆盖视觉配置中的推理设备')
    replay.add_argument('--output', type=Path, default=None, help='回放分析 JSON 路径')
    return parser


def _main_capture(args: argparse.Namespace) -> int:
    """执行 capture 子命令."""
    output_dir = args.output.expanduser().resolve()
    if output_dir.exists() and any(output_dir.iterdir()) and not args.overwrite:
        raise ValueError(f'输出目录非空：{output_dir}；如需覆盖请传 --overwrite')
    vision_params = load_vision_parameters(args.vision_config)
    task_params = load_ros_parameters(args.task_config, TASK_NODE_NAME)
    session_config = session_config_from_parameters(task_params)
    session_config.vision_config()
    eye_config = _eye_in_hand_record(args.eye_in_hand_config)
    urdf_model = FR5Model(
        args.urdf.expanduser().resolve(),
        terminal_link='flange',
        tip_offset=np.zeros(3),
    )
    flange_tcp = flange_tcp_from_urdf(urdf_model)
    weights_path = (
        default_weights_path()
        if args.weights is None
        else args.weights.expanduser().resolve()
    )
    if not weights_path.is_file():
        raise ValueError(f'权重文件不存在：{weights_path}')
    if args.reference is not None:
        reference_targets(json.loads(
            args.reference.expanduser().read_text(encoding='utf-8'),
        ))
    if args.timeout <= 0.0 or args.max_joint_age_s <= 0.0:
        raise ValueError('timeout 与 max-joint-age-s 必须大于 0')
    capture = _collect_capture(
        args,
        vision_params,
        urdf_model=urdf_model,
        eye_config=eye_config,
        flange_tcp=flange_tcp,
    )
    result = _write_and_analyze_capture(
        args,
        vision_params,
        session_config,
        capture,
        eye_config,
        weights_path,
    )
    analysis = result['analysis']
    print(json.dumps({
        'record_dir': result['record_dir'],
        'vision_ok': None if analysis is None else analysis['vision']['ok'],
        'plan_ok': None if analysis is None else analysis['plan']['ok'],
        'output': None if analysis is None else analysis.get('output_path'),
    }, ensure_ascii=False))
    if analysis is None:
        return 0
    return 0 if analysis['plan']['ok'] else 2


def _main_replay(args: argparse.Namespace) -> int:
    """执行 replay 子命令."""
    analysis = analyze_record(
        args.record,
        weights_override=args.weights,
        device_override=args.device,
        reference_path=args.reference,
        output_path=args.output,
        mode='replay',
    )
    summary = {
        'record_dir': analysis['record_dir'],
        'vision_ok': analysis['vision']['ok'],
        'plan_ok': analysis['plan']['ok'],
        'error_code': (
            analysis['vision']['error']['code']
            if analysis['vision']['error'] is not None
            else analysis['plan']['error_code']
        ),
        'targets': (
            analysis['plan']['targets']
            if analysis['plan']['targets'] is not None
            else None
        ),
        'diff': analysis['diff'],
        'output': analysis.get('output_path'),
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if analysis['plan']['ok'] else 2


def main(argv: list[str] | None = None) -> int:
    """运行单瓶现场采集或回放."""
    parser = _build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == 'capture':
            return _main_capture(args)
        return _main_replay(args)
    except (OSError, ValueError, TimeoutError, json.JSONDecodeError) as exc:
        print(f'错误：{exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
