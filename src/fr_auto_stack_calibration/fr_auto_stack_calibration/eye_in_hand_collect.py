"""交互式采集 eye-in-hand 标定样本；默认不连接机械臂."""

from __future__ import annotations

from datetime import datetime
from pathlib import Path
import math
import select
import sys
import time
from typing import Any

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from fr_auto_stack_calibration.board import (
    BoardPoseResult,
    board_tilt_deg,
    detect_board_pose,
)
from fr_auto_stack_calibration.eye_in_hand_session import (
    EYE_IN_HAND_CALIBRATION_TYPE,
    EYE_IN_HAND_SCHEMA_VERSION,
)
from fr_auto_stack_calibration.robot_client import (
    RobotClientError,
    RobotPoseClient,
)
from fr_auto_stack_calibration.robot_pose import (
    RobotPose,
    pose_difference,
)
from fr_auto_stack_calibration.session_io import (
    save_json_atomic,
    utc_now_iso,
)
from fr_auto_stack_calibration.site_config import (
    CalibrationConfigError,
    CalibrationSiteConfig,
    load_calibration_site_config,
    validate_robot_connection_fields,
)
from fr_auto_stack_calibration.transforms import (
    make_transform,
    transform_difference,
)


MAX_SENSOR_AGE_SEC = 1.0
DUPLICATE_TRANSLATION_M = 0.005
DUPLICATE_ROTATION_DEG = 0.5
FLANGE_FRAME = 'flange'


class EyeInHandCollector(Node):
    """订阅相机、读取法兰位姿并保存 eye-in-hand session."""

    def __init__(self) -> None:
        """声明参数、加载站点配置并订阅相机话题."""
        super().__init__('eye_in_hand_collect')
        self.declare_parameter('site_config', '')
        self.declare_parameter('allow_robot_connection', False)
        self.declare_parameter('session_root', '')
        self.declare_parameter('target_samples', 25)
        self.declare_parameter('min_board_tilt_deg', 0.0)

        site_path = str(self.get_parameter('site_config').value)
        if not site_path:
            raise CalibrationConfigError(
                '必须通过 site_config 指定标定站点 YAML'
            )
        self.site_path = Path(site_path).expanduser().resolve()
        self.site = load_calibration_site_config(self.site_path)
        self.allow_robot_connection = bool(
            self.get_parameter('allow_robot_connection').value
        )
        self.session_root = str(
            self.get_parameter('session_root').value
        )
        self.target_samples = int(
            self.get_parameter('target_samples').value
        )
        if self.target_samples < 1:
            raise CalibrationConfigError('target_samples 必须大于 0')
        self.min_board_tilt_deg = float(
            self.get_parameter('min_board_tilt_deg').value
        )
        if (
            not math.isfinite(self.min_board_tilt_deg)
            or self.min_board_tilt_deg < 0.0
            or self.min_board_tilt_deg >= 90.0
        ):
            raise CalibrationConfigError(
                'min_board_tilt_deg 必须在 [0, 90) 内'
            )

        self._bridge = CvBridge()
        self._latest_image: dict[str, Any] | None = None
        self._latest_camera_info: dict[str, Any] | None = None
        self._session_dir: Path | None = None
        self._session_data: dict[str, Any] | None = None
        self._sample_counter = 0
        self._robot_client: RobotPoseClient | None = None
        self._stop_requested = False

        self.create_subscription(
            Image,
            self.site.camera.image_topic,
            self._on_image,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            self.site.camera.camera_info_topic,
            self._on_camera_info,
            qos_profile_sensor_data,
        )

    def _on_image(self, message: Image) -> None:
        """缓存最新彩色帧，不在回调中执行 PnP."""
        try:
            image = self._bridge.imgmsg_to_cv2(
                message,
                desired_encoding=self.site.camera.encoding,
            )
        except (CvBridgeError, TypeError) as exc:
            self.get_logger().warning(f'图像转换失败: {exc}')
            return
        self._latest_image = {
            'image': np.array(image, copy=True),
            'stamp_sec': int(message.header.stamp.sec),
            'stamp_nanosec': int(message.header.stamp.nanosec),
            'frame_id': str(message.header.frame_id),
            'received_monotonic': time.monotonic(),
        }

    def _on_camera_info(self, message: CameraInfo) -> None:
        """缓存并校验最新 CameraInfo 内参."""
        try:
            matrix = np.asarray(message.k, dtype=float).reshape(3, 3)
            distortion = np.asarray(message.d, dtype=float).reshape(-1)
        except (ValueError, TypeError):
            self.get_logger().warning('CameraInfo 内参维度非法')
            return
        if (
            not np.all(np.isfinite(matrix))
            or not np.all(np.isfinite(distortion))
            or matrix[0, 0] <= 0.0
            or matrix[1, 1] <= 0.0
        ):
            self.get_logger().warning('CameraInfo 内参不是有效有限值')
            return
        self._latest_camera_info = {
            'width': int(message.width),
            'height': int(message.height),
            'camera_matrix': matrix,
            'distortion_coefficients': distortion,
            'frame_id': str(message.header.frame_id),
            'received_monotonic': time.monotonic(),
        }

    def _camera_status(self) -> str:
        """返回相机数据是否可用的中文原因，空串表示可用."""
        image_info = self._latest_image
        if image_info is None:
            return '尚未收到彩色图像'
        image_age = time.monotonic() - float(
            image_info['received_monotonic']
        )
        if image_age > MAX_SENSOR_AGE_SEC:
            return f'彩色图像已过期 {image_age:.2f}s'
        if image_info['frame_id'] != self.site.camera.frame_id:
            return (
                f"彩色图 frame_id={image_info['frame_id']!r}，"
                f"期望 {self.site.camera.frame_id!r}"
            )
        info = self._latest_camera_info
        if info is None:
            return '尚未收到 CameraInfo'
        info_age = time.monotonic() - float(info['received_monotonic'])
        if info_age > MAX_SENSOR_AGE_SEC:
            return f'CameraInfo 已过期 {info_age:.2f}s'
        if info['frame_id'] != self.site.camera.frame_id:
            return (
                f"CameraInfo frame_id={info['frame_id']!r}，"
                f"期望 {self.site.camera.frame_id!r}"
            )
        image_shape = image_info['image'].shape
        if (
            int(info['width']) != int(image_shape[1])
            or int(info['height']) != int(image_shape[0])
        ):
            return 'CameraInfo 分辨率与彩色图像不一致'
        return ''

    def _detect_latest(self) -> BoardPoseResult | None:
        """对最新图像执行一次 Charuco 检测."""
        reason = self._camera_status()
        if reason:
            self.get_logger().warning(reason)
            return None
        image_info = self._latest_image
        info = self._latest_camera_info
        assert image_info is not None
        assert info is not None
        return detect_board_pose(
            image_info['image'],
            info['camera_matrix'],
            info['distortion_coefficients'],
            self.site.board,
        )

    def preview_once(self) -> None:
        """不连接机械臂，只显示当前标定板识别结果."""
        result = self._detect_latest()
        if result is None:
            return
        if result.success:
            assert result.rotation_matrix is not None
            assert result.translation_m is not None
            tilt_deg = board_tilt_deg(result.rotation_matrix)
            distance_mm = (
                float(np.linalg.norm(result.translation_m)) * 1000.0
            )
            print(
                '[预览] 检测成功: '
                f'markers={result.marker_count}, '
                f'corners={result.charuco_corner_count}, '
                f'reprojection={result.reprojection_error_px:.3f}px, '
                f'tilt={tilt_deg:.1f}deg, '
                f'distance={distance_mm:.0f}mm'
            )
        else:
            print(f'[预览] 未通过: {result.reason}')

    def _resolve_session_dir(self) -> Path:
        """创建本次采集唯一的 session 目录."""
        if self.session_root:
            root = Path(self.session_root).expanduser().resolve()
        else:
            root = self.site_path.parent / 'eye_in_hand_sessions'
        root.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        candidate = root / timestamp
        suffix = 1
        while candidate.exists():
            candidate = root / f'{timestamp}_{suffix}'
            suffix += 1
        candidate.mkdir(parents=True)
        return candidate

    def prepare_session(self) -> None:
        """初始化 eye-in-hand session.json，不连接任何设备."""
        self._session_dir = self._resolve_session_dir()
        self._session_data = {
            'schema_version': EYE_IN_HAND_SCHEMA_VERSION,
            'calibration_type': EYE_IN_HAND_CALIBRATION_TYPE,
            'created_at': utc_now_iso(),
            'parent_frame': FLANGE_FRAME,
            'child_frame': self.site.camera.frame_id,
            'board': self.site.board.to_dict(),
            'camera': {
                'image_topic': self.site.camera.image_topic,
                'camera_info_topic': self.site.camera.camera_info_topic,
                'frame_id': self.site.camera.frame_id,
                'encoding': self.site.camera.encoding,
                'width': None,
                'height': None,
                'camera_matrix': None,
                'distortion_coefficients': None,
            },
            'samples': [],
            'rejected': [],
        }
        self._save_session()
        self.get_logger().info(f'标定 session 目录: {self._session_dir}')

    def _save_session(self) -> None:
        """原子保存当前 session.json."""
        if self._session_dir is None or self._session_data is None:
            return
        save_json_atomic(
            self._session_dir / 'session.json',
            self._session_data,
        )

    def connect_robot(self) -> None:
        """在已经确认安全后启动 arm_control 常驻连接."""
        validate_robot_connection_fields(self.site)
        client = RobotPoseClient(
            command=self.site.robot.arm_control_command,
            brand=self.site.robot.arm_brand,
            ip_address=self.site.robot.arm_ip,
            use_drag_teach=self.site.robot.use_drag_teach,
            startup_timeout_sec=self.site.robot.startup_timeout_sec,
            pose_timeout_sec=self.site.robot.pose_timeout_sec,
        )
        client.start()
        self._robot_client = client
        self.get_logger().warning(
            'arm_control 已连接；请保持急停可触及'
        )

    def _wait_spin(self, duration_sec: float) -> None:
        """等待期间持续处理 ROS 回调，保持图像最新."""
        deadline = time.monotonic() + max(0.0, duration_sec)
        while rclpy.ok() and time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            rclpy.spin_once(
                self,
                timeout_sec=min(0.02, max(0.0, remaining)),
            )

    def _append_rejection(
        self,
        reason: str,
        result: BoardPoseResult | None = None,
    ) -> None:
        """记录一次未接受的原因，便于现场排查."""
        if self._session_data is None:
            return
        record: dict[str, Any] = {
            'at': utc_now_iso(),
            'reason': reason,
        }
        if result is not None:
            record.update(
                {
                    'marker_count': result.marker_count,
                    'charuco_corner_count': (
                        result.charuco_corner_count
                    ),
                    'reprojection_error_px': (
                        result.reprojection_error_px
                    ),
                }
            )
        self._session_data['rejected'].append(record)
        self._save_session()

    def _robot_static_pose(self) -> RobotPose | None:
        """读取并确认机械臂在等待窗口内保持静止."""
        client = self._robot_client
        if client is None or not client.is_running:
            self._append_rejection('机械臂未连接，无法读取法兰位姿')
            return None
        try:
            before = client.read_pose()
            self._wait_spin(self.site.robot.stationary_wait_sec)
            after = client.read_pose()
        except RobotClientError as exc:
            self._append_rejection(f'读取法兰位姿失败: {exc}')
            return None
        position_delta, rotation_delta = pose_difference(before, after)
        if (
            position_delta > self.site.robot.max_position_delta_m
            or rotation_delta
            > self.site.robot.max_rotation_delta_deg
        ):
            reason = (
                f'机械臂未停稳: 位置差 {position_delta * 1000:.2f}mm，'
                f'姿态差 {rotation_delta:.3f}°'
            )
            self._append_rejection(reason)
            print(f'[跳过] {reason}')
            return None
        return after

    def _is_duplicate_pose(self, robot_pose: RobotPose) -> bool:
        """拒绝与已有样本几乎完全相同的机器人位姿."""
        if self._session_data is None:
            return False
        candidate = robot_pose.as_transform()
        for sample in self._session_data['samples']:
            existing = np.asarray(
                sample['T_base_flange'],
                dtype=float,
            )
            translation_delta, rotation_delta = transform_difference(
                existing,
                candidate,
            )
            if (
                translation_delta < DUPLICATE_TRANSLATION_M
                and rotation_delta < DUPLICATE_ROTATION_DEG
            ):
                return True
        return False

    def _save_overlay(
        self,
        image: np.ndarray,
        result: BoardPoseResult,
        path: Path,
    ) -> None:
        """保存带标定板坐标轴的调试图，失败不影响样本."""
        if (
            result.rvec is None
            or result.tvec is None
            or self._latest_camera_info is None
        ):
            return
        debug_image = image.copy()
        info = self._latest_camera_info
        try:
            cv2.drawFrameAxes(
                debug_image,
                info['camera_matrix'],
                info['distortion_coefficients'].reshape(-1, 1),
                result.rvec,
                result.tvec,
                max(0.03, self.site.board.square_length_m * 3.0),
            )
            cv2.putText(
                debug_image,
                f'corners={result.charuco_corner_count} '
                f'err={result.reprojection_error_px:.2f}px',
                (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2,
            )
            cv2.imwrite(str(path), debug_image)
        except cv2.error as exc:
            self.get_logger().warning(f'调试图保存失败: {exc}')

    def capture_sample(self) -> bool:
        """完成静止检查、PnP、原始图落盘并追加一个样本."""
        if self._session_dir is None or self._session_data is None:
            raise RuntimeError('采集前必须先调用 prepare_session')
        camera_reason = self._camera_status()
        if camera_reason:
            self._append_rejection(camera_reason)
            print(f'[跳过] {camera_reason}')
            return False
        robot_pose = self._robot_static_pose()
        if robot_pose is None:
            return False
        camera_reason = self._camera_status()
        if camera_reason:
            self._append_rejection(camera_reason)
            print(f'[跳过] {camera_reason}')
            return False
        if self._is_duplicate_pose(robot_pose):
            reason = (
                '该机器人位姿与已有样本几乎相同，请改变位置或姿态'
            )
            self._append_rejection(reason)
            print(f'[跳过] {reason}')
            return False

        result = self._detect_latest()
        if result is None:
            return False
        if not result.success:
            self._append_rejection(result.reason, result)
            print(f'[跳过] {result.reason}')
            return False

        assert result.rotation_matrix is not None
        assert result.translation_m is not None
        tilt_deg = board_tilt_deg(result.rotation_matrix)
        distance_m = float(np.linalg.norm(result.translation_m))
        if (
            self.min_board_tilt_deg > 0.0
            and tilt_deg < self.min_board_tilt_deg
        ):
            reason = (
                f'标定板倾角 {tilt_deg:.1f}° 小于要求 '
                f'{self.min_board_tilt_deg:.1f}°；请改变相机姿态，'
                '让板面更倾斜地对向相机'
            )
            self._append_rejection(reason, result)
            print(f'[跳过] {reason}')
            return False

        client = self._robot_client
        if client is None:
            self._append_rejection('机械臂连接已丢失')
            return False
        try:
            final_pose = client.read_pose()
        except RobotClientError as exc:
            reason = f'PnP 后读取位姿失败: {exc}'
            self._append_rejection(reason)
            print(f'[跳过] {reason}')
            return False
        position_delta, rotation_delta = pose_difference(
            robot_pose,
            final_pose,
        )
        if (
            position_delta > self.site.robot.max_position_delta_m
            or rotation_delta
            > self.site.robot.max_rotation_delta_deg
        ):
            reason = (
                'PnP 处理期间机械臂发生移动: '
                f'{position_delta * 1000:.2f}mm / '
                f'{rotation_delta:.3f}°'
            )
            self._append_rejection(reason)
            print(f'[跳过] {reason}')
            return False

        image_info = self._latest_image
        info = self._latest_camera_info
        assert image_info is not None
        assert info is not None
        assert result.rotation_matrix is not None
        assert result.translation_m is not None
        assert result.reprojection_error_px is not None

        sample_number = self._sample_counter
        image_name = f'sample_{sample_number:04d}.png'
        image_path = self._session_dir / image_name
        if not cv2.imwrite(str(image_path), image_info['image']):
            reason = f'保存原始图像失败: {image_path}'
            self._append_rejection(reason)
            print(f'[跳过] {reason}')
            return False
        self._save_overlay(
            image_info['image'],
            result,
            self._session_dir
            / f'sample_{sample_number:04d}_overlay.jpg',
        )

        T_cam_board = make_transform(
            result.rotation_matrix,
            result.translation_m,
        )
        self._session_data['camera'].update(
            {
                'width': int(info['width']),
                'height': int(info['height']),
                'camera_matrix': [
                    [float(value) for value in row]
                    for row in info['camera_matrix']
                ],
                'distortion_coefficients': [
                    float(value)
                    for value in info[
                        'distortion_coefficients'
                    ].reshape(-1)
                ],
            }
        )
        self._session_data['samples'].append(
            {
                'sample_id': f'sample_{sample_number:04d}',
                'image_file': image_name,
                'captured_at': utc_now_iso(),
                'image_stamp': {
                    'sec': int(image_info['stamp_sec']),
                    'nanosec': int(image_info['stamp_nanosec']),
                },
                'T_base_flange': [
                    [float(value) for value in row]
                    for row in robot_pose.as_transform()
                ],
                'T_cam_board': [
                    [float(value) for value in row]
                    for row in T_cam_board
                ],
                'robot_pose_xyz_mm_rpy_deg': [
                    float(value)
                    for value in robot_pose.raw_xyz_mm_rpy_deg
                ],
                'pnp_reprojection_error_px': float(
                    result.reprojection_error_px
                ),
                'charuco_corner_count': int(
                    result.charuco_corner_count
                ),
                'marker_count': int(result.marker_count),
                'board_tilt_deg': float(tilt_deg),
                'board_distance_m': float(distance_m),
            }
        )
        self._sample_counter += 1
        self._save_session()
        print(
            f'[已采集 {self._sample_counter}/{self.target_samples}] '
            f'corners={result.charuco_corner_count} '
            f'markers={result.marker_count} '
            f'reproj={result.reprojection_error_px:.3f}px '
            f'tilt={tilt_deg:.1f}deg '
            f'distance={distance_m * 1000.0:.0f}mm'
        )
        if self._sample_counter == self.target_samples:
            print('已达到目标样本数；可继续补充或按 q 结束。')
        return True

    def _poll_stdin(self, timeout_sec: float) -> str | None:
        """用 select 轮询终端输入，None 表示暂无输入."""
        if sys.stdin is None:
            return '__EOF__'
        ready, _, _ = select.select(
            [sys.stdin],
            [],
            [],
            timeout_sec,
        )
        if not ready:
            return None
        line = sys.stdin.readline()
        if line == '':
            return '__EOF__'
        return line.strip()

    def run_interactive(self) -> None:
        """运行交互循环：Enter 采集/预览，s 状态，q 退出."""
        print(
            '操作: Enter=采集/预览，s=查看状态，q=退出。'
            ' 采集期间请缓慢人工拖动机械臂并等待停稳。'
        )
        while rclpy.ok() and not self._stop_requested:
            rclpy.spin_once(self, timeout_sec=0.05)
            command = self._poll_stdin(0.0)
            if command is None:
                continue
            if command == '__EOF__' or command.lower() in ('q', 'quit'):
                break
            if command == '':
                if self.allow_robot_connection:
                    self.capture_sample()
                else:
                    self.preview_once()
            elif command.lower() == 's':
                status = self._camera_status()
                print(
                    f'样本 {self._sample_counter}/'
                    f'{self.target_samples}；'
                    f'相机: {status or "就绪"}；'
                    f'机械臂: '
                    f'{"已连接" if self._robot_client is not None else "未连接"}'
                )
            else:
                print('未知命令，只支持 Enter、s、q。')

    def shutdown(self) -> None:
        """关闭 arm_control 并提示人工确认拖动示教已退出."""
        if self._robot_client is None:
            return
        used_drag_teach = self.site.robot.use_drag_teach
        self._robot_client.close()
        self._robot_client = None
        if used_drag_teach:
            print(
                '注意: 程序断开不会关闭控制器的拖动示教开关。'
                '请立即通过示教器/Web 面板退出拖动示教并确认机械臂安全。'
            )


def _confirm_robot_connection(
    site: CalibrationSiteConfig,
) -> bool:
    """连接前显示风险并要求交互输入 YES."""
    print('即将启动外部 arm_control 连接机械臂：')
    print(
        f'  {site.robot.arm_control_command} '
        f'{site.robot.arm_brand} {site.robot.arm_ip} '
        '--server '
        + ('--dragteach' if site.robot.use_drag_teach else '')
    )
    print(
        'arm_control 连接时会短暂执行 Mode(0) 和 RobotEnable(1)，'
        '随后按配置进入手动/拖动示教。'
    )
    print(
        '本程序不发送机械臂运动命令，但会改变模式和使能状态。'
        '请确认已清场、急停可触及且项目负责人在场。'
    )
    if not sys.stdin.isatty():
        print('标准输入不是交互终端，拒绝连接机械臂。')
        return False
    try:
        answer = input('确认安全后输入 YES 继续，其他输入取消: ')
    except EOFError:
        return False
    return answer.strip() == 'YES'


def main(args: list[str] | None = None) -> int:
    """启动采集节点；未开启连接参数时只做相机预览."""
    rclpy.init(args=args)
    node: EyeInHandCollector | None = None
    exit_code = 0
    try:
        node = EyeInHandCollector()
        if node.allow_robot_connection:
            if not _confirm_robot_connection(node.site):
                node.get_logger().warning(
                    '未获得交互确认，取消连接机械臂'
                )
                node._stop_requested = True
            else:
                node.prepare_session()
                node.connect_robot()
        else:
            node.get_logger().info(
                'allow_robot_connection=false：只预览标定板，'
                '不连接机械臂，不保存样本'
            )
        if not node._stop_requested:
            node.run_interactive()
    except (
        CalibrationConfigError,
        RobotClientError,
    ) as exc:
        print(f'[ERROR] {exc}', file=sys.stderr)
        exit_code = 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
