"""一键启动单瓶视觉抓放：RealSense、站点栈、关节源与任务 Action。

示例：
  ros2 launch fr_auto_stack_task bottle2_pick_place.launch.py \
    mode:=dry-run place:=place_2 speed:=10 joint_speed:=0.04
"""

import math
import os
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _find_project_root() -> Path:
    """从 launch 文件向上定位包含 config/site 的项目根目录。"""
    for parent in Path(__file__).resolve().parents:
        if (parent / 'config/site/single_bottle_task.yaml').is_file():
            return parent
    raise RuntimeError('找不到项目根目录（config/site/single_bottle_task.yaml）')


ROOT = _find_project_root()
SITE = ROOT / 'config/site'
TASK_CONFIG = SITE / 'single_bottle_task.yaml'
PLACE_POINTS = SITE / 'place_points.yaml'
SCENE_CONFIG = SITE / 'single_bottle_scene.yaml'
VISION_CONFIG = SITE / 'single_bottle_vision.yaml'
EYE_IN_HAND_CONFIG = SITE / 'eye_in_hand.yaml'
KINEMATICS_URDF = SITE / 'fairino5_v6_gripper_calibrated.urdf'
CONTROL_URDF = SITE / 'fairino5_v6_gripper_control.urdf'
CONTROLLER_CONFIG = SITE / 'single_bottle_controllers.yaml'
JOINT_READER = ROOT / 'tools/fr5_joint_stream/fr5-joint-stream'
DEFAULT_WEIGHTS = ROOT / 'models/bottle2_yolo26/best.pt'
DEFAULT_VISION_PYTHON = Path.home() / 'yolo_venv/bin/python'


def _positive(value: str, name: str) -> float:
    try:
        number = float(value)
    except ValueError as exc:
        raise ValueError(f'{name} 必须是正数') from exc
    if not math.isfinite(number) or number <= 0.0:
        raise ValueError(f'{name} 必须是有限正数')
    return number


def _launch_setup(context):
    mode = LaunchConfiguration('mode').perform(context).strip()
    if mode not in ('preview', 'dry-run', 'execute'):
        raise ValueError('mode 必须是 preview、dry-run 或 execute')
    place = LaunchConfiguration('place').perform(context).strip()
    confirm = LaunchConfiguration('confirm_execute').perform(context).strip()
    if mode == 'execute' and confirm != 'true':
        raise ValueError(
            '真机执行需显式追加 confirm_execute:=true（确认工作区内无人、急停可达）',
        )
    speed_mm_s = _positive(LaunchConfiguration('speed').perform(context), 'speed')
    joint_speed = _positive(
        LaunchConfiguration('joint_speed').perform(context), 'joint_speed',
    )
    weights = Path(LaunchConfiguration('weights').perform(context))
    vision_python = Path(
        LaunchConfiguration('vision_python').perform(context),
    )
    robot_ip = LaunchConfiguration('robot_ip').perform(context).strip()
    startup_timeout = _positive(
        LaunchConfiguration('startup_timeout').perform(context),
        'startup_timeout',
    )
    target_timeout = _positive(
        LaunchConfiguration('timeout').perform(context), 'timeout',
    )
    action_timeout_raw = LaunchConfiguration('action_timeout').perform(context).strip()
    if action_timeout_raw:
        action_timeout = _positive(action_timeout_raw, 'action_timeout')
    else:
        action_timeout = 1200.0 if mode == 'execute' else 180.0
    if not weights.is_file():
        raise ValueError(f'找不到视觉权重：{weights}')
    if not vision_python.is_file():
        raise ValueError(f'找不到视觉解释器：{vision_python}')
    if not JOINT_READER.is_file():
        raise ValueError(f'找不到只读关节流工具：{JOINT_READER}')
    task = yaml.safe_load(TASK_CONFIG.read_text(encoding='utf-8'))
    values = task['fr_auto_stack_task_node']['ros__parameters']
    log_dir = ROOT / 'log' / 'bottle2_pick_place' / (
        f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_{mode}_launch"
    )
    log_dir.mkdir(parents=True, exist_ok=True)
    view = LaunchConfiguration('view').perform(context).strip() == 'true'

    actions = []
    camera_share = Path(get_package_share_directory('realsense2_camera'))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(camera_share / 'launch' / 'rs_launch.py'),
        ),
        launch_arguments={
            'enable_color': 'true',
            'enable_depth': 'true',
            'align_depth.enable': 'true',
            'rgb_camera.color_profile': '640x480x15',
            'depth_module.depth_profile': '640x480x15',
            'publish_tf': 'false',
        }.items(),
    ))
    site_args = {
        'kinematics_urdf': str(KINEMATICS_URDF),
        'eye_in_hand_config': str(EYE_IN_HAND_CONFIG),
        'task_params': str(TASK_CONFIG),
        'scene_yaml': str(SCENE_CONFIG),
        'vision_params': str(VISION_CONFIG),
        'vision_python': str(vision_python),
        'bottle_weights': str(weights),
        'max_tcp_speed_m_s': repr(speed_mm_s / 1000.0),
        'max_joint_speed_rad_s': repr(joint_speed),
        'place': place,
        'place_points': str(PLACE_POINTS),
        'site_motion_enabled': 'true' if mode == 'execute' else 'false',
        'site_setup_verified': 'true' if mode == 'execute' else 'false',
    }
    if mode == 'execute':
        site_args.update({
            'control_urdf': str(CONTROL_URDF),
            'controller_config': str(CONTROLLER_CONFIG),
            'activate': 'true',
        })
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(__file__).with_name('single_bottle_site.launch.py')),
        ),
        launch_arguments=site_args.items(),
    ))
    if mode != 'execute':
        actions.append(Node(
            package='fr_auto_stack_task',
            executable='live_joint_bridge',
            output='screen',
            parameters=[{
                'reader_command': str(JOINT_READER),
                'robot_ip': robot_ip,
                'reader_rate_hz': 10.0,
            }],
        ))
    if view:
        if os.environ.get('DISPLAY'):
            actions.append(Node(
                package='rqt_image_view',
                executable='rqt_image_view',
                arguments=['/fr_auto_stack_vision/debug_image'],
                output='log',
            ))
        else:
            actions.append(LogInfo(
                msg='未检测到 DISPLAY，跳过实时检测窗口（可用 view:=false 关闭本提示）',
            ))
    runner = Node(
        package='fr_auto_stack_task',
        executable='bottle2_runner',
        output='both',
        parameters=[{
            'mode': mode,
            'detections_topic': str(
                values.get('detections_topic', '/vision/bottle_axis'),
            ),
            'target_class': str(values.get('target_class', 'bottle')),
            'min_confidence': float(values.get('min_confidence', 0.70)),
            'max_detection_age_s': float(
                values.get('max_detection_age_s', 1.0),
            ),
            'startup_timeout_s': startup_timeout,
            'target_timeout_s': target_timeout,
            'action_timeout_s': action_timeout,
            'require_scene': mode != 'preview',
            'expected_scene_objects': [
                str(item) for item in values.get('required_scene_objects', [])
            ],
            'need_tool_do': mode == 'execute',
            'place_name': place,
            'log_path': str(log_dir / 'runner.log'),
        }],
    )
    actions.append(runner)
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=runner,
        on_exit=[Shutdown(reason='单瓶任务进程结束')],
    )))
    if mode == 'execute':
        actions.append(LogInfo(
            msg='真机模式：将激活 Fairino 驱动、使能机械臂并发送夹爪 Tool DO 指令。',
        ))
    actions.append(LogInfo(
        msg=(
            f'单瓶抓放：mode={mode} place={place} '
            f'TCP速度={speed_mm_s:g} mm/s 关节速度={joint_speed:g} rad/s '
            f'日志={log_dir}'
        ),
    ))
    return actions


def generate_launch_description():
    """声明参数并搭建完整单瓶任务。"""
    return LaunchDescription([
        SetEnvironmentVariable(
            'ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '137'),
        ),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        DeclareLaunchArgument(
            'mode', default_value='dry-run',
            description='preview / dry-run / execute',
        ),
        DeclareLaunchArgument(
            'place', default_value='place_1',
            description='place_1 / place_2 / place_3',
        ),
        DeclareLaunchArgument(
            'speed', default_value='10',
            description='TCP 线速度上限（mm/s）',
        ),
        DeclareLaunchArgument(
            'joint_speed', default_value='0.04',
            description='关节角速度上限（rad/s）',
        ),
        DeclareLaunchArgument(
            'confirm_execute', default_value='false',
            description='真机 execute 必须显式设为 true',
        ),
        DeclareLaunchArgument(
            'weights', default_value=str(DEFAULT_WEIGHTS),
            description='YOLO 模型权重路径',
        ),
        DeclareLaunchArgument(
            'vision_python', default_value=str(DEFAULT_VISION_PYTHON),
            description='运行视觉节点的 Python 解释器',
        ),
        DeclareLaunchArgument(
            'robot_ip', default_value='127.0.0.1',
            description='只读关节流使用的控制器地址',
        ),
        DeclareLaunchArgument('startup_timeout', default_value='60'),
        DeclareLaunchArgument('timeout', default_value='40'),
        DeclareLaunchArgument(
            'view', default_value='true',
            description='打开 rqt_image_view 显示实时检测画面（需要图形界面）',
        ),
        DeclareLaunchArgument(
            'action_timeout', default_value='',
            description='Action 终态超时（秒）；留空时 dry-run=180、execute=1200',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
