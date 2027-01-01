"""启动站点 TF、MoveIt 和任务节点，由外部控制器提供关节状态和运动接口。"""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

from fr_auto_stack_task.site_scene import box_objects


def _nodes(context):
    urdf_path = LaunchConfiguration('kinematics_urdf').perform(context)
    config = LaunchConfiguration('eye_in_hand_config').perform(context)
    task = LaunchConfiguration('task_params').perform(context)
    joint_states = LaunchConfiguration('joint_states_topic').perform(context)
    robot = Path(urdf_path).read_text(encoding='utf-8')
    control = LaunchConfiguration('control_urdf').perform(context)
    controllers = LaunchConfiguration('controller_config').perform(context)
    activate = LaunchConfiguration('activate').perform(context) == 'true'
    scene = LaunchConfiguration('scene_yaml').perform(context)
    if bool(control) != bool(controllers) or (activate and not control):
        raise ValueError('真实控制启动须同时提供控制 URDF 与控制器 YAML')
    if control:
        described = ET.parse(control).getroot()
        plugin = described.find('ros2_control')
        if plugin is None:
            raise ValueError('控制 URDF 缺少 ros2_control 描述')
        described.remove(plugin)
        if ET.canonicalize(ET.tostring(described), strip_text=True) != ET.canonicalize(
            robot, strip_text=True,
        ):
            raise ValueError('控制 URDF 和纯模型不一致，请重新生成')
    scene_ids = {item.id for item in box_objects(scene)} if scene else set()
    site_motion = LaunchConfiguration('site_motion_enabled').perform(context).strip()
    site_verified = LaunchConfiguration('site_setup_verified').perform(context).strip()
    if activate:
        params = yaml.safe_load(Path(task).read_text(encoding='utf-8'))
        values = params['fr_auto_stack_task_node']['ros__parameters']
        verified = (
            site_verified == 'true' if site_verified
            else values.get('site_setup_verified') is True
        )
        if not verified:
            raise ValueError('需先核对工位、夹爪与停机验收记录')
        if not set(values.get('required_scene_objects', [])) <= scene_ids or not scene_ids:
            raise ValueError('需要包含全部必需障碍物的站点场景文件')
    vision_params = LaunchConfiguration('vision_params').perform(context)
    vision_python = LaunchConfiguration('vision_python').perform(context)
    weights = LaunchConfiguration('bottle_weights').perform(context)
    vision = (vision_params, vision_python, weights)
    if any(vision) and not all(vision):
        raise ValueError('视觉启动须同时提供 vision_params、vision_python 与 bottle_weights')
    task_overrides = {
        'kinematics_urdf': urdf_path,
        'joint_states_topic': joint_states,
    }
    if site_motion:
        task_overrides['site_motion_enabled'] = site_motion == 'true'
    if site_verified:
        task_overrides['site_setup_verified'] = site_verified == 'true'
    place = LaunchConfiguration('place').perform(context).strip()
    place_points = LaunchConfiguration('place_points').perform(context).strip()
    if place:
        if not place_points:
            raise ValueError('指定 place 时必须同时提供 place_points YAML')
        points = yaml.safe_load(Path(place_points).read_text(encoding='utf-8')) or {}
        entry = (points.get('points') or {}).get(place)
        if not isinstance(entry, dict) or not isinstance(entry.get('tcp'), dict):
            raise ValueError(f'放置点 {place} 不存在于 {place_points}')
        tcp = entry['tcp']
        position = [float(value) for value in tcp['position_m']]
        try:
            clearance = float(entry.get('release_clearance_m', 0.0))
        except (TypeError, ValueError) as exc:
            raise ValueError(
                f'放置点 {place} 的 release_clearance_m 必须是数值',
            ) from exc
        if not math.isfinite(clearance) or clearance < 0.0:
            raise ValueError(
                f'放置点 {place} 的 release_clearance_m 必须是非负有限数值',
            )
        position[2] += clearance
        task_overrides['place_position_m'] = position
        task_overrides['place_orientation_rpy_deg'] = [
            float(value) for value in tcp['orientation_rpy_deg']
        ]
    for name in ('max_joint_speed_rad_s', 'max_tcp_speed_m_s'):
        raw = LaunchConfiguration(name).perform(context).strip()
        if not raw:
            continue
        try:
            value = float(raw)
        except ValueError as exc:
            raise ValueError(f'{name} 必须是正数') from exc
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} 必须是有限正数')
        task_overrides[name] = value
    scene_launch = Path(__file__).with_name('single_bottle_scene.launch.py')
    nodes = [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher', output='screen',
            parameters=[{'robot_description': ParameterValue(robot, value_type=str)}],
            remappings=[('joint_states', joint_states)],
        ),
        Node(
            package='fr_auto_stack_bringup', executable='eye_in_hand_tf_publisher',
            output='screen',
            parameters=[{'site_config': config}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(scene_launch)),
            launch_arguments={
                'kinematics_urdf': urdf_path, 'joint_states_topic': joint_states,
                'arm_srdf': LaunchConfiguration('arm_srdf').perform(context),
                'scene_yaml': scene,
            }.items(),
        ),
        Node(
            package='fr_auto_stack_task', executable='task_node', output='both',
            parameters=[task, task_overrides],
        ),
    ]
    if scene:
        nodes.append(Node(package='fr_auto_stack_task', executable='configure_bottle_scene',
                          arguments=[scene], output='screen'))
    if control:
        control_launch = scene_launch.with_name('single_bottle_fairino_control.launch.py')
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(control_launch)),
            launch_arguments={'control_urdf': control, 'controller_config': controllers,
                              'activate': str(activate).lower()}.items(),
        ))
    if vision_params:
        if not all(Path(path).is_file() for path in (vision_params, vision_python, weights)):
            raise ValueError('视觉配置、解释器与模型权重必须为可读本地文件')
        nodes.append(ExecuteProcess(cmd=[
            vision_python, '-m', 'fr_auto_stack_vision.vision_node', '--ros-args',
            '--params-file', vision_params, '-p', f'model_path:={weights}',
        ], output='both'))
    return nodes


def generate_launch_description():
    """由现场选择纯模型、标定结果和任务配置。"""
    return LaunchDescription([
        DeclareLaunchArgument('kinematics_urdf', description='校准后的纯模型夹爪 URDF'),
        DeclareLaunchArgument('eye_in_hand_config'),
        DeclareLaunchArgument('task_params', description='现场任务 YAML，默认关闭运动'),
        DeclareLaunchArgument('arm_srdf', default_value=''),
        DeclareLaunchArgument('joint_states_topic', default_value='/joint_states'),
        DeclareLaunchArgument(
            'max_joint_speed_rad_s', default_value='',
            description='可选：覆盖任务 YAML 的关节速度上限（rad/s）',
        ),
        DeclareLaunchArgument(
            'max_tcp_speed_m_s', default_value='',
            description='可选：覆盖任务 YAML 的 TCP 线速度上限（m/s）',
        ),
        DeclareLaunchArgument('scene_yaml', default_value=''),
        DeclareLaunchArgument('control_urdf', default_value=''),
        DeclareLaunchArgument('controller_config', default_value=''),
        DeclareLaunchArgument('activate', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'site_motion_enabled', default_value='',
            description='可选：覆盖任务 YAML 的真实运动开关（true/false）',
        ),
        DeclareLaunchArgument(
            'site_setup_verified', default_value='',
            description='可选：覆盖任务 YAML 的现场验收开关（true/false）',
        ),
        DeclareLaunchArgument(
            'place', default_value='',
            description='可选：place_1 / place_2 / place_3，覆盖任务 YAML 放置点',
        ),
        DeclareLaunchArgument(
            'place_points', default_value='',
            description='与 place 配套的 place_points.yaml 路径',
        ),
        DeclareLaunchArgument('vision_params', default_value=''),
        DeclareLaunchArgument('vision_python', default_value=''),
        DeclareLaunchArgument('bottle_weights', default_value=''),
        OpaqueFunction(function=_nodes),
    ])
