"""按现场配置加载 FR5 ros2_control，默认保持真实硬件未配置。"""

from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _nodes(context):
    urdf = Path(LaunchConfiguration('control_urdf').perform(context)).read_text(encoding='utf-8')
    controllers = LaunchConfiguration('controller_config').perform(context)
    enabled = LaunchConfiguration('activate').perform(context) == 'true'
    plugins = [item.text for item in ET.fromstring(urdf).findall('ros2_control/hardware/plugin')]
    if plugins != ['fairino_hardware/FairinoHardwareInterface']:
        raise ValueError('请使用 render_fairino_control_035.py 生成真实控制 URDF')
    manager_params = {'robot_description': ParameterValue(urdf, value_type=str)}
    if not enabled:
        manager_params['hardware_components_initial_state'] = {'unconfigured': ['FR5Fairino']}
    nodes = [Node(
        package='controller_manager', executable='ros2_control_node', output='screen',
        parameters=[controllers, manager_params],
    )]
    if enabled:
        nodes.extend(Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=[name, '-c', '/controller_manager', '-p', controllers,
                       '--controller-manager-timeout', '45'],
        ) for name in ('joint_state_broadcaster', 'fairino5_controller'))
    return nodes


def generate_launch_description():
    """现场确认后才激活 Fairino 真实硬件。"""
    return LaunchDescription([
        DeclareLaunchArgument('control_urdf'),
        DeclareLaunchArgument('controller_config'),
        DeclareLaunchArgument('activate', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=_nodes),
    ])
