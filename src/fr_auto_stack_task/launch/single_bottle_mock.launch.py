"""启动只使用 GenericSystem 的单瓶任务与 TF，域内无相机或真机驱动。"""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import numpy as np
from scipy.spatial.transform import Rotation

from fr_auto_stack_task.fr5_kinematics import FR5Model
from fr_auto_stack_task.gripper_pick_place_sim import INITIAL_JOINT_SEED
from fr_auto_stack_task.gripper_task import RigidTransform, top_down_rotation
from fr_auto_stack_task.single_carton_sim import CONTROLLER, fake_parameters
from fr_auto_stack_task.trajectory_backend import flange_tcp_from_urdf


NAMESPACE = '/bottle_mock'
JOINT_STATES = f'{NAMESPACE}/joint_state_broadcaster/joint_states'


def _nodes(context):
    """用同一份夹爪 URDF、模型和已知仿真起点组装整条链路。"""
    share = Path(get_package_share_directory('fr_auto_stack_task'))
    urdf = share / 'urdf' / 'fairino5_v6_gripper.urdf'
    controller_params = share / 'config' / 'bottle_mock_controllers.yaml'
    model = FR5Model(urdf, terminal_link='flange', tip_offset=np.zeros(3))
    use_scene = LaunchConfiguration('check_scene').perform(context) == 'true'
    start_tcp = RigidTransform.from_position_rotation(
        [0.40, -0.20, 0.40], top_down_rotation(),
    )
    start_flange = start_tcp.compose(flange_tcp_from_urdf(model).inverse())
    # 对带桌面的场景从肘部在桌面上方的 IK 分支起步。
    seed = np.array([0.4, -2.4, -1.9, -0.8, -1.6, -0.3]) if use_scene else INITIAL_JOINT_SEED
    start_joints = model.solve(
        start_flange.translation, seed,
        target_orientation=Rotation.from_matrix(start_flange.rotation),
    )
    parameters = fake_parameters(model, start_joints, NAMESPACE)
    manager = parameters[f'{NAMESPACE}/controller_manager']['ros__parameters']
    config_path = Path(LaunchConfiguration('eye_in_hand_config').perform(context))
    if not config_path.is_file():
        raise RuntimeError('eye_in_hand_config 必须指向一个可读的标定 YAML')
    spawn_controllers = [Node(
        package='controller_manager', executable='spawner', namespace=NAMESPACE,
        arguments=[
            name, '-c', f'{NAMESPACE}/controller_manager', '-p', str(controller_params),
            '--controller-manager-timeout', '12',
        ],
        output='screen',
    ) for name in ('joint_state_broadcaster', CONTROLLER)]
    scene = []
    if use_scene:
        scene.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'single_bottle_scene.launch.py')),
            launch_arguments={
                'kinematics_urdf': str(urdf), 'joint_states_topic': JOINT_STATES,
                'arm_srdf': LaunchConfiguration('arm_srdf').perform(context),
            }.items(),
        ))
    return [
        Node(
            package='controller_manager', executable='ros2_control_node', namespace=NAMESPACE,
            parameters=[manager], output='screen',
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=NAMESPACE,
            parameters=[{'robot_description': ET.tostring(model.robot, encoding='unicode')}],
            remappings=[('joint_states', JOINT_STATES)], output='screen',
        ),
        Node(
            package='fr_auto_stack_bringup', executable='eye_in_hand_tf_publisher',
            namespace=NAMESPACE, parameters=[{'site_config': str(config_path)}], output='screen',
        ),
        *spawn_controllers,
        *scene,
        Node(
            package='fr_auto_stack_task', executable='task_node', namespace=NAMESPACE,
            parameters=[{
                'execution_backend': 'trajectory_mock',
                'kinematics_urdf': str(urdf),
                'joint_states_topic': JOINT_STATES,
                'trajectory_action': f'{NAMESPACE}/{CONTROLLER}/follow_joint_trajectory',
                'max_joint_speed_rad_s': 1.0,
                'state_validity_service': '/check_state_validity' if use_scene else '',
                'planning_service': '/plan_kinematic_path' if use_scene else '',
            }],
            output='screen',
        ),
    ]


def generate_launch_description():
    """限制在本机隔离域并启动假硬件。"""
    return LaunchDescription([
        DeclareLaunchArgument('eye_in_hand_config', description='仿真或现场 eye-in-hand YAML'),
        DeclareLaunchArgument('ros_domain_id', default_value='104'),
        DeclareLaunchArgument('check_scene', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('arm_srdf', default_value=''),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('ros_domain_id')),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        OpaqueFunction(function=_nodes),
    ])
