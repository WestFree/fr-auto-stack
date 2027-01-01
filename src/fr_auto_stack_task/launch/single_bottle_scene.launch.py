"""为单瓶任务启动 MoveIt 场景检查，轨迹执行关闭。"""

from itertools import combinations
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _allowed_collision_pairs(scene_yaml):
    if not scene_yaml:
        return []
    raw = yaml.safe_load(Path(scene_yaml).read_text(encoding='utf-8')) or {}
    pairs = raw.get('allowed_collision_pairs', [])
    if not isinstance(pairs, list):
        raise ValueError('allowed_collision_pairs 必须是 [名称, 名称] 数组')
    encoded = []
    for pair in pairs:
        if (
            not isinstance(pair, list)
            or len(pair) != 2
            or not all(isinstance(name, str) and name.strip() for name in pair)
        ):
            raise ValueError('allowed_collision_pairs 每项必须是两个非空名称')
        encoded.append(f'{pair[0].strip()}:{pair[1].strip()}')
    return encoded


def _semantic_model(urdf, arm_srdf):
    robot = ET.fromstring(urdf)
    name = robot.attrib['name']
    semantic = ET.parse(arm_srdf).getroot() if arm_srdf else ET.Element('robot', name=name)
    if semantic.attrib['name'] != name:
        raise ValueError('SRDF 机器人名称与 URDF 不一致')
    if semantic.find("group[@name='fairino5_v6_group']") is None:
        group = ET.SubElement(semantic, 'group', name='fairino5_v6_group')
        ET.SubElement(group, 'chain', base_link='base_link', tip_link='flange')

    fixed_parents = {}
    pairs = {frozenset((item.attrib['link1'], item.attrib['link2']))
             for item in semantic.findall('disable_collisions')}

    def exclude(link_a, link_b, reason):
        pair = frozenset((link_a, link_b))
        if pair not in pairs:
            ET.SubElement(
                semantic, 'disable_collisions', link1=link_a, link2=link_b, reason=reason,
            )
            pairs.add(pair)

    for joint in robot.findall('joint'):
        parent = joint.find('parent').attrib['link']
        child = joint.find('child').attrib['link']
        exclude(parent, child, 'Adjacent')
        if joint.attrib['type'] == 'fixed':
            fixed_parents[child] = parent
    rigid_groups = {}
    for link in robot.findall('link'):
        member = root = link.attrib['name']
        while root in fixed_parents:
            root = fixed_parents[root]
        rigid_groups.setdefault(root, []).append(member)
    for members in rigid_groups.values():
        for first, second in combinations(members, 2):
            exclude(first, second, 'RigidAssembly')
    return ET.tostring(semantic, encoding='unicode')


def _launch(context):
    urdf_file = LaunchConfiguration('kinematics_urdf').perform(context)
    arm_srdf = LaunchConfiguration('arm_srdf').perform(context)
    scene_yaml = LaunchConfiguration('scene_yaml').perform(context)
    urdf = Path(urdf_file).read_text(encoding='utf-8')
    for mesh in ET.fromstring(urdf).findall('.//collision/geometry/mesh'):
        filename = mesh.attrib['filename']
        if filename.startswith('package://'):
            package, _, relative = filename.removeprefix('package://').partition('/')
            path = Path(get_package_share_directory(package)) / relative
        else:
            path = Path(urdf_file).parent / filename.removeprefix('file://')
        if not path.is_file():
            raise FileNotFoundError(f'无法校验碰撞几何，缺少网格：{path}')
    semantic = _semantic_model(urdf, arm_srdf)
    parameters = {
        'robot_description': ParameterValue(urdf, value_type=str),
        'robot_description_semantic': ParameterValue(semantic, value_type=str),
    }
    allowed_pairs = _allowed_collision_pairs(scene_yaml)
    if allowed_pairs:
        parameters['allowed_collision_pairs'] = allowed_pairs
    return [Node(
        package='fr_auto_stack_scene', executable='bottle_scene', output='both',
        parameters=[parameters],
        remappings=[('joint_states', LaunchConfiguration('joint_states_topic'))],
    )]


def generate_launch_description():
    """保留关节订阅作为现场或假硬件对工位场景的唯一输入。"""
    return LaunchDescription([
        DeclareLaunchArgument('kinematics_urdf', description='纯模型夹爪 URDF'),
        DeclareLaunchArgument('arm_srdf', default_value='', description='可选已验证的 FR5 本体 SRDF'),
        DeclareLaunchArgument('joint_states_topic', default_value='/joint_states'),
        DeclareLaunchArgument('scene_yaml', default_value='', description='可选站点场景 YAML'),
        OpaqueFunction(function=_launch),
    ])
