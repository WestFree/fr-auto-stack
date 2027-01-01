"""把已测量的工位几何装入 MoveIt 场景，不调用运动接口。"""

import argparse
from pathlib import Path

from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
import numpy as np
import rclpy
from rclpy.utilities import remove_ros_args
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
import yaml


def _vector3(value, label):
    """校验并转换三维向量。"""
    array = np.asarray(value, dtype=float)
    if array.shape != (3,) or not np.all(np.isfinite(array)):
        raise ValueError(f'{label} 必须是三个有限数值')
    return array


def _positive(value, label):
    """校验并转换正数标量。"""
    if isinstance(value, bool):
        raise ValueError(f'{label} 不能是布尔值')
    result = float(value)
    if not np.isfinite(result) or result <= 0.0:
        raise ValueError(f'{label} 必须是大于零的有限数值')
    return result


def scene_object_specs(path, *, allow_incomplete=False):
    """读取工位 YAML 中的盒子或圆柱参数，可跳过未测条目。"""
    config = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    boxes = config.get('boxes') if isinstance(config, dict) else None
    if not isinstance(boxes, list) or not boxes:
        raise ValueError('工位配置必须包含至少一个已测量的场景物体')
    specs = []
    incomplete = []
    names = set()
    for box in boxes:
        if not isinstance(box, dict):
            raise ValueError('工位物体必须是配置映射')
        name = box.get('id')
        if not isinstance(name, str) or not name.strip() or name in names:
            raise ValueError(f'工位物体名称无效或重复：{name!r}')
        shape = str(box.get('shape', 'box')).strip().lower()
        if shape not in ('box', 'cylinder'):
            raise ValueError(f'工位物体 {name} 的 shape 只支持 box 或 cylinder')
        shape_fields = ('size_m',) if shape == 'box' else (
            'radius_m', 'height_m',
        )
        required = ('center_m', 'rpy_rad', *shape_fields)
        if any(box.get(field) is None for field in required):
            if allow_incomplete:
                incomplete.append(name)
                continue
            raise ValueError(f'工位物体 {name} 缺少实测形状参数')
        position = _vector3(box['center_m'], f'{name}.center_m')
        angles = _vector3(box['rpy_rad'], f'{name}.rpy_rad')
        spec = {
            'id': name,
            'shape': shape,
            'center_m': position,
            'rpy_rad': angles,
            'size_m': None,
            'radius_m': None,
            'height_m': None,
        }
        if shape == 'box':
            size = _vector3(box['size_m'], f'{name}.size_m')
            if np.any(size <= 0.0):
                raise ValueError(f'工位物体 {name} 尺寸必须大于零')
            spec['size_m'] = size
        else:
            spec['radius_m'] = _positive(
                box['radius_m'], f'{name}.radius_m',
            )
            spec['height_m'] = _positive(
                box['height_m'], f'{name}.height_m',
            )
        specs.append(spec)
        names.add(name)
    if not allow_incomplete and not specs:
        raise ValueError('工位配置没有完整的实测场景物体')
    return specs, incomplete


def scene_objects(path):
    """将工位 YAML 中的盒子或圆柱转换成基座系 MoveIt 几何体。"""
    specs, _ = scene_object_specs(path)
    objects = []
    for spec in specs:
        name = spec['id']
        position = spec['center_m']
        angles = spec['rpy_rad']
        x, y, z, w = Rotation.from_euler('xyz', angles).as_quat().tolist()
        pose = Pose(
            position=Point(
                x=float(position[0]),
                y=float(position[1]),
                z=float(position[2]),
            ),
            orientation=Quaternion(x=x, y=y, z=z, w=w),
        )
        if spec['shape'] == 'box':
            primitive = SolidPrimitive(
                type=SolidPrimitive.BOX,
                dimensions=spec['size_m'].tolist(),
            )
        else:
            primitive = SolidPrimitive(
                type=SolidPrimitive.CYLINDER,
                dimensions=[spec['height_m'], spec['radius_m']],
            )
        item = CollisionObject(
            id=name, operation=CollisionObject.ADD, primitive_poses=[pose],
            primitives=[primitive],
        )
        item.header.frame_id = 'base_link'
        objects.append(item)
    return objects


box_objects = scene_objects


def _call(node, client, request):
    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError(f'MoveIt 服务未就绪：{client.srv_name}')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    if not future.done():
        raise TimeoutError(f'MoveIt 服务超时：{client.srv_name}')
    return future.result()


def apply_boxes(path):
    """应用工位几何，并通过场景读取回验写入的对象名称。"""
    scene_objects_to_apply = scene_objects(path)
    node = rclpy.create_node('configure_bottle_scene')
    try:
        apply = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        get = node.create_client(GetPlanningScene, '/get_planning_scene')
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = scene_objects_to_apply
        if not _call(node, apply, request).success:
            raise RuntimeError('MoveIt 未接受工位几何')
        query = GetPlanningScene.Request()
        query.components.components = query.components.WORLD_OBJECT_GEOMETRY
        accepted = _call(node, get, query).scene.world.collision_objects
        actual = {item.id for item in accepted}
        expected = {item.id for item in scene_objects_to_apply}
        if not expected <= actual:
            raise RuntimeError(f'MoveIt 场景缺少物体 {expected - actual}')
        return sorted(actual)
    finally:
        node.destroy_node()


def main():
    """从 YAML 装入场景并列出服务确认的物体。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene_yaml', type=Path)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init(args=[])
    try:
        print('场景物体 ' + ', '.join(apply_boxes(args.scene_yaml)))
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
