"""从站点场景 YAML 发布 RViz 可视化标记，不连接真实机械臂。"""

from __future__ import annotations

from pathlib import Path
import sys

from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .site_scene import scene_object_specs


BOX_COLORS = {
    'base_pedestal': (0.48, 0.58, 0.72, 0.68),
    'workbench': (0.20, 0.55, 0.88, 0.32),
    'obstacle_5': (0.94, 0.42, 0.12, 0.38),
    'pallet': (0.93, 0.67, 0.18, 0.42),
}
EDGE_COLORS = {
    'base_pedestal': (0.90, 0.93, 0.98, 1.0),
    'workbench': (0.46, 0.75, 1.00, 1.0),
    'obstacle_5': (1.00, 0.65, 0.28, 1.0),
    'pallet': (1.00, 0.80, 0.30, 1.0),
}
DEFAULT_COLOR = (0.20, 0.78, 0.55, 0.32)
DEFAULT_EDGE_COLOR = (0.42, 0.95, 0.70, 1.0)


def _color(values: tuple[float, float, float, float]) -> ColorRGBA:
    """把 RGBA 元组转换为 ROS 颜色消息。"""
    return ColorRGBA(r=float(values[0]), g=float(values[1]),
                     b=float(values[2]), a=float(values[3]))


def _box_corners(
    center: np.ndarray,
    size: np.ndarray,
    rpy: np.ndarray,
) -> np.ndarray:
    """返回旋转后长方体在 base_link 下的八个角点。"""
    hx, hy, hz = size / 2.0
    local = np.array([
        [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
        [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz],
    ])
    rotation = Rotation.from_euler('xyz', rpy).as_matrix()
    return local @ rotation.T + center


def _base_marker(namespace: str, marker_id: int, marker_type: int) -> Marker:
    """创建绑定到 base_link 的标记骨架。"""
    marker = Marker()
    marker.header.frame_id = 'base_link'
    marker.ns = namespace
    marker.id = int(marker_id)
    marker.type = int(marker_type)
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    return marker


def _box_markers(
    index: int,
    object_id: str,
    center: np.ndarray,
    size: np.ndarray,
    rpy: np.ndarray,
    corners: np.ndarray,
) -> list[Marker]:
    """为一个实测盒子生成实体、线框和标签标记。"""
    fill = _base_marker('site_boxes', index, Marker.CUBE)
    x, y, z, w = Rotation.from_euler('xyz', rpy).as_quat().tolist()
    fill.pose = Pose(
        position=Point(
            x=float(center[0]), y=float(center[1]), z=float(center[2]),
        ),
        orientation=Quaternion(x=float(x), y=float(y), z=float(z), w=float(w)),
    )
    fill.scale = Vector3(x=float(size[0]), y=float(size[1]), z=float(size[2]))
    fill.color = _color(BOX_COLORS.get(object_id, DEFAULT_COLOR))

    outline = _base_marker('site_box_outlines', index, Marker.LINE_LIST)
    edge_color = _color(EDGE_COLORS.get(object_id, DEFAULT_EDGE_COLOR))
    outline.points = [Point(x=float(corners[i][0]), y=float(corners[i][1]),
                            z=float(corners[i][2])) for i in (
                                0, 1, 1, 2, 2, 3, 3, 0,
                                4, 5, 5, 6, 6, 7, 7, 4,
                                0, 4, 1, 5, 2, 6, 3, 7,
                            )]
    outline.colors = [edge_color for _ in outline.points]
    outline.scale.x = 0.006

    label = _base_marker('site_labels', index, Marker.TEXT_VIEW_FACING)
    label.pose.position = Point(
        x=float(center[0]), y=float(center[1]),
        z=float(np.max(corners[:, 2]) + 0.045),
    )
    label.scale.z = 0.025
    label.color = _color((0.94, 0.96, 1.0, 1.0))
    label.text = object_id
    return [fill, outline, label]


def _cylinder_rings(
    center: np.ndarray,
    radius: float,
    height: float,
    rpy: np.ndarray,
    segments: int = 32,
) -> tuple[np.ndarray, np.ndarray]:
    """返回旋转后圆柱上下底面在 base_link 下的环形采样点。"""
    angles = np.linspace(0.0, 2.0 * np.pi, segments, endpoint=False)
    ring = np.column_stack((
        radius * np.cos(angles),
        radius * np.sin(angles),
        np.zeros_like(angles),
    ))
    rotation = Rotation.from_euler('xyz', rpy).as_matrix()
    bottom = ring.copy()
    bottom[:, 2] = -height / 2.0
    top = ring.copy()
    top[:, 2] = height / 2.0
    return (
        bottom @ rotation.T + center,
        top @ rotation.T + center,
    )


def _cylinder_markers(
    index: int,
    object_id: str,
    center: np.ndarray,
    radius: float,
    height: float,
    rpy: np.ndarray,
    bottom: np.ndarray,
    top: np.ndarray,
) -> list[Marker]:
    """为一个实测圆柱生成实体、线框和标签标记。"""
    fill = _base_marker('site_boxes', index, Marker.CYLINDER)
    x, y, z, w = Rotation.from_euler('xyz', rpy).as_quat().tolist()
    fill.pose = Pose(
        position=Point(
            x=float(center[0]), y=float(center[1]), z=float(center[2]),
        ),
        orientation=Quaternion(x=float(x), y=float(y), z=float(z), w=float(w)),
    )
    fill.scale = Vector3(
        x=float(2.0 * radius),
        y=float(2.0 * radius),
        z=float(height),
    )
    fill.color = _color(BOX_COLORS.get(object_id, DEFAULT_COLOR))

    outline = _base_marker('site_box_outlines', index, Marker.LINE_LIST)
    edge_color = _color(EDGE_COLORS.get(object_id, DEFAULT_EDGE_COLOR))
    segment_count = len(bottom)
    for index_point in range(segment_count):
        next_point = (index_point + 1) % segment_count
        for ring in (bottom, top):
            for endpoint in (ring[index_point], ring[next_point]):
                outline.points.append(Point(
                    x=float(endpoint[0]),
                    y=float(endpoint[1]),
                    z=float(endpoint[2]),
                ))
    for index_point in range(0, segment_count, max(1, segment_count // 4)):
        for ring_point in (bottom[index_point], top[index_point]):
            outline.points.append(Point(
                x=float(ring_point[0]),
                y=float(ring_point[1]),
                z=float(ring_point[2]),
            ))
    outline.colors = [edge_color for _ in outline.points]
    outline.scale.x = 0.006

    all_points = np.vstack((bottom, top))
    label = _base_marker('site_labels', index, Marker.TEXT_VIEW_FACING)
    label_x = center[0]
    label_z = center[2]
    if object_id != 'base_pedestal':
        label_z = np.max(all_points[:, 2]) + 0.045
    label.pose.position = Point(
        x=float(label_x), y=float(center[1]), z=float(label_z),
    )
    label.scale.z = 0.025
    label.color = _color((0.94, 0.96, 1.0, 1.0))
    label.text = object_id
    return [fill, outline, label]


def _floor_markers(floor_z: float) -> list[Marker]:
    """生成地面板和地面网格。"""
    plane = _base_marker('floor_plane', 0, Marker.CUBE)
    plane.pose.position = Point(x=-0.20, y=0.0, z=float(floor_z - 0.002))
    plane.scale = Vector3(x=2.0, y=1.6, z=0.004)
    plane.color = _color((0.16, 0.18, 0.22, 0.55))

    grid = _base_marker('floor_grid', 0, Marker.LINE_LIST)
    grid.scale.x = 0.004
    grid.color = _color((0.45, 0.48, 0.53, 0.55))
    for x_value in np.arange(-1.2, 0.801, 0.2):
        grid.points.extend([
            Point(x=float(x_value), y=-0.8, z=float(floor_z)),
            Point(x=float(x_value), y=0.8, z=float(floor_z)),
        ])
    for y_value in np.arange(-0.8, 0.801, 0.2):
        grid.points.extend([
            Point(x=-1.2, y=float(y_value), z=float(floor_z)),
            Point(x=0.8, y=float(y_value), z=float(floor_z)),
        ])

    return [plane, grid]


def _base_axes_markers() -> list[Marker]:
    """生成 base_link 坐标轴标记。"""
    axes = _base_marker('base_axes', 0, Marker.LINE_LIST)
    axes.points = [
        Point(x=0.0, y=0.0, z=0.0), Point(x=0.25, y=0.0, z=0.0),
        Point(x=0.0, y=0.0, z=0.0), Point(x=0.0, y=0.25, z=0.0),
        Point(x=0.0, y=0.0, z=0.0), Point(x=0.0, y=0.0, z=0.25),
    ]
    red = _color((1.0, 0.20, 0.20, 1.0))
    green = _color((0.20, 0.95, 0.30, 1.0))
    blue = _color((0.25, 0.45, 1.0, 1.0))
    axes.colors = [red, red, green, green, blue, blue]
    axes.scale.x = 0.008
    markers = [axes]
    for index, (text, point, color) in enumerate((
        ('+X', (0.28, 0.0, 0.0), red),
        ('+Y', (0.0, 0.28, 0.0), green),
        ('+Z', (0.0, 0.0, 0.28), blue),
    )):
        label = _base_marker(
            'base_axis_labels', index, Marker.TEXT_VIEW_FACING,
        )
        label.pose.position = Point(x=point[0], y=point[1], z=point[2])
        label.scale.z = 0.03
        label.color = color
        label.text = text
        markers.append(label)
    return markers


def build_scene_markers(scene_path: Path, fallback_floor_z_m: float = -0.67):
    """从场景文件构建 RViz 标记，返回标记、缺失项和推导地面高度。"""
    specs, incomplete = scene_object_specs(scene_path, allow_incomplete=True)
    markers = []
    pedestal_bottoms = []
    for index, spec in enumerate(specs):
        if spec['shape'] == 'box':
            corners = _box_corners(
                spec['center_m'], spec['size_m'], spec['rpy_rad'],
            )
            bottom_z = float(np.min(corners[:, 2]))
            markers.extend(_box_markers(
                index, spec['id'], spec['center_m'], spec['size_m'],
                spec['rpy_rad'], corners,
            ))
        else:
            bottom, top = _cylinder_rings(
                spec['center_m'], spec['radius_m'], spec['height_m'],
                spec['rpy_rad'],
            )
            bottom_z = float(np.min(np.vstack((bottom, top))[:, 2]))
            markers.extend(_cylinder_markers(
                index, spec['id'], spec['center_m'], spec['radius_m'],
                spec['height_m'], spec['rpy_rad'], bottom, top,
            ))
        if spec['id'] == 'base_pedestal':
            pedestal_bottoms.append(bottom_z)
    floor_z = (
        pedestal_bottoms[0] if pedestal_bottoms else float(fallback_floor_z_m)
    )
    markers.extend(_floor_markers(floor_z))
    markers.extend(_base_axes_markers())
    return MarkerArray(markers=markers), incomplete, floor_z


class SitePreviewNode(Node):
    """周期性发布站点几何的 RViz MarkerArray."""

    def __init__(self) -> None:
        """加载场景文件并创建预览标记发布器。"""
        super().__init__('fr_auto_stack_site_preview')
        scene_yaml = str(
            self.declare_parameter('scene_yaml', '').value,
        ).strip()
        if not scene_yaml:
            raise ValueError('必须提供 scene_yaml 参数')
        scene_path = Path(scene_yaml).expanduser().resolve()
        if not scene_path.is_file():
            raise FileNotFoundError(f'场景文件不存在：{scene_path}')
        fallback_floor = float(
            self.declare_parameter('floor_z_m', -0.67).value,
        )
        period_s = float(self.declare_parameter('publish_period_s', 0.5).value)
        if period_s <= 0.0:
            raise ValueError('publish_period_s 必须大于 0')
        self._markers, incomplete, self._floor_z = build_scene_markers(
            scene_path, fallback_floor,
        )
        self._publisher = self.create_publisher(
            MarkerArray, 'site_preview/markers', 1,
        )
        self._timer = self.create_timer(period_s, self._publish)
        self._publish()
        self.get_logger().info(
            f'已加载场景：{scene_path}；地面 z={self._floor_z:.3f} m；'
            f'已绘制 {len(self._markers.markers)} 个标记',
        )
        if incomplete:
            self.get_logger().warning(
                '以下场景物体尚未测量，暂不显示：' + ', '.join(incomplete),
            )

    def _publish(self) -> None:
        """用当前时间戳发布全部场景标记。"""
        stamp = self.get_clock().now().to_msg()
        for marker in self._markers.markers:
            marker.header.stamp = stamp
        self._publisher.publish(self._markers)


def main(argv=None) -> int:
    """启动站点场景预览节点。"""
    rclpy.init(args=argv)
    node = None
    try:
        node = SitePreviewNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f'站点预览启动失败：{exc}', file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
