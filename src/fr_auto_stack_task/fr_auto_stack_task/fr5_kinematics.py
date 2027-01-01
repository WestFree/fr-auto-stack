"""从 FR5 URDF 读取仿真关节链，计算笛卡尔路径的关节采样。"""

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .single_carton_demo import Position, TaskStep


JOINT_NAMES = tuple(f'j{index}' for index in range(1, 7))
TOP_DOWN = Rotation.from_euler('x', np.pi)


def coordinates(position: Position) -> np.ndarray:
    """将任务坐标转换为求解器输入。"""
    return np.array([position.x, position.y, position.z])


@dataclass(frozen=True)
class Joint:
    """URDF 中一段关节的坐标和角度约束。"""

    name: str
    translation: np.ndarray
    rotation: Rotation
    axis: np.ndarray | None
    limits: tuple[float, float] | None

    @classmethod
    def from_xml(cls, element: ET.Element) -> 'Joint':
        """提取固定关节或旋转关节。"""
        origin = element.find('origin')
        xyz = np.fromstring(origin.attrib['xyz'], sep=' ')
        rpy_values = np.fromstring(origin.attrib['rpy'], sep=' ')
        rpy = Rotation.from_euler('xyz', rpy_values)
        axis = None
        limits = None
        if element.attrib['type'] == 'revolute':
            axis = np.fromstring(element.find('axis').attrib['xyz'], sep=' ')
            axis = axis / np.linalg.norm(axis)
            limit = element.find('limit').attrib
            limits = (float(limit['lower']), float(limit['upper']))
        elif element.attrib['type'] != 'fixed':
            raise ValueError(f"不支持的关节类型：{element.attrib['type']}")
        return cls(element.attrib['name'], xyz, rpy, axis, limits)


class FR5Model:
    """固定 base_link 的 FR5 链及可配置的末端工具点。"""

    def __init__(
        self,
        path: Path,
        terminal_link: str = 'suction_cup',
        tip_offset: np.ndarray | None = None,
    ) -> None:
        """读取纯模型描述并解析从基座到末端工具链。"""
        self.robot = ET.parse(path).getroot()
        robot_name = self.robot.attrib.get('name')
        if self.robot.tag != 'robot' or robot_name != 'fairino5_v6_robot':
            raise ValueError('需要 FR5 v6 URDF')
        hardware_tags = ('ros2_control', 'plugin', 'transmission')
        if any(
            next(self.robot.iter(tag), None) is not None
            for tag in hardware_tags
        ):
            raise ValueError('只接受无硬件配置的 FR5 模型')

        joints = {
            item.find('child').attrib['link']: item
            for item in self.robot.findall('joint')
        }
        chain = []
        link = terminal_link
        while link != 'base_link':
            if len(chain) >= len(joints) or link not in joints:
                raise ValueError(f'无法建立 base_link 到 {terminal_link} 的关节链')
            element = joints[link]
            chain.append(Joint.from_xml(element))
            link = element.find('parent').attrib['link']
        self.chain = tuple(reversed(chain))
        actuated = [joint for joint in self.chain if joint.limits is not None]
        if tuple(joint.name for joint in actuated) != JOINT_NAMES:
            raise ValueError('模型的可动关节与 FR5 j1–j6 不一致')
        self.lower, self.upper = np.array(
            [joint.limits for joint in actuated],
        ).T
        if tip_offset is None:
            if terminal_link != 'suction_cup':
                raise ValueError(
                    '非吸盘模型必须显式提供 tip_offset',
                )
            cup_collision = self.robot.find(
                "link[@name='suction_cup']/collision",
            )
            if cup_collision is None:
                raise ValueError('吸盘模型缺少 collision 定义')
            cup_center_z = float(
                cup_collision.find('origin').attrib['xyz'].split()[2],
            )
            cup_length = float(
                cup_collision.find('geometry/cylinder').attrib['length'],
            )
            self.tip_offset = np.array(
                [0.0, 0.0, cup_center_z + cup_length / 2],
            )
        else:
            offset = np.asarray(tip_offset, dtype=float)
            if offset.shape != (3,) or not np.all(np.isfinite(offset)):
                raise ValueError('tip_offset 必须是 3 个有限数值')
            self.tip_offset = offset.copy()

    def _forward_to_terminal(
        self,
        angles: np.ndarray,
    ) -> tuple[np.ndarray, Rotation]:
        """返回基座到末端的各关节原点和末端姿态。"""
        points = [np.zeros(3)]
        rotation = Rotation.identity()
        values = iter(angles)
        for joint in self.chain:
            points.append(points[-1] + rotation.apply(joint.translation))
            rotation = rotation * joint.rotation
            if joint.axis is not None:
                angle = next(values)
                rotation = rotation * Rotation.from_rotvec(
                    joint.axis * angle,
                )
        return np.array(points), rotation

    def forward_terminal(
        self,
        angles: np.ndarray,
    ) -> tuple[np.ndarray, Rotation]:
        """返回末端链终点的原点和姿态，不叠加 tip_offset。"""
        points, orientation = self._forward_to_terminal(angles)
        return points[-1].copy(), orientation

    def forward(self, angles: np.ndarray) -> tuple[np.ndarray, Rotation]:
        """返回各关节原点、叠加 tip_offset 后的末端位置和末端姿态。"""
        points, orientation = self._forward_to_terminal(angles)
        tip_position = points[-1] + orientation.apply(self.tip_offset)
        return np.vstack((points, tip_position)), orientation

    def solve(
        self,
        target: np.ndarray,
        seed: np.ndarray,
        target_orientation: Rotation | None = None,
    ) -> np.ndarray:
        """在关节限位内求末端位置和姿态的逆运动学。"""
        orientation_target = (
            TOP_DOWN if target_orientation is None else target_orientation
        )
        if not isinstance(orientation_target, Rotation):
            raise ValueError('target_orientation 必须是 scipy Rotation')
        target = np.asarray(target, dtype=float)
        seed = np.asarray(seed, dtype=float)

        def residual(angles: np.ndarray) -> np.ndarray:
            points, orientation = self.forward(angles)
            angular_error = (
                orientation_target.inv() * orientation
            ).as_rotvec()
            return np.concatenate((points[-1] - target, 0.2 * angular_error))

        def attempt(start: np.ndarray) -> np.ndarray | None:
            solution = least_squares(
                residual, start, bounds=(self.lower, self.upper),
                ftol=1e-9, xtol=1e-9, gtol=1e-9, max_nfev=120,
            )
            if (
                not solution.success
                or np.linalg.norm(residual(solution.x)) > 1e-5
            ):
                return None
            return solution.x

        primary = attempt(seed)
        if primary is not None:
            return primary
        best = None
        best_distance = math.inf
        for candidate in self._fallback_seeds(target):
            solved = attempt(candidate)
            if solved is None:
                continue
            distance = float(np.linalg.norm(solved - seed))
            if distance < best_distance:
                best = solved
                best_distance = distance
        if best is None:
            raise ValueError(f'无法求解仿真目标 {target.tolist()}')
        return best

    def _fallback_seeds(self, target: np.ndarray) -> list[np.ndarray]:
        """生成确定性的多起点 IK 种子，覆盖正/反向基座与常见下探姿态。"""
        epsilon = 1e-6
        lower = self.lower + epsilon
        upper = self.upper - epsilon
        seeds: list[np.ndarray] = []
        horizontal = math.hypot(float(target[0]), float(target[1]))
        azimuth = (
            math.atan2(float(target[1]), float(target[0]))
            if horizontal > 1e-6 else 0.0
        )
        j1_values: list[float] = []
        for raw in (azimuth + math.pi, azimuth):
            wrapped = math.atan2(math.sin(raw), math.cos(raw))
            if lower[0] < wrapped < upper[0]:
                j1_values.append(wrapped)
        postures_deg = (
            (-45, 50, -90, -90, 130),
            (-45, 50, -90, -90, 0),
            (-45, 50, -90, -90, -50),
            (-60, 80, -120, -90, 0),
            (-30, 90, -90, -90, 0),
            (-70, 100, -100, -90, 0),
            (-90, 120, -60, -90, 0),
        )
        for j1 in j1_values:
            for posture in postures_deg:
                seeds.append(np.clip(
                    np.radians([math.degrees(j1), *posture]),
                    lower, upper,
                ))
        for j1_deg in (0, 120, -120):
            seeds.append(np.clip(
                np.radians([j1_deg, -45, 50, -90, -90, 0]),
                lower, upper,
            ))
        return seeds

    def sample_path(
        self, steps: tuple[TaskStep, ...],
    ) -> tuple[np.ndarray, list[tuple[TaskStep, list[np.ndarray]]]]:
        """按直线分段采样，并沿用上一个关节解。"""
        current = coordinates(steps[0].position) + np.array(
            [0.0, 0.0, 0.05],
        )
        initial = self.solve(
            current,
            np.array([0.0, -1.8, 1.8, -1.8, -1.5, 0.0]),
        )
        angles = initial
        path = []
        for step in steps:
            target = coordinates(step.position)
            count = int(np.ceil(np.linalg.norm(target - current) / 0.015))
            samples = []
            for fraction in np.linspace(0, 1, count + 1)[1:]:
                previous = angles
                sample_target = current + fraction * (target - current)
                angles = self.solve(sample_target, previous)
                if np.max(np.abs(angles - previous)) > 0.20:
                    raise ValueError(f'阶段 {step.phase} 的相邻关节解发生跳变')
                samples.append(angles)
            path.append((step, samples))
            current = target
        return initial, path


def plan_cartesian_joint_path(
    model: FR5Model,
    start_position: np.ndarray,
    start_orientation: Rotation,
    target_position: np.ndarray,
    target_orientation: Rotation,
    seed_angles: np.ndarray,
    max_step_m: float = 0.015,
    max_joint_step_rad: float = 0.20,
) -> list[np.ndarray]:
    """沿直线和姿态插值生成连续关节采样，返回不含起点的目标序列。"""
    start = np.asarray(start_position, dtype=float)
    target = np.asarray(target_position, dtype=float)
    seed = np.asarray(seed_angles, dtype=float)
    if start.shape != (3,) or not np.all(np.isfinite(start)):
        raise ValueError('start_position 必须是 3 个有限数值')
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise ValueError('target_position 必须是 3 个有限数值')
    if seed.shape != (6,) or not np.all(np.isfinite(seed)):
        raise ValueError('seed_angles 必须是 6 个有限数值')
    if not isinstance(start_orientation, Rotation):
        raise ValueError('start_orientation 必须是 scipy Rotation')
    if not isinstance(target_orientation, Rotation):
        raise ValueError('target_orientation 必须是 scipy Rotation')
    if not np.isfinite(max_step_m) or max_step_m <= 0.0:
        raise ValueError('max_step_m 必须是大于零的有限数值')
    if not np.isfinite(max_joint_step_rad) or max_joint_step_rad <= 0.0:
        raise ValueError('max_joint_step_rad 必须是大于零的有限数值')

    distance = float(np.linalg.norm(target - start))
    rotation_vector = (
        start_orientation.inv() * target_orientation
    ).as_rotvec()
    count = max(1, int(np.ceil(distance / max_step_m)),
                int(np.ceil(np.linalg.norm(rotation_vector) / np.deg2rad(5.0))))
    samples: list[np.ndarray] = []
    previous = seed.copy()
    for fraction in np.linspace(0.0, 1.0, count + 1)[1:]:
        position = start + fraction * (target - start)
        orientation = start_orientation * Rotation.from_rotvec(
            fraction * rotation_vector,
        )
        angles = model.solve(
            position,
            previous,
            target_orientation=orientation,
        )
        if np.max(np.abs(angles - previous)) > max_joint_step_rad:
            raise ValueError('相邻关节解发生跳变')
        samples.append(angles)
        previous = angles
    return samples
