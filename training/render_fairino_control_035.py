"""离线给现场的纯模型 URDF 附加 Fairino ros2_control 位置接口。"""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from fr_auto_stack_task.fr5_kinematics import FR5Model, JOINT_NAMES
from fr_auto_stack_task.trajectory_backend import flange_tcp_from_urdf


def main():
    """生成独立的控制描述文件，与规划所用纯模型保留相同的 TCP。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kinematics_urdf', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--tcp-z-m', type=float)
    parser.add_argument('--kinematics-output', type=Path)
    args = parser.parse_args()
    model = FR5Model(args.kinematics_urdf, terminal_link='flange', tip_offset=np.zeros(3))
    if (args.tcp_z_m is None) != (args.kinematics_output is None):
        parser.error('--tcp-z-m 和 --kinematics-output 必须同时提供')
    if args.output.exists() or (args.kinematics_output is not None
                                and args.kinematics_output.exists()):
        parser.error('输出文件已存在，保留现有文件')
    if model.robot.find('ros2_control') is not None:
        parser.error('输入须为纯模型 URDF')
    if args.tcp_z_m is not None:
        if not np.isfinite(args.tcp_z_m) or not 0.0 < args.tcp_z_m < 0.5:
            parser.error('--tcp-z-m 必须是小于 0.5 m 的正值')
        origin = model.robot.find("joint[@name='gripper_tcp_fixed']/origin")
        origin.set('xyz', f'0 0 {args.tcp_z_m:.9g}')
    flange_tcp_from_urdf(model)
    if args.kinematics_output is not None:
        args.kinematics_output.parent.mkdir(parents=True, exist_ok=True)
        with args.kinematics_output.open('xb') as output:
            ET.ElementTree(model.robot).write(output, encoding='utf-8', xml_declaration=True)
    control = ET.SubElement(model.robot, 'ros2_control', name='FR5Fairino', type='system')
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'fairino_hardware/FairinoHardwareInterface'
    ET.SubElement(hardware, 'param', name='bottle_tool_do_service').text = (
        '/fairino_remote_command_service'
    )
    for joint_name in JOINT_NAMES:
        joint = ET.SubElement(control, 'joint', name=joint_name)
        ET.SubElement(joint, 'command_interface', name='position')
        ET.SubElement(joint, 'state_interface', name='position')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('xb') as output:
        ET.ElementTree(model.robot).write(output, encoding='utf-8', xml_declaration=True)
    print(args.output)


if __name__ == '__main__':
    main()
