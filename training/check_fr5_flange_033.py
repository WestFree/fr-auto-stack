"""用现场抄录的关节度数和法兰位姿核对 FR5 URDF 正运动学。"""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from fr_auto_stack_calibration.robot_pose import parse_pose_line
from fr_auto_stack_task.fr5_kinematics import FR5Model


def compare(urdf, joints_deg, flange_mm_deg):
    """采用步骤 033 的位置和姿态门槛，返回测量与预测的差值。"""
    feedback = parse_pose_line('POSE ' + ' '.join(str(value) for value in flange_mm_deg))
    model = FR5Model(urdf, terminal_link='flange', tip_offset=np.zeros(3))
    angles = np.deg2rad(joints_deg)
    out_of_range = np.any(angles < model.lower) or np.any(angles > model.upper)
    if not np.all(np.isfinite(angles)) or out_of_range:
        raise ValueError('关节度数不合法或越出当前 URDF 限位')
    predicted_m, orientation = model.forward_terminal(angles)
    delta_mm = (predicted_m - feedback.position_m) * 1000.0
    position_error_mm = float(np.linalg.norm(delta_mm))
    flip = Rotation.from_matrix(feedback.rotation_matrix).inv() * orientation
    angle_error_deg = float(np.rad2deg(flip.magnitude()))
    return {
        'joint_angles_deg': list(joints_deg),
        'measured_flange_mm_deg': list(flange_mm_deg),
        'predicted_flange_m': predicted_m.tolist(),
        'predicted_flange_quaternion_xyzw': orientation.as_quat().tolist(),
        'position_difference_mm': delta_mm.tolist(),
        'position_error_mm': position_error_mm,
        'orientation_error_deg': angle_error_deg,
        'passed': position_error_mm <= 5.0 and angle_error_deg <= 1.0,
    }


def main():
    """从命令行读取一组先前记录的现场数据。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--joints-deg', type=float, nargs=6, required=True)
    parser.add_argument('--flange-mm-deg', type=float, nargs=6, required=True)
    args = parser.parse_args()
    report = compare(args.urdf, args.joints_deg, args.flange_mm_deg)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
