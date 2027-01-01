# 步骤 019：最小闭环——给定坐标定位到其上方

> 2026-12-21 方案变更（步骤 020）：本项目已放弃纸箱/吸盘，改为 eye-in-hand + 夹爪抓小物体。本步骤的 `0.188 m` 吸盘偏置、吸盘朝下姿态和“吸盘尖端到目标上方”的语义只保留为历史原型；`goto_above` 代码暂不删除，但不得用于当前夹爪真机运动，后续需替换为夹爪工具链。

> 所属阶段：阶段 4（任务）  
> 状态：已替换/暂停（历史原型保留；不再作为当前夹爪项目的真机运动入口）
> 前置状态：步骤 016 视觉 `base_link` 输出可用（按 D-037 临时接受手眼标定）；步骤 018 排样核心已完成  
> 变更原因：先跑通“给定 `base_link` 坐标 → 机械臂法兰定位到目标上方”的最小闭环，暂不引入 MoveIt、完整任务状态机和复杂边界  
> 安全级别：代码实现与离线验证不连接机械臂；真实运动必须由项目负责人执行并确认现场安全

## 本步目标

新增一个最小命令行入口 `goto_above`，输入目标点在 `base_link` 下的坐标 `(x, y, z)`，计算吸盘尖端位于目标上方一个安全高度时的法兰目标位姿，并通过现有 `arm_control` 外部进程执行一次低速 `MoveJ` 到位。

本步暂时采用直接调用 `arm_control` 的临时方案，以最短路径先让“坐标 → 法兰位姿 → 机械臂到位”跑通；后续再替换为 `fairino_hardware` / `ros2_control` / MoveIt，不影响本步已确认的坐标公式和测试。

## 1. 最小语义

输入目标点 `p_target = [x, y, z]` 定义为 `base_link` 下希望吸盘尖端悬停在其上方的物体顶面点，单位米。

计算：

```text
p_tip_above = p_target + [0, 0, clearance]
R_down = Rz(-90°) · Rx(180°)
p_flange = p_tip_above - R_down · [0, 0, suction_length]
```

其中：

- `clearance` 是吸盘尖端相对目标点的上方安全距离，默认 `0.10 m`；
- `suction_length` 是法兰面到吸盘尖端的距离，本工位默认 `0.188 m`；
- 吸盘朝下姿态采用旧工程已核实的法兰姿态 `Rz(-90°) · Rx(180°)`，即 `arm_control` 使用的 `RX=180°、RY=0°、RZ=-90°`；
- 当前姿态下 `p_flange.z = p_target.z + clearance + suction_length`，其余轴不额外加偏置；
- 不估计箱子 yaw，不做碰撞检查，不做托盘排样和抓取动作，不发送吸盘 IO。

## 2. 调用与配置

为保持最小，不新增 ROS Action 或完整任务节点。先在 `fr_auto_stack_task` 增加 `goto_above` 命令行入口：

```text
ros2 run fr_auto_stack_task goto_above \
  --x X --y Y --z Z \
  --site-config config/site/hand_eye_calibration.yaml \
  [--clearance 0.10] [--suction-length 0.188] \
  --execute
```

- `--site-config` 只读取已有站点配置中的 `robot.arm_control_command`、`robot.arm_brand`、`robot.arm_ip`，不把现场路径和 IP 写进源码；
- 不传 `--execute` 时只打印计算后的目标位姿和将执行的命令，不启动任何外部进程；
- 传入 `--execute` 时才启动 `arm_control` 执行一次 `x y z rx ry rz --joint`（`MoveJ`，输入单位为 mm/deg）；
- 输入只检查有限数值、`clearance >= 0`、`suction_length > 0`，不加入工作空间和碰撞等复杂边界判断；
- 实现纯计算函数和命令构造函数的单元测试，并做不连接机械臂的 dry-run 验收。

## 3. 验收标准

- 给定示例目标 `(0.50, -0.20, 0.30) m`、默认 `clearance=0.10 m`、`suction_length=0.188 m` 时，法兰目标为 `(500.0, -200.0, 588.0) mm`，姿态为 `(180.0, 0.0, -90.0) deg`；
- 纯计算单元测试通过；
- 未传 `--execute` 时只输出计算和命令，不连接机械臂；
- 真实机械臂执行由项目负责人在现场确认后手动运行，先低速检查上方目标是否可达、是否碰撞后再考虑落点；
- 本步不修改视觉、排样、手眼标定，也不执行 `git commit`。

## 4. 执行记录

2026-12-21 实际执行结果：

- 新增 `src/fr_auto_stack_task/fr_auto_stack_task/goto_above.py`：
  - 纯 Python 实现 `Point3D`、`ArmPose`、`ArmControlConfig`；
  - `rotation_from_rpy_deg` 与 `SUCTION_DOWN_ROTATION` 按 `Rz(rz)·Ry(ry)·Rx(rx)` 约定实现；
  - `compute_above_pose` 计算吸盘尖端上方点并反算法兰位姿；
  - `load_arm_control_config` 从站点配置 `robot` 段读取外部命令、品牌和 IP；
  - `build_arm_control_argv` 把米转为毫米，并追加 `--joint`；
  - `run_arm_control` 检查退出码、失败标记和 `[到位后位姿]` 输出；
  - 默认只干跑，传入 `--execute` 才启动 `arm_control`。
- 新增 `src/fr_auto_stack_task/test/test_goto_above.py`，9 项测试通过：
  - 示例目标点 `(0.50, -0.20, 0.30) m` 计算得到法兰 `(0.500, -0.200, 0.588) m`、`RPY=(180.0, 0.0, -90.0) deg`；
  - 吸盘姿态矩阵的局部 `+z` 指向 `base_link` 的 `-z`；
  - 零安全距离、自定义安全距离/吸盘长度、非法数值拒绝；
  - 米到毫米转换及 `--joint` 参数构造；
  - 站点配置读取、命令行覆盖和缺失字段拒绝；
  - 外部命令失败标记、非零退出码和缺少到位位姿的检测；
  - 默认干跑不调用机械臂执行函数。
- 实际命令与结果：

```bash
cd {{REPO_ROOT}}
PYTHONPATH=src/fr_auto_stack_task python3 -m pytest \
  src/fr_auto_stack_task/test/test_goto_above.py -q
```

  结果：`9 passed in 0.02s`。

```bash
python3 -m flake8 \
  src/fr_auto_stack_task/fr_auto_stack_task/goto_above.py \
  src/fr_auto_stack_task/test/test_goto_above.py
```

  结果：无输出，通过。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select fr_auto_stack_task
source install/setup.bash
ros2 pkg executables fr_auto_stack_task
```

  构建成功；可执行入口包含：

```text
fr_auto_stack_task goto_above
fr_auto_stack_task single_carton_demo
```

- 干跑输出：

```bash
ros2 run fr_auto_stack_task goto_above \
  --x 0.50 --y -0.20 --z 0.30 \
  --site-config config/site/hand_eye_calibration.yaml
```

  ```text
  目标点(base_link): (0.500, -0.200, 0.300) m
  法兰目标: (0.500, -0.200, 0.588) m, RPY=(180.0, 0.0, -90.0) deg
  arm_control 命令: ... 500.000 -200.000 588.000 180.000 0.000 -90.000 --joint
  未传 --execute：仅干跑，未连接机械臂。
  ```

- 本步骤尚未运行 `--execute`，尚未连接 Fairino，未使能或运动机械臂；现场确认坐标在安全可达区域后，由项目负责人执行真机验证。

## 4.1 真机验证命令（待现场确认后执行）

先确认现场清场、急停可触及、目标点上方没有障碍，并确认给定坐标是该点在 `base_link` 下的坐标。不要把机械臂正上方空间当成已验证可达，第一次应选择低速、明显远离奇异点且不会碰到桌面的测试点。

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run fr_auto_stack_task goto_above \
  --x 0.50 --y -0.20 --z 0.30 \
  --clearance 0.10 \
  --site-config config/site/hand_eye_calibration.yaml \
  --execute
```

执行后终端应输出 `arm_control` 的连接日志、`[到位后位姿]` 和 `定位到目标上方完成。`。如果目标不可达、控制器报警或机械臂运动方向不符合预期，立即按急停并停止继续测试。

## 5. 已知取舍

- 本步直接调用 `arm_control` 是为了最快跑通闭环，属于临时硬件适配层；后续唯一硬件所有者迁移到 `fairino_hardware` / `ros2_control` 时，`goto_above` 的位姿计算函数可保留，执行后端替换即可。
- 本步不做工作空间、奇异点、碰撞、速度分级和视觉自动触发，这些都留到最小闭环跑通后逐步补齐。
