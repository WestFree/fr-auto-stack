# 步骤 029：为当前真机补充夹爪 URDF 代理模型

> 状态：已完成（离线代理模型；精确尺寸与安装角仍待实测）
> 所属阶段：阶段 0 / 4（硬件基线与任务工具链）
> 前置条件：步骤 026 已给出夹爪主要实测尺寸与 `T_flange_gripper_tcp` 平移部分；步骤 027 已使用夹爪 `gripper_tcp` 完成离线/假硬件演练
> 安全级别：仅修改和校验静态 URDF，不连接 Fairino、RealSense、MoveIt 或 `ros2_control`
> 最近更新：2026-12-23

## 背景与目标

现有 `src/fr_auto_stack_task/urdf/fairino5_v6.urdf` 是步骤 015 的历史模型，
末端仍挂着吸盘 `suction_cup`，无法在 RViz 或后续 MoveIt 模型中直观看到当前夹爪。
本步骤新增当前真机使用的夹爪版 URDF，在 `flange` 后增加夹爪外形代理和
`gripper_tcp` 固定坐标系。

本步骤只解决“模型里能看到夹爪、能查询夹爪坐标系”的问题，不把照片估算值当作
精密碰撞模型，也不改变步骤 026 中仍未确认的安装角和开合时序。

## 1. 文件与边界

- 新增当前夹爪模型：
  `src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf`
- 保留历史吸盘模型：
  `src/fr_auto_stack_task/urdf/fairino5_v6.urdf`，继续供步骤 015 回归使用；
- 两个模型只作为不同末端版本的独立文件，不在同一个 URDF 中同时挂载吸盘和夹爪；
- `fr_auto_stack_task/setup.py` 已使用 `glob('urdf/*.urdf')`，新增文件会自动安装；
- 不修改 `FR5Model` 的吸盘默认逻辑，不修改步骤 015 的历史脚本。

## 2. 坐标系与几何约定

沿用步骤 026：

- `flange` 原点为法兰安装面，局部 `+Z` 指向夹爪外伸方向；
- `gripper_tcp` 原点位于两指夹持区中线，距指尖 `25 mm`；
- `gripper_tcp` 在 `flange` 下的平移为 `[0.0, 0.0, 0.175] m`；
- `x_tcp` 为两指张合方向，`z_tcp` 为夹爪接近方向，`y_tcp = z_tcp × x_tcp`；
- `yaw_mount` 尚未实测，本 URDF 暂按张合方向沿 `flange +X` 建模，
  并在文件和文档中明确标注为**可视化代理假设**，不得当作真机安装角结论。

夹爪外形按以下尺寸建模：

| 部件 | 建模尺寸 / 位置 | 来源与性质 |
| --- | --- | --- |
| 转接板 | 圆柱，半径 `40 mm`，长度 `25 mm`，`z=0–25 mm` | G01 照片估算 |
| 夹爪本体 | 盒子 `90 × 100 × 105 mm`，`z=25–130 mm`；含前部横梁 `181 × 60 × 35 mm` | G03–G05 照片估算 |
| 左右连杆座 | 单侧盒子 `25 × 95 × 35 mm`，外廓约 `180 mm` | 照片估算，近似表达外侧宽结构 |
| 四根夹指 | 单根 `15 × 34 × 70 mm`，`z=130–200 mm` | 单侧有效指长 70 mm 为实测；厚度/宽度为照片估算 |
| 四片红色指垫 | 单片 `12 × 30 × 70 mm`，贴在两指内侧 | 长度 70 mm 为实测；厚度/宽度为照片估算 |
| 四个指尖红色端帽 | 单个 `27 × 36 × 18 mm`，包住 182–200 mm 的指尖端面 | 照片外形近似，保持 110 mm 张开净距 |
| 张开净距 | 左右指垫内表面约 `110 mm` | 用户提供最宽内侧值 |
| `gripper_tcp` | 固定关节 `xyz="0 0 0.175"`，原点显示标记 | 步骤 026 暂定 TCP |

建模说明：

1. 这是连杆式夹爪的**简化代理模型**，用四根蓝绿色夹指和四片红色指垫近似照片外形，
   不模拟真实四连杆运动，也不建立夹爪开合关节；
2. 夹爪由工具 DO 控制，没有开合位置反馈，URDF 只描述当前张开几何；
3. 惯性质量与惯量仅为占位值，不代表实测动力学参数；
4. 25 mm 深处的实际内侧净距、真实 `yaw_mount`、外廓包络和精确碰撞形状仍待实测，
   因此本模型暂不用于精确碰撞检查或真机抓取验收。

## 3. 关节与 link 结构

在 `flange` 下增加以下固定关节：

```text
flange
├── gripper_adapter
├── gripper_body
├── gripper_left_linkage
├── gripper_right_linkage
├── gripper_left_upper_finger
├── gripper_left_lower_finger
├── gripper_right_upper_finger
├── gripper_right_lower_finger
└── gripper_tcp
```

所有关节均为 `fixed`。夹爪的零部件作为独立 link 保留，便于后续按真实尺寸替换，
也便于在 RViz 中分辨本体、夹指、指垫和 TCP。

## 4. 验收标准

- 新 URDF 可被 `check_urdf` 和 `urdf_parser_py` 正常解析；
- 机械臂原有 `base_link → ... → flange` 关节链不变；
- 新 URDF 不包含 `suction_cup`，历史 `fairino5_v6.urdf` 保持不变；
- `flange → gripper_tcp` 为 fixed 关节，平移为 `[0, 0, 0.175] m`；
- 模型包含本体、连杆座、四根夹指、四片指垫和 `gripper_tcp`；
- 新增解析测试并通过任务包原有单元测试；
- 不连接真机、不启动相机、不启动 MoveIt 或真实控制器，不执行 `git commit`。

## 实际执行记录

2026-12-23 在无真机条件下完成步骤 029：

- 新增 `src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf`：
  - 保留原 FR5 的 `base_link → ... → wrist3_link → flange` 关节链；
  - 删除该文件中的 `suction_cup`，新增 `gripper_adapter`、`gripper_body`、
    `gripper_left_linkage`、`gripper_right_linkage`、四根夹指和 `gripper_tcp`；
  - `gripper_body` 内含前部横梁，用同 link 几何视觉连接本体与左右连杆座；
  - 四根夹指分别位于每侧上下位置，内侧红色指垫内表面位于 `x=±0.055 m`，
    对应 `110 mm` 张开净距；
  - 四个指尖增加红色端帽，近似照片中包住指尖端面的软指套；
  - 夹指尖端位于 `z=0.200 m`，单根指长 `0.070 m`；`gripper_tcp` 固定在
    `flange` 下 `[0, 0, 0.175] m`，距指尖 `0.025 m`；
  - 夹爪外形方向暂按 `flange +X` 建模，并在文件注释中明确
    `yaw_mount` 尚未实测，不能作为真机安装角结论；
  - 夹爪按张开状态描述，不建立开合关节；质量、惯量及未实测外形均为占位/估算。
- 保留历史 `fairino5_v6.urdf` 不变，仍含 `suction_cup`，继续供步骤 015 回归使用。
- 新增 `src/fr_auto_stack_task/test/test_gripper_urdf.py`，验证：
  - 新 URDF 不包含吸盘，夹爪相关关节均为指向 `flange` 的 fixed 关节；
  - `gripper_tcp_fixed` 平移为 `[0, 0, 0.175] m`、旋转为 0；
  - 张开净距 `110 mm`、指长 `70 mm`、指尖 `200 mm`、TCP 距指尖 `25 mm`；
  - `FR5Model` 可直接以 `gripper_tcp` 为末端点求解到目标位姿。
- 校验与测试结果：
  - `/opt/ros/humble/bin/check_urdf` 对夹爪版 URDF 解析成功，
    `base_link` 下 `flange` 挂载 9 个夹爪相关子 link；
  - `pytest -q src/fr_auto_stack_task/test`：`36 passed`；
  - `colcon build --symlink-install --packages-select fr_auto_stack_task` 成功；
  - `colcon test --packages-select fr_auto_stack_task` 后按该包测试基底统计：
    `36 tests, 0 errors, 0 failures, 0 skipped`；
  - 新增测试文件 `flake8` 通过；
  - 安装目录已出现
    `install/fr_auto_stack_task/share/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf`；
  - 使用新 URDF 运行步骤 027 的隔离假硬件演练通过：`8/8` 阶段完成，
    夹爪序列 `open -> close -> open`，最大位置误差 `0.000 mm`、姿态误差 `0.000°`，
    `acceptance.passed=True`，且结束后无控制器/相机/视觉进程残留。
- 本步骤未连接 Fairino、未启动相机、未启动 MoveIt 或真实 `ros2_control`，
  未发送任何机械臂运动或夹爪命令，未执行 `git commit`。

后续真机可用时仍需确认或替换：

- 夹爪相对 `flange` 的真实安装角 `yaw_mount`；
- 距指尖 `25 mm` 深处的有效开口；
- 夹爪精确外廓、连杆包络和真实动力学参数；
- 开合时间 `T_open` / `T_close`、闭合保持和失电行为。
