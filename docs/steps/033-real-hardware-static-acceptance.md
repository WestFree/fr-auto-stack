# 步骤 033：真机静态验收、夹爪实测与 eye-in-hand 基线确认

> 状态：待执行（文档先行；尚未在真机执行）
> 所属阶段：阶段 0 / 2 / 4（真机硬件基线、感知标定验收与夹爪实测）
> 前置条件：步骤 020 已记录 FR5/D435/X1 夹爪硬件基线；步骤 026 已给出夹爪几何与
> `gripper_tcp` 初值，但 G18、25 mm 深处有效开口、G20–G22 仍待实测；步骤 028/030
> 已建立临时 eye-in-hand 配置与静态 TF；步骤 032 已完成隔离任务节点与 Action 验收
> 安全级别：真机静态验收。**禁止程序自动发送机械臂关节或笛卡尔轨迹**；只允许在
> 项目负责人确认、急停可触达、工作区清空、有人监护的前提下，使用示教器/`arm_control`
> 做受控读取、拖动示教摆位和夹爪 Tool DO 开合测试；不连接 MoveIt，不启动真实
> `ros2_control` 运动控制，不运行完整抓取
> 最近更新：2026-12-26
>
> 后续更新（2026-12-30）：手眼标定已按正式真机多轮 8/8 验证定为完全版（`quality_passed: true`、`provisional: false`）；文中“临时标定/质量未过”的描述为当时记录。

## 背景与目标

### 路线调整说明

原计划在没有真机的条件下，把步骤 033 定为“任务节点接
`FollowJointTrajectory` + `mock_components/GenericSystem` 完整 launch”。
2026-12-26 起真机恢复可操作，因此决定调整顺序：

1. **步骤 033（本步骤）**：先用真机补齐“不自动运动”的硬件基线与静态验收，
   包括机械臂/URDF 一致性、夹爪实测参数和 eye-in-hand 静态定位验证；
2. **步骤 034**：再做任务节点 + `FollowJointTrajectory` +
   `mock_components/GenericSystem` 的完整 launch 回归（离线、无运动风险）；
3. **步骤 035**：最后才接真机低速运动适配器，从单段小范围运动与急停验证开始，
   逐步过渡到完整 8 阶段抓取。

这样安排的原因：当前夹爪安装角、有效开口、开合时序和 eye-in-hand 标定结果都还
带有占位或临时接受标记。直接用真机跑自动轨迹，一旦坐标或 TCP 有偏差，容易碰撞
或误夹；先用静态方式把这些未知量测清楚，风险最低、信息量最大。

### 本步骤核心目标

1. 完成真机安全前置检查，记录当前机械臂状态、关节角与法兰位姿；
2. 用真机关节角和法兰位姿核对 `fairino5_v6_gripper.urdf` 与 `FR5Model`；
3. 实测并补齐夹爪 G18、25 mm 深处有效开口、G20–G22，更新步骤 026 与硬件基线；
4. 在不自动运动的前提下，用拖动示教采集 4–6 个姿态，验证
   `vision_node target_frame:=base_link` 的静态定位一致性；
5. 根据实测结果决定：是直接进入 034/035，还是先回到步骤 028 重新标定。

## 1. 本步骤做与不做

### 1.1 要做

- 现场安全确认：急停、工作区、夹爪附近无遮挡、相机与线缆无干涉；
- 读取真机当前状态：关节角、法兰位姿、故障码、模式、使能、急停状态、Tool DO；
- 核对真机关节角 → `FR5Model` 正运动学 → `flange` 位姿，与控制器返回值比较；
- 夹爪实测：
  - 安装角 `yaw_mount` 与方向确认；
  - 完全张开时、距指尖 25 mm 深处的有效净距；
  - 张开/闭合时间；
  - 只发闭合指令时是否保持闭合，以及急停/断电/断通信时的表现；
  - 复核 Tool DO 映射：张开 `DO0=1, DO1=0`，闭合 `DO0=0, DO1=1`；
- 用拖动示教把机械臂摆到 4–6 个静止姿态，每个姿态验证：
  - 相机能稳定检出单个 `bottle`；
  - `vision_node target_frame:=base_link` 输出的 `header.frame_id`、时间戳和
    三维坐标有效且可重复；
  - 同一固定目标在 `base_link` 下的坐标抖动在可接受范围内；
- 回填步骤 026、步骤 028/030、`docs/HARDWARE_BASELINE.md` 和本文档。

### 1.2 不做

- 不发送任何自动机械臂运动指令：
  - 不使用 `arm_control` 的位置参数、`--movej`、`--grasp`、`--approach`、`--via`、
    `--end`；
  - 不向真实 `joint_trajectory_controller` 发送轨迹，不运行 MoveIt；
  - 不运行步骤 032 任务节点的 `execution_backend=fake`/`dry_run=false` 来“顺便动一下”；
- 不做真实抓取/搬运，不测试负重搬运和长时间夹持；
- 不修改 `RunStackTask.action`、`.msg` 或步骤 032 的接口字段；
- 不把临时 `eye_in_hand.yaml` 的 `quality_passed: false` 改成 `true`；
  即使本步骤静态重复性通过，也只新增“静态验证结论”，不篡改原质量门槛结果；
- 不改 `$HOME/yolo_venv`、模型权重、旧 `arm_control` 源码和 `config/site/`；
- 不执行 `git commit`。

## 2. 安全前置检查

在执行任何命令前逐项确认，并在本步骤执行记录中写明：

- [ ] 硬件急停按钮在触手可及位置，并确认其有效；
- [ ] 机械臂工作范围内清空杂物，尤其是夹爪开合区域和相机支架附近；
- [ ] 了解 `arm_control` 连接不是纯只读：连接时会执行 `Mode(0)`、`RobotEnable(1)`、
      `SetSpeed(10)`，并启用断线自动停止；即使 `--pose`、`--io-state` 等读取命令
      也会使能机械臂；
- [ ] 若程序异常、夹爪异常或机械臂有意外动作，优先拍硬件急停，而不是依赖软件；
- [ ] 夹爪测试时手不进入两指之间，夹爪前方不放人或易损物；
- [ ] 执行拖动示教前，确认机械臂周围清空，并由负责人确认是否允许开启
      `--dragteach`（会切到手动模式 + `DragTeachSwitch(1)`）；
- [ ] 测试结束后确认机械臂处于安全状态（至少不为自动运行状态），夹爪回到张开；
- [ ] 所有真机命令由项目负责人在现场确认后执行，助手不擅自发送。

## 3. 机械臂状态与 URDF / 运动学核对

### 3.1 现场状态记录

只允许使用以下读取/模式命令（均会连接并使能机械臂，执行前必须完成第 2 节检查）：

```bash
ARM_CONTROL_DIR="{{LEGACY_SDK_ROOT}}/02_summer_camp_task/summer_camp_task/arm_control"
cd "$ARM_CONTROL_DIR"

# 读取当前法兰位姿（mm / deg）
./run_arm_control.sh fairino 192.0.2.2 --pose

# 读取工具 DO 状态（诊断用）
./run_arm_control.sh fairino 192.0.2.2 --io-state
```

说明：

- `--pose` 读取 `GetActualToolFlangePose`（法兰位姿，不是 TCP 位姿）；
- `--io-state` 读取 `GetToolDO` 与 `GetDO`；
- **旧 `arm_control --joints` 对法奥并未实现**：`fairino_robot.cpp` 没有覆写
  `getJoint()`，会落到基类默认返回 `false`，不能用来读取法奥关节角；
- 当前姿态的 6 个关节角优先从示教器读取；若示教器读数不方便，由步骤 033
  新增一个最小只读工具直接调用 SDK `GetActualJointPosDegree`（只做 RPC 读取，
  不发运动命令、不改模式和使能状态），详见第 6 节。

记录表（待执行时填写）：

| 项目 | 实测值 | 备注 |
| --- | --- | --- |
| 日期/执行人 |  |  |
| 控制器地址 / 网络 | `192.0.2.2` / `eno1` `192.0.2.100/24` | 执行前 ping/Web UI 确认 |
| 故障码 `main/sub` |  | 应为 `0/0`；否则先排查，不继续 |
| 模式 / 使能 / 急停 |  | `Mode(0)`/`RobotEnable(1)` 等 |
| 当前关节角 J1–J6 | `J1=...` | 单位 deg，记录到 0.01° |
| 当前法兰位姿 | `x,y,z,rx,ry,rz=...` | 位置 mm、姿态 deg |
| Tool DO 状态 | `0x..` | 记录当前开合状态 |

### 3.2 `FR5Model` 正运动学对照

在静止状态下，将 3.1 读到的关节角输入 `FR5Model`（`terminal_link='flange'`，
URDF 使用 `src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf`），得到预测的
`T_base_flange`，再与 `--pose` 的真实法兰位姿对比。

需要核对的项：

- 关节顺序是否为 J1–J6，单位是否为度；
- 正运动学位置误差（mm）与姿态误差（deg）；
- 法兰 `+Z` 方向是否确实指向工具外伸方向；
- URDF 的 `base_link` 原点与真实控制器基座坐标系是否一致。

建议至少在两个静止姿态下核对（当前姿态 + 手动拖动后的一个安全姿态），每个姿态
记录一次关节角与法兰位姿。

**建议通过标准**（若现场实测明显超过，先停下来定位原因，不进入后续动作）：

- 位置误差 ≤ `5 mm`；
- 姿态误差 ≤ `1.0°`；
- 关节角/法兰位姿稳定，读数重复误差小于 `0.1° / 0.5 mm`。

若误差超限，优先检查：URDF 版本是否对应当前 FR5 v6、关节零位/正方向、单位换算、
法兰定义（`GetActualToolFlangePose` 与 `GetActualTCPPose` 混用）和工具坐标系设置。

## 4. 夹爪参数实测（补齐步骤 026）

### 4.1 待测项目

以下项目用于替换步骤 026 和任务层中的占位/估算值：

| 编号 | 项目 | 测量要求 | 当前状态 | 本次实测 |
| --- | --- | --- | --- | --- |
| G18 | 安装角 `yaw_mount` | 确定两指张合方向相对法兰 `+X/+Y/-X/-Y` 的转角；可用示教器/手动单轴微动配合观察，禁止程序自动运动 | 待现场确认 |  |
| G09b | 25 mm 深处有效净距 | 完全张开，用卡尺/直尺距指尖前端 25 mm 处测两侧夹持面净距，测 3 次取均值与最大偏差 | 待补测 |  |
| G20 | 张开时间 `T_open` | 从发出张开指令到完全张开并稳定，3 次取均值与最大值 | 待测 |  |
| G21 | 闭合时间 `T_close` | 从发出闭合指令到完全闭合/夹紧并稳定，3 次取均值与最大值 | 待测 |  |
| G22 | 闭合保持行为 | 只发送闭合指令后保持 5–10 s，观察是否自动张开；再确认急停/断通信时状态 | 待确认（旧观察疑似脚本行为） |  |
| G23 | Tool DO 映射复核 | 张开 `DO0=1, DO1=0`；闭合 `DO0=0, DO1=1`；禁止两路同时为 1 | 已有初步实测 |  |
| G24 | TCP 距离复核 | 从法兰安装基准面沿外伸方向量到“25 mm 深处夹持中心”，核对 `0.175 m` | 当前为 `200 - 25 = 175 mm` 推算 |  |

补充说明：旧命令
`./run_arm_control.sh fairino 192.0.2.2 --clear --gripper close --gtime 1.5`
在 `main.cpp` 中会先闭合，等待 `gtime`，然后**主动调用 `setGripper(true)` 回张开**，
因此“先闭合再自动张开”是脚本设计行为，不等价于夹爪硬件自身自动松开。G22 需要用
只发送闭合指令、不自动回张开的最小探测方式确认。

### 4.2 安全测试方法

- 开合测试只允许在清空夹爪区域、确认不急停锁定的情况下执行；
- 张开/闭合命令必须成对写入 Tool DO：

```text
张开：DO0=1, DO1=0
闭合：DO0=0, DO1=1
```

- 不允许 `DO0=1, DO1=1` 同时出现；避免同时激励双线圈；
- 首次测试优先使用较小 `gtime`（如 `0.5–1.0 s`），确认方向正确后再按时序测量；
- 旧 `arm_control --gripper` 会在结束后自动回张开，适合做基本动作确认；
  保持行为 G22 必须使用“不自动回张开”的最小工具，且需要显式确认后才发送 DO；
- 测试结束后夹爪回到张开安全态，确认机械臂处于安全状态。

开合动作确认命令（执行前必须安全确认）：

```bash
cd {{LEGACY_SDK_ROOT}}/02_summer_camp_task/summer_camp_task/arm_control

# 张开（结束后脚本会保持张开）
./run_arm_control.sh fairino 192.0.2.2 --gripper open --gtime 1.0

# 闭合（结束后脚本会自动回张开；仅用于方向/时序观察）
./run_arm_control.sh fairino 192.0.2.2 --gripper close --gtime 1.5
```

### 4.3 回填要求

- 把 G18、G09b、G20–G24 实测值写入本步骤文档及步骤 026；
- 如果 `t_flange_tcp` 与 `0.175 m` 不符，记录实测值，后续步骤再统一更新 URDF 与
  任务配置；本步骤不临时改代码；
- 如果 `yaw_mount` 仍无法确定（例如现场无法可靠判断法兰轴），保持“占位”状态并
  写明原因，不要在配置里伪称已确认。

## 5. eye-in-hand 静态验收

### 5.1 现场准备与场景

- 在桌面固定放置**一个**横放瓶子，处于机械臂工作空间内、相机在 4–6 个姿态下都
  能看到瓶身，且画面里没有第二个瓶子或强干扰物；
- 使用 D435 彩色 + 对齐深度，隔离 ROS 域（建议 `ROS_DOMAIN_ID=87`、
  `ROS_LOCALHOST_ONLY=1`）；
- `vision_node` 使用当前 `bottle_yolo26/best.pt`（仓库外路径由现场指定），参数：

```text
target_class:=bottle
target_frame:=base_link
max_targets:=1
confidence_threshold:=0.9
```

- 继续使用 `config/site/eye_in_hand.yaml` 的临时标定值，**本步骤不改标定矩阵**；
  `eye_in_hand_tf_publisher` 会输出 provisional warning，这是预期的。

### 5.2 机械臂姿态采集

使用拖动示教（`arm_control --server --dragteach` 或示教器）由人工把机械臂摆到
4–6 个静止姿态，每个姿态要求：

1. 相机能完整看到瓶子，镜头不逆光、不遮挡；
2. 与上一姿态相比，相机位置或姿态有可见变化（至少覆盖左右、远近、俯仰中的多种
   变化），但不要到工作空间边缘或可能碰撞的位置；
3. 人工松手后机械臂完全停稳，至少保持静止 2 秒再采集；
4. 记录该姿态的 6 个关节角（度）和法兰位姿（mm/deg），作为后续 FK 与 TF 输入。

建议姿态分布：

- 一个名义中间姿态（正对瓶子、距离适中）；
- 左偏/右偏各一个；
- 近/远各一个；
- 俯仰或绕光轴变化 1–2 个（只要瓶子仍在画面内）。

### 5.3 静态 TF 与视觉链路

为了在不动机械臂的前提下使用 `vision_node target_frame:=base_link`，本步骤计划
新增一个最小静态辅助脚本（见第 6 节）：

```text
输入：当前姿态的 6 个关节角（取自示教器或步骤 033 的最小只读读取工具）
  → FR5Model 计算 T_base_flange
  → 发布一次静态 TF：base_link → flange
  → 已有 eye_in_hand_tf_publisher 发布 flange → camera_color_optical_frame
  → vision_node 即可将相机系检测点转换到 base_link
```

注意：该静态 TF 只用于本步骤“单个静止姿态”的验证，不代表已经接入真实
`ros2_control` 或真实关节状态链路；动态 TF 验收留到步骤 035。每个姿态都需重新
输入该姿态的关节角，并确认 TF 与姿态一一对应，禁止用上一个姿态的 TF 继续跑。

采集时同时确认：

- 彩色图、对齐深度图和 `CameraInfo` 三个 Topic 均存在；
- `eye_in_hand_tf_publisher` 正常发布 `flange → camera_color_optical_frame`；
- `/vision/detected_objects` 的 `header.frame_id == base_link`；
- `header.stamp` 与彩色图时间戳一致；
- 检测消息中恰好一个对象、`class_name == bottle`、`confidence >= 0.9`；
- 三维点 `x/y/z` 全部有限，距离在合理范围（例如 `z` 与深度量级一致，不出现 NaN/0）。

### 5.4 验收标准

每个姿态静止采集连续 30 帧 `DetectedObjectArray`，统计每个姿态下 `base_link`
坐标 `x/y/z` 的均值、极差和标准差：

| 检查项 | 建议门槛 |
| --- | --- |
| 有效姿态数 | 至少 4 个姿态完成 30 帧采集，且每帧恰好 1 个 `bottle` |
| 帧格式 | `header.frame_id == base_link`，时间戳有效，数值有限 |
| 单姿态重复性 | 30 帧内每个轴极差 ≤ `10 mm`，标准差 ≤ `5 mm` |
| 跨姿态一致性 | 4–6 个姿态的坐标均值，各轴最大偏差 ≤ `20 mm` |
| 失败边界 | 跨姿态均值偏差 `20–50 mm`：标记为“仅静态可定位、不可直接抓取”，先复标定；> `50 mm` 或 TF 时间戳失败/跳变：判定不通过 |

说明：上述门槛是首版工程门槛，不是最终精度指标；若现场达不到，优先检查：

- 标定板是否刚性固定、胶带是否松动；
- 相机支架/夹爪连接是否松动；
- `eye_in_hand.yaml` 旋转质量本来就未通过门槛（`quality_passed: false`）；
- 拖动姿态是否稳定、采集时是否完全停稳；
- 深度是否来自稳定区域、瓶子是否被遮挡。

若静态验收不通过，**不进入任何自动运动步骤**，直接回到步骤 028：

1. 先排查支架刚性、线缆拉扯、标定板固定方式；
2. 重新采集更均匀的姿态并复算 eye-in-hand；
3. 复算后再执行本步骤第 5 节验收。

### 5.5 结论记录

本步骤结束时给出明确结论，不能模糊处理：

```text
静态验收结果：通过 / 有条件通过 / 不通过
通过姿态数：_/_
单姿态最大极差：_ mm
跨姿态最大均值偏差：_ mm
是否允许进入 034 / 035：_（034 可独立进行；035 需通过本步骤）
```

同时注意：即使静态验收通过，`config/site/eye_in_hand.yaml` 的
`quality_passed` 仍保持原来的 `false`，除非重新标定本身通过质量门槛。静态
重复性结论单独记录，不修改原字段含义。

## 6. 本步骤需要新增的最小辅助工具

本步骤代码只服务于“静态验收”，不接真机运动：

1. **只读关节角读取工具**（仅当示教器读数不方便时新增）：
   - 直接使用现有 Fairino C++ SDK，仅调用 `RPC` +
     `GetActualJointPosDegree` + `CloseRPC`，打印 6 个关节角（度）；
   - 不调用 `Mode`/`RobotEnable`/`MoveJ`/`MoveL`/`SetToolDO` 等改变状态的接口；
   - 单独编译为最小工具放 `training/` 或独立目录，不把厂商 SDK 链接进 ROS 2
     运行时包；
   - 如果示教器已能可靠读出关节角，优先直接手抄记录，不新增工具。
2. **静态姿态 TF 发布器**（建议放 `fr_auto_stack_bringup`）：
   - 输入：URDF 路径、6 个关节角（度）、`parent_frame=base_link`、
     `child_frame=flange`；
   - 使用 `FR5Model` 计算 `T_base_flange`，发布静态 TF；
   - 不连接 Fairino，不订阅关节状态，不控制机械臂；
   - 单独启动/退出，每个姿态重新运行。
3. **静态验收脚本**（放 `training/`）：
   - 订阅 `/vision/detected_objects`，每个姿态采集 30 帧；
   - 计算均值、极差、标准差，检查 `frame_id`、类别、置信度、有限值和时间戳；
   - 输出 JSON 到仓库外 `fr_auto_stack_training/static_eye_in_hand_033/`；
   - 不启动相机、不启动任务节点。
4. **夹爪 DO 最小探测脚本**（如现有 `arm_control` 不方便测 G22）：
   - 默认 `dry-run`，必须显式确认后才发送 Tool DO；
   - 只写 `DO0/DO1`，绝不发送任何运动命令；
   - 支持“只闭合、不自动回张开”的保持测试，以及恢复正常张开；
   - 复用 `arm_control --server` 只发 `--tdo` 命令，或直接封装已有接口；
   - 若复用 `--server`，必须确认每条命令只含 `--tdo`，不发送
     `--movej`、位置参数、`--grasp` 等。
5. **纯 Python 单元测试**：
   - 静态 TF 发布器：输入关节角正确转换、非法数值拒绝、不产生副作用；
   - 验收统计函数：均值/极差/标准差、帧格式拒绝、门槛判定；
   - 夹爪探测脚本：默认 dry-run、不发送运动命令、DO 互斥校验。

本步骤不修改 `vision_node` 算法、不修改 `fr_auto_stack_interfaces` 字段、不修改
步骤 032 的任务节点逻辑；如实现过程中发现必须改动，先回到对应步骤文档更新。

## 7. 验收清单

| 检查项 | 通过条件 |
| --- | --- |
| 安全前置 | 第 2 节全部勾选并记录；急停可达；执行期间有人监护 |
| 状态读取 | 记录机械臂关节角、法兰位姿、故障码、模式/使能/急停、Tool DO |
| URDF/运动学 | 两个静止姿态下 `FR5Model` 预测法兰位姿与真机读数误差 ≤ `5 mm` / `1.0°` |
| 夹爪参数 | G18、G09b、G20–G24 均有实测值或明确记录“仍无法确认”的原因 |
| 夹爪安全 | DO0/DO1 互斥复核；测试结束夹爪回到张开；未发生两路同时为 1 |
| eye-in-hand 静态 | ≥ 4 个姿态各 30 帧有效单瓶检测，`frame_id=base_link`，时间戳/数值有效；单姿态极差 ≤ `10 mm`；跨姿态均值偏差 ≤ `20 mm`（或按 5.4 判定并记录） |
| 零自动运动 | 全程未发送任何关节/笛卡尔运动指令，未启动 MoveIt/真实轨迹控制器 |
| 文档回填 | 本步骤、步骤 026、步骤 028/030、`docs/HARDWARE_BASELINE.md` 已同步；产物位于仓库外验收目录 |
| 进程清理 | 验收结束后无残留相机、视觉、TF 发布或 `arm_control` 进程；机械臂处于安全状态 |

## 8. 命令草案（现场确认后再执行）

### 8.1 状态读取

```bash
cd {{LEGACY_SDK_ROOT}}/02_summer_camp_task/summer_camp_task/arm_control

./run_arm_control.sh fairino 192.0.2.2 --pose
./run_arm_control.sh fairino 192.0.2.2 --io-state
```

关节角由示教器或第 6 节的只读关节角工具读取；不要执行旧 `--joints`（法奥未实现）。

### 8.2 拖动示教读取位姿与关节角

仅在确认安全并允许拖动示教时使用；`--dragteach` 会切手动模式并开启拖动开关。
在常驻终端里每摆好一个姿态，发送一次 `--pose` 读取法兰位姿（不发送运动命令）；
关节角用示教器或第 6 节的只读关节角工具读取：

```bash
cd {{LEGACY_SDK_ROOT}}/02_summer_camp_task/summer_camp_task/arm_control
./run_arm_control.sh fairino 192.0.2.2 --server --dragteach
```

终端出现 `READY` 后，逐行输入：

```text
--pose
```

每行输出后以 `END` 结束；该连接只用于读取和拖动示教，不输入任何运动参数或
`--movej`。

### 8.3 夹爪开合确认

```bash
cd {{LEGACY_SDK_ROOT}}/02_summer_camp_task/summer_camp_task/arm_control
./run_arm_control.sh fairino 192.0.2.2 --gripper open --gtime 1.0
./run_arm_control.sh fairino 192.0.2.2 --gripper close --gtime 1.5
```

注意：旧脚本在 `--gtime` 后会主动回张开；G22 保持行为测试待第 6 节的
最小探测脚本实现后再做。

### 8.4 静态 eye-in-hand 链路（待第 6 节工具实现后）

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log_033
mkdir -p "$ROS_LOG_DIR"

# 终端 A：相机（见步骤 025/COMMAND_CHEATSHEET）
# 终端 B：eye-in-hand 静态 TF
ros2 run fr_auto_stack_bringup eye_in_hand_tf_publisher --ros-args \
  -p site_config:={{REPO_ROOT}}/config/site/eye_in_hand.yaml

# 终端 C：按当前姿态关节角发布 base_link -> flange 静态 TF
# （命令参数以 033 实现后的静态 TF 发布器为准）

# 终端 D：vision_node，目标帧 base_link
$HOME/yolo_venv/bin/python -m fr_auto_stack_vision.vision_node --ros-args \
  -p model_path:={{TRAINING_ROOT}}/bottle_yolo26/best.pt \
  -p target_class:=bottle \
  -p target_frame:=base_link \
  -p max_targets:=1 \
  -p confidence_threshold:=0.9
```

注：`model_path` 按现场已验证的实际 `bottle_yolo26/best.pt` 路径填写，不写入仓库配置。

### 8.5 收尾检查

```bash
pgrep -af 'realsense2_camera|vision_node|eye_in_hand_tf_publisher|arm_control'
```

确认没有本步骤残留进程，机械臂处于安全状态，夹爪回到张开。

## 9. 风险、回退与后续

### 9.1 主要风险

- **`arm_control` 连接会切自动模式并使能**：即使只是 `--pose`/`--io-state`，也不是
  纯只读；现场必须清场、有人监护、急停可达，测试后恢复安全状态；
- **夹爪 DO 误写**：`DO0/DO1` 必须互斥，禁止同时为 1；测试时手不得进入夹爪；
- **拖动示教碰撞**：相机支架、线缆、夹爪与桌面可能干涉；摆位前先目视确认路径；
- **临时标定误差**：`eye_in_hand.yaml` 的 `quality_passed=false`，静态验收可能
  不达标；不达标时禁止进入真机自动运动，不通过“调参数”掩盖问题；
- **静态 TF 误用**：每姿态的 `base_link → flange` 静态 TF 只在当前静止姿态有效，
  不能拿来做运动控制或真实关节状态反馈；
- **样本不足**：只用 4–6 个姿态验证不能替代正式标定，结论只覆盖当前工位和当前
  相机安装状态。

### 9.2 回退方式

- 任何异常先停止操作、恢复机械臂安全状态，保留现场数据和日志；
- 静态验收不通过时，不进入 034/035 中的任何真机运动，先回到步骤 028 复标；
- 本步骤不改动主线代码和接口；新增辅助工具可独立停用，不影响步骤 027/031/032
  的现有测试与运行。

### 9.3 后续步骤

1. **步骤 034**：任务节点接入 `FollowJointTrajectory`，使用
   `mock_components/GenericSystem`、`joint_state_broadcaster`、
   `joint_trajectory_controller` 与 `robot_state_publisher` 做完整 launch
   回归；仍不连接真机；
2. **步骤 035**：依据本步骤实测的夹爪参数和标定基线，接入真机低速单段运动与
   急停验证；通过后再逐步进入 8 阶段抓取。

## 实际执行记录

尚未开始执行。待项目负责人确认本步骤范围与安全前置后，再按本步骤实施辅助工具、
采集数据和回填结果。

步骤 034 已提供两项离线准备工具。`training/check_fr5_flange_033.py` 比较手抄的关节角与法兰位姿。`training/verify_single_bottle_static_033.py` 订阅已有检测结果，记录逐姿态统计及跨姿态、参考点误差。两个程序均不连接机械臂控制器。见 [现场接入与首次抓取](035-single-bottle-commissioning.md#现场静态验收)。
