# FR Auto Stack 接口与坐标约定

> 版本：阶段 1 / v0.1  
> 状态：007 执行后冻结第一批接口  
> 适用范围：`fr_auto_stack_interfaces` 与后续视觉、排样、任务、启动包  
> 最近更新：2026-12-19

本文档是模块之间通信的规范性约定。字段语义、单位和坐标系以此为准；步骤文档负责记录如何实现和验收，不替代本文档。

当前 FR5 单瓶工位使用 `base_link → flange` 动态 TF，以及 `flange → camera_color_optical_frame` 和 `flange → gripper_tcp` 静态 TF。瓶轴在 [DetectedObject](#41-detectedobjectmsg) 的专用话题上传递。当前工位配置与验收见[步骤 037](steps/037-formal-single-bottle-integration.md)。

## 1. 基本原则

1. 所有距离使用米，角度使用弧度，时间使用 ROS 2 时间戳。
2. 所有位姿使用 `geometry_msgs/Pose`，四元数遵循 `x, y, z, w` 字段顺序；不得再用裸数组下标约定。
3. 所有测量/检测消息包含 `std_msgs/Header`，明确采集时间与坐标系统。
4. 视觉只输出物体感知结果，不包含吸盘长度、法兰目标或运动命令。
5. 任务层只通过标准 Topic、Action 和 MoveIt 适配层工作，不再订阅 `Float32MultiArray` 或 `/cmd` 之类的隐式协议。
6. 现场 IP、标定矩阵、工位坐标和模型路径不写入接口定义；现场参数放站点配置，仓库只保留示例。

## 2. 坐标系与 TF 约定

### 2.1 目标 TF 树

```text
base_link
├── tool0
│   └── suction_tip
└── camera_link
    └── camera_color_optical_frame
```

| 坐标系 | 语义 | 所有者 |
| --- | --- | --- |
| `base_link` | 机器人基座坐标系，位姿以机器人基座为参考 | 机器人 URDF / 硬件包 |
| `tool0` | 机械臂法兰坐标系，由机器人运动学给出 | 机器人 URDF |
| `suction_tip` | 吸盘实际接触点（TCP），表示工具几何 | 工具描述 / 站点静态 TF |
| `camera_link` | 相机安装坐标系 | RealSense 驱动 / 站点静态 TF |
| `camera_color_optical_frame` | 彩色相机光学坐标系 | RealSense 驱动 / 标定链路 |

光学坐标系遵守 ROS 相机约定：

- `x` 向右；
- `y` 向下；
- `z` 沿光轴向前。

像素反投影必须在 `camera_color_optical_frame` 中计算，再通过 TF2 变换到目标坐标系。不得默认把光学坐标点当作 `camera_link` 下的点。

### 2.2 标定与工具偏移的唯一归属

- 手眼标定只保存一份；由 `fr_auto_stack_bringup` 以静态 TF 发布 `base_link` 到相机链的变换。
- 视觉节点用图像 `header.stamp` 查询 `base_link <- camera_color_optical_frame`，不在检测算法中硬编码旋转矩阵和平移向量。
- `tool0 -> suction_tip` 由工具描述或静态 TF 发布；任务层根据它对物体顶面位姿计算法兰目标。
- `DetectedObject`、`TrayDetection` 和 `PackingPlan` 中不得加入吸盘长度或法兰偏置。

### 2.3 物体坐标系

箱子、托盘和放置目标统一使用右手系：

- 原点位于物体**顶面中心**；
- `x` 轴沿长边；
- `y` 轴沿短边；
- `z` 轴垂直于顶面并朝外（物体平放时朝上）。

`size` 的三个分量分别是物体沿自身 `x`、`y`、`z` 轴的外形尺寸：

```text
size.x = 长边尺寸
size.y = 短边尺寸
size.z = 高度/厚度
```

因此，一个顶面中心为 `p`、高度为 `h` 的箱体，其底面位于物体局部坐标的 `z = -h`。不要把物体姿态定义成底面中心或几何中心，否则任务层必须在多处以部位为前提做隐式换算。

托盘 `pose` 的 `z = 0` 平面就是托盘顶面。放置规划得到的 `Placement.pose` 是箱子自身的顶面中心位姿；箱子平放在托盘顶面时：

```text
placement.position = tray_pose * [x_tray, y_tray, item_size.z]
placement.orientation = tray_pose.orientation * Rz(0 或 +90°)
```

其中 `x_tray`、`y_tray` 是箱子在托盘顶面投影中心相对托盘原点的偏移。`rotated = true` 表示箱子绕托盘 `+z` 旋转了 `+90°`，使箱子自身 `x` 轴与托盘 `y` 轴平行。

### 2.4 时间与 frame 规则

- `Header.stamp` 表示采集或测量时刻，不能填节点处理完成的时刻代替。
- 消费端用当前时间与 `Header.stamp` 的差值检查数据是否过期。
- `Header.frame_id` 必须非空；`DetectedObjectArray` 中每个对象的 `header.stamp` 与 `header.frame_id` 必须与数组头一致。
- 第一阶段实际链路默认统一发布到 `base_link`；接口保留 `frame_id` 字段，消费端仍应按 `frame_id` 校验或通过 TF2 变换，而不是忽略它。
- 查询 TF 时优先使用图像/消息的时间戳做时间匹配；不能无条件用最新 TF 代替历史时刻 TF。

## 3. 接口清单

第一批只定义实际需要的消息和 Action，不为了“凑齐类型”创建空 Service。

| 类型 | 名称 | 用途 |
| --- | --- | --- |
| Topic | `fr_auto_stack_interfaces/msg/DetectedObjectArray` | 视觉节点发布当前帧有效箱子/目标检测结果 |
| Topic | `fr_auto_stack_interfaces/msg/TrayDetection` | 视觉节点发布当前检测到的托盘顶面与尺寸 |
| 内部数据结构 | `fr_auto_stack_interfaces/msg/PackingPlan` | 排样结果，含成功标志、错误码和 `Placement[]` |
| 内部数据结构 | `fr_auto_stack_interfaces/msg/Placement` | 单个放置目标的位姿与是否旋转 |
| Action | `fr_auto_stack_interfaces/action/RunStackTask` | 任务层唯一公开的长时间搬运/码垛执行入口 |

说明：排样核心按架构设计是纯 Python 库，由任务包在进程内调用，因此第一批不创建 `ComputePacking.srv`。如果后续确实需要独立排样进程或远程查询，再通过新增步骤文档引入 Service，不提前占用接口名。

## 4. 消息定义

### 4.1 `DetectedObject.msg`

```text
std_msgs/Header header
string object_id
string class_name
geometry_msgs/Pose pose
geometry_msgs/Vector3 size
float32 confidence
```

| 字段 | 单位/范围 | 语义 |
| --- | --- | --- |
| `header` | ROS 时间 / frame | 该目标测量时刻和 `pose` 所在坐标系 |
| `object_id` | 字符串 | 在单个检测帧/批次内唯一的临时实例标识；不承诺跨帧持久跟踪 |
| `class_name` | 字符串 | 模型类别名，例如 `carton`；不写死在本接口包中 |
| `pose` | 米 / 四元数 | 通用检测为物体顶面中心位姿，`z` 轴垂直顶面朝外。瓶轴专用话题为瓶轴中心位姿 |
| `size` | 米 | 沿物体自身 `x/y/z` 的尺寸，三个分量必须为有限正数 |
| `confidence` | `[0.0, 1.0]` | 检测置信度 |

约束：

- 只发布有效检测，不发布零位姿、零尺寸或占位目标；
- `pose.orientation` 必须是有效单位四元数，不能把全零四元数当默认值；
- `object_id` 不能当作长期追踪 ID，也不能跨节点重启复用为同一物体身份。

单瓶工位使用 `/vision/bottle_axis`，仍用 `DetectedObjectArray`。`pose.position` 是 `base_link` 下的瓶轴中心，`pose.orientation` 的 `x` 轴沿瓶子水平长轴，长轴方向以 180° 为周期，`z` 轴朝基座上方。`size` 保存估计的长、宽和高。视觉按检测框外局部支撑面或深度前景估计瓶轴，不依赖固定台面高度；检测框贴边、深度前景不足或同时有多个瓶体候选时发布空数组。TF 按图像时间戳查询，任务节点用同一时间戳检查观测时效；预抓重验为可选开关，默认关闭。

### 4.2 `DetectedObjectArray.msg`

```text
std_msgs/Header header
DetectedObject[] objects
```

- `header` 是本帧快照时间与坐标系统。
- 收到有效图像但没有检测到目标时，允许发布空数组（带有效 `header`），让消费端区分“当前帧无目标”和“视觉节点断流”。
- 数组中每个对象的 `header` 必须与数组头一致。

### 4.3 `TrayDetection.msg`

```text
std_msgs/Header header
string tray_id
geometry_msgs/Pose pose
geometry_msgs/Vector3 size
float32 confidence
```

| 字段 | 单位/范围 | 语义 |
| --- | --- | --- |
| `header` | ROS 时间 / frame | 托盘测量时刻和 `pose` 所在坐标系 |
| `tray_id` | 字符串 | 本次检测的托盘实例标识；单托盘场景可为稳定名称 |
| `pose` | 米 / 四元数 | 托盘顶面中心位姿，`x` 沿长边，`y` 沿短边，`z` 朝外 |
| `size` | 米 | 托盘顶面长、宽、厚度/高度；`x >= y > 0`，`z >= 0` |
| `confidence` | `[0.0, 1.0]` | 托盘分割/检测置信度 |

当前不发布“无效托盘”；未检测到托盘时不发送消息，由消费端按最大数据年龄判定无有效托盘。

### 4.4 `Placement.msg`

```text
uint32 index
geometry_msgs/Pose pose
bool rotated
```

| 字段 | 单位/范围 | 语义 |
| --- | --- | --- |
| `index` | 从 0 开始 | 在本次 `PackingPlan.placements` 中的顺序号 |
| `pose` | 米 / 四元数 | 被放置物体的目标顶面中心位姿，坐标系由所属计划头给出 |
| `rotated` | 布尔 | `true` 表示箱子绕托盘 `+z` 旋转 `+90°` |

`PackingPlan` 中 `placements` 的 `index` 必须连续为 `0..N-1`，不得跳号。

### 4.5 `PackingPlan.msg`

```text
std_msgs/Header header
bool success
string error_code
string message
Placement[] placements
```

| 字段 | 语义 |
| --- | --- |
| `header` | 输入托盘观测的采集时间；`frame_id` 为所有 `placements.pose` 的坐标系 |
| `success` | `true` 时 `error_code == "OK"` 且 `placements` 完整有效；`false` 时 `placements` 为空 |
| `error_code` | 稳定机器可读错误码，见第 6 节 |
| `message` | 供人阅读的简要原因，不用于程序分支 |
| `placements` | 放置结果，顺序即执行顺序 |

## 5. Action 定义

### 5.1 `RunStackTask.action`

```text
# Goal
uint32 target_count
bool dry_run
---
# Result
bool success
uint32 placed_count
string error_code
string message
---
# Feedback
string phase
uint32 current_index
uint32 total
float32 progress
```

| 区段 | 字段 | 单位/范围 | 语义 |
| --- | --- | --- | --- |
| Goal | `target_count` | 正整数 | 本次任务要完成的放置数量；第一版仅支持 `1`，其它值返回 `INVALID_GOAL` |
| Goal | `dry_run` | 布尔 | `true` 时只检查数据、规划和可行性，不向机械臂发送运动命令 |
| Result | `success` | 布尔 | 所选择的校验、假执行或真实指令流程完成且无错误时为 `true` |
| Result | `placed_count` | 非负整数 | `dry_run` 为通过校验数，假执行为模拟完成数。当前真实夹爪没有物体确认反馈，真实执行返回 `0`，`message` 记录指令流程结果。 |
| Result | `error_code` | 字符串 | 成功为 `OK`，否则见第 6 节 |
| Result | `message` | 字符串 | 人类可读诊断 |
| Feedback | `phase` | 字符串 | 当前状态机阶段，见 5.2 |
| Feedback | `current_index` | 非负整数 | 当前正在处理的 0 基索引；等待阶段可为 0 |
| Feedback | `total` | 正整数 | 本次任务计划总数，通常等于 `target_count` |
| Feedback | `progress` | `[0.0, 1.0]` | 完成比例，单调不减 |

任务同一时间只能有一个活动目标。步骤 032 的实现中，活动 Goal 存在时新 Goal 在 `goal_callback` 直接返回 `GoalResponse.REJECT`，不打断正在执行的任务，不并发执行运动。默认 `execution_backend=disabled` 时只允许 `dry_run=true`；非 dry-run 返回 `ROBOT_NOT_READY`。

### 5.2 当前阶段名

阶段名采用小写 `snake_case`，以步骤 032 的夹爪任务实现为当前基线：

```text
waiting_for_observations
validating
planning
approaching_above
descending_to_grasp
closing_gripper
lifting
transporting
descending_to_place
opening_gripper
retreating
dry_run_complete
```

旧纸箱/吸盘草案中的 `moving_to_pick`、`descending_to_pick`、`grasping`、
`moving_to_place`、`releasing` 不再作为当前实现阶段；仅保留为历史参考。

反馈规则（步骤 032）：

1. 收到 Goal 后发送 `waiting_for_observations`（`progress=0.0`）；
2. `validating`、`planning` 均从 `progress=0.0` 开始；
3. `dry_run=true` 校验成功后发送 `dry_run_complete`（`progress=1.0`）；
4. 执行路径固定为 8 个阶段：`approaching_above → descending_to_grasp →
   closing_gripper → lifting → transporting → descending_to_place →
   opening_gripper → retreating`；
5. `current_index=0`、`total=1`；进入第 `i` 个执行阶段（0 基）时
   `progress=i/8.0`，`retreating` 完成后发送同阶段 `progress=1.0`；
6. 取消或失败后不再发送后续阶段 Feedback。

步骤 034 加入了 `trajectory_mock` 和 `trajectory_real`。两者在执行前用关节反馈预检完整关节路径，失效时返回明确错误。真实模式使用已加载的站点障碍物和随夹爪移动的瓶体包络。`site_motion_enabled` 默认为关闭。在途取消会等轨迹控制器终态，无法确认时停止接收后续执行请求。客户端收到最终 Result 后应以该 Result 为准。ROS 2 Humble 的 Action 客户端可能先收到服务结果，再收到话题上的最后一条 Feedback。

步骤 037 起，`approaching_above` 和 `transporting` 两段自由空间路径由场景节点的 `/plan_kinematic_path`（`moveit_msgs/srv/GetMotionPlan`）使用 OMPL RRTConnect 避障规划：前者从当前姿态/安全收臂点规划到抓取点上方预抓点，后者从抬升点搬运到放置点上方。`descending_to_grasp`、`lifting`、`descending_to_place` 和 `retreating` 保持确定性笛卡尔直线。OMPL 结果在任务节点内按小关节步长重采样，并逐点校验关节限位、三维工作空间、最低安全高度和 `/check_state_validity` 碰撞；搬运段把瓶体包络附着到 `gripper_tcp` 后一起检查。全部段预检成功后才开始执行。工位按基座系有符号高度和三维活动半径校验。`place_position_m`、`place_orientation_rpy_deg` 定义独立的松爪位姿，RPY 按固定轴 XYZ 和度解释。默认按首帧观测直接完成下降、抓取、搬运和放置，不在预抓点停等新帧；显式设置 `require_pregrasp_recheck: true` 时才会在预抓点等待新观测，缺帧或漂移时以 `INVALID_OBSERVATION` 终止并停在预抓点。`dry_run` 校验几何和轨迹，不调用夹爪、也不需要轨迹控制器可用。

真实夹爪由硬件插件通过厂商服务接收 `PulseToolDO(通道,请求毫秒)`。驱动先清零，给选定方向上电，随后清零并回读两路输出。无法确认清零时锁定工具服务，任务停止并要求现场复核。脉冲确认后还有独立的机械稳定等待。放置成功仍需实物反馈或现场确认。

## 6. 错误码

错误码为稳定字符串，不依赖展示文本：

| 错误码 | 含义 |
| --- | --- |
| `OK` | 成功 |
| `INVALID_GOAL` | 目标参数非法 |
| `STALE_DETECTION` | 检测/托盘数据超过允许年龄 |
| `NO_OBJECTS` | 当前没有可用目标 |
| `NO_TRAY` | 当前没有可用托盘 |
| `PACKING_FAILED` | 尺寸或间距导致无法排样 |
| `WORKSPACE_VIOLATION` | 目标超出工作空间/安全限制 |
| `INVALID_OBSERVATION` | 检测消息字段、Header、frame、类别、置信度或时间戳等视觉观测校验失败，但不属于 `NO_OBJECTS`、`STALE_DETECTION`、`WORKSPACE_VIOLATION` 的情况 |
| `ROBOT_NOT_READY` | 关节状态、控制器或硬件未就绪 |
| `PLANNING_FAILED` | MoveIt 规划失败 |
| `EXECUTION_FAILED` | 规划执行失败 |
| `CANCELLED` | 任务被取消 |
| `TIMEOUT` | 等待数据或执行超时 |
| `INTERNAL_ERROR` | 未归类的内部异常 |

## 7. Topic 和 QoS 初步约定

| 接口 | 命名 | QoS 初步建议 |
| --- | --- | --- |
| 箱子/目标检测结果 | `/vision/detected_objects` | `Reliable`、`KeepLast(1)`、`Volatile` |
| 托盘检测结果 | `/vision/tray` | `Reliable`、`KeepLast(1)`、`Volatile` |
| 任务执行 | `/task/run_stack_task` | ROS 2 Action 标准 QoS |

选择 `KeepLast(1)` 是因为这些消息发布的是“当前最新感知结果”，旧帧积压没有执行价值；任务层必须结合 `header.stamp` 判断数据是否过期。实际实现时如果与相机输入 QoS 组合需要调整，必须在视觉包步骤文档中记录兼容性验证。

## 8. 变换计算示例

这是一个**合成示例**，不来自现场标定，也不应写入部署配置。

假设托盘顶面在 `base_link` 下为：

```text
tray.position    = (0.60, 0.00, 0.80) m
tray.orientation = (0, 0, 0, 1)
tray.size        = (0.80, 0.60, 0.02) m
```

箱子尺寸为 `(0.355, 0.300, 0.260) m`，间距 `0.020 m`，放 2 个。沿托盘 `x` 方向排一行时：

```text
offset_x = (0.80 - (2*0.355 + 0.020)) / 2 = 0.035 m
center_x0 = 0.035 + 0.355/2 = 0.2125 m
center_x1 = 0.035 + 0.355 + 0.020 + 0.355/2 = 0.5875 m
center_y  = 0.60/2 = 0.300 m
```

按“物体顶面中心”约定，箱子顶面比托盘顶面高一个箱高 `0.260 m`，因此两个放置位姿的位置为：

```text
placement[0].position = (0.8125, 0.3000, 1.0600) m
placement[1].position = (1.1875, 0.3000, 1.0600) m
```

两者 `orientation = (0, 0, 0, 1)`，`rotated = false`。此时箱底位于 `z = 0.80 m`，正好接触托盘顶面。若 `rotated = true`，朝向应为绕 `base_link` 的 `+z` 轴旋转 `+90°` 的四元数 `(0, 0, 0.7071068, 0.7071068)`。

## 9. 接口变更规则

- 阶段 1 内允许为修正语义而调整 v0.1，但必须先改本文件、对应步骤文档，再改 `.msg/.action`，重新构建并回填证据。
- 进入任务包实现后，破坏性字段变更必须升级接口版本并在总纲记录迁移方式。
- 禁止在消息中重新引入 `Float32MultiArray` 目标、`/cmd` 整数完成信号、硬编码标定矩阵或现场 IP。
