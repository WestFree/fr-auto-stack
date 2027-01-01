# FR Auto Stack ROS 2 重构文档

> 状态：方案切换（2026-12-26）：放弃纸箱/吸盘，改为 eye-in-hand 相机 + 夹爪抓小物体；步骤 024 完成 `bottle` 模型训练，步骤 025 完成相机系三维定位验收，步骤 027 完成夹爪任务离线状态机与假硬件验证，步骤 029 补充当前夹爪版 URDF 代理模型，步骤 030 完成 eye-in-hand TF 工具链发布与离线链路验收，步骤 031 完成视觉单瓶快照到夹爪目标的离线与假硬件闭环，步骤 032 完成任务节点、`RunStackTask` Action 与隔离 fake/dry-run 验收
> 新工作区：`{{REPO_ROOT}}`  
> 旧代码参考：`{{LEGACY_WORKSPACE}}/fr_auto_stack_backup`  
> 旧代码状态：已知曾在真机启动运行，摄像头识别链路工作正常；旧运行机 `{{LEGACY_PC_HOME}}` 已于 2026-12-19 确认不可用，本地备份只作只读参考  
> 旧运行时机器：`{{LEGACY_PC_HOME}}`（已确认不可用）；当前开发机 `WORKSTATION` 为唯一可操作环境，控制器可通过 `eno1` 直连  
> 开发方式：从零构建新工程；旧代码只作为行为基线和对照样本；默认由项目负责人操作，阶段 0 只读诊断经授权可由助手执行  
> 文档规则：每个可验收步骤先写步骤文档，再执行，完成后回填结果  
> 当前步骤：步骤 032 已完成 `/vision/detected_objects` 订阅、`/task/run_stack_task` Action 任务节点、dry-run 与进程内 fake 8 阶段执行、取消/超时/并发 Goal 拒绝的隔离验收；因真机暂时不可用，下一步实现 `FollowJointTrajectory` / `ros2_control` 运动适配器与 `mock_components` 完整 launch 回归；步骤 026 的夹爪安装角、有效开口和开合时序仍待真机实测
> 目标环境：ROS 2 Humble  
> 最近更新：2026-12-26

## 1. 文档目的

这份文档是新工程的长期记录，不只用于列待办事项。后续每个阶段都应在开始前补充目标，在完成后补充结果、验证证据、遇到的问题和下一步决定。

记录时区分三类信息：

- **已验证事实**：直接来自源码、配置、日志或运行结果。
- **已确定决策**：双方明确采用的设计选择。
- **待验证假设 / 开放问题**：尚未通过代码或运行验证的内容。

旧工程保持只读，作为行为对照和回滚依据。新代码只写在 `fr_auto_stack/` 中，避免重构过程中破坏当前可运行版本。

### 1.1 权威来源与防漂移规则

为避免凭印象补全、把猜测当成现状或偏离既定路线，后续遵守以下规则：

1. `docs/REFACTORING.md` 是总纲，记录范围、目标、包边界、长期路线、决策和阶段状态。
2. `docs/steps/` 保存具体步骤文档。每个可执行动作必须先写入当前步骤文档；未写入步骤文档的命令、代码和参数不执行。
3. 关于旧代码的结论必须有明确来源：源码路径和行号、配置文件路径，或实际命令输出。不能根据文件名或经验猜测其行为。
4. 尚未验证的内容必须标注为“待确认”或“假设”，并写出验证方式，不能直接当作设计事实。
5. 如果总纲、步骤文档和口头讨论出现冲突，先停下来核对并更新文档；未确认前不继续操作。
6. 步骤文档执行前状态为“待执行”，验收后回填实际结果并改为“已完成”；发现路线变化时同步更新决策记录。
7. 不因已经创建了某个包或文件就坚持继续；先判断当前步骤的验收是否仍成立。

## 2. 重构目标与非目标

### 2.1 目标

1. 把当前真机版本视为已知可运行基线，重构期间保持其识别和运动行为可对照、可回退。
2. 在新工作区从零构建第一方代码，不复制旧工程的结构、包边界和脚本组织方式。
3. 按职责划分为清晰、可独立构建和测试的 ROS 2 包。
4. 用有类型的消息、服务和 Action 表达接口，不再用无字段名的数组和暗号式整数通信。
5. 建立统一、可验证的坐标变换和物体位姿约定。
6. 让视觉、排样、任务执行和硬件控制可以分别测试。
7. 机器人的 SDK/RPC 连接只有一个所有者，启动和退出遵循 ROS 2 生命周期。
8. 参数、标定、模型路径和启动组合可配置、可复现，不依赖个人绝对路径。
9. 先通过旧版对照、离线数据和仿真验证，再逐项接入真机。
10. 形成边界清楚、许可证合规、可公开构建和复现的开源仓库。

### 2.2 非目标

- 不重写 YOLO、MoveIt、`pymoveit2`、Fairino SDK 或 RealSense 驱动。
- 不在重构同时追求检测精度提升或运动速度优化。
- 不把手眼标定和检测算法重写混在一起；旧标定失效后，将重新标定作为独立可验收步骤，再接入唯一静态 TF。
- 不一开始引入 MoveIt Task Constructor；当前流程优先用简单、可观察的任务状态机实现。
- 不为每个节点或每种机器人型号建立一个包，避免过度拆分。
- 不在未完成离线和仿真验证前直接让新代码接管真机。

## 3. 当前系统盘点

### 3.1 旧工程目录与包

旧工程位于 `fr_auto_stack_backup1/fr_auto_stack_backup`，没有根级 Git，内部同时存在 `build/`、`install/`、`log/`、压缩包、重复源码和 `__pycache__`。

当前发现的主要包：

| 当前路径 / 包 | 实际职责 | 主要问题 |
| --- | --- | --- |
| `src/fa_py_moveit_test/src/pymoveit2` | MoveIt Python 接口，同时托管业务脚本 | 第三方包被业务代码污染；`camera.py`、`New1.py`、`verify_pipeline.py` 被当作该包程序安装 |
| `src/camera_driver` | 箱子检测、托盘检测、手眼计算 | 不是 ROS 包；存在与 `pymoveit2/examples` 同名的不同副本；含硬编码路径和标定矩阵 |
| `src/fairino_test/src/fairino_hardware` | ros2_control 硬件接口、命令服务、状态广播 | 两种机器人访问方式放在同一包，都会占用控制器连接 |
| `src/fairino_test/src/fairino_msgs` | Fairino 非实时状态和远程命令接口 | 偏硬件诊断，不应直接充当上层业务接口 |
| `src/fairino_test/src/fairino_description` | URDF、网格和 RViz 资源 | 需要保留，但应明确来源和版本 |
| `src/fairino_test/src/fairino*_v6_moveit2_config` | 7 套 MoveIt 配置 | 有多份近似配置；需要确认实际启用的型号 |
| `src/fairino_test/src/fairino_robot/fairino_mtc_demo` | MTC 示例 | 任务和场景写死，仅适合作为参考示例 |
| `src/fairino_test/src/frcobot_ros2` | Fairino 上游资料的多个版本和压缩包 | 存在多个版本目录与压缩包，需要确定唯一来源 |

许可证现状也需要在阶段 0 核实：仓库里目前只有 `pymoveit2` 带有明确的 BSD 3-Clause 许可证文件，多套 MoveIt 配置声明为 BSD；`fairino_hardware`、`fairino_description`、`fairino_msgs`、`fairino_mtc_demo` 的 `package.xml` 仍写着 `TODO: License declaration`。Fairino SDK 二进制库、上游 `frcobot_ros2`、机器人网格模型和 YOLO 权重的再分发条件不能由业务代码的许可证代替。

### 3.2 当前主要运行链路

从代码注释和启动脚本可以还原出以下链路，均需在阶段 0 用实际运行记录进一步确认：

```text
箱子识别链路
RealSense 图像/深度/内参
  -> camera.py（检测、手眼变换、平滑、GUI、加吸盘偏置）
  -> /goal_position (Float32MultiArray[7])
  -> pose_goal_node.py 或 verify_pipeline.py
  -> MoveIt 规划与执行
  -> ros2_control
  -> fairino_hardware
  -> Fairino RPC

托盘排样链路
真实相机输入
  -> New1.py（托盘分割、角点、尺寸、排样、GUI）
  -> /goal_position
  -> /cmd 完成信号

标定链路
相机 + arm_control 子进程
  -> biaoding.py
  -> 人工复制 manual_R / manual_T 到各个脚本
```

### 3.3 已验证的架构问题

#### 1. 第三方包与业务代码混合

`src/fa_py_moveit_test/src/pymoveit2/CMakeLists.txt:11` 将业务脚本加入 `pymoveit2` 的安装列表。业务代码无法独立发布、测试和版本管理，上游更新也会变得困难。

#### 2. 单个节点承担过多职责

`examples/camera.py` 同时负责：

- 订阅彩色图、深度图和相机内参；
- 加载 YOLO 模型；
- 检测目标并计算深度；
- 手眼坐标变换；
- 目标平滑；
- 吸盘偏置；
- 调试图像和交互式 GUI；
- 发布机械臂目标。

视觉节点因此同时知道相机、标定、末端工具和机器人控制语义，任何一处变化都可能影响其他部分。

#### 3. 视觉输出混入末端几何

`examples/camera.py:342` 将箱顶坐标加上 `suction_offset_z` 后作为“法兰目标”发布。视觉本应输出物体位姿；吸盘长度属于末端工具描述，应由 URDF/TF 或任务执行层处理。

#### 4. 同类脚本存在不等价副本

`src/camera_driver/camera.py` 和 `src/fa_py_moveit_test/src/pymoveit2/examples/camera.py` 路径不同、内容不同，且对输出坐标的 z 处理不同。当前无法仅凭文件名判断哪一份是正式版本，必须在阶段 0 根据运行记录、修改时间和参数确认唯一基线。

#### 5. 接口没有类型和坐标语义

`/goal_position` 使用 `Float32MultiArray`，位置、四元数顺序和单位只存在于实现者的约定中；消息没有 `Header`、时间戳和 `frame_id`，也没有字段名。`/cmd` 使用一个 `Int32` 同时表示命令或完成事件，缺少身份、关联和错误信息，无法判断消息是否过期、对应哪个任务。

#### 6. 运动入口不可靠且可能并发

`examples/pose_goal_node.py:82` 订阅 `goal_position`，`:101` 对每条消息新建一个线程执行运动，`:169` 在完成后调用 `rclpy.shutdown()`。因此它：

- 没有单一活动任务和队列语义；
- 没有标准反馈、取消和结果；
- 连续收到消息时可能并发调用运动接口；
- 会因一次运动结束而结束整个节点进程。

#### 7. 机器人设备没有唯一所有者

`fairino_hardware` 是 ros2_control 硬件接口，`command_server_node.cpp` 又启动了 `fr_command_server` 和 `fr_state_brodcast`。两者都可能连接同一个 Fairino 控制器。`biaoding.py` 还直接启动外部 `arm_control`，并要求先停止 MoveIt。

旧问题日志已经记录过 RPC 端口占用、残留伺服状态、过期 `joint_states` 和意外运动。后续必须明确规定：**只有 ros2_control 硬件接口可以拥有写控制器的 RPC 连接**。

#### 8. 配置、路径和环境不可复现

现有代码中存在 `{{LEGACY_PC_HOME}}`、绝对模型路径、内嵌的旋转矩阵和平移向量、固定控制点、硬编码 IP，以及依赖 conda 环境启动某些节点的脚本。部分 Python 包也没有在 `package.xml` 中声明依赖。

#### 9. 生命周期依赖 shell 强制管理

`verify_all.sh:17` 写死了多个外部工作区路径，`:27` 通过进程名匹配发送 `TERM` 和 `KILL`，中间依赖固定 `sleep`。这说明进程启动顺序、就绪判断和退出收尾没有通过 ROS 2 launch 和控制器生命周期表达。

### 3.4 已有的机械臂状态来源

旧代码已经提供机械臂状态，而且至少有两套并行来源：

1. **ros2_control / `/joint_states` 链路**
   - `fairino_hardware_interface.cpp:210` 通过 `GetActualJointPosDegree()` 读取六个关节的当前位置，并转换为弧度写入状态接口。
   - `fairino_hardware_interface.cpp:69` 导出六个 `position` 状态接口。
   - `joint_state_broadcaster` 根据这些接口发布标准 `/joint_states`，供 MoveIt、TF 和任务节点使用。
2. **`ros2_cmd_server` 的 `RobotNonrtState` 链路**
   - `command_server_node.cpp:13` 创建 `fr_state_brodcast` 节点。
   - `command_server.cpp:2596` 发布 `nonrt_state_data`，消息类型为 `fairino_msgs/msg/RobotNonrtState`。
   - 消息中包含关节位置、关节扭矩、笛卡尔位姿、法兰位姿、机器人模式、主/子错误码、急停状态、运动完成标志等大量字段。

此外，`pymoveit2` 在节点内部缓存 `joint_state`，`verify_pipeline.py` 会等待 `/joint_states` 首次到达，`biaoding.py` 曾同时订阅 `RobotNonrtState` 和 `/joint_states`。

现有问题不是缺少状态数据，而是：

- 两套来源来自不同连接和不同数据路径，可能不同步；同时保留两个连接还会争用控制器端口。
- `fairino_hardware_interface` 当前只导出关节位置，没有通过同一连接统一提供使能、模式、急停、故障码和运动状态。
- `biaoding.py:401` 的注释明确指出 `nonrt_state_data` 曾因解析脆弱而被弃用，说明其可靠性不能直接假定。
- 状态消息不等于状态管理：当前没有统一的“连接中、已使能、空闲、执行中、故障、急停”状态机，各节点通过首次收到 `/joint_states`、等待超时或进程状态间接判断。
- 运行状态、任务状态和静态配置是三个不同概念。`/joint_states` 不能回答使用哪份标定或哪个模型版本；任务阶段也不应混入硬件状态消息。

建议在真机接入阶段统一为：

- `/joint_states` 只负责运动学反馈，数据由 `fairino_hardware` 拥有的 ros2_control 链路产生。
- `fairino_hardware` 在同一连接和读取周期中发布有类型的机器人状态/诊断信息，明确包含时间戳、连接状态、使能状态、模式、急停、错误码和运动状态。
- 任务节点只消费一个权威的机器人状态来源，并维护独立的任务状态机。
- `ros2_cmd_server` 仅作为离线诊断工具，不参与正常控制链路。

## 4. 目标架构

### 4.1 目标工作区

```text
fr_auto_stack/
├── docs/
│   └── REFACTORING.md
├── src/
│   ├── fr_auto_stack_interfaces/
│   ├── fr_auto_stack_vision/
│   ├── fr_auto_stack_packing/
│   ├── fr_auto_stack_calibration/
│   ├── fr_auto_stack_task/
│   ├── fr_auto_stack_bringup/
│   ├── fairino_description/          # 保留并确认来源
│   ├── fairino_hardware/             # 仅保留硬件接口
│   ├── fairino5_v6_moveit2_config/   # 实际使用的配置
│   └── third_party/                  # 第三方源码或引用说明
└── README.md
```

包会按阶段逐步创建，不会一次性建立所有空包。

### 4.2 包职责与依赖方向

| 包 | 职责 | 不应该负责 |
| --- | --- | --- |
| `fr_auto_stack_interfaces` | 业务 msg / srv / action 定义 | 节点实现、硬件驱动 |
| `fr_auto_stack_vision` | 图像订阅、目标检测、3D 定位、TF 变换、发布 `class_name`/位姿/尺寸/置信度 | MoveIt、吸盘偏置、夹爪偏置、工具选择策略、任务状态机 |
| `fr_auto_stack_packing` | 排样、尺寸校验、摆放位姿生成；核心为纯 Python | 相机订阅、机器人控制 |
| `fr_auto_stack_calibration` | Charuco 手眼样本采集、离线求解、残差与方向校验 | 运行时检测、机械臂运动控制、吸盘偏置 |
| `fr_auto_stack_task` | 任务状态机、工具描述与选择策略、MoveIt 调用、单任务执行、取消与错误处理 | 模型推理、原始 SDK 连接 |
| `fr_auto_stack_bringup` | launch、YAML、站点标定静态 TF、进程组合 | 业务算法实现、机械臂运动 |
| `fairino_hardware` | ros2_control 生命周期和控制器通信 | 上层任务逻辑、额外 SDK 连接 |

依赖方向：

```text
fr_auto_stack_bringup
├── fr_auto_stack_vision ──> fr_auto_stack_interfaces
├── fr_auto_stack_task ────> fr_auto_stack_interfaces
│                         └> fr_auto_stack_packing
├── fairino5_v6_moveit2_config
├── fairino_hardware
└── realsense2_camera
```

`pymoveit2` 作为第三方库被任务包使用，不再存放业务节点。`fr_auto_stack_packing` 不依赖 `rclpy`，可脱离 ROS 单独测试。

### 4.3 坐标系与位姿约定

阶段 1 必须把以下内容写成明确的接口约定，并在代码和 RViz 中验证：

- `base_link`：机械臂基座坐标系。
- `camera_link` / `camera_color_optical_frame`：区分相机安装坐标系与光轴坐标系。当前像素反投影公式得到的是光学坐标系下的点，不能默认把它当作普通 `camera_link`。
- `tool0`：机械臂法兰坐标系。
- `suction_tip`：吸盘实际接触点，作为吸盘工具中心点（TCP）。
- `gripper_tcp`：夹爪夹持中心点（后续步骤定义）；吸盘与夹爪各自维护独立工具变换，不能共用一个 TCP。
- 手眼标定结果只保存一份，作为 `base_link` 到相机坐标系的静态 TF 配置，由 bringup 发布。
- 同一份 `T_base_camera` 由吸盘和夹爪共用：只要相机、机械臂基座以及二者安装关系未变，更换末端工具不需要重新做手眼标定；但每套工具必须分别定义并验证自己的 `T_flange_tool`。
- 视觉输出的物体位姿不包含吸盘或夹爪偏置。任务层根据物体位姿、所选工具 TCP 和工具策略计算法兰目标。

物体姿态草案：

- 箱子或托盘的原点位于顶面中心；
- `x` 轴沿长边，`y` 轴沿短边，`z` 轴垂直顶面朝外；
- `size` 使用米，顺序明确为 `[x, y, z]`；
- 所有位姿使用 `geometry_msgs/Pose`，位置为米，四元数遵守 ROS 标准字段；
- 每条检测带 `std_msgs/Header`，明确时间戳和数据所在坐标系。

这些约定需在阶段 1 与现有算法结果逐项核对后再定稿。

### 4.4 接口草案

接口名称和字段在阶段 1 最终确认，下面是设计方向，不是已经冻结的定义。

```text
DetectedObject.msg
  std_msgs/Header header
  string object_id
  string class_name
  geometry_msgs/Pose pose
  geometry_msgs/Vector3 size
  float32 confidence
```

`class_name` 用于表达多类别检测结果（例如第一版 `carton`，后续新增 `small_object` 占位类）；视觉消息不携带“应该用吸盘还是夹爪执行”的字段，工具选择属于任务层策略。

```text
DetectedObjectArray.msg
  std_msgs/Header header
  DetectedObject[] objects
```

```text
RunStackTask.action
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

通信类型的选择原则：

- 状态和传感数据：Topic。
- 需要立即返回结果的查询：Service。
- 可能耗时、需要反馈和取消的操作：Action。
- 不再使用 Topic 直接触发机械臂运动，也不使用 `/cmd` 这类无上下文的完成信号。

### 4.5 开源发布边界

开源不是把旧目录整体上传，而是先划分哪些文件可以公开、以什么许可证公开、哪些由使用者自行安装。

| 内容 | 建议处理方式 |
| --- | --- |
| 新写的业务代码（接口、视觉、排样、任务、bringup） | 作为第一方代码公开；阶段 0 确定统一许可证，ROS 2 生态可优先评估 Apache-2.0，但需确认无冲突 |
| `pymoveit2` | 保持 BSD 3-Clause，保留原作者版权和 LICENSE；优先通过上游依赖引入 |
| `fairino_hardware`、`fairino_description`、MoveIt 配置、网格模型 | 先核对来源与权属；保留原许可证，不能仅因复制进仓库就改成本项目许可证 |
| Fairino SDK 和 `libfairino.so` | 默认不假定可再分发；许可证允许才可携带二进制，否则提供安装说明和版本检查，由使用者从官方渠道获取 |
| YOLO 模型权重 | 权重单列版本、校验和、模型卡和许可；先确认权重来源、训练数据权利以及 Ultralytics 版本对应的许可义务 |
| 现场标定、IP、工位坐标、抓取参数 | 仓库只提供 `example` 模板；真实部署配置放在不入库的站点配置层 |
| 日志、`.claude`、`.vscode`、本地数据库、备份压缩包 | 不进入公开仓库；新仓库使用全新的 Git 历史 |

开源许可证需要重点核对两类兼容性：

- Fairino SDK、机器人模型和上游包的许可证是否允许再分发及修改后发布。
- Ultralytics YOLO 代码和权重的许可证是否与本项目选择的许可证兼容；该项不能只凭“模型文件已在本地”判断。

公开仓库的最低要求：

- 根目录有明确的项目 `LICENSE`、第三方声明和依赖安装说明；
- 新仓库没有密钥、个人路径、内网地址、旧日志和无关的 IDE 配置；
- 离线的公开示例可以构建；真机运行说明不依赖作者机器上的隐藏文件；
- 模型和专有 SDK 的获取方式合法、可验证，并有版本与校验信息。

### 4.6 学习和开发方式

项目采用标准 ROS 2 工具链和循序渐进的实现方式，沿用此前学习的 ROS 2 项目流程，但使用本项目的包职责和接口，不照搬教学示例或旧工程中的脚本结构。

- 创建包：使用 `ros2 pkg create`，根据包类型选择 `ament_python` 或 `ament_cmake`。
- 构建与加载：使用 `colcon build` 和 `source install/setup.bash`。
- 运行和观察：使用 `ros2 run`、`ros2 launch`、`ros2 node`、`ros2 topic`、`ros2 service`、`ros2 action`、`ros2 interface show` 等标准命令。
- 编写节点：Python 使用 `rclpy`，需要 C++ 或 ros2_control 插件时使用 `rclcpp`。
- 工程约束：不引入不必要的重型框架；每创建一个包就完成最小构建和验收，再进入下一包。
- 许可证：每个新包创建时通过 `--license Apache-2.0` 写入标识，但第一方代码的最终许可证选择和第三方许可证审计仍在阶段 0 确认。

## 5. 总体实施顺序

大方向采用：

**准备与基线 → 接口与坐标系 → 感知 → 算法 → 任务 → 启动与仿真 → 真机接入 → 清理验收**

原始设想的“接口、感知、算法、任务、启动”是正确的，但还需要第 0 阶段确定基线和约束，以及最后的仿真、真机和安全验收。感知中的几何计算可以作为感知包内部模块先写单元测试；排样算法仍独立成包。任务层在接入真机前，先用假数据和模拟运动验证。

### 阶段总览

| 阶段 | 目标 | 主要产物 | 验收方式 | 状态 |
| --- | --- | --- | --- | --- |
| 0 | 准备与基线 | 工作区、约束、基线清单、开放问题 | 目录清晰、来源和基线可追溯 | 进行中 |
| 1 | 接口与坐标系 | `fr_auto_stack_interfaces`、接口与 TF 文档 | 接口可编译、字段和坐标约定无歧义 | 已完成 |
| 2 | 感知 | 视觉节点、模型参数、多类别扩展、TF2 输出 | 离线图像/rosbag 可稳定输出检测结果 | 进行中 |
| 3 | 算法 | 纯 Python 排样包及几何测试 | 单元测试覆盖边界与异常 | 已完成 |
| 4 | 任务 | Action 服务、状态机、单/双工具策略、MoveIt 适配层 | 模拟环境完成、取消、超时、工具选择和错误用例 | 未开始 |
| 5 | 启动与仿真 | bringup、YAML、仿真 launch | 一条命令启动/退出，无残留进程 | 未开始 |
| 6 | 真机接入 | 唯一硬件所有者、生命周期与安全检查 | 人工监护下低速验证通过 | 未开始 |
| 7 | 清理验收 | 删除旧链、迁移文档、回归记录 | 新流程可复现且旧流程已归档 | 未开始 |

## 6. 分阶段详细步骤

### 阶段 0：准备与基线

**目标**：在改代码前确定“以什么为基准”“哪些行为绝对不能变”和“哪些内容可以开源”。

**任务**：

1. 旧运行机 `{{LEGACY_PC_HOME}}` 已确认不可用，不再等待该机器的运行态信息：
   - 将旧机器的实际启动命令、`ros2 pkg prefix`、运行节点和权重映射标记为“无法确认”；
   - 本地备份只作只读参考，不把其中的绝对路径或 `install/` 当作旧运行证据；
   - 用新电脑 `WORKSTATION` 的可复现只读盘点、控制器 Web UI 信息（FR5、V3.9.7）和后续受控验证建立替代基线。
2. 在不改变真机行为的前提下采集基线：
   - 记录箱子识别输出的像素、深度、基座位姿随时间的变化；
   - 记录托盘角点、尺寸、排样结果和失败案例；
   - 条件允许时用 rosbag2 录制相机、TF、`/joint_states`、识别输出和状态话题；
   - 记录一组代表性场景和允许误差，作为后续新旧版本对照。
3. 完成开源合规盘点：
   - 列出每个目录的来源、作者、许可证和是否允许再分发；
   - 区分第一方代码、第三方源码、机器人模型、SDK 二进制、模型权重和部署数据；
   - 第一方代码选择统一许可证；第三方内容保留原许可证和声明；
   - 对权重、数据集和 Fairino SDK 的公开方式作出明确决定。
4. 清理公开发布风险：
   - 列出所有绝对路径、内网 IP、账户名、标定值和现场参数；
   - 将“代码默认值”和“现场部署配置”分开；
   - 计划新建 Git 历史，不把旧备份、日志和 IDE 数据库带进去；
   - 后续使用密钥扫描工具检查待公开内容。
5. 记录当前环境：
   - Ubuntu 和 ROS 2 版本；
   - 相机、MoveIt、`realsense2_camera` 所在工作区；
   - Python、PyTorch、Ultralytics、OpenCV、NumPy 版本；
   - 当前实际启动命令和已知注意事项。
6. 建立新工作区约定：
   - 新代码只进入 `fr_auto_stack/src`；
   - 旧备份只读；
   - 后续建立根级 Git 和 `.gitignore`；
   - 不提交 `build/install/log`、缓存、压缩包和 IDE 数据库。
7. 标记已知危险点：RPC 占用、残留伺服状态、过期关节状态、硬编码坐标、进程清理和缺少急停保护。

**产物**：

- 旧运行态不可得事实清单、本地备份盘点，以及新电脑/控制器可验证基线；
- 开源来源与许可证清单、第一方许可证决定；
- 站点配置模板和不得公开的文件清单；
- 根级 Git 仓库与忽略规则；
- 正式模型、权重和第三方代码的来源记录；
- 本阶段确认的开放问题结论。

**验收标准**：

- 任何人能说清楚哪些旧运行态事实已无法确认、当前基线来自哪些文件和实测输出；
- 箱子识别和托盘排样均有可对照的基线记录；
- 任何准备公开的文件都能回答“谁写的、什么许可证、能否公开”；
- 新目录内不混入旧构建产物；
- 不依赖口头记忆就能找到模型、标定和启动命令；
- 后续每一阶段都有可对比的输入或结果。

**本阶段学习点**：ROS 2 工作区结构、包发现与安装覆盖关系、外部依赖边界、版本与可复现性、实验基线、开源许可证和发布卫生。

### 阶段 1：接口与坐标系

**目标**：先固定模块之间“怎么说话”，避免后续每个节点各自发明格式。

**任务**：

1. 创建 `fr_auto_stack_interfaces`，建立最小 msg / srv / action 集合。
2. 定义箱子、托盘、检测结果、排样结果和任务动作的字段；字段要包含时间戳和坐标系。
3. 明确 TF 树、物体姿态原点、轴方向、单位和 TCP 偏移的归属。
4. 明确 Topic、Service、Action 各自的使用场景和 QoS 初步约定。
5. 编写接口说明和示例数据，确定哪些接口属于稳定契约，哪些允许在阶段内调整。
6. 只构建接口包并检查生成代码，不实现业务节点。

**产物**：

- 可编译的接口包；
- 接口说明与坐标约定文档；
- 一份手算或绘图确认的坐标变换示例。

**验收标准**：

- `colcon build --packages-select fr_auto_stack_interfaces` 通过；
- `ros2 interface show` 能看到字段、单位和语义；
- 任意一个位姿都能回答：在哪个坐标系、原点在哪里、朝向是什么、哪一帧采集；
- 视觉和任务层不再依赖数组下标约定。

**本阶段学习点**：ROS 2 IDL、`ament_cmake` 接口包、消息/服务/Action 差异、TF 约定、接口版本意识。

### 阶段 2：感知

**目标**：建立只输出“物体感知结果”的独立视觉包。

**任务**：

1. 创建 `fr_auto_stack_vision`，先选一条最小链路：相机输入 → 单类目标检测 → 3D 点/位姿 → 带 Header 的检测消息。
2. 将图像订阅从检测逻辑中拆开，分别测试数据接收、内参就绪和检测计算。
3. 将模型路径、类别、置信度、输入话题、输出话题、坐标系全部参数化。
4. 用 TF2 查询相机到基座的变换，把标定矩阵从代码迁移到配置/静态 TF。
5. 使用 `camera_color_optical_frame` 进行像素反投影，避免把光学坐标系误当成普通相机连杆坐标系。
6. 移除视觉节点中的吸盘偏置、机器人目标和运动触发。
7. 将调试画图与 GUI 放到可选调试工具；核心检测节点默认不使用 GUI。
8. 增加离线测试：合成深度、无效深度、目标缺失、置信度阈值、坐标变换和输出字段检查。
9. 步骤 016 完成后，按步骤 017 的规划扩展为多类别模型；保留现有 `carton` 模型作为基线，不把类别名当作工具动作，也不让视觉节点决定吸或抓。

**产物**：

- 可单独启动的视觉节点；
- 参数化配置和模型资源定位方式；
- 离线图像或 rosbag 回放测试。

**验收标准**：

- 不启动 MoveIt 也能运行视觉节点；
- 输出消息包含正确时间戳、`frame_id`、位姿、尺寸和置信度；
- 同一份回放数据重复运行得到稳定结果；
- 相机缺失、内参收到前、图中无目标时不会发布伪目标或崩溃；
- 修改标定不需要修改检测算法。

**本阶段学习点**：`rclpy` 节点、QoS、参数、TF2、时间戳、图像与深度消息、模型资源放置、离线回放测试。

### 阶段 3：算法

**目标**：将纯计算逻辑从 ROS 节点中独立出来，做到无需机器人即可验证。

**任务**：

1. 创建 `fr_auto_stack_packing`，核心模块不导入 `rclpy`。
2. 将托盘尺寸理解、网格排样、间距、边界检查和失败条件迁移到明确的数据结构中。
3. 若几何计算尚未抽出，将位姿变换、角点排序和尺寸计算整理为可测试函数。
4. 为正常排样、放不下、箱体尺寸非法、托盘尺寸不合理、旋转方向等场景建立测试。
5. 确认“算法失败”和“相机没检测到”返回不同的错误语义。

**产物**：

- 纯 Python 算法库；
- 单元测试；
- 必要的示例输入输出。

**验收标准**：

- 测试不依赖 ROS、相机或机器人；
- 每次相同输入得到相同排样；
- 错误输入有明确结果，不会返回部分无效目标；
- 后续任务节点可以直接调用，无需复制公式。

**本阶段学习点**：ROS 包与纯 Python 模块的边界、依赖注入、单元测试、数值和边界条件。

### 阶段 4：任务

**目标**：建立唯一的业务执行入口，把感知和运动连接成可靠的状态机。

**任务**：

1. 创建 `fr_auto_stack_task`，实现动作服务，例如 `RunStackTask`。
2. 定义清晰阶段：等待数据、检查有效检测、生成放置点、规划接近、下降、吸取、抬升、搬运、放置、回撤、完成。
3. 同一时间只允许一个活动任务；新目标按拒绝或替换策略处理，不能并发启动运动。
4. 使用 Action 反馈阶段、当前索引和进度，支持取消和超时。
5. 增加任务开始前检查：关节状态是否存在且未过期、检测结果是否过期、目标是否在工作空间、控制器是否就绪。
6. 用 MoveIt 适配层封装规划执行；不要直接把 `pymoveit2` 细节散落在状态机各处。
7. 吸盘 TCP 由 `suction_tip` 坐标系或工具描述提供，任务层计算最终法兰目标。
8. 先在模拟 MoveIt/假硬件上测试正常、取消、超时、无目标、无效关节状态等场景。
9. 按步骤 017 增加工具策略层：`carton → 吸盘`、`small_object → 夹爪` 的映射来自站点或任务配置；低置信度、类别冲突、尺寸超出夹爪开度或位姿不稳定时不发送运动命令。

**产物**：

- 可调用、可取消的任务 Action 服务；
- 状态机与 MoveIt 适配层；
- 错误码和阶段反馈；
- 模拟环境测试。

**验收标准**：

- 连续发送多个目标不会导致任务重叠；
- 取消后不再发送下一段运动；
- 相机断流或旧目标不会触发运动；
- 任务失败能说明发生在哪个阶段；
- 无需连接真机即可验证主要逻辑。

**本阶段学习点**：ROS 2 Action、回调组与执行器、状态机、MoveIt 接口、取消与超时、并发控制、错误建模。

### 阶段 5：启动与仿真

**目标**：用 ROS 2 launch 和配置组合完整系统，取代 shell 中的固定等待和强杀。

**任务**：

1. 创建 `fr_auto_stack_bringup`，按用途拆分 launch：
   - `stack.launch.py`：完整运行；
   - `sim.launch.py`：模拟硬件；
   - `calibration.launch.py`：标定；
   - `vision_only.launch.py` 或等价的最小调试入口。
2. 将机器人型号、是否使用 RViz、是否模拟、模型路径、标定文件和任务参数改为 launch 参数与 YAML。
3. 通过 launch 事件、控制器状态和生命周期管理启动顺序，不依赖固定时长 `sleep`。
4. 明确退出行为：停止新任务、结束运动、控制器 deactivate、硬件关闭连接。
5. 移除按进程名全局 `pkill` 的做法。
6. 在仿真中跑通启动 → 执行 → 取消/失败 → 退出的完整流程。

**产物**：

- bringup 包；
- 配置文件和标定文件；
- 仿真入口；
- 启动与退出说明。

**验收标准**：

- 一条命令能启动整套仿真链路；
- 正常退出后无残留节点和占用；
- 不修改源码即可切换配置或覆盖参数；
- 不同终端不依赖隐藏的环境变量和手工启动顺序。

**本阶段学习点**：ROS 2 launch、配置组合、生命周期、事件处理、参数文件、仿真测试。

### 阶段 6：真机接入

**目标**：在已经验证过的软件边界上接入真实设备，并控制风险。

**任务**：

1. 确认 `fairino_hardware` 是控制器 RPC/SDK 的唯一所有者。
2. 将 `ros2_cmd_server`、状态广播和 `arm_control` 从默认链路移到独立诊断入口，不参与正常任务启动。
3. 将 IP、重试、初值读取、伺服周期、关节顺序和工作空间限制参数化。
4. 验证 `on_activate` / `on_deactivate` 能处理连接占用、读状态失败、执行失败和正常关闭。
5. 真机测试按“只读状态 → 小幅单轴/单段运动 → 空载任务 → 低速完整任务”的顺序进行。
6. 始终保留人工急停和低速限制；先确认实际 TCP、物体坐标和标定误差，再讨论精度优化。
7. 记录每次真机测试的启动、动作、结果、异常和恢复方式。

**产物**：

- 单硬件所有者的运行链路；
- 真机验证记录；
- 配置化的安全边界和运动限制。

**验收标准**：

- 多次启停不会留下 RPC 占用或伺服状态；
- 过期关节状态、无效检测或控制器异常不会触发运动；
- 急停和取消行为明确；
- 单段位置和姿态误差在事先约定的范围内；
- 风险由代码边界和运行检查控制，而不是只靠人工记得关机。

**本阶段学习点**：`ros2_control` 生命周期、硬件接口、真实设备启动顺序、故障恢复、运动安全。

### 阶段 7：清理与验收

**目标**：让新流程成为唯一可维护的实现，并把经验留在文档中。

**任务**：

1. 删除或归档旧业务节点、旧脚本和重复模型。
2. 将 `PROBLEM_LOG.md` 中的有效经验和故障排查项迁入新文档或单独的故障手册。
3. 更新 README，写清依赖安装、构建、启动、仿真、标定和常见错误。
4. 运行一次完整回归并保存输出摘要。
5. 记录尚未解决但明确不影响当前版本的问题。

**验收标准**：

- 新成员只阅读 `fr_auto_stack/` 就能完成构建和仿真；
- 旧代码不再被默认启动，但备份仍可追溯；
- 文档中的命令、路径和参数与实际一致；
- 已知限制被明确记录，没有隐藏的“先这样跑”的步骤。

## 7. 每一步的协作方式

采用“步骤文档先于行动、用户亲手操作、结果回填”的方式。

### 7.1 一个步骤的完整流程

1. **先写步骤文档**：助手在 `docs/steps/` 下创建本步文档，先说明目标、前置条件、要理解的概念、具体操作、预期输出、验收标准和安全注意事项。
2. **确认后执行**：默认由项目负责人执行；若用户明确授权助手执行，助手可以在当前终端直接运行步骤文档中列出的只读检查。涉及修改文件、创建包或让机械臂使能/运动时，仍须按步骤文档得到明确确认。
3. **反馈实际结果**：用户把终端输出、文件状态、报错或真机现象贴回来。
4. **分析和修正**：助手解释结果；若失败，先定位原因，再补充修正步骤，不跳过失败继续下一步。
5. **验收和回填**：达到验收标准后，把实际执行记录、结论和遗留问题写回步骤文档。
6. **更新总文档**：只在阶段状态、重要决策或路线发生变化时更新本文件。

一个“步骤”应当是一次可独立验证的工作，例如“建立接口包并成功编译”或“采集一组相机基线”。不要为单个明显无须解释的小命令单独写长文档，也不要把整个阶段塞进一个步骤。

### 7.2 步骤文档模板

每个步骤文档至少包含以下内容：

```text
# 步骤 NNN：标题

## 目标
本步完成后能确认什么。

## 前置条件
需要的环境、文件或上一步结果。

## 要理解的概念
本步涉及的 ROS 2 或工程概念。

## 用户操作
需要亲手执行的命令、文件编辑和参数。

## 预期结果
正常时应该看到什么。

## 验收标准
如何确认本步完成，而不是凭感觉认为完成。

## 常见错误与排查
可能出现的失败和最小处理方式。

## 安全说明
涉及相机、控制器或机械臂时的风险和停止条件。

## 实际结果
完成后回填命令输出摘要、检查结果和结论。
```

### 7.3 固定约束

- 只做本步需要的改动，不同时改算法精度、标定值或运动速度。
- 运行最小范围构建和测试，再根据需要扩大到相关包。
- 涉及真机的操作必须先说明风险、动作范围和停止条件，并由用户明确确认。
- 如果旧代码行为与新接口冲突，先记录差异并用小实验验证，不凭猜测直接改接口或标定。
- 文档保持可执行而不是只做展示；命令、路径和参数必须与当前工程一致。

## 8. 决策记录

| 编号 | 决策 | 状态 | 说明 |
| --- | --- | --- | --- |
| D-001 | 新工程放在 `arm_ws/fr_auto_stack` | 已确定 | 旧备份保持只读 |
| D-002 | 先做接口与坐标约定，再写业务节点 | 已确定 | 避免隐式数组和坐标语义继续扩散 |
| D-003 | 按接口、感知、算法、任务、启动分界，但前后增加基线/验收阶段 | 已确定 | 每阶段必须可验收 |
| D-004 | `pymoveit2` 作为第三方依赖，不再承载业务节点 | 已确定 | 2026-12-19 选用 apt `ros-humble-pymoveit2` 5.1.0（BSD-3-Clause），不复制旧备份 4.0.0，也不放进第一方 `src` |
| D-005 | 控制器只由 `fairino_hardware` 连接 | 建议 | 需与现有诊断工具分离 |
| D-006 | 第一条完整链路先做箱子检测到搬运，再做托盘排样 | 待确认 | 两条链路共用视觉和任务框架 |
| D-007 | `/joint_states` 用于运动学，机器人模式/故障/急停由同一硬件接口统一发布 | 建议 | 不把 `RobotNonrtState` 直接当作唯一可信控制依据 |
| D-008 | 旧工程是已知可运行的真机基线，重构以行为可对照、可回退为前提 | 已确定 | 不把重构等同于改算法或重新调参 |
| D-009 | 先完成许可证、模型权重和 SDK 再分发审计，再公开仓库 | 已确定 | 不能把整个旧备份直接作为公开仓库 |
| D-010 | 现场标定和部署参数与通用代码分离，入库只保留示例模板 | 建议 | 便于开源，也避免路径和内网信息泄露 |
| D-011 | 在第一方代码上从零构建，旧工程只作为行为基线和验证金标准 | 已确定 | 不复制旧包结构、节点边界和脚本组织 |
| D-012 | 默认由项目负责人执行代码、终端和真机操作 | 已调整 | 阶段 0 只读诊断的例外见 D-016；运动前仍需单独确认 |
| D-013 | 每个可验收步骤先写步骤文档，再执行并回填结果 | 已确定 | 文档保存在 `docs/steps/`，避免无计划地堆代码 |
| D-014 | 使用标准 ROS 2 工具链，沿用循序渐进的 ROS 2 开发方式 | 已确定 | 使用 `ros2 pkg create`、`colcon`、`ros2 run/launch` 等标准命令 |
| D-015 | 未写入已确认步骤文档的操作不执行 | 已确定 | 防止临时起意和凭印象偏离既定路线 |
| D-016 | 用户授权助手在当前终端直接执行阶段 0 的只读检查 | 已确定 | 用户在场并连接真机；不启动机械臂使能、伺服或运动 |
| D-017 | 旧系统实际运行机器是 `{{LEGACY_PC_HOME}}`，当前开发机不是旧运行时环境 | 已调整 | 2026-12-19 用户确认旧机器不可用；不再等待旧机器输出，旧运行态事实标记为无法确认 |
| D-018 | 旧运行态不可恢复时，以本地只读备份、新电脑实测和控制器 Web UI 可见信息建立替代基线 | 已确定 | 替代基线必须来自源码/配置/命令输出；不得凭猜测补全旧机器行为，对应步骤 003 |
| D-019 | 控制器账号密码、现场密钥和部署凭据不得写入 Git、文档或日志 | 已确定 | 2026-12-19 用户已提供 Web UI 登录凭据；公开仓库只保留示例配置，登录由项目负责人本机输入 |
| D-020 | 第一方代码许可证采用 Apache-2.0 | 已确定 | 2026-12-19 用户确认“采用 2.0”；第三方依赖保留各自许可证和声明，公开前继续审计 Fairino SDK/权重条款 |
| D-021 | 依赖最小化：`realsense2_camera`、`pymoveit2` 走 apt；视觉运行时用 `$HOME/yolo_venv` | 已确定 | 2026-12-19 用户确认；apt 包与 yolo_venv 补包拆分执行，不安装 pyrealsense2，不升级现有 torch/ultralytics/numpy/opencv |
| D-022 | `exp017` GPU 训练期间不修改 `yolo_venv`、不运行 YOLO 推理；补装 `transforms3d==0.4.2` 延后到训练结束 | 已确定 | 2026-12-19 用户报告训练占用约 90% GPU、3.1 GB 显存；不创建 `yolo_venv2`，因为它不能隔离 GPU 和共享 Ultralytics 配置且会重复占用数 GB |
| D-023 | 后续机械臂 Ultralytics 运行使用独立 `YOLO_CONFIG_DIR` | 建议（步骤 005 记录） | 已确认已安装的 Ultralytics 源码以 `YOLO_CONFIG_DIR` 决定用户配置目录，避免与训练共享 `~/.config/Ultralytics/settings.json` |
| D-024 | 代码、接口定义和配置注释使用中文，标准 ROS 2 术语保留英文 | 已确定 | 2026-12-19 用户明确要求；字段名、类型名以及 `Goal`、`Result`、`Feedback` 等标准术语保持英文，其余注释用中文说明语义、单位和约束 |
| D-025 | 核心代码采用“助手落盘 + 项目负责人审阅 + 按能力安排小练习”的混合模式 | 已调整 | 2026-12-19 最初约定整份核心文件由用户手输；步骤 009 中用户反馈整文件手敲太慢且编程基础仍需加强，改由助手直接生成可运行代码并负责逐步讲解，用户重点理解数据流和关键逻辑，必要时只亲手改写 3–10 行关键片段；用户可随时要求恢复手输 |
| D-026 | 训练结束后直接接入真实相机与旧权重 YOLO，不再先做纯离线回放步骤 | 已确定 | 2026-12-19 用户确认 `exp017` 已结束并要求直接写检测代码、打开相机查看纸箱检测和置信度；原计划步骤 011 调整为真实相机 + YOLO 检测，mock 节点保留作回归测试 |
| D-027 | 旧备份中的 `yolo_model98.pt` 先只读复用，不提交到 Git | 已确定 | 2026-12-19 用户确认旧模型可直接使用；本地验证通过 `model_path` 参数指向备份路径，公开仓库前单独审计权重来源与许可证，站点路径不写入代码默认值 |
| D-028 | 视觉节点先支持在相机光学坐标系验证检测，`base_link` 变换通过参数和 TF2 接入 | 已确定 | 2026-12-19 无手眼静态 TF 时可将 `target_frame` 设为 `camera_color_optical_frame` 验证检测与置信度；默认目标仍为 `base_link`，后续由 bringup 静态 TF 提供标定 |
| D-029 | 暂缓遮挡纸箱模型训练，先清场复测旧权重与真实相机链路 | 已确定 | 2026-12-19 用户修改计划：暂不训练遮挡模型；待机械臂移出视野后复测 `yolo_model98.pt` 的真实检测结果，再由实测决定是否重训或采集新数据 |
| D-030 | 步骤 011 按真实相机检测链路验收，不把深度过滤等同于模型精度通过 | 已确定 | 2026-12-19 清场后旧权重可检出真实纸箱，但仍有高置信度背景误检；`max_depth_m=1.8` 过滤了 1.98–2.02m 的背景框，模型精度需另设数据与评估步骤 |
| D-031 | 用纸箱抠图生成合成数据集并重训 YOLO26n 新权重 | 已采用（步骤 012 完成） | 2026-12-19 用户提出拍摄纸箱、抠图、生成约 2000 张合成图并自动标注；已生成 1600/200/200、240 张负样本的数据集，训练从官方 `yolo26n.pt` 开始，不继续旧 `yolo_model98.pt` |
| D-032 | 步骤 012 背景由 Python 脚本生成，不使用纯真实无纸箱照片 | 已确定 | 2026-12-19 实测纸箱仍在托盘上、手工 inpaint 涂抹严重，用户确认背景可直接用脚本生成；最终采用约 25% 清理后的 RealSense 相机背景（按 split 分配 3/1/1）+ 75% 程序纹理背景，共 9 类程序纹理，并保存 5 张 `camera_clean_*.jpg` |
| D-033 | 训练目录统一收进 `carton_yolo26/`，直接复制用户已有 `yolo26n.pt` 为起点，最终保存 `best.pt` | 已确定 | 2026-12-19 用户要求简化训练流程；权重、`train.py`、`evaluate.py`、`_deps`、数据集和 `runs/` 均在 `{{TRAINING_ROOT}}/carton_yolo26/`，不改 `yolo_venv`、不覆盖原权重 |
| D-034 | 机械臂和相机移动后旧手眼标定作废，步骤 016 改为重新标定 | 已确定 | 2026-12-20 用户确认设备已挪动；旧矩阵不迁移、不微调；新增 `fr_auto_stack_calibration` 负责 Charuco 采集与离线求解，结果只写不入库站点配置；采集阶段如需进入拖动示教必须先获现场安全确认，且不发送运动命令 |
| D-035 | 共享一份手眼标定，吸盘与夹爪作为独立工具；视觉多类别输出，任务层按类别和几何条件选择工具 | 已确定（方案，步骤 017 待执行） | 2026-12-20 用户提出纸箱吸盘、小物体夹爪方案。`T_base_camera` 只依赖 `base_link` 与相机且共享；`suction_tip` 与 `gripper_tcp` 分别标定。现有 `carton` 模型保留，新增 `small_object` 用独立版本的两类别模型验证；先完成步骤 016 和吸盘纸箱基线，再修改视觉模型与任务策略代码 |
| D-036 | 手眼标定暂停，不把未过门槛结果写成正式站点配置；转入与标定解耦的阶段 3 排样算法 | 已调整（同日由 D-037 取代） | 2026-12-21 三轮采集均未过质量门槛，用户一度决定暂停；当日后续因标定板非标准决定临时接受第三轮结果，见 D-037 |
| D-037 | 临时接受第三轮手眼标定写入站点配置，继续后续开发；保留 `quality_passed: false` 元数据，后续条件具备时补标定 | 已确定（2026-12-21 项目负责人决定） | 标定板非标准且只能双面胶固定，难以达到原精度门槛（第三轮平移 RMS 4.63 mm / 最大 10.16 mm，旋转 RMS 0.880° / 最大 1.690°）。用户决定先按第三轮结果继续，写入不入库 `config/site/hand_eye.yaml`；静态 TF 冒烟通过，后续完成 `vision_node target_frame:=base_link` 验收，然后在刚性条件具备时重新标定替换 |
| D-038 | 放弃纸箱/吸盘方案，迁移为末端 D435 eye-in-hand + 夹爪抓取小物体；旧步骤 016/017/019 的 eye-to-hand 或吸盘结论标记为被替换 | 已确定（2026-12-21 项目负责人决定） | 相机已从外部支架改到夹爪/法兰上方支架，末端已由吸盘改为夹爪，旧 `config/site/hand_eye.yaml` 和静态 `base_link → camera_color_optical_frame` TF 失效。新目标类别暂未冻结，小物体模型尚未训练；旧纸箱权重与文档只作历史参考，不默认加载 |
| D-039 | 夹爪控制第一版归机器人硬件归属层；使用 Fairino RPC `SetToolDO`，不单独建立夹爪通信包 | 已确定（2026-12-21 现场验证） | 夹爪通过 X1 8 芯工具接口连接法奥工具端；现场确认张开 `DO0=1, DO1=0`、闭合 `DO0=0, DO1=1`。`arm_control --clear --gripper close --gtime 1.5` 表现为先闭合再自动张开，属于演示逻辑而非故障；该命令会清故障、使能并写 DO，不视为只读命令。任务层后续只使用标准语义接口，不直接操作原始 DO |
| D-040 | 小物体识别模型采用新数据和独立模型版本；旧 `carton` 模型/数据集不覆盖、不默认加载 | 已调整（由 D-041 提前训练） | 原计划在 eye-in-hand 标定和需求确认后再训练；2026-12-21 用户要求先推进卫生纸小物体模型训练，见 D-041 |
| D-041 | 先于 eye-in-hand 标定训练第一版 `paper` 模型；用真实难负样本修补后保留两版对照 | 已采用（步骤 021 完成） | 用 `Paper/` 6 张原图/抠图生成 2000 张合成数据集；第一版在 `paper1` 顶部桌边误检 0.9375 后，把不含目标的桌边/工装区域加入 train 并重训。第二版 6 张真实图 6 TP/0 FP/0 FN、IoU 0.939–0.990；权重位于仓库外 `paper_yolo26/best.pt`，尚未作为视觉节点默认模型 |
| D-042 | `paper` 实时手持效果不可用后切换为 `bottle`，并加入桌边/Charuco/鞋地难负样本训练独立 `bottle` 模型 | 已采用（步骤 024 完成） | 步骤 023 实时预览中 `paper` 手持运动框住手和纸、置信度降至 0.74；项目负责人改用 `Bottle/` 素材。第一版 `bottle` 在 `bottle5` 底部误检白鞋 0.8783，补入不含目标的鞋/地面区域重训后 8 张真实图 8 TP/0 FP/0 FN、IoU 0.873–0.983；旧 `carton`/`paper` 权重保留且未被覆盖，`bottle` 尚未作为视觉节点默认模型 |
| D-043 | `vision_node` 增加 `max_targets` 单帧限制和可配置 `sensor_qos_reliability`；默认匹配 D435 的 `RELIABLE` 订阅；视觉验收保持 `camera_color_optical_frame` | 已采用（步骤 025 完成） | RealSense 彩色发布端实测为 `RELIABLE + TRANSIENT_LOCAL`，原 `BEST_EFFORT` 订阅丢帧并造成彩色/深度不同步；改 `RELIABLE` 后稳定 `4.99 Hz`、同步告警消失。`max_targets=1` 与 `confidence_threshold=0.9` 只用于当前单瓶场景，参数可调，不写成模型能力结论 |
| D-044 | 无真机期间先完成任务层的夹爪抽象、8 阶段状态机、离线日志演练和 `mock_components/GenericSystem` 假硬件演练 | 已采用（步骤 027 完成离线部分） | 用户确认当前手头没有真机；步骤 027 只验证接口、阶段顺序、夹爪命令序列、失败策略、假硬件关节反馈和进程清理。`T_flange_gripper_tcp=[0,0,0.175] m` 的旋转部分及 `T_open/T_close` 未实测，结果显式标记 `transform_placeholder=true` / `timing_placeholder=true`，不得用于真机；步骤 026 仍未完成 |
| D-045 | 当前真机夹爪使用独立 URDF 代理模型，保留旧吸盘 URDF 作为步骤 015 历史回归 | 已采用（步骤 029 完成离线模型） | 新增 `fairino5_v6_gripper.urdf`，不改动含 `suction_cup` 的历史 `fairino5_v6.urdf`；夹爪模型按张开状态近似照片外形，`gripper_tcp` 固定在 `flange` 下 `[0,0,0.175] m`。由于 `yaw_mount`、25 mm 深处开口及精确动力学未实测，模型明确标为可视化/TF 代理，不用于精确碰撞或真机抓取验收 |
| D-046 | 新增 `eye_in_hand_tf_publisher`，按 `config/site/eye_in_hand.yaml` 发布唯一静态 TF `flange → camera_color_optical_frame`；`flange → gripper_tcp` 只由夹爪 URDF 提供 | 已采用（步骤 030 完成离线验收） | 配置缺失/非法直接非零退出；`quality_passed`/`provisional` 状态在启动日志中明确告警；`base_link → flange` 仍由机器人状态/假硬件提供，不发布旧 `base_link → camera` 静态 TF；离线完整链路误差 ≤ 1e-6，未连接真机 |
| D-047 | 第一版瓶子固定朝向摆放；视觉目标规划在任务包内以纯 Python 实现，先离线/假硬件闭环，不等待 `yaw_mount` 实测 | 已采用（步骤 031 完成离线与假硬件验收） | 项目负责人明确第一版不做瓶子 `yaw` 估计，`yaw_mount` 继续占位；`vision_target_planner` 校验单瓶、`base_link`、置信度 `>=0.9`、时间戳和工作空间，生成 `grasp=detection+[0,0,-0.030] m` 与 `top_down_rotation()`；不使用视觉 `size` 当瓶径，不接真机 |
| D-048 | 步骤 032 完成任务节点、`RunStackTask` Action 与进程内 fake 执行闭环；默认 `disabled` 后端，先隔离验收再接真实控制器 | 已采用（步骤 032 完成隔离验收） | 新增纯 Python `task_session` 与 ROS 节点 `task_node`；订阅 `/vision/detected_objects`，提供 `/task/run_stack_task`；dry-run、fake 8 阶段、取消、超时、并发拒绝均通过；Feedback QoS 深度调整为 64 避免连发 Feedback 丢帧；未连接真机，`real_placed_count=0` |
| D-049 | 手眼标定定为完全版 | 已确定（2026-12-30 项目负责人决定，基于正式真机多轮 8/8 验证） | `config/site/eye_in_hand.yaml` 元数据更新为 `quality_passed: true`、`provisional: false`、`acceptance_status: final_accepted_by_owner`；正式 ROS 2 链路在真机 `place_1/place_2/place_3` 多轮 8/8 阶段执行成功；离线残差数值原样保留在 `offline_gate_*` 字段与历史记录中 |

## 9. 阶段 0 需要确认的开放问题

1. 当前正式使用的机器人型号已由 Web UI 和现场确认为 FR5（6 轴）；第一版围绕该型号完成夹爪抓取与小物体搬运。
2. 2026-12-21 已确定放弃纸箱/吸盘，第一版目标是夹爪识别并抓取小物体；托盘排样/码垛保留为后续扩展。
3. `examples/camera.py` 与 `src/camera_driver/camera.py` 哪一份是实际运行版本？各自对应哪个 `.pt` 模型？
4. 吸盘已拆除；当前夹爪的 `gripper_tcp` 平移暂定 `[0,0,0.175] m`，旋转、25 mm 深处有效开口、夹爪型号、开合时间、保持行为、精确外形/碰撞包络和动力学参数仍待实测。
5. 相机已确认安装在末端支架，属于 eye-in-hand；旧 eye-to-hand 标定和静态 `base_link → camera_color_optical_frame` TF 已失效，需用外部固定标定板重新求解 `T_tool0_camera_color_optical_frame`。
6. 是否可以在不动机械臂的情况下录制一组相机 rosbag？
7. 目前有哪些可用的仿真条件：MoveIt fake hardware、Gazebo，还是只用离线数据和 mock Action？
8. 是否允许为 `fr_auto_stack/` 初始化 Git 仓库并在每阶段做本地提交？
9. 第一方代码许可证已确定为 Apache-2.0（2026-12-19）；仍需在公开前整理第三方许可证声明，并确认 Fairino SDK 与模型权重的再分发条款。
10. 模型权重是否由本项目自己训练或有明确再分发权？Fairino SDK 是否允许随公开仓库发布？
11. 夹爪通过 X1 8 芯工具接口使用 Fairino RPC `SetToolDO` 控制，张开 `DO0=1/DO1=0`、闭合 `DO0=0/DO1=1` 已实测；夹爪型号、开合时间、状态反馈和失电行为仍待确认。
12. 第一版 `bottle` 类别模型已训练并在相机系完成 40 帧单瓶验收；瓶子的真实三维尺寸、重量、抓取深度、夹爪开合方向和目标数量范围仍需确认，不能沿用固定 `default_yaw_rad=0.0` 和假设高度作为最终抓取几何。
13. 当前第一版只使用单类别 `bottle`；后续是否增加多类别、是否扩展到纸箱/其它小物体，另立步骤确认，避免训练标签与模型版本漂移。

## 10. 执行日志

### 2026-12-18：建立重构工作区和文档

- 创建新工作区目录 `fr_auto_stack/`。
- 完成旧工程盘点，记录当前包、运行链路、耦合问题和风险点。
- 确定分阶段路线：准备与基线 → 接口与坐标系 → 感知 → 算法 → 任务 → 启动与仿真 → 真机接入 → 清理验收。
- 当前未修改旧工程，未初始化 Git，未创建业务包。
- 下一步：进入阶段 0，确认开放问题，建立基线清单和仓库规范。

### 2026-12-18：确定从零构建和手操流程

- 确定第一方代码从零构建，旧工程只作为已验证行为基线，不直接复制其结构。
- 确定用户负责亲手执行代码、终端和真机操作，助手通过步骤文档提供代码、命令、解释和审查。
- 确定采用“步骤文档先于行动、完成后回填结果”的记录方式，步骤文档放在 `docs/steps/`。
- 后续工作从阶段 0 的第一步文档开始，尚未创建业务包。

### 2026-12-18：建立权威规则和步骤 001

- 增加权威来源与防漂移规则，明确总纲、步骤文档和实际验证结果之间的关系。
- 明确采用标准 ROS 2 工具链和循序渐进的实现方式。
- 创建 `docs/steps/` 索引和第一份步骤文档 `001-runtime-baseline.md`。
- 步骤 001 只做真机运行环境的只读确认，不创建包、不修改旧代码、不触发机械臂运动。

### 2026-12-18：授权助手执行阶段 0 只读诊断

- 更新 D-012：默认仍由项目负责人操作，阶段 0 只读诊断允许助手在当前终端执行。
- 增加 D-016：助手执行只读检查时不得启动机械臂使能、伺服或运动。
- 更新步骤 001 的执行方式，具体结果仍须由真实终端输出回填。
- 当前尚未连接真机，尚未执行步骤 001。

### 2026-12-18：步骤 001 只读检查与运行环境边界确认

- 在当前主机 `WORKSTATION` 完成了只读检查：系统为 Ubuntu 22.04、ROS 2 Humble、Python 3.10.12，基础环境有 MoveIt 和 ros2_control 相关包；未发现当前主机安装的旧版本运行工作区。
- RealSense 435i 出现在 USB 总线上并有 `/dev/video0` 至 `/dev/video5`；旧代码备份中的 `install/setup.sh` 和动态库链接仍指向 `{{LEGACY_PC_HOME}}`，不能直接在当前主机复用。
- 当前主机基础环境找不到 `pymoveit2`、`realsense2_camera`、`fairino_hardware`，也没有正在运行的旧程序进程。
- 用户确认旧系统正常运行在 `{{LEGACY_PC_HOME}}` 那台机器上，而不是当前会话主机。
- 因旧运行时的实际环境不在当前会话主机，步骤 001 尚未完成；需要确定如何访问旧机器或由用户在旧机器执行只读检查并回传输出。

### 2026-12-18：区分新电脑开发与法奥控制器网络连接

- 用户决定在新电脑上进行代码操作，旧机器 `{{LEGACY_PC_HOME}}` 保留为旧系统运行基线来源。
- 当前新电脑 `WORKSTATION` 的 `eno1` 有物理链路，但 `有线连接 1` 当前为自动 IPv4 且没有获得地址；没有到 `192.0.2.0/24` 的路由。
- 新增步骤 002：在新电脑上为 `eno1` 配置法奥控制器同网段静态 IPv4，并只读验证连通性；不启动 ROS 节点或机械臂。

### 2026-12-19：步骤 002 完成，控制器网络已连通

- 查明修复前无法访问的原因：NetworkManager 历史日志显示 `2026-12-14` 曾有绑定 `eno1` 的静态连接 `fairino-local-check`，当前该连接已不在配置列表，仅剩自动 DHCP 的“有线连接 1”，因此 `eno1` 无法获得 IPv4 地址。
- 项目负责人在 `WORKSTATION` 上新建了绑定 `eno1` 的连接“机械臂”，配置为手动 IPv4 `192.0.2.100/24`，无网关、无 DNS；原日常上网网卡保持默认路由。
- 验收结果：`eno1` 有 `192.0.2.100/24`；到 `192.0.2.2` 的路由经过 `eno1`；`ping` 7/7 和 3/3 均成功；`http://192.0.2.2` 经 302 跳转后返回登录页 `200 OK`；HTTPS 443 当前被拒绝。
- 记录两个注意项：“机械臂”连接的 `autoconnect` 当前为否，重启后需手动启用；系统手动代理未忽略 `192.0.2.2`，浏览器访问 HTTP 页面时如失败需将该地址加入忽略主机。
- 本步骤未启动 ROS 2 节点，未加载硬件接口，未发送任何机械臂控制或运动命令；下一步继续步骤 001 或编写新电脑只读环境检查步骤。

### 2026-12-19：旧机器不可用，改用新电脑只读基线

- 用户确认已可通过浏览器打开控制器页面 `http://192.0.2.2/index.html`；截图确认机器人型号 FR5、控制器软件版本 V3.9.7、当前程序 `use.lua`、状态 `Stopped`。
- 用户确认旧运行机 `{{LEGACY_PC_HOME}}` 已经不可用，无法再采集旧机器的实际启动环境、包路径和权重映射；步骤 001 状态调整为“已调整”，相关运行态事实标记为无法确认。
- 新增决策 D-018、D-019：以本地备份 + 新电脑实测 + 控制器 Web UI 建立替代基线；控制器登录凭据和现场密钥不得写入仓库、文档或日志。
- 新建步骤 003 `docs/steps/003-new-pc-baseline.md`：只读盘点系统、ROS 2、Python、RealSense、本地备份和 Fairino SDK；不安装、不编译、不创建包、不启动相机流或机械臂。

### 2026-12-19：步骤 003 只读环境与硬件基线完成

- 新电脑 `WORKSTATION`：Ubuntu 22.04.5 LTS、内核 6.8.0-138-generic、ROS 2 Humble、Python 3.10.12、colcon/rosdep 可用；`ROS_DOMAIN_ID` 和 `RMW_IMPLEMENTATION` 未设置。
- 基础环境已装 MoveIt 2、`ros2_control`、`controller_manager`、`joint_state_broadcaster`、`joint_trajectory_controller`；筛选结果中没有 `realsense2_camera`、`pymoveit2` 或 `fairino_*` 包。
- 系统 Python 有 `rclpy`、NumPy 1.21.5、OpenCV 4.5.4、`cv_bridge`、`tf2_ros`、`transforms3d` 0.3.1，缺 torch/ultralytics/pyrealsense2/pymoveit2；`$HOME/yolo_venv` 有 torch 2.2.2+cu121、ultralytics 8.3.0、NumPy 1.26.4、OpenCV 4.11.0，缺 transforms3d/pyrealsense2/pymoveit2。
- 导入 ultralytics 时输出“settings reset to default values”警告，并更新了 `$HOME/.config/Ultralytics/settings.json`；该副作用不属于仓库或机器人控制，已记录。
- RealSense 435i 在 USB 可见（8086:0b3a），`/dev/video0` 至 `/dev/video5` 存在；`robot` 不在 `video` 组，但设备 ACL 明确授予 `user:robot:rw-`，`os.access` 对 6 个节点均返回可读写。`v4l2-ctl` 未安装。
- 控制器 Web UI 只读页面确认 FR5、web 版本 v3.9.7（2026-06-25 19:19）、控制器版本 V3.9.33-QX；控制箱板、6 个驱动器和末端板固件版本已记录。网络页面显示网卡 0 为 192.0.2.57/24（WebRecovery），网卡 1 为 192.0.2.2/24（WebAPP）；未修改任何参数，未记录登录凭据。
- 本地备份含 12 个 package.xml：`pymoveit2` 为 BSD 3-Clause；7 个型号 MoveIt 配置包声明 BSD；`fairino_description`、`fairino_msgs`、`fairino_hardware`、`fairino_mtc_demo` 仍为 TODO。Fairino SDK 含 3 个头文件和 2.2.2/2.2.3 两个 x86-64 ELF 库，备份中未见 SDK 许可证文本。
- 旧备份中的 `libfairino.so` 链接仍指向 `{{LEGACY_PC_HOME}}`，当前断开；新工作区只有文档和 `src/.gitkeep`。步骤 003 验收通过，未安装、编译、创建包、打开相机流、连接 RPC 或发送运动命令；下一步编写步骤 004“依赖与环境方案”。

### 2026-12-19：确定依赖方案并编写步骤 004

- 用户确认：`realsense2_camera` 用 apt，视觉环境用现有 `$HOME/yolo_venv`，第一方代码采用 Apache-2.0；`pymoveit2` 由助手选择版本。
- 核对 apt 源：`ros-humble-realsense2-camera` 候选 4.59.2，`ros-humble-pymoveit2` 候选 5.1.0；`apt-get -s` 模拟为新增 6 包、卸载 0 包。
- 核对上游 `pymoveit2` 5.1.0：README 明确支持 ROS 2 Humble，许可证 BSD-3-Clause；决定使用 apt 5.1.0，不使用旧备份夹带的 4.0.0 源码，不复制到第一方 `src`。
- 核对旧视觉脚本导入：未引用 `pyrealsense2`；采用标准 `realsense2_camera` 后在 yolo_venv 只补 `transforms3d==0.4.2`（PyPI 最新版本可用，且不升级现有科学计算包）。
- 新增步骤 004 `docs/steps/004-install-dependencies.md`，状态待执行；本步只做 apt/pip 安装与导入验证，不启动相机流、不创建 ROS 包、不连接 Fairino RPC 或发送运动命令。

### 2026-12-19：训练任务并行，拆分 apt 安装与视觉虚拟环境补包

- 用户报告 `exp017` 正在于 `{{OTHER_TRAINING_DIR}}/` 进行 GPU 训练，使用 `$HOME/yolo_venv`，占用约 90% GPU、3.1 GB 显存。
- 调整步骤 004：只执行 apt 安装 `ros-humble-realsense2-camera` 和 `ros-humble-pymoveit2`，以及系统 Python 导入验证；apt 不改 `yolo_venv`、不使用 GPU，安装时也不执行 apt upgrade/autoremove。
- 新增步骤 005 `docs/steps/005-vision-venv-dependency.md`：等 `exp017` 正常结束且确认无训练进程后，再向 `yolo_venv` 安装 `transforms3d==0.4.2`，并验证 torch/ultralytics/numpy/opencv 版本未变化。
- 不创建 `yolo_venv2`：它不能隔离 GPU 争用和共享的 Ultralytics 用户配置，还会重复大型依赖；继续使用现有 `yolo_venv`，训练结束前不改动、不运行 YOLO/GPU 测试。
- 已只读确认已安装的 Ultralytics 源码支持 `YOLO_CONFIG_DIR`（`ultralytics/utils/__init__.py`），后续机械臂视觉使用独立配置目录。
- 本次仅更新文档，没有向 `yolo_venv` 安装包、没有启动 GPU/相机/机器人操作。

### 2026-12-19：步骤 004 完成

- `ros-humble-librealsense2 2.59.2`、`ros-humble-realsense2-camera 4.59.2`、`ros-humble-realsense2-camera-msgs 4.59.2`、`ros-humble-pymoveit2 5.1.0` 经 `dpkg-query` 确认为 `install ok installed`。
- `ros2 pkg prefix realsense2_camera` 和 `ros2 pkg prefix pymoveit2` 均返回 `/opt/ros/humble`；系统 Python 可导入 `/opt/ros/humble/local/lib/python3.10/dist-packages/pymoveit2/__init__.py`。
- 训练仍未结束；本步骤未修改 `yolo_venv`，未运行相机、YOLO/GPU 或 Fairino RPC。步骤 005 继续等待训练结束，下一步可准备不依赖 GPU 的步骤 006（Git 与接口包）。

### 2026-12-19：编写步骤 006（Git 与接口包骨架）

- 只读确认 `fr_auto_stack` 及其父目录当前都不是 Git 仓库；Git 2.34.1，`git init -b` 可用；系统存在 `/usr/share/common-licenses/Apache-2.0`。
- 新建步骤 006 `docs/steps/006-git-and-interface-package.md`：在 `fr_auto_stack` 内初始化独立 `main` 分支 Git 仓库，添加 `.gitignore`、根 `README.md` 和 Apache-2.0 `LICENSE`。
- 步骤 006 使用 `ros2 pkg create fr_auto_stack_interfaces --build-type ament_cmake --license Apache-2.0 --destination-directory src` 创建第一个包的空骨架，只构建该包验证 `colcon` 和 `ros2 pkg prefix`，不做正式消息/动作定义（留给步骤 007）。
- 已核对 `ros2 pkg create` 支持 `--license`、`--maintainer-name`、`--maintainer-email`、`--destination-directory`；提醒填写愿意公开的维护者身份。
- 本步骤不需要 GPU 和 `yolo_venv`，可在 `exp017` 训练期间执行；未执行 `git init`、未创建包、未修改 `yolo_venv`、未启动真机或视觉程序。

### 2026-12-19：步骤 006 完成

- 用户配置的 Git 身份：`WORKSTATION <maintainer@example.com>`；`fr_auto_stack` 已初始化为 `main` 分支独立 Git 仓库；根目录具有 Apache-2.0 `LICENSE`、`README.md` 和 `.gitignore`，原 `Readme.md` 已规范为 `README.md`。
- 通过 `ros2 pkg create` 创建 `fr_auto_stack_interfaces`（`ament_cmake`，Apache-2.0，format 3，version 0.0.0），已生成 `package.xml`、`CMakeLists.txt` 和包内 `LICENSE`；目前没有自定义消息/动作，符合本步骤只建骨架的范围。
- `colcon build --packages-select fr_auto_stack_interfaces --symlink-install` 成功（Summary: 1 package finished）；`ros2 pkg prefix` 返回 `{{REPO_ROOT}}/install/fr_auto_stack_interfaces`，`ros2 pkg list` 能发现该包。
- `.gitignore` 已忽略 `build/`、`install/`、`log/`；首次本地提交为 `4aab787c35a1b124739bf2a167c4006713c28ded`（`chore: bootstrap workspace and interface package`），提交后工作区干净，未配置远端或推送。
- 已删除不再需要的 `src/.gitkeep`；本步骤未修改 `yolo_venv`、未执行 pip、未运行 YOLO/GPU、相机或机械臂操作，训练进程未受影响。
- 阶段 1 进入“进行中”；下一步编写步骤 007：先确定接口字段与坐标语义，再修改接口包生成代码。步骤 005 继续等待 `exp017` 训练结束。

### 2026-12-19：步骤 007 完成，接口注释统一为中文

- 新增接口规范 `docs/INTERFACES.md` 和步骤 007 文档，冻结 TF 树、物体顶面中心约定、手眼标定/吸盘 TCP 归属、Topic/Service/Action 分工、QoS 与错误码。
- `fr_auto_stack_interfaces` 新增 `DetectedObject`、`DetectedObjectArray`、`TrayDetection`、`Placement`、`PackingPlan` 五个消息和 `RunStackTask` 一个 Action；更新 `package.xml`、`CMakeLists.txt` 并按单包构建验证。
- 首次构建期间主机死机重启，`exp017` 训练提前结束；重启后确认 `colcon_build.rc` 返回码为 `0`，安装产物完整。用户已报告训练提前结束，步骤 005 仍待确认训练和 GPU 状态后再执行。
- 用户要求代码、接口和配置注释使用中文，标准 ROS 2 术语保留英文；已将新增接口与 `CMakeLists.txt` 说明性注释改为中文，保留 `Goal`、`Result`、`Feedback` 标题，新增决策 D-024。重建成功（`Summary: 1 package finished`），6 个接口均通过 `ros2 interface show`、Python 导入和字段检查。
- 步骤 007 验收通过，阶段 1 标记为已完成。本步骤未启动相机、YOLO、MoveIt、`ros2_control` 或 Fairino 控制进程，未修改 `yolo_venv`、训练目录或旧备份；下一步编写步骤 008（感知包骨架）。

### 2026-12-19：步骤 008 完成，感知包骨架建立

- 用户确认当前实验仍在运行，要求在不打断实验的前提下继续；本步骤只使用系统 ROS 2 Humble 和 CPU 侧构建，未查询或干预训练进程，未修改 `yolo_venv`。
- 通过标准 `ros2 pkg create` 创建 `fr_auto_stack_vision`（`ament_python`、Apache-2.0、format 3），生成 `package.xml`、`setup.py`、`setup.cfg`、包内 `LICENSE`、资源标记、Python 包模块和测试模板；包内 `console_scripts` 为空。
- `package.xml` 只声明阶段 2 起始的 6 个基础依赖：`rclpy`、`std_msgs`、`geometry_msgs`、`sensor_msgs`、`tf2_ros`、`fr_auto_stack_interfaces`；本步未引入 `cv_bridge`、`image_geometry`、`tf2_geometry_msgs`、`ultralytics` 等后续依赖。
- `colcon build --packages-select fr_auto_stack_vision --symlink-install` 成功（`Summary: 1 package finished [30.2s]`）；`ros2 pkg prefix` 返回工作区安装前缀，`ros2 pkg list` 同时发现接口包和感知包，`ros2 pkg executables fr_auto_stack_vision` 为空，Python 模块可导入。
- 步骤 008 验收通过，阶段 2 标记为“进行中”。本步未创建节点、未打开相机、未运行 YOLO/MoveIt/`ros2_control`/Fairino，未触碰旧备份或训练目录；下一步编写步骤 009（纯几何与 TF2 合成数据单元测试）。

### 2026-12-19：步骤 009 完成，纯几何与接口校验通过合成数据测试

- 新增 `src/fr_auto_stack_vision/fr_auto_stack_vision/geometry.py`，实现光学坐标系像素反投影、四元数归一化与偏航角转换、TF2 点变换、物体顶面中心 `Pose` 构造，以及 `DetectedObject`/`DetectedObjectArray` 构造与 Header、尺寸、置信度、唯一 ID 校验；使用深拷贝避免 ROS 2 嵌套消息引用共享。
- 用户反馈整文件手敲太慢且编程基础仍需加强，经沟通将 D-025 调整为混合模式：助手负责生成完整可运行代码并讲解，项目负责人重点理解数据流、阅读关键函数、按需做小段手写练习，不强制抄写整文件。
- `package.xml` 增加 `tf2_geometry_msgs` 依赖；`test/test_geometry.py` 增加 14 项 CPU 合成数据测试，全部通过（`14 passed in 0.18s`），Flake8 与 PEP 257 检查通过；注释使用中文，标准 ROS 2 术语保留英文。
- `colcon build --packages-select fr_auto_stack_vision --symlink-install` 成功（`Summary: 1 package finished [31.0s]`）；`ros2 pkg executables fr_auto_stack_vision` 仍为空，符合本步未创建节点的范围。
- 步骤 009 验收通过，阶段 2 仍为“进行中”。本步未启动相机、YOLO、MoveIt、`ros2_control` 或 Fairino，未访问训练目录或修改 `yolo_venv`；下一步编写步骤 010（视觉节点骨架与 mock 检测输入，CPU 离线验证）。

### 2026-12-19：步骤 010 完成，模拟视觉节点发布链路打通

- 新增 `fr_auto_stack_vision/mock_vision_node.py`：`rclpy` 节点 `fr_auto_stack_mock_vision`，提供 `output_topic`、`frame_id`、`publish_rate_hz` 参数，使用 `Reliable`、`KeepLast(1)`、`Volatile` QoS 向 `/vision/detected_objects` 发布 `DetectedObjectArray`，并复用 `geometry.py` 构造和校验两个合成目标。
- `setup.py` 注册 `mock_vision_node` 可执行入口；新增 `test/test_mock_vision_node.py`，在同一进程内由独立接收节点和 `SingleThreadedExecutor` 验证真实 ROS 2 发布/订阅；所有测试使用 `ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1` 和 `ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log` 隔离。
- 几何与集成测试共 `15 passed in 0.72s`，Flake8 与 PEP 257 通过。测试首次在受限终端因 `~/.ros/log` 不可写失败，改用 `/tmp` 日志目录后通过；这是运行环境权限问题，不是消息逻辑问题。
- 最终单包构建成功（`Summary: 1 package finished [1min 0s]`）；`ros2 pkg executables fr_auto_stack_vision` 显示 `mock_vision_node`；隔离域跨进程 `ros2 topic echo --once` 收到包含两个合成目标的完整消息，节点收到 `SIGINT` 后正常退出。
- 步骤 010 验收通过，阶段 2 仍为“进行中”。本步骤未启动相机、YOLO、MoveIt、`ros2_control` 或 Fairino，未修改 `yolo_venv`、训练目录或旧备份；下一步拟编写步骤 011（检测器适配边界与 CPU 离线输入/输出回放）。

### 2026-12-19：步骤 005 完成，步骤 011 代码完成但相机卡在 USB 2.1

- 确认 `exp017` 已结束且 GPU 无计算进程后，向 `$HOME/yolo_venv` 只安装 `transforms3d==0.4.2`；torch 2.2.2+cu121、ultralytics 8.3.0、numpy 1.26.4、opencv-python 4.11.0.86 保持不变，步骤 005 回填完成。
- 按 D-026 调整步骤 011 为真实相机 + 旧权重 YOLO 检测：新增 `detector.py`（Detection 数据结构、`parse_yolo_result`、延迟加载且带预热的 `YoloDetector`）和 `vision_node.py`（相机订阅、时间戳同步、深度采样、TF2 反投影、`DetectedObjectArray` 发布、调试图像与置信度/耗时周期统计）；`package.xml` 增加 `cv_bridge` 等依赖并注册 `vision_node` 入口。
- 新增纯 CPU 检测器测试与合成帧集成测试；修复调试图像开关与同名方法冲突、调试图像 QoS 不兼容两个问题，并加入重复帧跳过和 CUDA 预热。全部 20 项测试通过，Flake8/PEP 257 通过，单包构建成功（`Summary: 1 package finished [0.81s]`）。
- 旧权重 `yolo_model98.pt` 只读复用：模型类别 `{0: 'carton'}`，在 `cuda:0` 加载，空图热推理约 16.9ms；真实节点 + 真实模型同进程离线喂帧连续处理 11 帧，推理约 21.2ms，统计输出置信度 min=0.694/max=0.944/avg=0.835（测试图为托盘场景，仅验证链路，不作为准确率结论）。
- RealSense D435I 当前以 USB 2.1（480M）枚举，驱动能创建 `/camera/camera` 和话题，但彩色单流/424x240@6fps 均报 `Frames didn't arrived within 5 seconds`，`ffmpeg` 直接抓 `/dev/video4` 无帧，`/dev/video*` 无其他占用；结论是物理端口/线缆问题。步骤 011 状态保持“进行中”，等待用户换 USB3 端口后继续真机相机实测。

### 2026-12-19：USB3 相机跑通，旧权重场景不匹配

- 用户将 RealSense 换到 USB3 后，`lsusb -t` 显示 Bus 02 Port 4、5000M；`realsense2_camera` 正常出帧，640x480@15 下彩色图 `rgb8`、对齐深度 `16UC1`、`CameraInfo` 三者均可用，`frame_id=camera_color_optical_frame`，彩色/深度时间戳一致；CameraInfo 内参 fx=607.65、fy=607.52、cx=333.97、cy=247.24（640x480）。
- 深度统计：纸箱/托盘区域约 1450–1603mm，地面约 1970–2200mm；原默认 `max_depth_m=1.5` 会过滤纸箱，已调整默认值为 1.8。
- 真实节点 + 旧权重实测：每帧原始检测 6–8 个 `carton`（置信度约 0.64–0.95），推理约 20.3ms；临时用 `max_depth_m=2.5` 验证发布链路，14 帧共发布 84 个目标，置信度 min=0.723/max=0.946/avg=0.885，2Hz，深度无效=0，TF/构造失败=0，目标 pose/size 字段合法。
- 人工核对调试图发现模型与当前场景严重不匹配：6 个高置信度框全部落在地面背景，真实蓝色托盘上的棕色纸箱未检出；降到 conf=0.01 仍无有效纸箱框。`yoloV8_segment.pt` 是 `pallet` 模型，`yolov8m-seg.pt` 是通用 COCO 模型，均不能替代。旧场景标定图上 `yolo_model98.pt` 的最高纸箱相关置信度也仅约 0.217，说明模型泛化较弱。
- 结论：当前不能把高置信度当成准确率；步骤 011 保持“进行中”，下一步先在纸箱居中、无遮挡、0.8–1.2m 距离复测；若仍漏检，需要将重新采集数据/训练模型立为独立步骤。

### 2026-12-19：暂停遮挡模型训练，改为移开机械臂后复测

- 用户修改计划：暂不训练“遮挡条件下也能识别”的新模型，等机械臂移出相机视野后，再使用现有旧权重复测真实检测结果。
- 本次只更新计划与文档，未创建步骤 012、未采集数据集、未启动训练，也未修改 `yolo_venv`、模型权重或旧备份。
- 下一步等待用户确认机械臂已经移开，再启动 RealSense 与 `vision_node` 复测旧权重；保存并人工核对调试图，判断漏检是否由机械臂/遮挡或视角导致。

### 2026-12-19：清场复测通过，步骤 011 完成

- 用户移开机械臂和管件后，RealSense D435I 以 USB 3.2、640x480@15 和 `align_depth` 正常出帧；彩色图、对齐深度图和 `CameraInfo` 时间戳同步，单帧诊断时间差 0.00ms。
- 旧权重 `yolo_model98.pt` 在清场后能检出蓝色托盘上的真实纸箱：单帧原始检测 7 个框中，纸箱框为 `conf=0.9326`、`bbox=[REDACTED]`、中心 `(423.8,206.9)`、深度 `1.599m`。
- 但旧模型仍有 6 个高置信度背景误检（`conf=0.7067–0.9316`），其深度为 `1.979–2.018m`，全部被 `max_depth_m=1.8` 过滤；因此连续运行时每帧发布 1 个正确纸箱目标，约为 2Hz、平均推理约 21ms。
- 节点发布的纸箱示例位姿约为 `([REDACTED])m`（`camera_color_optical_frame`），尺寸约为 `([REDACTED])m`，置信度约 `0.933`；`size.z=0.100m` 仍是假设高度。
- 连续运行偶发彩色/深度时间差 0.267–0.934s 告警，节点会跳过对应周期；单帧同步正常，该问题留待后续可靠性排查。
- 结论：步骤 011 的真实相机检测链路验收通过，但旧模型精度未通过；不能把深度过滤当作模型已解决背景误检。遮挡模型训练继续暂缓，后续路线待用户决定。

### 2026-12-19：确定步骤 012，准备合成纸箱数据集和 YOLO26 重训

- 用户提出新路线：自己拍摄并抠出纸箱素材，由助手生成约 2000 张带纹理的合成图片，随机旋转、正反面粘贴并自动生成标注，再重新训练 YOLO26 模型并真机检测。
- 助手核对环境：`yolo_venv` 的 `ultralytics==8.3.0` 不含 YOLO26 支持；本地 `ultralytics 8.4.90` 源码可通过 `PYTHONPATH` 与现有 `torch 2.2.2+cu121` 加载 `yolo26n.pt`（任务 `detect`，约 2.57M 参数），无需修改 `yolo_venv`。
- 建议方案写入步骤 012：真实相机背景与程序纹理混合、约 10%–15% 无纸箱负样本、按背景分组划分 1600/200/200，自动根据 alpha 掩码生成 YOLO 标注；生成数据集与训练分开验收，训练和真机复测放入步骤 013。
- 当前仅写方案与索引，尚未创建数据集、生成图片或启动训练；等待用户提供纸箱 RGBA 抠图素材并确认方案。

### 2026-12-19：盘点旧源码目录权重，确认只有 `yolo_model98.pt` 能检测纸箱

- 按用户要求只扫描旧工程 `fr_auto_stack_backup1/fr_auto_stack_backup/src/`，发现且仅发现 3 个权重：`yolo_model98.pt`（`carton`）、`yoloV8_segment.pt`（`pallet`）、`yolov8m-seg.pt`（COCO 80 类）。
- 使用现有 `$HOME/yolo_venv` 和 `cuda:0` 在清场真机图和此前遮挡图上逐个推理：`yolo_model98.pt` 清场 `conf>=0.6` 输出 7 个 `carton` 框，仅 1 个命中真实纸箱（`0.9348`，IoU `0.985`），其余 6 个为背景误检，纯推理约 `17.6ms/帧`；遮挡图仍漏检纸箱。
- `yoloV8_segment.pt` 只输出 `pallet`（清场 `0.9336`，约 `4.3ms/帧`）；`yolov8m-seg.pt` 在 `conf>=0.6` 下无检测，降低阈值后最高仅 `0.064` 且类别为 `sink/chair/book/toilet`，无 `carton` 类，不能替代。
- 源码确认：`camera.py:129` 使用 `yolo_model98.pt`，`camera.py:422` 按 `carton` 和 `conf>0.6` 取最高分掩码目标，未做深度范围过滤；`New1.py:289` 使用 `yoloV8_segment.pt` 检测 `pallet`。
- 对照图保存在 `/tmp/fr_auto_stack_source_models_compare.jpg`（本机临时文件，未入库）；结论：旧源码内没有更好的现成纸箱权重，继续按步骤 012 重训新模型。

### 2026-12-19：步骤 012 完成，2000 张合成纸箱数据集生成并通过校验

- 用户提供 `Train_box/` 素材（7 张原图、7 张 RGBA 抠图与 `box.png`）；清理后使用 `2/3/5/6/7/box.png` 共 6 张，排除含手的 `1.png`、`4.png`，`5.png` 仅有 16 行像素右角贴边并保留。清理后的抠图保存在仓库外 `assets/cutouts_clean/`，`Train_box/` 已加入 `.gitignore`，避免原始素材误提交。
- 背景方案按 D-032 调整：由 `training/generate_carton_synthetic_dataset.py` 生成。脚本读取 5 张 RealSense 640x480 画面，通过棕色纸箱掩码与蓝色托盘凸包、二次光照拟合补全出无纸箱托盘背景 `assets/backgrounds/camera_clean_00.jpg`–`04.jpg`（训练集用 `00/01/02`，验证集用 `03`，测试集用 `04`）；其余为 9 类程序纹理背景（`scene_composite`、`tile_floor`、`blue_pallet`、`white_table`、`concrete`、`wood`、`gradient`、`dark_metal`、`fabric`）。全量 2000 张中，清理相机背景 497 张（24.85%），程序纹理 1503 张（75.15%）。
- 先运行 20 张试运行（`14/3/3`，负样本 4 张，框 27 个），目视发现渐变背景过亮、织物纹理和木纹过于规则/偏黄、低分辨率 `box.png` 放得过大，已调整后重新生成；最终全量 2000 张（`train=1600`、`val=200`、`test=200`），负样本 240 张（12.0%），标注框 2428 个，单框短边 52–255 px（中位数 138 px），生成耗时约 247 s，数据集约 60 MB。
- `training/inspect_yolo_dataset.py` 全量校验通过：2000 张图片与 2000 个标签数量一致、负样本为空标签、所有标签格式和坐标范围合法、无损坏图片、无跨 split 重复图片、无 `background_id` 跨 split 泄漏；`previews/report.json` 中 `errors=[]`、`warnings=[]`，并生成 `preview_{train,val,test}.jpg` 抽样网格。
- 本步骤只写了 `training/` 离线脚本并生成仓库外数据集；未训练 YOLO26n、未修改 `yolo_venv`、未连接 Fairino、未运行 MoveIt 或发送机械臂运动命令。下一步编写并执行步骤 013：用本地 `ultralytics 8.4.90` + `yolo26n.pt` 在该数据集上训练，然后在 RealSense 真机上复测并与旧权重对比。

### 2026-12-19：步骤 013 完成，YOLO26n 训练与真实相机对比通过

- 按用户要求简化训练目录：将用户之前下载的 `yolo26n.pt` 复制到 `carton_yolo26/yolo26n.pt`（原文件保留，SHA256 `9b09cc8b…`），权重、`train.py`、`evaluate.py`、`_deps`、数据集与 `runs/` 统一放在 `{{TRAINING_ROOT}}/carton_yolo26/`。首次试跑缺少 `polars` 中断，随后把 `polars 2.0.0` + `polars-runtime-32 2.0.0` 装到该目录 `_deps/`，未改动 `yolo_venv`。
- 训练使用本地 `ultralytics 8.4.90`、`torch 2.2.2+cu121`、RTX 3060，`imgsz=640`、`batch=16`、`epochs=60`、`patience=15`、`seed=42`、`cache=True`；第 55 轮早停，最佳权重来自第 40 轮，耗时约 11.5 分钟，权重保存为 `carton_yolo26/best.pt`（`5.2 MB`，SHA256 前缀 `df1b23f96abd2fb10677`）。
- `val`（200 图/231 框）Precision `0.9957`、Recall `0.9998`、mAP50 `0.995`、mAP50-95 `0.995`；`test`（200 图/243 框）Precision `0.9918`、Recall `1.0`、mAP50 `0.995`、mAP50-95 `0.995`。
- 真实相机离线对比（5 张 640x480 截图）：新模型在 `conf>=0.6` 和 `conf>=0.25` 下均为 5 TP / 0 FP / 0 FN（每帧 1 框，置信度 `0.9875–0.9884`，IoU `0.805–0.854`）；旧权重 `yolo_model98.pt` 在 `conf>=0.6` 下 5 TP / 29 FP / 0 FN，在 `conf>=0.25` 下 5 TP / 48 FP / 0 FN。5 张清理后无纸箱背景上新模型 0 误检（旧模型 33/50 个误检）。
- 实时复测：RealSense 丢前 2 秒曝光预热后抓取 3 帧，新模型每帧 1 框、3 TP / 0 FP / 0 FN、IoU `0.885–0.910`、置信度 `0.9875–0.9884`；旧权重 `conf>=0.6` 每帧 8 框、0 TP / 24 FP / 3 FN。
- 证据保存在仓库外：`train.log`、`eval.log`、`eval_live.log`、`runs/carton_yolo26n/`（曲线/混淆矩阵）、`runs/eval/`（`evaluation.json` 与新旧对比图）、`runs/eval_live/`（实时 3 帧统计与对比图）、`live_captures/`。旧权重、`yolo_venv`、旧备份均未修改；未连接 Fairino、未运行 MoveIt 或发送机械臂运动命令。下一步步骤 014：把 `best.pt` 通过 `model_path` 参数接入 `fr_auto_stack_vision` 验证 ROS 2 节点链路。

### 2026-12-20：步骤 014、015 验收通过并回填

- 项目负责人现场运行 `vision_node` 并粘贴 `/vision/detected_objects` 输出，确认步骤 014 视觉节点链路通过。保存的 3 条消息均为单目标 `carton`，`frame_id=camera_color_optical_frame`，置信度 `0.9875–0.9888`，三维坐标 `([REDACTED])`、`([REDACTED])`、`([REDACTED])` m，姿态固定为单位四元数；连续静止 5 帧、空场景和退出日志未随粘贴记录保留，已如实标注。
- 步骤 015 固定工位单箱日志演练与假硬件仿真演练通过：8 个阶段、失败注入、非法参数、关节限位、假硬件反馈和顶吸朝向验证完成，实际搬运数量 `0`；同时把旧备份的 `fairino5_v6.urdf` 复制到 `src/fr_auto_stack_task/urdf/` 并更新文档路径，仿真不再依赖旧备份目录。
- 步骤 014、015 状态均更新为“已完成”；阶段 2 感知仍为“进行中”，后续待完成 `base_link` 手眼静态 TF、离线/rosbag 回放重复性和中心点稳定性验收。

### 2026-12-20：机械臂与相机移动，步骤 016 改为重新手眼标定

- 项目负责人确认机械臂和相机都已移动位置，旧手眼变换不再对应当前物理工位，步骤 016 旧版“整理旧标定值”方案作废；不改用旧矩阵，也不凭感觉微调。
- 重写 `docs/steps/016-vision-base-link-tf.md`：定义 eye-to-hand 重新标定流程、标定板实测门槛、`GetActualToolFlangePose` 位姿来源、Charuco 多样姿态采样、残差/多算法/留一检查、不入库站点配置、`base_link` 静态 TF 和 `vision_node` 验收。
- 核对当前开发机旧 `arm_control` 源码：连接会执行 `Mode(0)`、`RobotEnable(1)`，并可在 `--dragteach` 下进入 `Mode(1)` + `DragTeachSwitch(1)`。文档已将其列为需单独确认的安全条件，采集程序不得发送运动命令，结束后必须退出拖动示教。
- 离线检查 `charuco_10x7.png`：`2400×1700`，可识别 `35` 个 marker（`0–34`）和 `54` 个 Charuco 角点，结构与 `DICT_5X5_100`、`10×7` 一致；实体打印尺寸仍待现场实测。
- 本次只修改文档与索引，未创建标定/启动包代码，未连接 Fairino，未启动相机或 MoveIt，未修改旧备份、模型或训练数据。

### 2026-12-20：确定共享标定与吸盘/夹爪分流方案

- 用户提出后续同时支持两类任务：识别到纸箱时使用吸盘贴近吸取，识别到小物体时使用夹爪抓取，并希望只保留一份手眼标定。
- 确定方案 D-035：一份 `T_base_camera` 由吸盘和夹爪共用；吸盘、夹爪各自维护工具 TCP 和工具策略，视觉只输出 `class_name`、位姿、尺寸和置信度。先完成步骤 016 与吸盘纸箱基线，不提前改视觉/任务代码。
- 新建步骤 017 作为后续规划文档，明确两类别模型从 `yolo26n.pt` 独立训练、保留现有 `carton` 权重版本、按类别检查混淆矩阵、低置信度或几何条件不满足时不动作。
- 本次只更新文档与索引，未修改检测模型、接口、视觉节点或任务代码；下一步继续步骤 016：先只开相机做 Charuco 预览，再按安全确认流程采集真实标定样本。

### 2026-12-21：步骤 016 三轮标定未过门槛，暂停并转入阶段 3

- 完成 `fr_auto_stack_calibration` 与 `fr_auto_stack_bringup` 的离线实现、静态 TF 冒烟和测试；采集工具新增板面倾角/距离显示与 `min_board_tilt_deg` 门禁（默认 0 不改变行为），标定包测试 65 项通过、2 项跳过、0 失败。
- 三轮现场采集与求解均被质量门禁拒绝，未写入正式 `config/site/hand_eye.yaml`：
  - session `20261221_122015`：25 组有效，平移 RMS 8.76 mm / 旋转 RMS 1.859°，未过；
  - session `20261221_135615`：32 组有效，板倾角中位数 9.3°，平移 RMS 4.56 mm / 旋转 RMS 1.867°，未过（TSAI 发散导致算法差 341.41 mm/51.118°）；
  - session `20261221_141435`：32 组有效，板倾角 25.6–46.2°全部达标；DANIILIDIS 平移 RMS 4.63 mm、最大 10.16 mm（超 0.16 mm），旋转 RMS 0.880°、最大 1.690°；算法差 7.03 mm/0.598°、留一漂移 0.93 mm/0.135° 通过；仍差 3 项未过。
- 第三轮诊断排除离群样本、PnP 求解器、板尺寸比例和图像时序；隐含 `T_flange_board` 散布约 0.8° RMS，判断剩余误差最可能来自双面胶/纸板柔性或翘曲。暂无法直接刚性固定，用户决定标定先到此为止。
- 当时未写入正式站点配置，只保留含 `quality_passed: false` 与失败项的未验收结果；完整数据写入步骤 016 第 10 节和 `docs/PROBLEMS_AND_LESSONS.md` `CAL-07`。后续该结果由 D-037 作为临时标定写入 `config/site/hand_eye.yaml`。
- 下一步转入阶段 3：新建步骤 018 文档，创建 `fr_auto_stack_packing` 纯 Python 排样算法包，实现托盘/纸箱尺寸校验、网格排样与边界/失败语义，配套不依赖 ROS 的单元测试；待标定板刚性条件改善后再恢复步骤 016。

### 2026-12-21：按用户决定临时接受第三轮手眼标定

- 用户说明标定板不是标准标定板，当前难以达到更高精度，决定先按第三轮结果继续，后面有机会再补标定（D-037）。
- 将 session `20261221_141435` 的 DANIILIDIS 解写入不入库 `config/site/hand_eye.yaml`，元数据保留 `quality_passed: false`、`acceptance_status: provisional_accepted_by_owner`、`failed_checks: [translation_max, rotation_rms, rotation_max]`、`known_issues` 和来源 session；加载校验矩阵行列式为 +1。
- 用 `hand_eye_tf_publisher` 加载该配置做静态 TF 冒烟，在隔离域 87 中 `tf2_echo base_link camera_color_optical_frame` 返回平移 `[REDACTED] m`、四元数 `[REDACTED]`（xyzw），与配置一致；未连接机械臂和相机。
- 步骤 016 由“暂停”改为“已调整（临时接受，继续 `base_link` 验收）”。

### 2026-12-21：真实相机验证 `base_link` 视觉输出（部分通过）

- 重新构建接口、标定、启动和视觉包；修正视觉包中文注释与模块 docstring 的 flake8/pep257 格式问题后，`colcon test` 共 `88 tests, 0 errors, 0 failures, 3 skipped`。
- 清理此前残留的旧相机预览进程后，在隔离域 87 启动真实 RealSense 彩色+对齐深度、`hand_eye_tf_publisher` 和 `vision_node`；未连接 Fairino，未启动 MoveIt/`ros2_control`。
- 真实相机下 `/vision/detected_objects` 的数组及对象 Header 均为 `base_link`；独立用同帧彩色/深度手算 `R·p_camera+t` 与节点发布值误差 `2.72e-16 m`，并确认视觉节点未叠加 `0.188 m` 吸盘偏置。
- 主纸箱 14 条静止样本跨度约 x `0.91 mm`、y `1.11 mm`、z `4.01 mm`，置信度 `0.9858–0.9878`；但画面左侧边缘还有第二只局部纸箱，14 条中 13 条数组同时发布 2 个 `carton`，所以严格单箱、移位/垫高和空场景验收尚未完成。
- 节点正常退出后确认无相机/视觉/TF/机械臂进程残留，`/dev/video*` 无占用，GPU `72 MiB`。`docs/steps/016-vision-base-link-tf.md`、`docs/PROBLEMS_AND_LESSONS.md` 已回填。

### 2026-12-21：步骤 016 视觉验收完成

- 项目负责人移走画面左侧第二只纸箱后，将 `vision_node` 运行参数临时设置为 `confidence_threshold=0.9`（暂不改代码默认值和模型权重）复测。
- 严格单箱通过：清场后 10/10、垫高后 16/16、直接台面 16/16 条消息均为单目标 `carton`，数组和对象 Header 均为 `base_link`，姿态保持单位四元数。
- 三维点按场景正确变化：单箱基线均值约 `([REDACTED]) m`；垫高约 7 cm 后 `([REDACTED]) m`（x/y/z 跨度 `0.44/0.59/1.00 mm`）；直接放台面 `([REDACTED]) m`，z 相对垫高下降 `67.25 mm`（约 6.7 cm），与现场约 7 cm 一致。
- 空场景通过：拿走纸箱后 11/11 条消息 `objects=[]`、`frame_id=base_link`，无伪目标；调试图确认画面为空。
- 相机、视觉、静态 TF 均已正常关闭，无残留进程或设备占用，GPU 显存恢复 `72 MiB`。步骤 016 标记为“已完成（按 D-037 临时接受标定）”；下一步新建步骤 018，开始 `fr_auto_stack_packing` 纯 Python 排样算法包。

### 2026-12-21：步骤 018 排样算法包完成

- 用标准 `ros2 pkg create` 创建 `fr_auto_stack_packing`（`ament_python`、Apache-2.0），实现 `planner.py`：纯 Python 数据类、输入校验、网格容量与方向选择、居中摆放、托盘位姿变换、边界检查、错误语义和确定性输出；核心不导入 ROS/相机/机械臂模块。
- 单元测试覆盖接口合成算例、旋转 90°、优先原方向、精确贴边、部分网格居中、托盘姿态变换、放不下、非法输入、四元数归一化、确定性、边界/间距与无 ROS 导入检查。
- 无 ROS 环境运行核心测试：`25 passed in 0.03s`；`colcon build --symlink-install --packages-select fr_auto_stack_packing` 成功；`colcon test --packages-select fr_auto_stack_packing` 为 `27 passed, 1 skipped`（跳过项是模板版权头检查），flake8/pep257 通过。
- 安装后导入示例验证：`docs/INTERFACES.md` 第 8 节输入返回两个顶面中心 `(0.8125, 0.3000, 1.0600)` 与 `(1.1875, 0.3000, 1.0600) m`，`rotated=False`。
- 过程中未启动相机、未连接机械臂、未启动 MoveIt/`ros2_control`，未执行 `git commit`；阶段 3 状态更新为已完成，下一步进入阶段 4 任务层接线。

### 2026-12-21：步骤 020 硬件基线与 eye-in-hand + 夹爪方案切换

- 用户确认重大方案变化：放弃纸箱/吸盘，相机从外部支架移到机械臂末端支架，末端改为夹爪，目标改为抓取小物体；小物体识别模型尚未训练。
- 已确认硬件基线：FR5 控制器 `192.0.2.2`，开发机 `eno1` `192.0.2.100/24`，ping/HTTP 可达；RealSense D435 序列号 `{{CAMERA_SERIAL}}`，安装在夹爪/法兰上方支架，属于 eye-in-hand。
- 已确认夹爪控制方式：通过 X1 8 芯工具接口连接法奥工具端，使用 Fairino RPC `SetToolDO`，第一版不建立独立夹爪通信包。现场验证张开为 `DO0=1, DO1=0`，闭合为 `DO0=0, DO1=1`。
- 已记录 `run_arm_control.sh fairino 192.0.2.2 --clear --gripper close --gtime 1.5` 的实测现象：夹爪先闭合，约 1.5 s 后自动重新张开；结合现有 `arm_control` 实现，这是演示命令恢复张开安全状态的逻辑，不是故障。该命令会连接、清故障、使能并写 DO，不能视为只读操作。
- 新增 `docs/steps/020-hardware-baseline-eye-in-hand-gripper.md`，记录已验证硬件事实、夹爪 DO 语义、待测参数、方案影响和后续步骤顺序。
- 将步骤 016（eye-to-hand 标定）、步骤 017（共享 `T_base_camera` 的吸盘/夹爪规划）、步骤 019（吸盘 `goto_above`）标记为已替换/历史参考；旧 `config/site/hand_eye.yaml`、静态 `base_link → camera_color_optical_frame` TF、`0.188 m` 吸盘偏置和固定 `yaw=0` 顶吸假设退出当前默认路径。
- 保留步骤 001–015、018 的历史实现和测试；旧纸箱数据集/权重不删除但不作为新任务默认模型。下一步补测夹爪最大开口、指长/指宽、接触面、开合时间、`gripper_tcp` 位姿和小物体尺寸，再进入 eye-in-hand 标定。
- 本次只更新文档，未启动相机、未连接机械臂、未清故障或发送任何夹爪/运动命令，未执行 `git commit`。

### 2026-12-21：步骤 021 完成 `paper` 小物体模型训练与真实图验收

- 用户提供 `{{DATASET_INPUT_ROOT}}/Paper/` 的 6 张原图与 6 张对齐 RGBA 抠图，要求沿用纸箱合成训练流程，先生成图片、自动标注并训练 `Paper` 的 `best.pt`，GPU 可用；优先推进模型训练，暂不继续夹爪标定。
- 新增 `training/generate_paper_synthetic_dataset.py`，生成 `paper_synth_2000`（1600/200/200、240 负样本、2148 个框）；真实背景严格取不含目标 alpha 的区域：train 使用 `paper3` 纯净垫面 + `paper2` 工装/设备 + `paper4` 桌边难负样本，val 使用 `paper5`，test 使用 `paper6`，无背景跨 split 泄漏。
- 第一版只用纯蓝色垫面真实背景训练，6 张真实图虽全部命中但在 `paper1` 顶部米黄色桌边出现 `0.9375` 误检；没有靠提高阈值掩盖，而是补充桌边/工装真实难负样本重新生成数据并重训，第一版保留为 `best_v1.pt` 与 `runs/v1/`。
- 第二版训练：`yolo26n.pt` 从已有文件复制，`_deps` 从纸箱训练目录复制，未改 `yolo_venv`；`epochs=60, imgsz=640, batch=16, patience=15, seed=42, device=0, cache=True`，第 59 轮早停、最佳权重第 44 轮，约 12.6 分钟、显存约 2.42 GB；融合模型 122 层、2,375,031 参数、5.2 GFLOPs。
- 第二版指标：`val` P=1.0/R=0.9951/mAP50=0.995/mAP50-95=0.995；`test` P=1.0/R=0.9999/mAP50=0.995/mAP50-95=0.995；6 张真实图 `6 TP / 0 FP / 0 FN`，IoU 0.9387–0.9897，最低最高置信度 0.9622。
- 最终权重位于仓库外 `{{TRAINING_ROOT}}/paper_yolo26/best.pt`（SHA256 `ce498b4f…`，约 5.2 MB）；旧 `carton_yolo26/best.pt` 哈希保持 `df1b23f9…` 未被覆盖。训练数据、权重、日志和 runs 均不入库。
- 未连接 Fairino、未启动相机、未运行 MoveIt/`ros2_control`、未发送任何运动或夹爪命令，也未执行 `git commit`；下一步可把 `paper` 模型通过参数接入视觉节点，并在步骤 022 eye-in-hand 标定完成后做真实相机链路验收。

### 2026-12-21：步骤 023 发现 `paper` 实时问题，步骤 024 完成 `bottle` 模型训练

- `paper` 模型实时预览截图显示 `targets:1, max conf:0.74, 16.1 FPS`，检测框覆盖移动中的
  手部与卫生纸，项目负责人判断不满足抓取需求，决定寄存器目标为瓶子。已在 `PROBLEMS_AND_LESSONS.md`
  记录 `VIS-08`，步骤 023 标记为“已调整”。
- 用户提供 `{{DATASET_INPUT_ROOT}}/Bottle/` 的 8 张原图和 8 张对齐 RGBA 抠图（alpha 内与原图
  平均绝对像素差 0.36–0.51，连通域均为 1）。新增 `training/generate_bottle_synthetic_dataset.py`，
  生成 `bottle_synth_2000`（1600/200/200、247 张负样本、2108 个框）；train 背景包含纯净蓝垫、
  顶部桌边/工装、底部鞋/裤脚/地面及两张由现场 Charuco 图片生成的标定板背景，val/test 分别为
  `bottle6`/`bottle3` 纯净蓝垫，无背景跨 split 泄漏。
- 第一版 `bottle`（57 轮早停、最佳第 42 轮，0.200 h）在 8 张真实图上 8 个瓶子命中但
  `bottle5.jpg` 底部白鞋误检 0.8783；根因是训练背景未包含该类负样本。把 `bottle1/4/5`
  底部不含瓶子的鞋/地面区域加入 train 后重训，第一版保留为 `best_v1.pt` 与 `runs/v1/`，
  过程记录为 `VIS-09`。
- 第二版训练：`epochs=60, imgsz=640, batch=16, patience=15, seed=42, device=0, cache=True`，
  60 轮完成、早停最佳第 45 轮，约 12.7 分钟、显存约 2.42 GB；融合模型 122 层、
  2,375,031 参数、5.2 GFLOPs。
- 第二版指标：`val` P=1.0/R=0.9981/mAP50=0.995/mAP50-95=0.995；`test`
  P=0.9851/R=1.0/mAP50=0.9948/mAP50-95=0.9939；8 张真实图 `8 TP / 0 FP / 0 FN`，
  IoU 0.873–0.983，最低最高置信度 0.9676。
- 最终权重位于仓库外 `{{TRAINING_ROOT}}/bottle_yolo26/best.pt`
  （SHA256 `6aa92278…`，类别 `bottle`，约 5.2 MB）；旧 `carton_yolo26/best.pt` 哈希
  `df1b23f9…` 与 `paper_yolo26/best.pt` 哈希 `ce498b4f…` 均未变化。仓库内无 `.pt` 文件。
- 本步骤未连接 Fairino、未启动相机、未发送运动或夹爪命令，未执行 `git commit`；
  后续可用通用预览脚本加载 `bottle_yolo26/best.pt` 做 RealSense 实时验证。

### 2026-12-21：步骤 025 完成 `bottle` 视觉节点相机系验收

- 新增步骤文档 `docs/steps/025-bottle-vision-node-camera-frame.md`，明确本步骤只验收
  `camera_color_optical_frame`，不伪造 `base_link`、不叠加吸盘/夹爪偏置。
- `fr_auto_stack_vision.vision_node` 增加 `max_targets` 参数（`0` 不限，本步骤显式设
  `1`，按置信度降序保留最高分目标），并补充纯函数与节点回归测试；
  `colcon test --packages-select fr_auto_stack_vision` 包内 `23 passed, 1 skipped`，
  flake8/pep257 通过；`colcon test-result --verbose` 汇总 `127 tests, 0 errors, 0 failures, 4 skipped`。
- 新增 `training/verify_vision_node.py`：同时订阅 `/vision/detected_objects`、原始彩色图
  Header 和调试图，要求连续 40 条消息每帧恰好 1 个 `bottle`，检验时间戳、`frame_id`、
  置信度、有限三维点与静止极差，并保存 `verification.json` 和关键帧调试图。
- 首轮验收因 QoS 不匹配失败：D435 彩色发布端为 `RELIABLE + TRANSIENT_LOCAL`，
  原 `BEST_EFFORT` 订阅只收到部分帧导致彩色/深度偶发不同步、输出时间戳无法与彩色图
  对账。4 秒探针显示 `BEST_EFFORT` 收到 28 帧彩色图，`RELIABLE` 收到 60 帧。
  给节点增加 `sensor_qos_reliability`（默认 `reliable`）并让验收脚本改用可靠订阅后，
  5 秒窗口 `25 帧/5.0 s = 4.99 Hz`，同步告警消失、`深度无效=0`、`TF/构造失败=0`。
- 真机最终验收（D435 `{{CAMERA_SERIAL}}`，彩色+对齐深度 `640×480@15`，`bottle` 模型，
  `cuda:0`，`conf=0.9`，`max_targets=1`，`target_frame=camera_color_optical_frame`）：
  连续 `40/40` 条消息通过，`尝试=1`、`重置=0`、`最大目标数=1`，频率 `4.9963 Hz`，
  置信度 `0.9891–0.9909`（均值 `0.9901`）；x/y/z 极差分别为
  `1.5 / 2.1 / 4.0 mm`，z 均值 `0.6007 m`，所有消息时间戳与原始彩色图 Header 精确匹配。
- 调试图保存了第 1/20/40 帧：`debug_attempt01_001.png`、`debug_attempt01_020.png`、
  `debug_attempt01_040.png`，位于仓库外
  `fr_auto_stack_training/bottle_yolo26/runs/vision_node_live/`。人工复核显示框与可见瓶身
  贴合、类别/置信度正确；瓶子靠近画面右边缘，瓶底部分出画，右侧框线贴在图像边界，
  建议后续居中补拍一张完整入镜调试图。
- 相机与视觉节点已正常关闭，未发现残留进程，GPU 显存恢复约 `108 MiB`；未连接 Fairino，
  未发送任何机械臂/夹爪命令，未执行 `git commit`。
- 用户反馈 eye-in-hand 标定已完成，但本步骤结束时工作区尚未发现
  `config/site/eye_in_hand.yaml`；下一步先核验标定产物与求解结果，再验证
  `base_link` TF 链和夹爪几何/任务。

### 2026-12-22：步骤 027 完成夹爪任务离线与假硬件验证

- 项目负责人说明当前没有真机，要求先推进不依赖硬件的步骤。按步骤 027 文档完成
  夹爪接口、8 阶段搬运状态机、离线日志演练和隔离假硬件演练；未连接 Fairino、
  未启动相机、未启动 MoveIt 或真实机器人驱动。
- 新增/完善 `gripper_interface.py`、`gripper_task.py`、
  `gripper_pick_place_demo.py`、`gripper_pick_place_sim.py`，并扩展
  `fr5_kinematics.py` 支持显式 `terminal_link` / `tip_offset`、任意目标姿态 IK
  与笛卡尔关节路径采样；原步骤 015 吸盘仿真调用保持兼容。
- 为 `fr5_auto_stack_task` 补充标准 `extras_require={'test': ['pytest']}` 和 ROS 依赖
  声明，使 `colcon test` 能实际发现并运行测试。
- 验证结果：
  - `colcon build --symlink-install --packages-select fr_auto_stack_task` 成功；
  - `pytest -q src/fr_auto_stack_task/test` 为 `33 passed`；
  - `colcon test-result` 为 `33 tests, 0 errors, 0 failures, 0 skipped`；
  - 修改文件 `flake8` 通过；
  - 离线成功流程 `8/8` 阶段、夹爪 `open -> close -> open`、`real_placed_count=0`、
    `confirmed_state=unconfirmed`，占位标记齐全；离线 `lifting` 失败注入保持闭合；
  - 假硬件 `mock_components/GenericSystem` 在隔离 ROS 域 `104` 下完成 `8/8` 阶段，
    6 段运动均从 `JointState` 反算实际末端，最大位置误差 `1.77e-12 m`、姿态误差
    `0.000°`，`acceptance.passed=True`；
  - 假硬件失败注入 `descending_to_grasp`、`closing_gripper`、`lifting` 均按预期中止，
    分别得到 `MOTION_TIMEOUT`、`GRIPPER_FAULT`、`MOTION_TIMEOUT`，闭合后失败不自动张开；
  - 步骤 015 旧假硬件仿真回归 8 阶段均通过，末端误差 `0.00 mm`；
  - 控制器退出返回码 `0`，无 `ros2_control_node`、`controller_manager`、spawner、
    相机或视觉节点残留。
- 过程中修复假硬件反馈时序问题：轨迹 Action 成功后立即读取 `JointState` 会读到上一
  100 Hz 周期状态，产生约 `1.19 mm` 瞬态误差；改为在 Action 返回后等待新一帧并确认
  进入容差，已记录到 `docs/PROBLEMS_AND_LESSONS.md` 的 `SIM-02`。
- 验收产物全部位于仓库外
  `../fr_auto_stack_training/gripper_sim_027/`；文档已回填步骤 027、
  `docs/steps/README.md`、`README.md` 和 `docs/COMMAND_CHEATSHEET.md`。
- 本步骤仅确认离线/假硬件行为：步骤 026 的 `yaw_mount`、25 mm 深处有效开口、
  `T_open/T_close` 和真实夹持仍待真机实测；未执行 `git commit`。

### 2026-12-23：步骤 029 完成当前夹爪 URDF 代理模型

- 项目负责人提供夹爪外形补充信息后，新增当前夹爪版 URDF：
  `src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf`。原
  `fairino5_v6.urdf` 继续保留吸盘 `suction_cup`，只作为步骤 015 历史回归模型，
  不在同一模型中同时挂载吸盘和夹爪。
- 夹爪版 URDF 在 `flange` 下增加本体、前部横梁、左右连杆座、四根蓝绿色夹指、
  四片红色指垫、四个红色指尖端帽和 `gripper_tcp`；`gripper_tcp` 为 fixed 关节，平移
  `[0, 0, 0.175] m`，距 0.200 m 指尖 25 mm。
- 代理几何按当前可用资料建模：张开净距约 110 mm、单根指长 70 mm、
  两侧连杆座外廓约 181 mm；未实测尺寸、质量、惯量均明确标注为照片估算或占位。
  夹爪按张开状态描述，不建立开合关节。由于 `yaw_mount` 尚未实测，
  张合方向暂按 `flange +X` 建模，仅用于可视化和 TF 代理。
- 新增 `src/fr_auto_stack_task/test/test_gripper_urdf.py`，锁住夹爪结构、
  TCP 位置、开口/指长几何和 `FR5Model` 兼容性。验证结果：
  `check_urdf` 解析成功；任务包 `pytest` 为 `36 passed`；
  `colcon build --symlink-install --packages-select fr_auto_stack_task` 成功；
  `colcon test --packages-select fr_auto_stack_task` 后包内统计为
  `36 tests, 0 errors, 0 failures, 0 skipped`；新增测试文件 `flake8` 通过。
- 用新夹爪 URDF 复跑步骤 027 隔离假硬件演练：`8/8` 阶段完成，夹爪序列
  `open -> close -> open`，最大位置误差 `0.000 mm`、姿态误差 `0.000°`，
  `acceptance.passed=True`；结束后无控制器、相机或视觉节点残留。
- 本步骤只修改 URDF、测试和文档，未连接 Fairino、未启动相机/MoveIt/真实
  `ros2_control`，未发送运动或夹爪命令，未执行 `git commit`。
- 下一步补 `flange → camera` 与 `flange → gripper_tcp` 的静态 TF/配置校验，
  并继续做不依赖真机的视觉目标到任务目标数据接口测试；真实安装角、有效开口、
  开合时序和夹持结果仍需真机实测。

### 2026-12-25：步骤 030 完成 eye-in-hand TF 工具链发布与离线验收

- 项目负责人在无真机条件下要求推进 TF 工具链发布。按“文档先于行动”先写
  `docs/steps/030-eye-in-hand-tool-tf-chain.md`，再实现和验证。
- `fr_auto_stack_bringup` 新增 `transform_config.py`、`eye_in_hand_config.py`、
  `eye_in_hand_tf_publisher.py` 和 `eye_in_hand_tf_publisher` 入口；旧
  `hand_eye_config.py` 保留历史兼容接口并复用通用校验；示例
  `config/eye_in_hand.example.yaml` 增加 metadata 示例。
- 发布器只发布 `flange → camera_color_optical_frame`；`flange → gripper_tcp`
  继续由 `fairino5_v6_gripper.urdf` / `robot_state_publisher` 提供，不重复发布；
  不再发布旧 `base_link → camera_color_optical_frame`。
- 加载 `config/site/eye_in_hand.yaml` 时输出明确 warning，保留
  `quality_passed=false`、`provisional=true`、`acceptance_status=provisional_accepted_by_owner`
  及 `rotation_rms`、`rotation_max`、`method_translation_spread` 失败检查；
  未修改站点配置与标定数值。
- 验证结果：
  - `colcon build --symlink-install --packages-select fr_auto_stack_bringup` 成功；
  - `colcon test` 包内统计 `55 tests, 0 errors, 0 failures, 1 skipped`；
  - 隔离域 `93` 仅发布器阶段：`/tf_static` 只有相机外参一条边，平移误差 `0.0 m`、
    旋转矩阵最大绝对误差 `3.33e-16`；
  - 加入 `robot_state_publisher` + 虚拟关节状态后完整链路：
    `base_link → camera` 与手算矩阵误差 `1.67e-16 m / 4.44e-16`，
    `base_link → gripper_tcp` 误差 `8.36e-17 m / 0.0`；无直接
    `base_link → camera/gripper_tcp/flange` 静态 TF；
  - 缺失 `site_config` 或错误 `parent_frame` 时发布器退出码 `1` 且不发布 TF；
  - 未连接 Fairino、相机、MoveIt 或真实 `ros2_control`，测试后无相关进程残留。
- 验收产物位于仓库外 `fr_auto_stack_training/tf_chain_030/`；文档已同步
  步骤 030、步骤 028、`docs/steps/README.md`、`docs/HARDWARE_BASELINE.md`、
  `docs/COMMAND_CHEATSHEET.md` 和本文件。下一步在真机恢复后补
  `vision_node target_frame:=base_link` 真实相机验收；无真机期间继续做视觉/任务离线性接口。

### 2026-12-26：步骤 031 完成视觉单瓶快照到夹爪目标与假硬件闭环

- 项目负责人确认第一版瓶子固定朝向摆放、`yaw_mount` 先保持不变，并要求先跑通
  步骤 031；按“文档先于行动”先写
  `docs/steps/031-vision-to-gripper-target.md`，再实现、测试和回填。
- 新增纯 Python `fr_auto_stack_task/vision_target_planner.py`：
  `DetectionSnapshot`、`DetectionArraySnapshot`、`VisionTargetConfig`、
  `VisionTargetError`、`VisionTargetPlan`，以及消息属性适配
  `snapshot_from_detected_object_array()`、离线 JSON 读取
  `snapshot_from_dict()` / `load_detection_snapshot_json()` 和规划函数
  `plan_pick_place_targets()`；
  - 要求数组与目标头一致、`frame_id=base_link`、恰好一个 `bottle`、
    `confidence >= 0.9`、时间戳不过期/不超前、数值有限、尺寸合法、
    抓取/放置点在工作空间与最低安全高度内；
  - 生成 `grasp_position = detection_position + [0, 0, -0.030] m`，
    抓取和放置姿态均用 `top_down_rotation()`；不估计 `yaw`，
    不把视觉 `size` 当瓶径，不使用旧吸盘 `0.188 m` 偏置；
  - `DetectionObjectArray` 消息通过鸭子类型适配，核心模块不导入 ROS；
  - 输出显式保留 `fixed_orientation`、`yaw_mount_placeholder`、
    `transform_placeholder`、`timing_placeholder`。
- `gripper_pick_place_sim.py` 增加 `--detections-json` 及视觉阈值参数；
  传入快照时忽略手工 `--grasp`，并在启动 `ros2_control_node` 之前完成规划；
  不带该参数的原步骤 027 手工模式保持不变。
- 新增 `test/test_vision_target_planner.py`，覆盖合法目标、配置覆盖、
  空/多目标、类别/置信度/frame、头部不一致、NaN/Inf、零四元数、非正尺寸、
  过期/未来时间戳、工作空间/安全高度、非法配置、规划失败零动作、
  合法规划接 8 阶段离线状态机、JSON 解析与 ROS 消息属性适配。
- 验证结果：
  - `colcon build --symlink-install --packages-select fr_auto_stack_task` 成功；
  - 包内 `pytest -q test` 为 `56 passed`；
  - `colcon test` 后 `colcon test-result` 为
    `56 tests, 0 errors, 0 failures, 0 skipped`；
  - 新增模块与测试通过 `flake8 --max-line-length=79` 和
    `pydocstyle --convention=pep257`；修改的模拟入口通过 `flake8`；
  - 合法离线快照驱动假硬件完成 `8/8` 阶段，夹爪 `open → close → open`，
    最大位置误差 `1.77e-12 m`、姿态误差 `0.000°`，`real_placed_count=0`，
    `simulated_placed_count=1`，`acceptance.passed=true`；
  - 过期快照与低置信度快照均在启动控制器前以退出码 `2` 拒绝
    （`TARGET_STALE` / `LOW_CONFIDENCE`），未创建输出结果目录；
  - 不带 `--detections-json` 的步骤 027 手工假硬件回归完成 `8/8` 阶段、
    误差 `0.000 mm / 0.000°`。
- 验收产物位于仓库外 `fr_auto_stack_training/vision_grasp_031/`；
  未连接 Fairino、相机、MoveIt 或真实 `ros2_control`，未修改 `config/site/`、
  `yolo_venv` 或模型权重，未执行 `git commit`。下一步在无真机期间可继续做
  `RunStackTask` Action 服务/任务订阅节点与回归测试；真机恢复后再做
  `vision_node target_frame:=base_link` 到本规划器的联调。

### 2026-12-26：步骤 032 完成任务节点与 `RunStackTask` Action 隔离验收

- 按“文档先于行动”先写
  `docs/steps/032-task-node-and-run-stack-task-action.md`，再实现、测试和回填。
- 新增纯 Python `fr_auto_stack_task/task_session.py`：
  `TaskSessionConfig`、`TaskGoalRequest`、`TaskFeedback`、`TaskOutcome`、
  `TaskSessionError`、`validate_goal_request()`、`map_vision_error()`、
  `map_task_error()`、`plan_targets()`、`run_dry_run()`、`run_fake_task()`；
  - 第一版只接受 `target_count=1`；
  - `dry_run` 只做校验、规划和 8 阶段目标构造，不创建夹爪/运动后端；
  - `fake` 默认使用 `FakeGripperBackend`、`RecordingMotionBackend` 与
    `placeholder_flange_tcp_transform()`，执行 8 阶段并保留
    `transform_placeholder=true`、`timing_placeholder=true`、
    `real_placed_count=0`；
  - 支持阶段边界分段检查取消，夹爪闭合后取消不自动张开；
  - 模块不导入 `rclpy`。
- 新增 ROS 2 节点 `fr_auto_stack_task/task_node.py`
  （节点 `fr_auto_stack_task_node`，入口 `ros2 run fr_auto_stack_task task_node`）：
  - 订阅 `/vision/detected_objects`，QoS 为
    `RELIABLE + KEEP_LAST(1) + VOLATILE`；
  - 提供 `/task/run_stack_task`（`RunStackTask`）Action；
  - 使用 `ReentrantCallbackGroup` 与 `MultiThreadedExecutor` 避免 Action
    执行阻塞订阅、取消与新 Goal 回调；
  - 默认 `execution_backend=disabled`，非 dry-run 在等待观测前直接返回
    `ROBOT_NOT_READY`；`fake` 仅用于隔离测试；
  - 活动 Goal 存在时新 Goal 返回 `GoalResponse.REJECT`；
  - Feedback 发布采用 `RELIABLE + KEEP_LAST(64) + VOLATILE`。
- `gripper_task.py` 增加可选 `phase_callback`，兼容旧调用与步骤 027/031
  回归；`setup.py` 增加 `task_node` 入口；`package.xml` 增加
  `fr_auto_stack_interfaces` 运行依赖；未修改任何 `.msg` / `.action` 字段。
- 新增 `test/test_task_session.py` 与 `test/test_task_node.py`，覆盖 Goal
  校验、错误码映射、dry-run、fake 8 阶段、夹爪 `open -> close -> open`、
  过期/空目标/低置信度/错误 frame/NaN/越界、禁用后端、无消息超时、并发
  Goal 拒绝、运行中取消、非法启动参数与无残留进程。
- 验证结果：
  - `colcon build --symlink-install --packages-select fr_auto_stack_task` 成功；
  - 包内 `pytest -q test` 为 `98 passed`；
  - `colcon test` 后 `colcon test-result` 为
    `98 tests, 0 errors, 0 failures, 0 skipped`；
  - 新增/修改文件通过 `flake8 --max-line-length=79` 与
    `pydocstyle --convention=pep257`；
  - 独立验收 `training/verify_task_action_032.py` 在隔离域 `95` 通过
    `101` 项检查（`failed_checks=[]`），覆盖无消息超时、非法 Goal、
    disabled 非 dry-run、合法 dry-run、过期/空/低置信度/错误 frame/越界、
    fake 8 阶段成功、并发 Goal 拒绝与运行中取消；
  - 验收产物位于仓库外 `fr_auto_stack_training/task_action_032/`；任务节点
    子进程退出码均为 `0`，结束后无残留。
- 发现并记录两个问题（详见 `docs/PROBLEMS_AND_LESSONS.md`）：
  1. `ActionServer` 默认 Feedback publisher 深度为 10，fake 瞬时 12 条
     Feedback 会丢掉最早的 `waiting_for_observations` 与 `validating`；
     已改为 `KEEP_LAST(64)`，测试客户端同样使用该 QoS；
  2. `rclpy` `ActionClient` 被拒绝 Goal 返回 `ClientGoalHandle(accepted=False)`
     而非 `None`，测试改为按 `accepted` 判断。
- 未连接 Fairino、真实相机、MoveIt 或真实 `ros2_control`，未修改
  `config/site/`、`yolo_venv` 或模型权重，未执行 `git commit`。下一步实现
  `FollowJointTrajectory` / `ros2_control` 运动适配器与 `mock_components`
  完整 launch 回归；真机恢复后再做真实相机 `vision_node target_frame:=base_link`
  联调。
