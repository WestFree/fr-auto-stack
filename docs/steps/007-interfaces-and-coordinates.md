# 步骤 007：定义第一批接口与坐标契约

> 状态：已完成  
> 所属阶段：阶段 1（接口与坐标系）  
> 前置条件：步骤 006 已完成；`fr_auto_stack_interfaces` 空包可构建；`exp017` 训练可以继续运行  
> 执行方式：用户已授权“可以进行 007”；助手按本文档操作、构建并回填结果  
> 安全级别：只写文档、ROS 2 接口定义并构建单接口包；不运行相机、YOLO、MoveIt、ros2_control、Fairino RPC，不发送任何运动命令  
> 最近更新：2026-12-19

## 目标

在写业务节点之前，把模块之间的第一批“说话方式”冻结为可编译、可检查的 ROS 2 接口：

1. 建立独立、可追溯的坐标与接口规范文档 `docs/INTERFACES.md`；
2. 明确 TF 树、物体顶面中心/轴向/尺寸、手眼标定和吸盘 TCP 的归属；
3. 在 `fr_auto_stack_interfaces` 中定义箱子检测、托盘检测、排样结果和任务 Action；
4. 只构建该接口包，并用 `ros2 interface show` 验证所有定义；
5. 不实现感知、排样、任务或启动节点。

## 为什么先做这一步

旧工程已经暴露出接口问题：

- `camera.py:343-350` 把箱子位姿加上 `suction_offset_z=0.188` 后，用 `Float32MultiArray[7]` 发布“法兰目标”；
- `camera.py:165-170` 把相机到手眼标定矩阵硬编码在检测节点中；
- `New1.py:350-357` 使用同一无字段数组发布目标，并订阅 `/cmd` 的 `Int32` 作为完成信号；
- `New1.py:555-560` 把箱高 `0.26 m` 的一半直接加到托盘顶面映射后的目标 z，坐标含义混合在业务代码里；
- `pose_goal_node.py:82-104` 对每条消息直接起线程执行运动，`:168-169` 完成后发布 `/cmd` 并关闭整个节点。

这些问题不能靠“先写节点，以后再统一”解决。接口和坐标系必须先成为各包共同遵守的文档契约。

## 非目标

- 不创建 `fr_auto_stack_vision`、`fr_auto_stack_packing`、`fr_auto_stack_task` 或 `fr_auto_stack_bringup` 的代码；
- 不修改或复制旧备份目录；
- 不运行 `realsense2_camera`、相机采集、YOLO 推理或任何 GPU 程序；
- 不运行 MoveIt、`ros2_control`、Fairino RPC，不使能或移动机械臂；
- 不修改 `$HOME/yolo_venv`，不安装新 apt/pip 包；
- 不定义 `ComputePacking.srv`：排样核心在架构上是纯 Python 库、由任务包进程内调用，当前没有独立远程调用需求；
- 不提前定义机器人硬件状态消息；待硬件适配阶段根据 Fairino 单一连接需要再设计。

## 要理解的概念

### 1. 接口包是什么

`fr_auto_stack_interfaces` 是 `ament_cmake` 包，只包含 `.msg`、`.srv`、`.action` 定义。构建时 `rosidl` 为 C++、Python 等生成代码；其他 ROS 2 包依赖它，而不是各自复制字段约定。

### 2. 为什么用 `geometry_msgs/Pose`

`Pose` 自带命名的 `position` 和 `orientation(x, y, z, w)`，配合 `Header.frame_id` 和时间戳，能消除 `[x,y,z,qx,qy,qz,qw]` 数组的隐式下标。ROS 四元数顺序是 `x, y, z, w`，不是 `w, x, y, z`。

### 3. 为什么视觉不能输出吸盘偏置

相机回答“物体在哪里、朝向如何”；任务层和工具描述回答“吸盘尖端相对法兰在哪里”。两者变化原因不同，混在一起会让重新标定、换工具、换任务都修改视觉代码。

### 4. Topic 与 Action 的分工

- Topic：持续发布当前感知结果，消费者取最新有效帧；
- Action：可能耗时、需要进度反馈、可取消并返回明确结果的机械臂任务。
- 第一批不创建 Service；没有独立查询/计算的跨进程需求。

## 接口与坐标契约摘要

完整规范见 [`docs/INTERFACES.md`](../INTERFACES.md)。本步骤冻结的核心内容如下。

### 坐标约定

```text
base_link
├── tool0
│   └── suction_tip
└── camera_link
    └── camera_color_optical_frame
```

- 箱子、托盘、放置目标的原点都在**顶面中心**；
- `x` 沿长边，`y` 沿短边，`z` 垂直顶面朝外；
- 距离用米、角度用弧度、四元数用 `geometry_msgs/Pose` 的 `x/y/z/w`；
- 像素反投影在 `camera_color_optical_frame` 中完成；
- 手眼标定只保留一份静态 TF；吸盘长度由 `tool0 -> suction_tip` 表达；
- 视觉消息不包含任何工具偏置或法兰目标。

### 新增接口文件

| 类型 | 定义 | 关键字段/语义 |
| --- | --- | --- |
| msg | `DetectedObject.msg` | `Header`、`object_id`、`class_name`、顶面中心 `Pose`、`Vector3 size`、`confidence` |
| msg | `DetectedObjectArray.msg` | 批快照 `Header`、`DetectedObject[] objects` |
| msg | `TrayDetection.msg` | `Header`、`tray_id`、托盘顶面 `Pose`、`Vector3 size`、`confidence` |
| msg | `Placement.msg` | `index`、目标物体顶面 `Pose`、`rotated` |
| msg | `PackingPlan.msg` | `Header`、`success`、`error_code`、`message`、`Placement[] placements` |
| action | `RunStackTask.action` | Goal: `target_count`、`dry_run`；Result: `success`、`placed_count`、`error_code`、`message`；Feedback: `phase`、`current_index`、`total`、`progress` |

### 放置位姿的计算含义

`Placement.pose` 是被放置箱子的目标顶面中心，而不是托盘表面点。箱子要落在托盘顶面上时，沿托盘/箱子的 `+z` 抬升一个箱高 `size.z`：

```text
placement.position = tray_pose * [x_tray, y_tray, item_size.z]
placement.orientation = tray_pose.orientation * Rz(0 或 +90°)
```

`docs/INTERFACES.md` 第 8 节给出一份合成算例，验证 `0.260 m` 箱高对应 `0.260 m` 的顶面抬升，箱底正好落到托盘顶面。

## 操作步骤

### 1. 先写规范文档

本步骤已先新增 `docs/INTERFACES.md` 和本文档，再修改任何接口文件。若后续发现合同有误，先修改文档，再改代码并重新构建。

### 2. 创建接口目录

```bash
cd {{REPO_ROOT}}/src/fr_auto_stack_interfaces
mkdir -p msg action
```

写入以下 `.msg` / `.action` 文件，字段与 `docs/INTERFACES.md` 完全一致。接口文件中的说明注释使用中文，`Goal`、`Result`、`Feedback` 等标准 ROS 2 术语保留英文；注释只解释单位、坐标系和约束，不写现场标定值：

```text
msg/DetectedObject.msg
msg/DetectedObjectArray.msg
msg/TrayDetection.msg
msg/Placement.msg
msg/PackingPlan.msg
action/RunStackTask.action
```

字段定义不在步骤文档中重复维护，以 `docs/INTERFACES.md` 和包内文件为准。

### 3. 更新 `package.xml`

保留原有维护者、Apache-2.0 声明和 `ament_cmake` 构建类型，增加接口生成/运行依赖：

```xml
<buildtool_depend>rosidl_default_generators</buildtool_depend>
<depend>action_msgs</depend>
<depend>geometry_msgs</depend>
<depend>std_msgs</depend>
<exec_depend>rosidl_default_runtime</exec_depend>
<member_of_group>rosidl_interface_packages</member_of_group>
```

### 4. 更新 `CMakeLists.txt`

保留 `ament_cmake` 和 lint 测试配置，查找生成依赖并调用 `rosidl_generate_interfaces`：

```cmake
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DetectedObject.msg"
  "msg/DetectedObjectArray.msg"
  "msg/TrayDetection.msg"
  "msg/Placement.msg"
  "msg/PackingPlan.msg"
  "action/RunStackTask.action"
  DEPENDENCIES action_msgs geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
```

### 5. 只构建接口包

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
colcon build --packages-select fr_auto_stack_interfaces --symlink-install
```

不要并行构建其他业务包，也不要启动任何 ROS 节点。

### 6. 检查接口

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 pkg prefix fr_auto_stack_interfaces
ros2 interface list | grep 'fr_auto_stack_interfaces'

ros2 interface show fr_auto_stack_interfaces/msg/DetectedObject
ros2 interface show fr_auto_stack_interfaces/msg/DetectedObjectArray
ros2 interface show fr_auto_stack_interfaces/msg/TrayDetection
ros2 interface show fr_auto_stack_interfaces/msg/Placement
ros2 interface show fr_auto_stack_interfaces/msg/PackingPlan
ros2 interface show fr_auto_stack_interfaces/action/RunStackTask
```

可额外只读检查 Python 生成模块是否可导入（不会启动节点）：

```bash
python3 - <<'PY'
from fr_auto_stack_interfaces.msg import (
    DetectedObject,
    DetectedObjectArray,
    PackingPlan,
    Placement,
    TrayDetection,
)
from fr_auto_stack_interfaces.action import RunStackTask

print("DetectedObject fields:", list(DetectedObject.get_fields_and_field_types()))
print("RunStackTask goal fields:", list(RunStackTask.Goal.get_fields_and_field_types()))
PY
```

## 预期结果

- `colcon` 只构建 `fr_auto_stack_interfaces`，并报告 `Summary: 1 package finished`；
- `ros2 interface list` 出现 5 个 `msg` 和 1 个 `action`；
- `ros2 interface show` 显示完整字段及注释，没有数组下标协议；
- Python 生成模块可导入，字段名与文档一致；
- `git status` 中只有文档、接口源文件和包配置，没有 `build/install/log`；
- 没有启动任何节点，没有访问相机、GPU、训练目录或机械臂。

## 验收标准

- `docs/INTERFACES.md` 与 `docs/steps/007-interfaces-and-coordinates.md` 已存在并相互引用；
- `fr_auto_stack_interfaces` 成功构建；
- 5 个 `.msg` 和 1 个 `.action` 均可通过 `ros2 interface show` 查看；
- 每个位姿都有 `Header.frame_id` 和时间戳语义，单位、原点、轴向和 TCP 偏移归属明确；
- 接口文件和 `CMakeLists.txt` 中的说明性注释使用中文，标准 ROS 2 术语保留英文；
- 接口中没有 `Float32MultiArray`、`/cmd` 整数协议、现场 IP/标定矩阵或账号密码；
- 第一方包仍声明 `Apache-2.0`，未修改第三方代码或旧备份；
- 实际命令输出已回填到本文档，步骤索引和总纲状态已同步。

## 常见错误与排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| `Unknown package 'fr_auto_stack_interfaces'` | 忘记 `source install/setup.bash` 或构建失败 | 先看 `colcon` 完整输出，再重新 source |
| `Could not find a package configuration file provided by "rosidl_default_generators"` | 未 source `/opt/ros/humble/setup.bash` | 重新 source 后重建 |
| Action 生成报缺少 `action_msgs` | `package.xml` 或 `rosidl_generate_interfaces DEPENDENCIES` 漏写 | 按上面配置补齐 |
| `ros2 interface show` 找不到类型 | 源文件未加入 `rosidl_generate_interfaces` 或构建未安装 | 检查 CMake 列表并重建 |
| `git status` 出现 `build/install/log` | `.gitignore` 被破坏 | 恢复忽略规则，不要提交构建产物 |

## 安全说明

本步骤只有文本编辑和接口代码生成。不得为了“顺便验证”而启动相机、训练、MoveIt、`ros2_control` 或 Fairino 控制进程。若终端中已有用户启动的真机进程，不接管、不终止、不发送话题/服务/Action 请求。

## 实际结果

### 0. 执行前状态

```text
fr_auto_stack_interfaces 仅有步骤 006 生成的 package.xml、CMakeLists.txt 和 LICENSE，
没有 msg/ 或 action/ 定义；步骤 007 开始前工作区为干净状态。
```

### 1. 接口定义与包配置

```text
已先写入 docs/INTERFACES.md 和步骤 007 文档，再新增：
  msg/DetectedObject.msg
  msg/DetectedObjectArray.msg
  msg/TrayDetection.msg
  msg/Placement.msg
  msg/PackingPlan.msg
  action/RunStackTask.action

package.xml 增加 rosidl_default_generators、rosidl_default_runtime、
action_msgs、geometry_msgs、std_msgs 及 rosidl_interface_packages 分组；
CMakeLists.txt 调用 rosidl_generate_interfaces 并导出 rosidl_default_runtime。
接口说明注释使用中文，`Goal`、`Result`、`Feedback` 标题保留英文。
```

### 2. 构建输出摘要

```text
首次构建期间主机发生死机重启，终端会话被中断；重启后确认
build/fr_auto_stack_interfaces/colcon_build.rc 返回码为 0，安装产物完整。

接口注释改为中文后再次执行：
colcon build --packages-select fr_auto_stack_interfaces --symlink-install

输出：
Starting >>> fr_auto_stack_interfaces
Finished <<< fr_auto_stack_interfaces [4.23s]
Summary: 1 package finished [4.40s]
命令退出码为 0。
```

### 3. `ros2 interface show` 与生成模块检查

```text
ros2 pkg prefix fr_auto_stack_interfaces
  -> {{REPO_ROOT}}/install/fr_auto_stack_interfaces

ros2 interface list 可找到：
  fr_auto_stack_interfaces/msg/DetectedObject
  fr_auto_stack_interfaces/msg/DetectedObjectArray
  fr_auto_stack_interfaces/msg/TrayDetection
  fr_auto_stack_interfaces/msg/Placement
  fr_auto_stack_interfaces/msg/PackingPlan
  fr_auto_stack_interfaces/action/RunStackTask

6 个接口均通过 ros2 interface show 显示完整字段，中文注释正常显示。
Python 生成模块导入检查通过：
  DetectedObject: ['header', 'object_id', 'class_name', 'pose', 'size', 'confidence']
  PackingPlan: ['header', 'success', 'error_code', 'message', 'placements']
  RunStackTask.Goal: ['target_count', 'dry_run']
  RunStackTask.Result: ['success', 'placed_count', 'error_code', 'message']
  RunStackTask.Feedback: ['phase', 'current_index', 'total', 'progress']
git diff --check 无输出。
```

### 4. 结论与下一步

```text
步骤 007 已满足全部验收标准：接口包可构建、6 个接口可查询、坐标和字段语义有
文档约束、说明注释使用中文且标准术语保留英文。本步骤未启动相机、YOLO、MoveIt、ros2_control
或 Fairino 控制进程，未修改 yolo_venv 或训练目录。

步骤 005 仍待执行：用户报告主机重启导致 exp017 提前结束，需先由用户确认训练
和 GPU 状态，再决定是否补装 transforms3d==0.4.2。下一步可在确认后编写步骤 008
（创建感知包骨架，不启动相机或模型推理）。
```
