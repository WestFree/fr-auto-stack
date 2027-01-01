# 步骤 010：创建模拟视觉节点并贯通检测消息发布

> 状态：已完成  
> 所属阶段：阶段 2（感知）  
> 前置条件：步骤 008、009 已完成；`fr_auto_stack_vision` 可构建、几何与接口构造函数已通过 14 项单元测试；当前实验仍在运行，禁止干扰训练、GPU 和 `yolo_venv`  
> 执行方式：按调整后的 D-025，由助手生成并验证完整可运行代码，项目负责人重点理解 ROS 2 节点、发布者和数据流  
> 安全级别：仅使用系统 ROS 2 Humble、CPU 和隔离的本地 DDS 域；不打开相机、不运行 YOLO、不连接机械臂、不修改虚拟环境或训练目录  
> 最近更新：2026-12-19

## 目标

在接入真实相机和 YOLO 之前，先建立并验证第一阶段 ROS 2 感知节点骨架：

1. 创建 `mock_vision_node.py`，实现一个最小 `rclpy` 节点；
2. 通过参数配置输出话题、`frame_id` 和发布频率；
3. 在定时器回调中构造两组合成箱子检测结果；
4. 使用步骤 009 的接口构造与校验函数生成 `DetectedObjectArray`；
5. 按接口文档约定配置 QoS：`Reliable`、`KeepLast(1)`、`Volatile`；
6. 在独立 `setup.py` 的 `console_scripts` 中注册 `mock_vision_node` 可执行入口；
7. 增加 ROS 2 集成测试，确认另一个节点能够实际收到字段合法的检测消息；
8. 用隔离的 `ROS_DOMAIN_ID` 和 `ROS_LOCALHOST_ONLY=1` 运行，避免干扰现有 ROS 图或真机。

本步骤验证的是“节点骨架 + 接口发布链路”，**不是**最终感知节点。节点名称明确带有 `mock_`，避免把合成检测误当作真机数据。

## 非目标

- 不订阅图像、深度图或 `CameraInfo`；
- 不打开 RealSense 相机，不启动 `realsense2_camera`；
- 不导入或运行 `ultralytics`、PyTorch、YOLO 或任何 GPU 程序；
- 不运行 `MoveIt`、`ros2_control`、Fairino RPC 或任何机械臂运动命令；
- 不修改 `fr_auto_stack_interfaces` 的字段定义；
- 不修改 `$HOME/yolo_venv`，不安装 pip 包，不访问训练目录；
- 不创建 launch 文件；完整启动组合留到阶段 5。

## 本步骤分工

### 助手生成的代码（项目负责人审阅关键逻辑）

| 文件 | 作用 |
| --- | --- |
| `src/fr_auto_stack_vision/fr_auto_stack_vision/mock_vision_node.py` | ROS 2 模拟视觉节点：参数、QoS 发布者、定时器和合成检测结果 |

### 助手直接生成的非核心文件

| 文件 | 改动 |
| --- | --- |
| `src/fr_auto_stack_vision/setup.py` | 在 `console_scripts` 注册 `mock_vision_node` |
| `src/fr_auto_stack_vision/test/test_mock_vision_node.py` | 隔离本地域内的发布/订阅集成测试 |
| `docs/steps/010-mock-vision-node.md` | 本步骤文档和结果回填 |
| `docs/steps/README.md`、`docs/REFACTORING.md`、`README.md` | 进度和结果同步 |

## 要理解的概念

### 1. ROS 2 节点和 Topic

`rclpy` 节点是进程中的 ROS 2 参与者。节点在构造函数里声明参数、创建发布者/订阅者，再交给执行器（executor）后台处理回调。本步骤的发布者是：

```text
/vision/detected_objects
类型：fr_auto_stack_interfaces/msg/DetectedObjectArray
```

### 2. QoS 匹配

接口文档约定检测结果使用 `Reliable`、`KeepLast(1)`、`Volatile`。发布者显式设置这个 QoS，避免把不存在的 JSON、数组下标或默认队列行为带回来。`KeepLast(1)` 表示只关心最近一帧感知结果，旧帧不积压。

### 3. 时间戳和 `frame_id`

每条消息的 `Header.stamp` 使用节点当前 ROS 时间 `get_clock().now().to_msg()`，不是文件时间或人工写死的时间；`frame_id` 通过参数控制，默认 `base_link`，表示位姿坐标系。

### 4. 为什么先用 mock 节点

真实相机与 YOLO 一旦接入，就会引入相机驱动、模型权重、GPU 和设备状态。先用纯粹的合成检测验证：

- 节点能启动、发布并能被另一个节点收到；
- `DetectedObjectArray` 的字段、Header 和时间戳正确；
- QoS、参数和接口构造逻辑正常；
- 不依赖 GPU 或机器人即可做回归测试。

### 5. 为什么用隔离 DDS 域

测试命令显式使用：

```bash
ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
```

这样测试中的发布者/订阅者只在本机独立域通信，不会和可能的真机 ROS 2 网络发生发现或消息交集。

## 操作步骤

### 1. 确认前置状态

```bash
cd {{REPO_ROOT}}
test -f src/fr_auto_stack_vision/fr_auto_stack_vision/geometry.py
test -f src/fr_auto_stack_vision/package.xml
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 pkg prefix fr_auto_stack_vision
```

### 2. 生成模拟节点和入口

助手直接生成：

- `mock_vision_node.py`；
- `setup.py` 的 `console_scripts` 入口：

```python
entry_points={
    'console_scripts': [
        'mock_vision_node = fr_auto_stack_vision.mock_vision_node:main',
    ],
},
```

不要启动真实相机或任何机械臂节点。

### 3. 构建感知包

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select fr_auto_stack_vision --symlink-install
```

### 4. 运行纯 CPU 单元和集成测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

mkdir -p /tmp/fr_auto_stack_ros_log

ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 \
ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log \
python3 -m pytest -q \
  src/fr_auto_stack_vision/test/test_geometry.py \
  src/fr_auto_stack_vision/test/test_mock_vision_node.py
```

集成测试在同一进程中创建 `MockVisionNode` 和一个普通订阅节点，使用 `SingleThreadedExecutor` 驱动双方，等待收到至少一帧 `DetectedObjectArray`，然后检查 Header、两个合成对象、四元数、尺寸、置信度和对象头一致性。`ROS_LOG_DIR` 指向 `/tmp`，避免测试日志写入工作区或依赖主目录写权限。

### 5. 检查可执行入口（只启动模拟节点）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

mkdir -p /tmp/fr_auto_stack_ros_log

ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 \
ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log \
timeout --preserve-status -s INT 2 \
  ros2 run fr_auto_stack_vision mock_vision_node
```

该命令只启动 `mock_vision_node`，2 秒后发送 `SIGINT`；不启动相机、YOLO 或 MoveIt。

## 预期结果

- `colcon build --packages-select fr_auto_stack_vision --symlink-install` 成功；
- `ros2 pkg executables fr_auto_stack_vision` 出现 `mock_vision_node`；
- `pytest` 中几何单测和节点集成测试全部通过；
- 订阅节点收到 `DetectedObjectArray`，`header.frame_id == 'base_link'`，时间戳非零；
- 消息包含两个 `mock-box-*` 对象，所有 header 的 frame/stamp 与数组头一致；
- 合成对象字段通过 `geometry.make_detected_object` 与数组构造校验；
- 测试与节点运行只在本机隔离域 `ROS_DOMAIN_ID=87`，没有启动真实设备程序。

## 验收标准

- `mock_vision_node.py` 存在，且只导入 ROS 2、`fr_auto_stack_interfaces` 和步骤 009 的纯几何模块；
- `setup.py` 注册 `mock_vision_node` 入口；
- 集成测试验证真实发布/订阅链路，而不是直接调用函数后断言；
- `colcon build` 和 `pytest` 均通过；
- 没有启动相机、YOLO、GPU、MoveIt、`ros2_control` 或 Fairino 连接；
- 实际结果已回填，步骤索引和总纲状态已同步。

## 常见错误与排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| 找不到 `mock_vision_node` 可执行文件 | `setup.py` 未更新或未重新构建 | 检查 `console_scripts`，重新构建并 `source install/setup.bash` |
| 订阅端收不到消息 | 发布/订阅 QoS 不兼容或测试域不同 | 确认使用同一 `ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1`，并核对 Reliable/KeepLast(1) |
| 节点导入失败 | 未 source ROS 2 或接口包 | 执行 `source /opt/ros/humble/setup.bash && source install/setup.bash` |
| 消息 Header 为空或时间戳为零 | 没有使用节点时钟构造 Header | 使用 `self.get_clock().now().to_msg()` 和参数 `frame_id` |
| 测试进程残留 | 集成测试没有在 `finally` 中 destroy/shutdown | 检查测试清理逻辑，不通过 `pkill` 清理整个系统 |
| 误启动相机或 GPU 程序 | 操作超出本步骤安全边界 | 立即停止并反馈，不干预正在运行的实验 |

## 安全说明

本步骤只能运行 CPU 侧的模拟节点和测试：

- 不使用 `ultralytics`、`torch`、CUDA 或任何模型权重；
- 不打开 RealSense、不启动 `realsense2_camera`；
- 不连接 Fairino、不运行 MoveIt 或 `ros2_control`；
- 不修改 `$HOME/yolo_venv`、训练目录或现有实验进程；
- 所有 ROS 测试使用隔离环境变量 `ROS_DOMAIN_ID=87` 和 `ROS_LOCALHOST_ONLY=1`；
- 日志写入 `/tmp/fr_auto_stack_ros_log`，不写入工作区；
- 不把模拟节点接入真机默认启动配置。

## 实际结果

### 0. 执行前状态

```text
步骤 009 已完成，geometry.py 与 14 项几何/接口测试通过；
fr_auto_stack_vision 可构建；当前实验仍在运行，未操作 GPU、相机、yolo_venv
或训练目录；本步骤继续使用系统 ROS 2 Humble 和隔离本地域。
```

### 1. 节点代码与入口

```text
新增：
  src/fr_auto_stack_vision/fr_auto_stack_vision/mock_vision_node.py
  src/fr_auto_stack_vision/test/test_mock_vision_node.py

mock_vision_node.py：
  - Node 名称 fr_auto_stack_mock_vision
  - 参数 output_topic、frame_id、publish_rate_hz
  - QoS：Reliable / KeepLast(1) / Volatile
  - 定时器回调构造两个合成目标并用 geometry 校验函数生成消息
  - 全部注释使用中文，标准 ROS 2 术语保留英文

setup.py 注册入口：
  mock_vision_node = fr_auto_stack_vision.mock_vision_node:main
```

### 2. 构建结果

```text
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select fr_auto_stack_vision --symlink-install

最终结果：
  Finished <<< fr_auto_stack_vision [1min 0s]
  Summary: 1 package finished [1min 0s]
  退出码为 0

ros2 pkg executables fr_auto_stack_vision
  fr_auto_stack_vision mock_vision_node
```

### 3. 单元测试与集成测试

```text
执行：
  mkdir -p /tmp/fr_auto_stack_ros_log
  ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 \
  ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log \
  python3 -m pytest -q \
    src/fr_auto_stack_vision/test/test_geometry.py \
    src/fr_auto_stack_vision/test/test_mock_vision_node.py

结果：
  ............... [100%]
  15 passed in 0.72s

Flake8 与 PEP 257 对新增文件的检查均通过。
测试首次在受限终端运行时，因 ~/.ros/log 不可写而在 rclpy.init 阶段失败；
按文档把 ROS_LOG_DIR 指向 /tmp/fr_auto_stack_ros_log 后通过，消息逻辑无问题。

跨进程冒烟检查（同一隔离域）：
  ros2 node list --no-daemon
    -> /fr_auto_stack_mock_vision
  ros2 topic list -t --no-daemon
    -> /vision/detected_objects [fr_auto_stack_interfaces/msg/DetectedObjectArray]
  ros2 topic echo --once --no-daemon \
    --qos-reliability reliable --qos-durability volatile --qos-depth 1 \
    /vision/detected_objects fr_auto_stack_interfaces/msg/DetectedObjectArray
    -> 收到完整 DetectedObjectArray：
       header.frame_id=base_link，stamp 非零；
       objects 共 2 项：mock-box-0、mock-box-1；
       class_name=carton，size=(0.30, 0.20, 0.15) m；
       朝向分别为单位四元数与绕 +z 旋转 90° 的四元数；
       confidence 分别约为 0.95 与 0.90。

节点日志：
  [INFO] [fr_auto_stack_mock_vision]: 模拟视觉节点开始向
  /vision/detected_objects 发布 2 个检测目标

超时发送 SIGINT 后模拟节点正常退出，退出码为 0；没有残留本次启动的节点。
```

### 4. 结论与下一步

```text
步骤 010 验收通过：模拟视觉节点已可启动并发布 DetectedObjectArray，
隔离本地域内跨进程订阅验证成功；QoS、参数、时间戳、frame_id 和接口构造
均与文档一致。

阶段 2 仍为“进行中”，本步骤只验证了模拟发布链路，尚未完成真实相机输入、
YOLO 检测、深度反投影和离线图像/rosbag 验证。

本步骤未启动相机、YOLO、MoveIt、ros2_control 或 Fairino，未修改 yolo_venv、
训练目录或旧备份；下一步拟编写步骤 011（检测器适配边界与 CPU 离线输入/输出
回放，不加载 YOLO）。等实验结束并确认 GPU 状态后，再进入真实 YOLO/RealSense
离线验证。
```
