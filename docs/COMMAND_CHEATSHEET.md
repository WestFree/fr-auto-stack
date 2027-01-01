# 命令行常规操作速查

> 最后整理：2026-12-25  
> 适用范围：Ubuntu 22.04、ROS 2 Humble、法奥 FR5、RealSense D435I  
> 安全边界：本文只收录查看、构建、测试、相机和离线仿真命令，不包含向真机发送运动指令的操作。

本文把重构过程中常用的命令行操作集中在一处，方便快速复制。每个步骤的详细验收条件仍以 `docs/steps/` 下的步骤文档为准。

## 0. 快速索引

| 想做什么 | 对应章节 | 关键命令或工具 |
| --- | --- | --- |
| 编译、查看接口、跑单元测试 | 第 2 节 | `colcon build`、`ros2 interface show`、`pytest` |
| 看节点、话题、消息频率和接口 | 第 3 节 | `ros2 node list`、`ros2 topic list -t`、`ros2 topic echo` |
| 在 RViz 中查看 FR5 URDF 和虚拟关节 | 第 4.1 节 | `robot_state_publisher`、`joint_state_publisher_gui`、`rviz2` |
| 发布、查询 eye-in-hand 静态 TF | 第 4.2 节 | `eye_in_hand_tf_publisher`、`tf2_echo` |
| 启动 RealSense 相机并检查画面 | 第 5 节 | `ros2 launch realsense2_camera rs_launch.py`、`rqt_image_view` |
| 实时打开摄像头看 YOLO 检测 | 第 6 节 | `carton_yolo26/live_preview.py` |
| 启动正式视觉节点发布检测结果 | 第 7 节 | `fr_auto_stack_vision.vision_node` |
| 做单箱或夹爪日志演练、假硬件轨迹演练、任务节点 Action 验收 | 第 8 节 | `single_carton_demo`、`single_carton_sim`、`gripper_pick_place_demo`、`gripper_pick_place_sim`、`task_node`、`verify_task_action_032.py` |
| 训练/评估纸箱模型、排查问题 | 第 9、10 节 | `train.py`、`evaluate.py`、`nvidia-smi`、`pgrep` |

## 1. 常用路径与默认环境

| 名称 | 路径或值 |
| --- | --- |
| 工程目录 | `{{REPO_ROOT}}` |
| 训练与模型目录 | `{{TRAINING_ROOT}}/carton_yolo26` |
| 新模型权重 | `{{TRAINING_ROOT}}/carton_yolo26/best.pt` |
| FR5 模型 URDF | `{{LEGACY_WORKSPACE}}/fr_auto_stack_backup/src/fairino_test/src/fairino_description/urdf/fairino5_v6.urdf` |
| 当前真机夹爪版 URDF | `{{REPO_ROOT}}/src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf` |
| fairino_description 安装前缀 | `{{LEGACY_WORKSPACE}}/fr_auto_stack_backup/install/fairino_description` |
| 相机、视觉、预览常用 ROS 域 | `ROS_DOMAIN_ID=87` |
| 假硬件仿真内部 ROS 域 | `103`（由仿真脚本自己设置） |
| TF 工具链离线验收域 | `93`（步骤 030 离线验收使用） |

大多数命令先在工程目录中执行：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
```

如果本仓库的包已经构建过，再加载本工作区：

```bash
source install/setup.bash
```

所有需要互相通信的终端必须使用相同的 `ROS_DOMAIN_ID`。如果某个终端看不到另一个终端的话题或节点，先检查是否执行了 `source`、域号是否一致、是否设置了 `ROS_LOCALHOST_ONLY=1`。

## 2. 构建、接口查看与测试

### 2.1 构建工作区

构建整个工作区：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

只构建某一个包，例如视觉包：

```bash
colcon build --symlink-install --packages-select fr_auto_stack_vision
```

只构建接口包：

```bash
colcon build --symlink-install --packages-select fr_auto_stack_interfaces
```

构建后必须重新执行 `source install/setup.bash`，否则可能仍在使用旧的可执行文件或旧接口。

### 2.2 查看包、节点和接口

```bash
ros2 pkg list | grep fr_auto_stack
ros2 pkg executables fr_auto_stack_vision
ros2 interface show fr_auto_stack_interfaces/msg/DetectedObjectArray
ros2 interface show fr_auto_stack_interfaces/action/RunStackTask
```

### 2.3 运行视觉包单元测试

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 -m pytest -q \
  src/fr_auto_stack_vision/test/test_geometry.py \
  src/fr_auto_stack_vision/test/test_mock_vision_node.py \
  src/fr_auto_stack_vision/test/test_detector.py \
  src/fr_auto_stack_vision/test/test_vision_node.py
```

### 2.4 启动模拟视觉节点（无相机）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
ros2 run fr_auto_stack_vision mock_vision_node
```

## 3. ROS 2 常用状态检查

启动某个节点后，另开终端检查：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

ros2 node list
ros2 topic list -t
ros2 topic info -v /vision/detected_objects
ros2 topic hz --qos-reliability best_effort /camera/camera/color/image_raw
ros2 topic echo --once /vision/detected_objects \
  fr_auto_stack_interfaces/msg/DetectedObjectArray
ros2 param get /fr_auto_stack_vision target_frame
```

常用停止方式是终端中按 `Ctrl+C`。检查是否还有残留进程：

```bash
pgrep -af 'realsense2_camera|realsense2_camera_node|live_preview.py|vision_node'
```

没有输出通常表示没有相关残留进程。不要在未确认进程归属时直接结束其他 ROS 会话。

## 4. URDF、RViz 与 eye-in-hand 静态 TF

### 4.1 用 RViz 查看 FR5 URDF

这一组命令只用于查看模型和关节运动学，不会连接法奥机械臂，也不会发送真实运动命令。

旧备份里的 `fairino_description` 安装目录包含 URDF 引用到的 STL 网格。旧工作区的 `install/setup.bash` 可能写死了 `{{LEGACY_PC_HOME}}`，不要直接 `source` 它；把 `fairino_description` 的安装前缀加入 `AMENT_PREFIX_PATH` 即可。

先确认网格包能被找到：

```bash
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="{{LEGACY_WORKSPACE}}/fr_auto_stack_backup/install/fairino_description:$AMENT_PREFIX_PATH"
ros2 pkg prefix fairino_description
```

#### 终端 A：发布机器人模型

```bash
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="{{LEGACY_WORKSPACE}}/fr_auto_stack_backup/install/fairino_description:$AMENT_PREFIX_PATH"
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

FR5_URDF="{{REPO_ROOT}}/src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf"

ros2 run robot_state_publisher robot_state_publisher "$FR5_URDF"
```

#### 终端 B：提供虚拟关节状态和滑块

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
ros2 run joint_state_publisher_gui joint_state_publisher_gui
```

拖动窗口中的 `j1` 到 `j6` 滑块，可以改变虚拟关节角。

#### 终端 C：打开 RViz

```bash
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="{{LEGACY_WORKSPACE}}/fr_auto_stack_backup/install/fairino_description:$AMENT_PREFIX_PATH"
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
rviz2
```

在 RViz 中依次操作：

1. 左侧 `Global Options` 的 `Fixed Frame` 选择 `base_link`。
2. 点击 `Add`，添加 `RobotModel`，将 `Description Topic` 设为 `/robot_description`。
3. 需要看坐标轴时再添加 `TF`。
4. 拖动 `joint_state_publisher_gui` 的关节滑块，观察虚拟 FR5 的姿态变化。

补充说明：

- 如果 RViz 中模型显示为白色或提示找不到网格，先在 RViz 所在终端确认 `ros2 pkg prefix fairino_description` 能返回正确路径。
- 这里加载的是当前真机夹爪版代理模型，可看到银灰本体、前部横梁、蓝绿色四指、红色指垫和黄色 `gripper_tcp` 标记。它只描述张开外形，不代表真实夹爪开合机构，精确尺寸和安装角仍待实测。
- 历史吸盘模型 `src/fr_auto_stack_task/urdf/fairino5_v6.urdf` 仍保留给步骤 015 回归使用，不要再作为当前真机末端工具模型。
- 这一步不会启动 `ros2_control`，也不会控制真实机械臂，只是查看 URDF 和关节变换。

### 4.2 eye-in-hand 静态 TF 发布与离线查询（步骤 030）

这一组命令只发布 `flange → camera_color_optical_frame` 标定 TF，并可配合夹爪版
URDF 和虚拟关节状态离线检查完整链路；不连接相机、Fairino、MoveIt 或真实
`ros2_control`。

先准备环境（所有终端保持一致）：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
```

#### 终端 A：发布 eye-in-hand 静态 TF

```bash
ros2 run fr_auto_stack_bringup eye_in_hand_tf_publisher \
  --ros-args -p site_config:="$PWD/config/site/eye_in_hand.yaml"
```

正常启动会打印 `已发布静态 TF: flange -> camera_color_optical_frame`。
当前 `config/site/eye_in_hand.yaml` 已定为完全版（`quality_passed: true`、
`provisional: false`、`acceptance_status: final_accepted_by_owner`），启动不再输出
临时标定 warning。

#### 终端 B：查询单段静态 TF

```bash
ros2 run tf2_ros tf2_echo flange camera_color_optical_frame
```

#### 完整工具链离线查询

在终端 A 运行发布器的基础上，再开两个终端（同一 `ROS_DOMAIN_ID=93`）：

```bash
# 终端 C：提供 FR5 关节链和 flange → gripper_tcp（来自夹爪版 URDF）
ros2 run robot_state_publisher robot_state_publisher \
  src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf
```

```bash
# 终端 D：提供虚拟关节状态，仅供离线验收；不是真实机器人状态
ros2 run joint_state_publisher joint_state_publisher \
  src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf
```

再在终端 B 查询：

```bash
ros2 run tf2_ros tf2_echo flange gripper_tcp
ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
ros2 run tf2_ros tf2_echo base_link gripper_tcp
```

注意：

- `base_link → flange` 必须来自机器人状态或假硬件；上面的 `joint_state_publisher`
  只是离线验收夹具，不得用于真机运动或抓取验收。
- `flange → gripper_tcp` 只由夹爪版 URDF 提供，bringup 中不重复发布；
- 旧 `hand_eye_tf_publisher` 仅作历史兼容，不再用于当前链路；
- 缺少 `site_config` 或 `parent_frame` 不是 `flange` 时，发布器退出码为 `1` 且不发布 TF。

## 5. RealSense 相机驱动

同一时间只能有一个进程占用 RealSense 相机。启动前先关闭 `live_preview.py`、其他相机驱动或占用相机的节点。

### 5.1 仅彩色流（用于实时预览）

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log
mkdir -p "$ROS_LOG_DIR"

ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true \
  enable_depth:=false \
  rgb_camera.color_profile:=640x480x30
```

### 5.2 彩色 + 对齐深度（用于正式视觉节点）

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log
mkdir -p "$ROS_LOG_DIR"

ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true \
  enable_depth:=true \
  align_depth.enable:=true \
  rgb_camera.color_profile:=640x480x15 \
  depth_module.depth_profile:=640x480x15
```

### 5.3 检查相机话题和画面

在另一个同级终端中执行：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

ros2 topic list -t | grep '/camera/camera/'
ros2 topic hz --qos-reliability best_effort /camera/camera/color/image_raw
ros2 topic echo --once --qos-reliability best_effort \
  /camera/camera/color/camera_info

ros2 run rqt_image_view rqt_image_view
```

常用话题：

| 话题 | 用途 |
| --- | --- |
| `/camera/camera/color/image_raw` | 彩色图 |
| `/camera/camera/color/camera_info` | 彩色相机内参 |
| `/camera/camera/aligned_depth_to_color/image_raw` | 对齐到彩色图的深度图 |

用 `lsusb -t` 检查 RealSense 是否以 USB 3 速率连接，正常情况下应看到 `5000M` 而不是 `480M`。相机驱动用完按 `Ctrl+C` 停止，再检查残留进程。

## 6. 实时 YOLO 纸箱预览

`live_preview.py` 会自动启动和关闭 RealSense 彩色流，所以不要再手动启动第 5.1 节的相机驱动。运行：

```bash
source /opt/ros/humble/setup.bash && \
$HOME/yolo_venv/bin/python \
{{TRAINING_ROOT}}/carton_yolo26/live_preview.py
```

默认参数：

- 模型：`{{TRAINING_ROOT}}/carton_yolo26/best.pt`
- 相机：`640x480@30` 彩色流
- 置信度阈值：`0.6`
- 推理设备：`0`

按 `Q`、`Esc` 或 `Ctrl+C` 退出，脚本会自动停止它启动的 RealSense 驱动。可覆盖的常用参数：

```bash
$HOME/yolo_venv/bin/python \
  {{TRAINING_ROOT}}/carton_yolo26/live_preview.py \
  --confidence 0.6 \
  --device 0
```

## 7. 正式视觉节点与 best.pt

步骤 014 的完整版本使用真实视觉节点。先确保没有运行 `live_preview.py`，然后：

### 终端 A：启动 RGB-D 相机

使用第 5.2 节的命令，保持终端运行。

### 终端 B：构建并启动视觉节点

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to fr_auto_stack_vision
source install/setup.bash

export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

TRAIN_DIR={{TRAINING_ROOT}}/carton_yolo26
ULTRALYTICS_SRC={{ULTRALYTICS_SRC}}
export PYTHONPATH="$ULTRALYTICS_SRC:$TRAIN_DIR/_deps${PYTHONPATH:+:$PYTHONPATH}"
export YOLO_CONFIG_DIR="$TRAIN_DIR/.yolo_config"

$HOME/yolo_venv/bin/python -m fr_auto_stack_vision.vision_node --ros-args \
  -p model_path:="$TRAIN_DIR/best.pt" \
  -p target_class:=carton \
  -p confidence_threshold:=0.6 \
  -p device:=auto \
  -p target_frame:=camera_color_optical_frame \
  -p detect_rate_hz:=2.0 \
  -p min_depth_m:=0.1 \
  -p max_depth_m:=1.8 \
  -p publish_debug_image:=true
```

### 终端 C：检查检测消息和调试图

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

ros2 topic echo --once /vision/detected_objects \
  fr_auto_stack_interfaces/msg/DetectedObjectArray

ros2 run rqt_image_view rqt_image_view
```

在 `rqt_image_view` 中选择 `/fr_auto_stack_vision/debug_image` 查看检测调试图。使用结束后先停止视觉节点，再停止相机驱动，确认相关节点消失：

```bash
ros2 node list
```

## 8. 离线日志演练与假硬件仿真

这一组操作只验证任务流程和假硬件控制链路，不连接真机。

### 8.1 单箱日志演练（步骤 015 历史原型）

```bash
cd {{REPO_ROOT}}
export PYTHONPATH="$PWD/src/fr_auto_stack_task${PYTHONPATH:+:$PYTHONPATH}"

python3 -B -m fr_auto_stack_task.single_carton_demo
python3 -B -m fr_auto_stack_task.single_carton_demo --fail-at lifting
```

正常运行会完成 8 个阶段并输出 `实际搬运数量=0`，退出码为 `0`；注入 `lifting` 失败时会在该阶段停止，退出码为 `1`。

### 8.2 单箱假硬件轨迹演练（步骤 015 历史原型）

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD/src/fr_auto_stack_task${PYTHONPATH:+:$PYTHONPATH}"

FR5_URDF="{{LEGACY_WORKSPACE}}/fr_auto_stack_backup/src/fairino_test/src/fairino_description/urdf/fairino5_v6.urdf"
SIM_OUTPUT=$(mktemp -d /tmp/fr5-step015.XXXXXX)

/usr/bin/python3 -B -m fr_auto_stack_task.single_carton_sim \
  --urdf "$FR5_URDF" \
  --output "$SIM_OUTPUT"
```

输出目录中会生成：

- `mock_controller.log`：假硬件控制器日志；
- `fr5_sim_result.json`：各阶段末端位置和误差；
- `fr5_sim_path.png`：根据模拟关节反馈重建的轨迹图。

### 8.3 夹爪搬运日志演练（步骤 027）

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

OUT="$PWD/../fr_auto_stack_training/gripper_sim_027"
/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_demo \
  --output "$OUT/offline_demo/success.json"

/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_demo \
  --fail-at lifting \
  --output "$OUT/offline_demo/fail_lifting.json"
```

成功流程完成 8 阶段并输出 `open -> close -> open`，退出码 `0`；
`--fail-at lifting` 会在抬升阶段中止且保持夹爪闭合，退出码 `1`。
结果中的 `transform_placeholder=true`、`timing_placeholder=true` 表示夹爪安装旋转
和开合时间仍是离线占位值。

### 8.4 夹爪搬运假硬件演练（步骤 027）

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

OUT="$PWD/../fr_auto_stack_training/gripper_sim_027"
/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_sim \
  --urdf src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf \
  --output "$OUT/success"

/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_sim \
  --urdf src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf \
  --open-time 0.05 --close-time 0.05 \
  --fail-at lifting \
  --output "$OUT/fail_lifting"
```

脚本内部设置 `ROS_DOMAIN_ID=104`、`ROS_LOCALHOST_ONLY=1`，只启动
`mock_components/GenericSystem` 假硬件和隔离控制器，不连接 Fairino 或真实相机。
成功时结果写入 `gripper_sim_result.json`，同时保存 `mock_controller.log`；
`--fail-at` 模式的任务退出码为 `1`，是否按预期安全中止看 JSON 的
`acceptance.passed`。

### 8.5 视觉目标到夹爪目标与假硬件闭环（步骤 031）

先生成一份时间戳为当前时间的离线单瓶快照，再运行假硬件：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log_031
mkdir -p "$ROS_LOG_DIR"

OUT="$PWD/../fr_auto_stack_training/vision_grasp_031"
mkdir -p "$OUT"
/usr/bin/python3 -c "import json, time; from pathlib import Path; out=Path('$OUT'); stamp=time.time(); payload={'frame_id':'base_link','stamp_s':stamp,'objects':[{'frame_id':'base_link','stamp_s':stamp,'object_id':'bottle-0','class_name':'bottle','position_m':[0.40,-0.20,0.28],'orientation_xyzw':[0.0,0.0,0.0,1.0],'size_m':[0.23,0.06,0.06],'confidence':0.99}]}; (out/'detection_snapshot.json').write_text(json.dumps(payload, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')"

/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_sim \
  --urdf src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf \
  --detections-json "$OUT/detection_snapshot.json" \
  --place 0.40 0.20 0.25 \
  --output "$OUT/success"
```

成功时：

- `target_source=detections_json`，`vision_target_plan.selected_object_id=bottle-0`；
- `grasp_tcp_base=[0.40,-0.20,0.25] m`，保持固定 `top_down_rotation()`；
- 8 阶段完成、夹爪 `open -> close -> open`、`real_placed_count=0`；
- `transform_placeholder=true`、`timing_placeholder=true`、
  `yaw_mount_placeholder=true`。

把快照时间戳改成 5 秒前或把置信度改成 0.5 再运行，应在启动假硬件前以退出码 `2`
输出 `[TARGET_STALE]` 或 `[LOW_CONFIDENCE]`，且不创建输出结果目录。

### 8.6 任务节点与 `RunStackTask` Action 隔离验收（步骤 032）

先构建任务包并运行独立验收脚本（使用隔离域 `95`，不连接真机、相机或 MoveIt）：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log_032
mkdir -p "$ROS_LOG_DIR"
colcon build --symlink-install --packages-select fr_auto_stack_task
source install/setup.bash

/usr/bin/python3 training/verify_task_action_032.py
```

验收结果保存到 `{{TRAINING_ROOT}}/task_action_032/`，
包含 `summary.json`、`node_disabled.log`、`node_fake.log` 与节点日志；预期
`passed=True`、`total_checks=101`、`failed_checks=[]`。

手动启动任务节点（仅隔离测试，`fake` 后端仅用于验证，不产生真实搬运）：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=95
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log_032
mkdir -p "$ROS_LOG_DIR"

ros2 run fr_auto_stack_task task_node --ros-args \
  -p execution_backend:=fake \
  -p gripper_open_time_s:=0.0 \
  -p gripper_close_time_s:=0.0 \
  -p fake_phase_delay_s:=0.1
```

在另一终端先发布一条时间戳为当前时间的单瓶 `DetectedObjectArray`，再发送 Goal：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=95
export ROS_LOCALHOST_ONLY=1

# dry-run：只校验与规划，不调用夹爪/运动后端
ros2 action send_goal /task/run_stack_task \
  fr_auto_stack_interfaces/action/RunStackTask \
  "{target_count: 1, dry_run: true}" --feedback

# fake 后端：执行 8 阶段假状态机，real_placed_count=0
ros2 action send_goal /task/run_stack_task \
  fr_auto_stack_interfaces/action/RunStackTask \
  "{target_count: 1, dry_run: false}" --feedback
```

说明：

- 默认 `execution_backend=disabled`，只允许 `dry_run=true`；非 dry-run 直接返回
  `ROBOT_NOT_READY`，不等待视觉观测、不执行动作；
- `fake` 后端仅用于隔离测试，`placed_count=1` 不代表真实搬运成功；
- 阶段顺序为 `approaching_above → descending_to_grasp → closing_gripper →
  lifting → transporting → descending_to_place → opening_gripper → retreating`，
  夹爪事件为 `open → close → open`。

## 9. 训练与评估脚本

训练和评估在仓库外目录 `{{TRAINING_ROOT}}/carton_yolo26` 中运行，使用 `yolo_venv`：

```bash
# 查看评估脚本帮助
$HOME/yolo_venv/bin/python \
  {{TRAINING_ROOT}}/carton_yolo26/evaluate.py --help

# 查看训练脚本帮助
$HOME/yolo_venv/bin/python \
  {{TRAINING_ROOT}}/carton_yolo26/train.py --help
```

训练会占用 GPU，运行前先确认没有其他训练任务或视觉推理占用显卡；常规查看和验收不需要重新训练。

## 10. 常见问题与收尾检查

### 10.1 查看窗口和相机状态

```bash
# 查看占用相机的进程
pgrep -af 'realsense2_camera|realsense2_camera_node|live_preview.py'

# 查看 USB 连接速率
lsusb -t

# 查看 GPU 占用
nvidia-smi

# 查看本机 ROS 节点
source /opt/ros/humble/setup.bash
source {{REPO_ROOT}}/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
ros2 node list
ros2 topic list -t
```

### 10.2 快速排查

- **看不到节点或话题**：检查所有终端是否 `source /opt/ros/humble/setup.bash`，是否加载了 `install/setup.bash`，`ROS_DOMAIN_ID` 是否一致。
- **相机没有画面**：检查是否被 `live_preview.py` 或其他相机驱动占用，检查 USB 是否为 `5000M`。
- **视觉节点没有输出目标**：先确认彩色图、对齐深度图和 `CameraInfo` 三个话题都存在，再检查深度范围和相机内参。
- **RViz 模型网格缺失**：确认已把 `fairino_description` 的安装前缀加入 `AMENT_PREFIX_PATH`，并能在同一终端执行 `ros2 pkg prefix fairino_description`。
- **脚本结束后仍有进程**：先用 `pgrep -af` 查看具体命令和进程号，再决定是否停止。

## 11. 相关文档

- [接口与坐标约定](INTERFACES.md)
- [重构总纲](REFACTORING.md)
- [步骤 011：真实相机 YOLO 检测](steps/011-real-camera-yolo-detection.md)
- [步骤 014：best.pt 视觉节点验收](steps/014-best-pt-vision-node-acceptance.md)
- [步骤 015：固定工位单箱模拟搬运](steps/015-fixed-arm-single-carton-simulation.md)
- [步骤 028：Eye-in-hand 标定与完全版配置](steps/028-eye-in-hand-recalibration.md)
- [步骤 030：Eye-in-hand TF 工具链发布](steps/030-eye-in-hand-tool-tf-chain.md)

## 12. 单瓶现场采集与离线回放

`training/capture_single_bottle_site.py` 用于每次单瓶抓取实验前保存可回放基线：
原始彩色图、对齐深度、`CameraInfo`、TF、关节/法兰读数、权重 SHA-256、配置副本、
Git SHA 和实际规划结果。`capture` 需要与站点节点使用相同的 `ROS_DOMAIN_ID`，
并已启动相机、`/joint_states`（或对应关节话题）、`robot_state_publisher` 和
`eye_in_hand_tf_publisher`；建议使用视觉虚拟环境解释器。

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=<与站点一致>
export ROS_LOCALHOST_ONLY=1

OUT=../fr_auto_stack_training/single_bottle_site_records/$(date +%Y%m%d_%H%M%S)
$HOME/yolo_venv/bin/python training/capture_single_bottle_site.py capture \
  --output "$OUT" \
  --weights ../fr_auto_stack_training/bottle_yolo26/best.pt \
  --reference src/fr_auto_stack_task/test/data/fr5_site_bottle_observation.json
```

采集结束后不需要相机、机械臂或 ROS 节点即可回放同一记录；默认使用记录目录中的
配置副本和参考目标，并重新调用正式 YOLO、瓶轴估计、抓取/放置规划和差值计算：

```bash
$HOME/yolo_venv/bin/python training/capture_single_bottle_site.py replay "$OUT"
```

`capture` 写入 `capture.json`、`raw/`、`configs/` 和 `analysis.json`；`replay`
默认写入 `replay_analysis.json`。`analysis.json` 中的 `diff` 按毫米和旋转夹角给出
抓取/放置位姿相对参考目标的差值；权重哈希与记录不一致时须用 `--weights` 显式指定。
