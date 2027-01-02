# FR5 ROS 2 Vision Stacking & Path Planning

面向法奥 FR5 机械臂的 ROS 2 视觉识别、排样与路径规划工程。

当前工位使用末端 RealSense D435、YOLO26 和螺杆夹爪抓放横置方瓶。视觉节点从
RGB-D 图像检测瓶子并发布 `/vision/bottle_axis`，任务节点完成整路径预检并经
`ros2_control` 执行；自由空间接近与转运由 MoveIt/OMPL 场景节点避障规划，抓取、
抬升、放置和退避保持确定性笛卡尔直线。

> 当前状态（2026-12-30）：正式 ROS 2 链路已在 FR5 真机完成 `place_1` / `place_2` /
> `place_3` 多轮 8/8 阶段执行，手眼标定为完全版。预抓点新帧重检默认关闭；
> 夹持力/负载保持与物理落位、取消/急停及 Fairino 驱动停机 `stack smashing`
> 仍待现场验收。详见 [步骤 037](docs/steps/037-formal-single-bottle-integration.md)。

## 功能概览

- 读取 RealSense 彩色、深度和相机信息话题，执行 YOLO 推理；
- 从检测结果和深度图估计瓶轴，并发布 `/vision/bottle_axis`；
- 提供纯 Python 排样算法和视觉目标规划；
- 使用 MoveIt/OMPL 检查场景碰撞与自由空间路径；
- 通过 `RunStackTask` Action 执行分段抓放任务；
- 提供手眼标定、只读 RViz 预览和现场诊断工具。

## 代码结构

| 路径 | 作用 |
| --- | --- |
| `src/fr_auto_stack_interfaces/` | Action、Message 等 ROS 2 接口定义 |
| `src/fr_auto_stack_vision/` | 视觉节点、YOLO 适配层、几何与瓶轴计算 |
| `src/fr_auto_stack_packing/` | 纯 Python 排样核心 |
| `src/fr_auto_stack_scene/` | MoveIt/OMPL 场景与规划服务 |
| `src/fr_auto_stack_task/` | 任务节点、抓放规划、轨迹执行与启动文件 |
| `src/fr_auto_stack_bringup/` | TF、标定结果发布等 bringup 组件 |
| `src/fr_auto_stack_calibration/` | 手眼标定工具 |
| `config/*.example.yaml` | 可提交的示例配置，不是现场实测值 |
| `config/site/` | 站点实测配置与标定结果，因绑定具体工位且含敏感信息，不随发布包提供 |
| `tools/` | FR5 关节流、夹爪诊断等辅助工具 |
| `training/` | 数据集生成、现场采集和验收脚本（不是 ROS 2 运行时包） |
| `records/` | 已整理的现场验收记录 |
| `docs/` | 架构、接口、操作命令和分步骤实施记录 |

## 环境要求

- Ubuntu 22.04，ROS 2 Humble；
- MoveIt 2、OMPL、`ros2_control`、RealSense ROS 2 驱动；
- Python 3.10，用于视觉节点的虚拟环境建议单独创建；
- 真机运行需要法奥 FR5 控制器、RealSense D435 和夹爪；
- 真机执行还需要有授权的 Fairino SDK 及 Fairino ROS 2 驱动源码。

## 新电脑部署

> 说明：本发布包包含代码、文档、工具脚本和一份当前权重
> `models/bottle2_yolo26/best.pt`；不包含现场 `config/site/`、标定照片、
> 验收原始数据、数据集和 Fairino 厂商 SDK。因此新电脑可以拉取、编译和测试代码，
> 但真机 `execute` 还需要在本地准备站点配置与授权 SDK。

### 1. 拉取代码

```bash
git clone <仓库地址> fr_auto_stack
cd fr_auto_stack
```

### 2. 安装 ROS 2 与系统依赖

已安装 ROS 2 Humble 后，执行：

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y \
  ros-humble-moveit \
  ros-humble-ompl \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-realsense2-camera \
  ros-humble-pymoveit2 \
  ros-humble-cv-bridge \
  ros-humble-rqt-image-view \
  ros-humble-rviz2 \
  python3-colcon-common-extensions \
  python3-venv python3-pip \
  python3-numpy python3-scipy python3-opencv python3-yaml \
  build-essential cmake g++
```

### 3. 准备视觉 Python 环境

不要向系统 Python 安装 PyTorch 和 Ultralytics，建议使用独立虚拟环境：

```bash
/usr/bin/python3 -m venv "$HOME/yolo_venv"
source "$HOME/yolo_venv/bin/activate"
python -m pip install --upgrade pip

# 按本机 CUDA/CPU 环境安装匹配的 PyTorch 与 torchvision
python -m pip install torch torchvision

python -m pip install \
  "ultralytics==8.3.0" \
  "numpy==1.26.4" \
  "opencv-python==4.11.0.86" \
  "transforms3d==0.4.2"
```

当前已验证的环境版本为：`torch 2.2.2+cu121`、`ultralytics 8.3.0`、
`numpy 1.26.4`、`opencv-python 4.11.0.86`、`transforms3d 0.4.2`。
新机器请根据实际 CUDA 版本安装对应的 PyTorch；没有 GPU 时使用 CPU 版本即可。

验证虚拟环境可以导入 ROS 2 和视觉依赖：

```bash
source /opt/ros/humble/setup.bash
"$HOME/yolo_venv/bin/python" -c \
  "import rclpy, cv_bridge, torch, ultralytics, cv2, transforms3d; print('vision env ok')"
```

### 4. 模型权重

仓库已附带当前生产权重，约 5.1 MB，类别名包含 `bottle`：

```text
models/bottle2_yolo26/best.pt
```

代码中的默认权重路径已经指向该文件。如果要替换成自己的权重，可以用
`--weights`（一键脚本）或 `weights:=`（ROS 2 launch）指定绝对路径或仓库内路径。
发布前已清理权重内嵌的本机训练路径元数据，模型参数和推理结果保持不变。

已验证权重的 SHA-256：

```text
34fd7dc3cc8b9355f72a437f318364bb5f217e758089b7f04645c96a7eda86d9  best.pt
```

YOLO/Ultralytics 权重遵循其各自许可证，公开仓库前请确认可以再分发。

### 5. 准备站点配置

出于隐私考虑，发布包不包含 `config/site/`、手眼标定结果和现场标定图片。
要在同一工位上运行，请从私有备份恢复以下文件到 `config/site/`，或按实际工位重新标定：

```text
config/site/eye_in_hand.yaml
config/site/fairino5_v6_gripper_calibrated.urdf
config/site/fairino5_v6_gripper_control.urdf
config/site/place_points.yaml
config/site/single_bottle_controllers.yaml
config/site/single_bottle_scene.yaml
config/site/single_bottle_task.yaml
config/site/single_bottle_vision.yaml
```

这些配置包含手眼标定、工位几何、放置点和任务安全开关，必须与当前机械臂、相机、
夹爪和桌面布置一致。换机械臂或重新安装相机后不能直接复用旧标定，需要重新执行
手眼标定和现场验收，参考 [步骤 022](docs/steps/022-eye-in-hand-calibration.md)、
[步骤 028](docs/steps/028-eye-in-hand-recalibration.md) 和
[步骤 035](docs/steps/035-single-bottle-commissioning.md)。

### 6. 准备 Fairino SDK 与真实控制驱动

仓库不携带法奥厂商 SDK、二进制库或 `fairino_hardware` 厂商源码，这些内容必须从
有授权的本地副本获取。只读关节流和夹爪诊断工具需要 SDK：

```bash
export FAIRINO_SDK_ROOT=/path/to/libfairino
./tools/fr5_joint_stream/build.sh
./tools/fr5_gripper/build.sh
```

`FAIRINO_SDK_ROOT` 目录下应包含 `include/robot.h` 和
`lib/x86/lib/libfairino.so`。只做视觉或代码测试时可以不构建这些现场工具；
进行真机或真实关节反馈联调时必须准备。

真机 `execute` 还要求先根据步骤 035 生成并编译带 Tool DO 桥的 Fairino 驱动
overlay，生成目录为 `build/fairino_driver_035/`。如果已授权的厂商源码目录为
`$FR5_VENDOR`（其中包含 `fairino_hardware`、`fairino_msgs`、
`fairino_description`），可执行：

```bash
FR5_DRIVER_WS="$PWD/build/fairino_driver_035"
python3 training/stage_fairino_driver_035.py \
  "$FR5_VENDOR/fairino_hardware" \
  --output "$FR5_DRIVER_WS/src/fairino_hardware"

source /opt/ros/humble/setup.bash
colcon --log-base "$FR5_DRIVER_WS/log" build \
  --base-paths "$FR5_DRIVER_WS/src" \
    "$FR5_VENDOR/fairino_msgs" "$FR5_VENDOR/fairino_description" \
  --build-base "$FR5_DRIVER_WS/build" \
  --install-base "$FR5_DRIVER_WS/install" \
  --cmake-args -DBUILD_TESTING=OFF
```

驱动补丁脚本遇到不匹配的厂商源码版本会停止，不要直接覆盖别的驱动版本。

### 7. 编译项目

在仓库根目录执行：

```bash
cd fr_auto_stack
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install
source install/setup.bash
```

如果已经编译了 Fairino 驱动 overlay，启动真实控制前还需要加载其环境：

```bash
source build/fairino_driver_035/install/local_setup.bash
```

检查 ROS 2 包和接口：

```bash
ros2 pkg list | grep '^fr_auto_stack_'
ros2 interface show fr_auto_stack_interfaces/action/RunStackTask
```

### 8. 运行

只读 RViz 预览（需要 `config/site/` 和 Fairino SDK；示例地址需替换为实际控制器地址）：

```bash
./run_live_preview.sh robot_ip:=192.0.2.2
```

单瓶任务一键入口：

```bash
# 只检测并显示视觉结果
./run_bottle2_pick_place.sh preview \
  --weights "$PWD/models/bottle2_yolo26/best.pt" \
  --vision-python "$HOME/yolo_venv/bin/python" \
  --robot-ip 192.0.2.2

# 只读关节反馈 + 整路径预检，不执行真实运动
./run_bottle2_pick_place.sh dry-run \
  --weights "$PWD/models/bottle2_yolo26/best.pt" \
  --vision-python "$HOME/yolo_venv/bin/python" \
  --robot-ip 192.0.2.2

# 真机抓放：必须在现场负责人确认、工作区无人、急停可达时执行
./run_bottle2_pick_place.sh execute --place place_1 --robot-ip 192.0.2.2
```

也可以直接使用 ROS 2 launch：

```bash
ros2 launch fr_auto_stack_task bottle2_pick_place.launch.py \
  mode:=dry-run place:=place_1 \
  weights:="$PWD/models/bottle2_yolo26/best.pt" \
  vision_python:="$HOME/yolo_venv/bin/python" \
  robot_ip:=192.0.2.2
```

上述命令中的 `192.0.2.2` 是文档示例地址，实际运行时必须替换为 FR5 控制器地址。
真机 `execute` 会临时启用 `site_motion_enabled` 和 `site_setup_verified`，并且
`confirm_execute` 必须显式为 `true`。默认模式是 `dry-run`，站点 YAML 中的安全
开关默认保持 `false`。首次运行前请先阅读
[操作命令](docs/操作.md)、[硬件基线](docs/HARDWARE_BASELINE.md) 和
[步骤 035](docs/steps/035-single-bottle-commissioning.md)。

## 常见问题

- **找不到视觉权重**：用 `--weights` 或 `weights:=` 指定绝对路径或仓库内路径。
- **找不到视觉解释器**：确认 `--vision-python` 指向独立虚拟环境，且已执行
  `source /opt/ros/humble/setup.bash`。
- **找不到 `config/site/single_bottle_task.yaml`**：补齐第 5 节的站点配置文件；
  这个文件是当前 `bottle2_pick_place.launch.py` 定位项目根目录的依据。
- **找不到 Fairino overlay**：完成第 6 节的驱动 overlay 编译，或仅做不依赖真机的
  代码测试。
- **相机或机械臂不可见**：检查 USB/网络、设备权限及 `ROS_DOMAIN_ID`、
  `ROS_LOCALHOST_ONLY` 环境变量。

## 主要文档

- [重构总纲](docs/REFACTORING.md)
- [接口文档](docs/INTERFACES.md)
- [操作命令](docs/操作.md)
- [现场问题与经验](docs/PROBLEMS_AND_LESSONS.md)
- [只读 RViz 预览](docs/LIVE_RVIZ_PREVIEW.md)
- [分步骤实施索引](docs/steps/README.md)

## 许可证

第一方代码采用 Apache License 2.0，见根目录 `LICENSE`。
第三方代码、模型和 SDK 保留各自许可证，不因被本项目引用而改变。
