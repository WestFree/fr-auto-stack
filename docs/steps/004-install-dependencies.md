# 步骤 004：安装 ROS 2 apt 依赖（视觉虚拟环境延后）

> 状态：已完成  
> 所属阶段：阶段 0（准备与基线）  
> 前置条件：步骤 002、003 已完成；控制器当前可访问但本步骤不连接控制器 RPC  
> 执行方式：由项目负责人在 `WORKSTATION` 终端执行并回传输出；如授权助手执行，需遵守同样的停止条件  
> 安全级别：仅安装 apt ROS 2 包和系统 Python 导入验证；不改 `yolo_venv`、不运行 GPU/YOLO、不启动相机流或 ROS 节点、不连接机械臂 RPC、不发送运动命令  
> 最近更新：2026-12-19

## 已确认决策

2026-12-19 用户确认：

1. `realsense2_camera` 使用 apt 二进制包；
2. 视觉计算环境沿用当前机器上的 `$HOME/yolo_venv`；
3. `pymoveit2` 由助手选择适合的版本；
4. 第一方代码许可证采用 Apache-2.0。

## 当前安全约束（2026-12-19 用户报告）

```text
用户报告：exp017 实验正在 GPU 训练中，占用约 90% GPU、3.1 GB 显存；
训练目录：{{OTHER_TRAINING_DIR}}/
训练使用环境：$HOME/yolo_venv
项目目录：{{REPO_ROOT}}/
```

因此本步骤调整为：

1. **现在允许做**：仅执行 apt 安装 `ros-humble-realsense2-camera`、
   `ros-humble-pymoveit2` 及系统 Python 导入验证。apt 包安装到 `/opt/ros/humble` 和系统目录，
   不修改 `$HOME/yolo_venv`，不使用 GPU。apt 模拟结果为新增 6 包、卸载 0 包。
2. **现在禁止做**：不向 `$HOME/yolo_venv` 执行任何 `pip install`、升级或卸载；
   不运行 YOLO 推理或任何 GPU 测试；不修改训练目录、不重启或终止训练进程。
3. **延后执行**：原计划在 `yolo_venv` 中安装 `transforms3d==0.4.2` 的操作移到步骤 005，
   必须等 `exp017` 训练正常结束并由用户确认后，再单独执行和验收。
4. **暂不新建 `yolo_venv2`**：另建虚拟环境不能隔离 GPU 争用，也不能隔离 Ultralytics 的
   用户级 `~/.config/Ultralytics/settings.json`，还会重复占用数 GB 磁盘并重新安装
   torch/ultralytics；当前保留 `$HOME/yolo_venv` 作为视觉环境，等待训练结束后补包。
5. 本步骤不执行 `apt upgrade`、`apt full-upgrade` 或 `apt autoremove`，只安装明确列出的两个包。

## 版本选择依据

### `realsense2_camera`

当前 apt 源提供：

```text
ros-humble-realsense2-camera 4.59.2-1jammy.20261116.194334
```

安装它会拉取匹配的 `ros-humble-realsense2-camera-msgs`、`ros-humble-librealsense2`
和少量基础依赖。使用 ROS 2 Humble 官方源构建的二进制包，避免在项目里维护相机驱动源码。

本步骤不安装 `ros-humble-realsense2-description` 和 `v4l-utils`：前者在需要
URDF/xacro 描述时再评估，后者仅用于设备诊断，当前不是阻塞项。

### `pymoveit2`

本地旧备份里是 4.0.0（BSD，`package.xml` 版本号 4.0.0）；当前 ROS 2 Humble apt 源
直接提供更新的稳定版本：

```text
ros-humble-pymoveit2 5.1.0-1jammy.20261106.131239
```

上游 5.1.0 的 README 声明支持 Humble，许可证为 BSD-3-Clause。新版代码统一面向
5.1.0 的公开 API，不复制旧备份中夹带的 4.0.0 第三方源码，也不把第三方代码放入第一方
`fr_auto_stack/src`。公开仓库中会保留其名称、来源、版本和 BSD-3-Clause 声明。

### Python 视觉环境（本步骤不改动）

继续保留现有 `$HOME/yolo_venv`，保留已确认可用的：

```text
torch 2.2.2+cu121
ultralytics 8.3.0
numpy 1.26.4
opencv 4.11.0
```

等 `exp017` 训练结束后，再由步骤 005 向 `yolo_venv` 只补充 `transforms3d==0.4.2`。
不向 `yolo_venv` 安装 ROS 2 Python 包；后续使用前先 `source /opt/ros/humble/setup.bash`，
让 `rclpy`、`cv_bridge`、`tf2_ros` 和通过 apt 安装的 `pymoveit2` 从 ROS 2 环境进入
`PYTHONPATH`。在训练运行期间，本步骤不向 `yolo_venv` 执行任何 pip 命令。

本步骤不安装 `pyrealsense2`：检查旧视觉脚本的导入后，没有发现 `pyrealsense2` 引用；
采用标准 `realsense2_camera` 节点时，视觉包订阅 ROS 2 图像和相机信息话题即可。
如果后续改写成直接访问相机的非 ROS 节点，再单独评估，不提前增加依赖。

## 非目标

- 不执行 `ros2 pkg create`，不创建任何新 ROS 2 包；
- 不初始化 Git，不编译第一方代码；
- 不修改旧备份，不复制其 `install/` 或 `libfairino` 到系统目录；
- 不启动 `realsense2_camera` 节点或打开相机流；
- 不运行 `rs_launch.py`、`viewer`、rosbag 或标定工具；
- 不连接 Fairino RPC，不运行 `fairino_hardware`，不使能或运动机械臂；
- 不向 `yolo_venv` 安装、升级、降级或卸载任何包，不运行 YOLO 推理或 GPU 测试；
- 不碰训练目录 `{{OTHER_TRAINING_DIR}}/`，不终止或重启训练进程；
- 不修改网络、代理、`eno1` 路由或 `autoconnect` 设置。

## 用户操作

### 1. 安装 ROS 2 二进制依赖

```bash
sudo apt update
sudo apt install -y ros-humble-realsense2-camera ros-humble-pymoveit2
```

预期：

```text
ros-humble-realsense2-camera 4.59.2...  已安装
ros-humble-pymoveit2 5.1.0...           已安装
```

同时会安装 `ros-humble-librealsense2`、`ros-humble-realsense2-camera-msgs`、
`ros-humble-diagnostic-updater`、`libglfw3-dev`；这是 apt 解析出的 6 个新包，不应卸载
任何现有包。

停止条件：若 apt 要求卸载现有 ROS 2/系统包、升级大量无关包或出现依赖冲突，先停止并
回传输出，不要继续强行安装。

### 2. 验证 apt 包和 ROS 2 入口

```bash
dpkg-query -W -f='${Package} ${Version} ${Status}\n' \
  ros-humble-realsense2-camera \
  ros-humble-pymoveit2 \
  ros-humble-librealsense2 \
  ros-humble-realsense2-camera-msgs

source /opt/ros/humble/setup.bash

ros2 pkg prefix realsense2_camera
ros2 pkg prefix pymoveit2
ros2 pkg executables realsense2_camera | head -n 10
ros2 pkg executables pymoveit2 | head -n 10
```

预期：

- 4 个包均显示 `install ok installed`；
- `ros2 pkg prefix` 能找到两个包；
- `ros2 pkg executables pymoveit2` 能列出上游 examples，例如 `pymoveit2 ex_doctor.py`。

### 3. 验证系统 Python

```bash
source /opt/ros/humble/setup.bash
python3 -c "import pymoveit2; print(pymoveit2.__file__)"
```

预期：系统 Python 能找到 `/opt/ros/humble` 下的 `pymoveit2`。本步骤不启动 `yolo_venv`，
不导入 torch/ultralytics，也不检查或改写其配置。

若失败，保留完整报错、执行的命令和 `apt` 的最后 30 行输出，不要删除文件或反复重试。

## 验收标准

- `ros-humble-realsense2-camera` 和 `ros-humble-pymoveit2` 已安装，版本与 apt 候选一致；
- 安装过程未卸载原有 ROS 2、MoveIt、`ros2_control` 或系统关键包；
- `ros2 pkg prefix` 能找到 `realsense2_camera` 和 `pymoveit2`；
- 系统 Python 可导入 `pymoveit2`；
- 全程未向 `yolo_venv` 执行 pip 或写入文件，未运行 YOLO/GPU 任务，未碰训练目录或进程；
- 未创建新 ROS 2 包、未编译第一方代码、未启动相机节点、未连接或使能机械臂；
- 实际版本和输出已回填本文档。

## 实际结果

### 0. 安装前检查（2026-12-19）

```text
apt 候选：
  ros-humble-realsense2-camera 4.59.2-1jammy.20261116.194334
  ros-humble-pymoveit2        5.1.0-1jammy.20261106.131239
  ros-humble-realsense2-camera 依赖的 librealsense2 2.59.2
apt -s 模拟：新增 6 个包，卸载 0 个包
pip index transforms3d：最新 0.4.2
上游 5.1.0 README：支持 Humble，许可证 BSD-3-Clause
旧备份：pymoveit2 package.xml 版本 4.0.0，BSD
用户报告的训练状态：exp017 正在 GPU 训练，yolo_venv 暂不修改
```

### 1. apt 安装结果

```text
dpkg-query 实测：
ros-humble-librealsense2 2.59.2-1jammy.20261116.181917 install ok installed
ros-humble-pymoveit2 5.1.0-1jammy.20261106.131239 install ok installed
ros-humble-realsense2-camera 4.59.2-1jammy.20261116.194334 install ok installed
ros-humble-realsense2-camera-msgs 4.59.2-1jammy.20261116.182445 install ok installed

说明：未另行回传 apt 安装过程的完整输出；本次通过 dpkg-query 确认了 4 个指定包的已安装状态和版本。
训练任务仍在进行中，本步骤没有修改 $HOME/yolo_venv，也没有运行 YOLO/GPU 测试。
```

### 2. ROS 2 包入口与系统 Python 验证

```text
source /opt/ros/humble/setup.bash 后：

ros2 pkg prefix realsense2_camera
  -> /opt/ros/humble
ros2 pkg prefix pymoveit2
  -> /opt/ros/humble
python3 -c "import pymoveit2; print(pymoveit2.__file__)"
  -> /opt/ros/humble/local/lib/python3.10/dist-packages/pymoveit2/__init__.py
```

### 3. 本步结论与下一步

```text
步骤 004 验收通过：
  ros-humble-realsense2-camera 4.59.2 和 ros-humble-pymoveit2 5.1.0 已安装；
  两个 ROS 2 包均能被 ros2 pkg prefix 定位；
  系统 Python 能导入 pymoveit2。

未执行的操作：
  未修改 $HOME/yolo_venv，未安装 transforms3d，未运行 YOLO 推理或任何 GPU 测试；
  未启动 realsense2_camera 节点，未打开相机流，未创建 ROS 2 包，未连接 Fairino RPC。

当前阻塞/延后项：
  步骤 005（在 yolo_venv 补充 transforms3d==0.4.2）继续等待 exp017 训练结束。

下一步：
  在不依赖 GPU 和 yolo_venv 的前提下，准备步骤 006：初始化新工程 Git 仓库并创建第一个
  ROS 2 接口包；必须先写好步骤 006 文档再执行。
```
