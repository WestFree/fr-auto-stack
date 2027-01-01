# 步骤 008：创建感知包骨架

> 状态：已完成  
> 所属阶段：阶段 2（感知）  
> 前置条件：步骤 007 已完成；`fr_auto_stack_interfaces` 已构建并可被工作区发现；用户报告实验仍在运行，当前禁止干扰训练、GPU 和 `yolo_venv`  
> 执行方式：用户已授权在“不打断实验”的前提下继续；助手按本文档创建并构建纯 CPU 的感知包骨架  
> 安全级别：只创建 ROS 2 Python 包骨架、文档和构建产物；不启动相机、YOLO、MoveIt、`ros2_control`、Fairino RPC，不修改 GPU、训练目录或虚拟环境  
> 最近更新：2026-12-19

## 目标

进入阶段 2（感知），先建立第一个纯视觉包的工程边界：

1. 用标准 `ros2 pkg create` 创建 `fr_auto_stack_vision`（`ament_python`，`Apache-2.0`）；
2. 只声明阶段 2 开始需要的基础依赖：
   - `rclpy`
   - `std_msgs`
   - `geometry_msgs`
   - `sensor_msgs`
   - `tf2_ros`
   - `fr_auto_stack_interfaces`
3. 检查标准 Python ROS 2 包结构（`package.xml`、`setup.py`、`setup.cfg`、`resource/`、包模块）；
4. 只构建、发现并导入该包，不实现节点逻辑；
5. 记录后续感知步骤的边界，使实验运行期间也能安全推进 CPU 侧工作。

## 为什么现在只做骨架

用户明确要求不能打断正在运行的实验。阶段 2 最终要完成：

```text
相机输入 → 检测 → 3D 定位 → TF2 坐标变换 → 发布 DetectedObjectArray / TrayDetection
```

但当前不执行任何与 GPU、模型、相机或 `yolo_venv` 有关的操作。把工作拆成：

1. **步骤 008（本步）**：创建 `fr_auto_stack_vision` 包骨架，只做构建验证；
2. **步骤 009**：实现纯几何模块和合成数据单元测试（像素反投影、顶面位姿、TF2 变换、接口字段构造），只使用 CPU 和标准 ROS 2；
3. **步骤 010**：在用户确认实验结束后，再接 YOLO 推理适配层和离线图像/深度数据；
4. **后续步骤**：在确认安全后，才打开 RealSense 数据流做离线回放/真机视觉验证。

本步骤不把“创建了感知包骨架”误报成阶段 2 已完成；阶段 2 的验收仍以离线图像/rosbag 稳定输出检测结果为准。

## 非目标

- 不创建任何视觉节点、检测器、相机订阅者或 TF2 监听节点；
- 不加载 YOLO 模型、权重或旧工程脚本；
- 不打开 RealSense 相机，不启动 `realsense2_camera`；
- 不运行 YOLO 推理、CUDA、PyTorch 或任何 GPU 程序；
- 不执行 pip，不修改 `$HOME/yolo_venv`，不创建新虚拟环境；
- 不触碰训练目录 `{{OTHER_TRAINING_DIR}}/` 或训练进程；
- 不连接 MoveIt、`ros2_control` 或 Fairino RPC，不发送机械臂命令；
- 不修改 `fr_auto_stack_interfaces` 的已冻结字段，不复制旧备份代码。

## 要理解的概念

### 1. 为什么感知包和接口包分开

`fr_auto_stack_interfaces` 只描述“消息长什么样”，不能依赖 `rclpy`、相机或检测器；`fr_auto_stack_vision` 才负责“如何从图像得到这些消息”。这样其他包可以只依赖接口定义，视觉节点也可以单独构建和测试。

### 2. `ament_python` 包的标准组成

`ros2 pkg create --build-type ament_python` 会生成：

- `package.xml`：包名、维护者、许可证和依赖；
- `setup.py`：Python 包安装信息和后续 `console_scripts` 入口；
- `setup.cfg`：脚本安装目录；
- `resource/fr_auto_stack_vision`：ROS 2 资源索引标记；
- `fr_auto_stack_vision/__init__.py`：Python 包模块；
- 标准测试模板：后续按需使用。

### 3. 依赖为什么先保持最小集合

本步还不导入 `cv_bridge`、`image_geometry`、`tf2_geometry_msgs` 或 `ultralytics`。等步骤 009/010 真正开始使用它们时，再在对应的步骤文档中补充依赖并重新构建，避免在骨架阶段引入未使用的包，也不会触碰 `yolo_venv`。

## 用户操作

以下操作都在 `WORKSTATION` 的 `fr_auto_stack` 工作区执行，并且只使用系统 ROS 2 Humble 环境。

### 0. 前置检查

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

test ! -e src/fr_auto_stack_vision && echo 'ok: vision package does not exist'
ros2 pkg prefix fr_auto_stack_interfaces
git config --get user.name
git config --get user.email
```

预期：

- 目标目录不存在；
- `fr_auto_stack_interfaces` 指向工作区 `install/fr_auto_stack_interfaces`；
- Git 身份为项目已使用的公开身份。

### 1. 使用标准命令创建包骨架

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 pkg create fr_auto_stack_vision \
  --build-type ament_python \
  --license Apache-2.0 \
  --maintainer-name "WORKSTATION" \
  --maintainer-email "maintainer@example.com" \
  --description "Vision perception package for FR Auto Stack" \
  --dependencies rclpy std_msgs geometry_msgs sensor_msgs tf2_ros fr_auto_stack_interfaces \
  --destination-directory src
```

说明：

- 这是标准 ROS 2 包创建命令，不手写 `setup.py` 骨架；
- 若提示目录已存在，立即停止检查，不覆盖已有内容；
- 本命令不需要 GPU、不需要相机，也不会导入 `ultralytics` 或 `torch`。

### 2. 检查生成的包结构

```bash
find src/fr_auto_stack_vision -maxdepth 3 -type f -print | sort
grep -nE '<name>|<version>|<license>|maintainer|<.*depend>' \
  src/fr_auto_stack_vision/package.xml
sed -n '1,160p' src/fr_auto_stack_vision/setup.py
```

预期存在：

```text
src/fr_auto_stack_vision/package.xml
src/fr_auto_stack_vision/setup.cfg
src/fr_auto_stack_vision/setup.py
src/fr_auto_stack_vision/resource/fr_auto_stack_vision
src/fr_auto_stack_vision/fr_auto_stack_vision/__init__.py
```

并确认 `package.xml` 中包含上述 6 个依赖，许可证为 `Apache-2.0`。此时包里应没有任何节点入口、相机订阅或模型加载代码。

### 3. 只构建感知包骨架

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

colcon build --packages-select fr_auto_stack_vision --symlink-install
```

不要使用 `--parallel-workers` 之外的方式启动多个工作区构建，也不要同时运行相机、YOLO 或 MoveIt。

### 4. 验证包可发现、可导入

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 pkg prefix fr_auto_stack_vision
ros2 pkg list | grep '^fr_auto_stack_vision$'
python3 - <<'PY'
import fr_auto_stack_vision

print(fr_auto_stack_vision.__file__)
PY
```

预期 `ros2 pkg prefix` 返回工作区 `install/fr_auto_stack_vision`，Python 导入返回该包模块路径。`ros2 pkg executables fr_auto_stack_vision` 此时可以为空，因为本步不创建节点。

## 预期结果

- 新目录 `src/fr_auto_stack_vision` 由 `ros2 pkg create` 创建；
- `package.xml` 中包名、维护者、Apache-2.0 和 6 个依赖正确；
- `colcon` 只构建 `fr_auto_stack_vision` 并成功退出；
- `ros2 pkg prefix`、`ros2 pkg list` 和系统 Python 导入检查通过；
- 没有创建节点、相机订阅、模型加载或任何运动控制代码；
- 没有修改 `fr_auto_stack_interfaces`、`yolo_venv`、训练目录、GPU 进程或旧备份；
- `build/`、`install/`、`log/` 不出现在待提交的 Git 变更中。

## 验收标准

- `src/fr_auto_stack_vision/package.xml`、`setup.py`、`setup.cfg`、资源标记和包模块存在；
- `colcon build --packages-select fr_auto_stack_vision --symlink-install` 成功；
- `ros2 pkg prefix fr_auto_stack_vision` 能找到工作区安装前缀；
- Python 模块可导入；
- 包声明 `Apache-2.0`，第一方代码注释遵守中文规范，技术术语保留英文；
- 本步骤没有触碰实验、GPU、相机、真机或虚拟环境；
- 实际结果已回填，步骤索引和总纲状态已同步。

## 常见错误与排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| `src/fr_auto_stack_vision` 已存在 | 重复执行创建命令 | 停止，先查看目录内容，不覆盖 |
| `ros2 pkg create` 找不到 ROS 命令 | 未 source ROS 2 | 执行 `source /opt/ros/humble/setup.bash` |
| 构建时找不到 `fr_auto_stack_interfaces` | 未加载工作区安装前缀 | 先执行 `source install/setup.bash`，确认接口包已构建 |
| `ros2 pkg prefix` 找不到视觉包 | 未 source 新安装前缀或构建失败 | 查看 `colcon` 完整日志并重新 source |
| 误启动了 GPU 或相机程序 | 操作超出本步骤范围 | 立即停止，不干预训练进程，把情况反馈给项目负责人 |

## 安全说明

本步骤的安全边界是：**只做 CPU 侧包骨架和构建，不运行任何感知程序。**

- 不执行 `pip`，不修改 `$HOME/yolo_venv`；
- 本步骤不查询 GPU 状态或训练进程，避免对实验造成任何干扰；
- 不打开相机流，不运行 YOLO，不启动 ROS 节点；
- 不连接 Fairino 控制器，不运行 MoveIt 或 `ros2_control`；
- 不修改旧工程或训练目录；
- 如果发现实验状态变化，先停止后续感知工作，等用户确认后再进入步骤 009。

## 实际结果

### 0. 执行前状态

```text
test ! -e src/fr_auto_stack_vision -> ok（目标目录不存在）
ros2 pkg prefix fr_auto_stack_interfaces
  -> {{REPO_ROOT}}/install/fr_auto_stack_interfaces
git user.name -> WORKSTATION
git user.email -> maintainer@example.com
系统 ROS 2 Humble 已提供 cv_bridge、image_geometry、tf2_ros、tf2_geometry_msgs；
本次没有安装任何 apt/pip 包。
```

### 1. 创建与包配置

```text
标准命令 ros2 pkg create fr_auto_stack_vision --build-type ament_python
--license Apache-2.0 ... 退出码为 0。

生成结构：
  src/fr_auto_stack_vision/LICENSE
  src/fr_auto_stack_vision/package.xml
  src/fr_auto_stack_vision/setup.py
  src/fr_auto_stack_vision/setup.cfg
  src/fr_auto_stack_vision/resource/fr_auto_stack_vision
  src/fr_auto_stack_vision/fr_auto_stack_vision/__init__.py
  src/fr_auto_stack_vision/test/test_copyright.py
  src/fr_auto_stack_vision/test/test_flake8.py
  src/fr_auto_stack_vision/test/test_pep257.py

package.xml：format 3、version 0.0.0、Apache-2.0、maintainer 为 WORKSTATION；
6 个 <depend> 均存在：rclpy、std_msgs、geometry_msgs、sensor_msgs、tf2_ros、
fr_auto_stack_interfaces；build_type 为 ament_python。
setup.py 的 console_scripts 为空，包内没有节点、模型或相机代码。
```

### 2. 构建与发现验证

```text
colcon build --packages-select fr_auto_stack_vision --symlink-install
  Starting >>> fr_auto_stack_vision
  Finished <<< fr_auto_stack_vision [30.0s]
  Summary: 1 package finished [30.2s]
  退出码为 0。

ros2 pkg prefix fr_auto_stack_vision
  -> {{REPO_ROOT}}/install/fr_auto_stack_vision
ros2 pkg prefix fr_auto_stack_interfaces
  -> {{REPO_ROOT}}/install/fr_auto_stack_interfaces
ros2 pkg list | grep '^fr_auto_stack_'
  -> fr_auto_stack_interfaces
  -> fr_auto_stack_vision
ros2 pkg executables fr_auto_stack_vision
  -> 无输出（符合预期：尚未定义节点）
python3 导入 fr_auto_stack_vision 成功，路径为工作区 build 下的 __init__.py。
git check-ignore build install log 均被忽略；git diff --check 无输出。
```

### 3. 结论与下一步

```text
步骤 008 验收通过：fr_auto_stack_vision 包骨架已创建、构建并可由 ROS 2 发现。
本步骤没有创建节点、运行相机或 YOLO、修改 yolo_venv、访问训练目录或 GPU，
也没有连接 MoveIt、ros2_control 或 Fairino。

阶段 2 状态仍为“进行中”，尚未达到离线图像/rosbag 稳定输出检测结果的阶段验收。
下一步为步骤 009：在 CPU 上实现像素反投影、顶面中心位姿构造和 TF2 变换的纯几何
模块，并用合成数据写单元测试；该步骤仍不运行 YOLO 推理、不打开相机、不碰训练环境。
```
