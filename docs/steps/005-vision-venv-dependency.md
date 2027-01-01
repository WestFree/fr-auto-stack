# 步骤 005：补齐视觉虚拟环境依赖（等待训练结束后）

> 状态：已完成
> 所属阶段：阶段 0（准备与基线）  
> 前置条件：步骤 004 已完成；`exp017` 训练已正常结束；用户确认当前没有训练的 GPU 进程  
> 执行方式：由项目负责人确认训练结束后在 `WORKSTATION` 执行并回传输出  
> 安全级别：只向 `$HOME/yolo_venv` 安装 `transforms3d==0.4.2` 并做导入验证；不运行 YOLO 推理、不打开相机、不连接机械臂  
> 最近更新：2026-12-19

## 目标

在 `exp017` 训练结束、GPU 空闲后，向既定的视觉环境 `$HOME/yolo_venv` 只补充
`transforms3d==0.4.2`，并验证原有包版本没有改变。

## 为什么现在不执行

用户报告 `exp017` 正在使用 `$HOME/yolo_venv` 进行 GPU 训练，占用约 90% GPU 和
3.1 GB 显存，训练目录为 `{{OTHER_TRAINING_DIR}}/`。

虽然 Linux 进程加载的共享库在内存中彼此独立，但在训练期间修改其依赖虚拟环境、同时
争用 GPU，或者覆盖共享的 Ultralytics 用户配置都存在不必要的风险。因此：

- 不使用 `yolo_venv2` 规避：另建环境无法解决 GPU 争用，也不能隔离共享的
  `~/.config/Ultralytics/settings.json`，还会重复安装大型依赖；
- 等训练结束、确认没有训练进程后，再向现有 `yolo_venv` 安装；
- 后续机械臂视觉测试如使用 Ultralytics，单独设置 `YOLO_CONFIG_DIR`，避免与训练共享用户配置。

## 非目标

- 不创建 `yolo_venv2` 或其他新的 GPU 虚拟环境；
- 不在训练结束前执行 pip；
- 不升级、降级或卸载 `torch`、`ultralytics`、`numpy`、`opencv`；
- 不运行 YOLO 训练、推理或 GPU 压力测试；
- 不打开 RealSense 视频流，不启动 `realsense2_camera` 或其他 ROS 节点；
- 不终止、重启或清理 `exp017` 训练进程，不触碰训练目录；
- 不连接 Fairino RPC，不使能或运动机械臂。

## 用户操作（必须等训练结束后）

### 1. 确认训练已经结束

训练结束后，由项目负责人执行只读确认；如果仍有训练进程，不要继续，也不要强制结束它：

```bash
date
nvidia-smi
ps -eo pid,etime,cmd | grep -E 'yolo|ultralytics|train' | grep -v grep || true
```

只有满足以下条件才继续：

- 用户确认 `exp017` 已正常结束；
- `ps` 中没有本次训练进程；
- `nvidia-smi` 中没有仍在运行训练的计算进程。

如果训练仍在进行，停止在本步骤之前，不执行下一步 pip。

### 2. 只安装指定版本

```bash
$HOME/yolo_venv/bin/python -m pip install 'transforms3d==0.4.2'
```

不要加 `--upgrade`，不要安装 `pyrealsense2` 或其他包。若 pip 提示要升级、降级或卸载
`numpy`、`opencv`、`torch`、`ultralytics`，停止并回传输出。

### 3. 只读验证环境

```bash
source /opt/ros/humble/setup.bash

$HOME/yolo_venv/bin/python - <<'PY'
import importlib
import importlib.metadata as md

for name in ("transforms3d", "numpy", "cv2", "rclpy", "cv_bridge", "tf2_ros", "pymoveit2"):
    mod = importlib.import_module(name)
    print(f"{name}: {getattr(mod, '__version__', '(no __version__)')} | {getattr(mod, '__file__', '')}")

for name in ("transforms3d", "torch", "ultralytics", "numpy", "opencv-python"):
    try:
        print(f"distribution {name}: {md.version(name)}")
    except md.PackageNotFoundError:
        print(f"distribution {name}: NOT FOUND")
PY

$HOME/yolo_venv/bin/python -m pip show transforms3d | grep -E '^(Name|Version|Location):'
```

说明：脚本只导入 CPU 侧的轻量模块，不用 `import torch`、`import ultralytics` 触发额外初始化，
也不执行模型加载或相机采集；torch/ultralytics 版本通过包元数据读取。

预期：

```text
transforms3d 0.4.2
torch 2.2.2+cu121（保持不变）
ultralytics 8.3.0（保持不变）
numpy 1.26.4（保持不变）
opencv 4.11.0（保持不变）
rclpy、cv_bridge、tf2_ros、pymoveit2 可导入（来自 /opt/ros/humble）
```

### 4. 后续机械臂视觉运行时的配置隔离（本步只记录，不运行）

后续运行机械臂视觉节点前，在终端显式设置独立配置目录，避免与训练共用
`~/.config/Ultralytics/settings.json`：

```bash
export YOLO_CONFIG_DIR="$HOME/.config/ultralytics_arm"
```

已确认已安装的 Ultralytics 源码使用 `YOLO_CONFIG_DIR` 决定 `USER_CONFIG_DIR`；
实际视觉测试必须另立步骤，并先确认不会与训练争用 GPU。

## 验收标准

- 训练已结束并由用户确认，没有仍在运行的训练进程；
- `yolo_venv` 中 `transforms3d==0.4.2` 安装成功并可导入；
- `torch 2.2.2+cu121`、`ultralytics 8.3.0`、`numpy 1.26.4`、`cv2 4.11.0` 均未被改动；
- `rclpy`、`cv_bridge`、`tf2_ros`、`pymoveit2` 在 source ROS 2 后可导入；
- 未创建 `yolo_venv2`，未运行 YOLO 推理、相机节点或机械臂控制；
- 实际输出已回填本文档。

## 实际结果

### 0. 训练结束确认

```text
2026-12-19 18:42 CST 在宿主机确认：
  nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv
  -> 只有表头，无正在运行的 GPU 计算进程；
  ps -eo pid,etime,cmd | grep -E 'yolo|ultralytics|train' | grep -v grep
  -> 无输出，训练进程已结束。
```

### 1. `transforms3d` 安装与版本验证

```text
只执行：
  $HOME/yolo_venv/bin/python -m pip install 'transforms3d==0.4.2'

输出摘要：
  Requirement already satisfied: numpy>=1.15 ... (1.26.4)
  Installing collected packages: transforms3d
  Successfully installed transforms3d-0.4.2

只读验证（source /opt/ros/humble/setup.bash 后使用 yolo_venv Python）：
  transforms3d 0.4.2 | $HOME/yolo_venv/lib/python3.10/site-packages/transforms3d/__init__.py
  numpy 1.26.4 | yolo_venv
  cv2 4.11.0 | yolo_venv
  rclpy、cv_bridge、tf2_ros、pymoveit2 均可导入（来自 /opt/ros/humble）
  元数据版本：
    torch 2.2.2+cu121
    ultralytics 8.3.0
    numpy 1.26.4
    opencv-python 4.11.0.86

未创建 yolo_venv2；未升级或卸载现有 torch/ultralytics/numpy/opencv。
```

### 2. 结论与下一步

```text
步骤 005 验收通过。初期训练并发期间没有修改 yolo_venv；训练结束并确认 GPU 空闲后
只补装了 transforms3d==0.4.2，原有依赖版本保持不变。

下一步按步骤 011 文档执行：先做 RealSense 驱动话题验证，再实现检测器适配与
真实相机视觉节点并运行纸箱检测。
```
