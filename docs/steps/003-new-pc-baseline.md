# 步骤 003：新电脑只读环境与硬件基线

> 状态：已完成  
> 所属阶段：阶段 0（准备与基线）  
> 前置条件：步骤 002 已完成（`eno1` 为 `192.0.2.100/24`，控制器 `192.0.2.2` 可达）；旧运行机 `{{LEGACY_PC_HOME}}` 已确认不可用  
> 执行方式：项目负责人执行只读命令并回传输出；阶段 0 只读诊断可经授权由助手执行  
> 安全级别：只读；不安装依赖、不改网络、不创建包、不编译、不启动 ROS 节点或机械臂控制接口  
> 最近更新：2026-12-19

## 目标

在不再依赖旧运行机的前提下，固定新电脑 `WORKSTATION` 当前的可验证基线：

1. 记录 Ubuntu、ROS 2 Humble、Python、colcon 和 rosdep 环境；
2. 记录基础 ROS 2 包和两个 Python 环境中已安装的关键依赖；
3. 确认 RealSense 435i 的 USB 与设备节点可见性；
4. 记录控制器 Web UI 可见的机器人型号和软件版本；
5. 盘点本地只读备份中的 ROS 2 包、`pymoveit2` 许可证、Fairino SDK 头文件和库版本；
6. 明确哪些旧运行态事实已永久无法确认，以及下一步安装依赖前还缺什么。

本步骤只建立“现状清单”，不开始安装和编码。

## 非目标

- 不执行 `ros2 pkg create`，不创建任何新包；
- 不安装 apt、pip、rosdep 依赖，不创建或修改 Python 虚拟环境；
- 不编译旧工程或新工程，不初始化 Git，不修改旧备份；
- 不启动 `camera.py`、`realsense2_camera`、MoveIt、`ros2_control`、`ros2_cmd_server` 或任何 ROS 节点；
- 不调用 Fairino SDK 的使能、伺服、点动、运动或远程命令接口；
- 不打开相机数据流，不录制 rosbag；
- 不在控制器 Web UI 点击运行、使能、示教、拖动或程序播放按钮；
- 不修改 `eno1`、默认路由或网络代理；
- 不把控制器登录账号密码写进文档、Git、脚本或日志。

## 已确认事实

2026-12-19，项目负责人已在 `WORKSTATION` 的浏览器中打开控制器页面并确认：

```text
地址：http://192.0.2.2/index.html
左下角型号：FR5
左下角版本显示：V3.9.7
“关于”页：web 版本 v3.9.7（2026-06-25 19:19），控制器版本 V3.9.33-QX
当前程序：use.lua
当前状态：Stopped
```

控制器 Web UI 的登录凭据属于现场敏感信息，不记录在本仓库中；后续如需操作 Web UI，由项目负责人本人在本机输入。

## 用户操作

以下命令均为只读检查，在 `WORKSTATION` 终端执行。

### 1. 系统、ROS 2 和基础工具

```bash
cd {{WORKSPACE_ROOT}}
source /opt/ros/humble/setup.bash

hostname
date
lsb_release -ds
uname -r
echo "ROS_DISTRO=${ROS_DISTRO:-<unset>}"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>}"
echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<unset>}"
python3 --version
which python3
command -v colcon || true
command -v rosdep || true
git --version
```

### 2. 已安装的 ROS 2 相关包

```bash
source /opt/ros/humble/setup.bash
ros2 pkg list | grep -E '^(moveit|ros2_control|controller_manager|joint_state_broadcaster|joint_trajectory_controller|realsense2_camera|pymoveit2|fairino)' | sort
```

### 3. 两个 Python 环境的关键包

系统 Python：

```bash
python3 - <<'PY'
import importlib
mods = [
    "rclpy", "numpy", "cv2", "cv_bridge", "tf2_ros",
    "transforms3d", "torch", "ultralytics",
    "pyrealsense2", "pymoveit2",
]
for name in mods:
    try:
        mod = importlib.import_module(name)
        print(f"{name}: {getattr(mod, '__version__', '(no __version__)')} | {getattr(mod, '__file__', '')}")
    except Exception as exc:
        print(f"{name}: NOT AVAILABLE | {type(exc).__name__}: {exc}")
PY
```

`yolo_venv`：

```bash
if [ -x $HOME/yolo_venv/bin/python ]; then
  $HOME/yolo_venv/bin/python - <<'PY'
import importlib
mods = [
    "rclpy", "numpy", "cv2", "cv_bridge", "tf2_ros",
    "transforms3d", "torch", "ultralytics",
    "pyrealsense2", "pymoveit2",
]
for name in mods:
    try:
        mod = importlib.import_module(name)
        print(f"{name}: {getattr(mod, '__version__', '(no __version__)')} | {getattr(mod, '__file__', '')}")
    except Exception as exc:
        print(f"{name}: NOT AVAILABLE | {type(exc).__name__}: {exc}")
PY
else
  echo "MISSING: $HOME/yolo_venv/bin/python"
fi
```

### 4. RealSense 相机可见性与当前用户权限

```bash
lsusb | grep -iE 'RealSense|Intel' || true
v4l2-ctl --list-devices 2>&1 || true
ls -l /dev/video* 2>&1 | head -n 12
id
groups
```

不打开相机流，不启动 RealSense ROS 节点。

### 5. 控制器 Web UI 当前只读状态

由项目负责人打开 `http://192.0.2.2` 并本机登录，只查看“状态信息”或“系统设置”等只读页面，不点击运行、使能、示教、拖动或修改参数。记录以下信息即可：

```text
机器人型号：
控制器软件版本：
当前程序名：
当前运行状态：
是否显示急停 / 报警 / 错误码：
```

已有截图已确认 FR5、V3.9.7、`use.lua`、`Stopped`；如页面还能看到机器人序列号或固件版本，可一并记录，但不要把账号密码写下来。

### 6. 本地备份和第三方资料盘点

```bash
cd {{WORKSPACE_ROOT}}

echo '=== ROS 2 package.xml ==='
find fr_auto_stack_backup1/fr_auto_stack_backup/src -name package.xml | sort

echo '=== package name / license ==='
find fr_auto_stack_backup1/fr_auto_stack_backup/src -name package.xml \
  -exec grep -HnE '<name>|<license>' {} +

echo '=== pymoveit2 LICENSE 开头 ==='
head -n 12 fr_auto_stack_backup1/fr_auto_stack_backup/src/fa_py_moveit_test/src/pymoveit2/LICENSE

echo '=== Fairino SDK 文件 ==='
find fr_auto_stack_backup1/fr_auto_stack_backup/src/fairino_test/src/fairino_hardware/libfairino \
  -maxdepth 3 -printf '%y %p -> %l\n' | sort
file fr_auto_stack_backup1/fr_auto_stack_backup/src/fairino_test/src/fairino_hardware/libfairino/lib/libfairino.so.2.2.2 \
     fr_auto_stack_backup1/fr_auto_stack_backup/src/fairino_test/src/fairino_hardware/libfairino/lib/libfairino.so.2.2.3
sha256sum fr_auto_stack_backup1/fr_auto_stack_backup/src/fairino_test/src/fairino_hardware/libfairino/lib/libfairino.so.2.2.3
readelf -d fr_auto_stack_backup1/fr_auto_stack_backup/src/fairino_test/src/fairino_hardware/libfairino/lib/libfairino.so.2.2.3 2>/dev/null | grep NEEDED || true

echo '=== 新工作区当前内容 ==='
find fr_auto_stack -maxdepth 3 -printf '%y %p\n' | sort
```

注意：旧的 `libfairino.so` 符号链接指向 `{{LEGACY_PC_HOME}}`，确认它当前是否断开即可，不要修复或改写旧备份。

## 回传格式

把上述六组命令的输出按编号贴回即可。输出中不要包含控制器账号密码、WiFi 密码或私人密钥。

## 验收标准

- 已记录新电脑的系统、ROS 2、Python、colcon/rosdep 和已安装 ROS 2 相关包；
- 已记录系统 Python 与 `$HOME/yolo_venv` 的关键包状态；
- 已确认 RealSense 435i 的 USB 设备、`/dev/video*` 节点和当前用户所属组；
- 已确认本地备份的包列表、`pymoveit2` 许可证和 Fairino SDK 版本/依赖；
- 已记录控制器页面显示的 FR5、V3.9.7 和只读状态信息；
- 明确列出“仍然缺少的依赖”和“无法从旧机器确认的事实”；
- 本步骤未安装、未编译、未创建包、未运行相机流、未连接 Fairino RPC、未使能或运动机械臂，未把凭据写入仓库。

## 实际结果

### 0. 已确认（来自用户截图）

```text
控制器 Web UI：http://192.0.2.2/index.html
机器人型号：FR5
Web 界面版本：v3.9.7（2026-06-25 19:19）
控制器版本（“关于”页）：V3.9.33-QX
当前程序：use.lua
当前状态：Stopped
登录凭据：不记录
```

### 1. 系统与 ROS 2 环境

```text
主机名：WORKSTATION
检查时间：2026-12-19 13:06:32 CST
系统：Ubuntu 22.04.5 LTS
内核：6.8.0-138-generic
ROS_DISTRO：humble
ROS_DOMAIN_ID：未设置
RMW_IMPLEMENTATION：未设置
Python：3.10.12（/usr/bin/python3）
colcon：/usr/bin/colcon
rosdep：/usr/bin/rosdep
git：2.34.1
```

### 2. ROS 2 包清单

```text
已安装的相关包：
controller_manager
controller_manager_msgs
joint_state_broadcaster
joint_trajectory_controller
moveit
moveit_common
moveit_configs_utils
moveit_core
moveit_kinematics
moveit_msgs
moveit_planners
moveit_planners_chomp
moveit_planners_ompl
moveit_plugins
moveit_resources_panda_description
moveit_resources_panda_moveit_config
moveit_ros
moveit_ros_benchmarks
moveit_ros_move_group
moveit_ros_occupancy_map_monitor
moveit_ros_perception
moveit_ros_planning
moveit_ros_planning_interface
moveit_ros_robot_interaction
moveit_ros_visualization
moveit_ros_warehouse
moveit_servo
moveit_setup_app_plugins
moveit_setup_assistant
moveit_setup_controllers
moveit_setup_core_plugins
moveit_setup_framework
moveit_setup_srdf_plugins
moveit_simple_controller_manager
moveit_task_constructor_capabilities
moveit_task_constructor_core
moveit_task_constructor_demo
moveit_task_constructor_msgs
moveit_task_constructor_visualization
moveit_visual_tools
ros2_control
ros2_controllers
ros2_control_test_assets

该筛选结果中未出现：realsense2_camera、pymoveit2、fairino_*。
```

### 3. Python 环境

```text
系统 Python（/usr/bin/python3）：
  rclpy：可用（无 __version__）
  numpy：1.21.5
  cv2：4.5.4
  cv_bridge：可用（无 __version__）
  tf2_ros：可用（无 __version__）
  transforms3d：0.3.1
  torch：不可用
  ultralytics：不可用
  pyrealsense2：不可用
  pymoveit2：不可用

$HOME/yolo_venv/bin/python：
  rclpy：可用（无 __version__，来自 /opt/ros/humble）
  numpy：1.26.4
  cv2：4.11.0
  cv_bridge：可用（无 __version__，来自 /opt/ros/humble）
  tf2_ros：可用（无 __version__，来自 /opt/ros/humble）
  transforms3d：不可用
  torch：2.2.2+cu121
  ultralytics：8.3.0
  pyrealsense2：不可用
  pymoveit2：不可用

副作用记录：导入 ultralytics 时出现 “Ultralytics settings reset to default values”
警告；$HOME/.config/Ultralytics/settings.json 的修改时间为本次检查时刻 13:06。
这只影响用户级 Ultralytics 设置，不影响仓库、ROS 环境或机械臂；后续需重新设置时再处理。

说明：yolo_venv 在加载 ROS 2 环境后能找到 rclpy/cv_bridge/tf2_ros，是因为终端已 source
/opt/ros/humble/setup.bash；这不表示这些 ROS 包安装在 venv 内。
```

### 4. RealSense 相机与权限

```text
lsusb：Bus 001 Device 005: ID 8086:0b3a Intel Corp. Intel(R) RealSense(TM) Depth Camera 435i
设备节点：/dev/video0 至 /dev/video5 均存在，所有者为 root:video，权限 crw-rw----+
v4l2-ctl：未安装（系统提示可安装 v4l-utils）

robot 用户所属组：
robot, adm, cdrom, sudo, dip, plugdev, lpadmin, lxd, sambashare
注意：当前不在 video 组。

补充只读权限检查：
  getfacl /dev/video0 显示 user:robot:rw-，mask::rw-
  os.access 对 /dev/video0 至 /dev/video5 均返回 readable=True, writable=True
结论：虽然有 ACL 授权，当前 robot 用户可以访问相机设备节点；本步骤未打开视频流。
```

### 5. 控制器只读页面信息

```text
Web UI 地址：http://192.0.2.2/index.html
当前程序：use.lua
当前状态：Stopped

“关于”页面：
  机器人型号：FR5
  机器人激活日期：0000-00-00
  web 版本：v3.9.7，2026-06-25 19:19
  控制器版本：V3.9.33-QX
  控制箱板固件：FR_CTRL_FV2.010.09，Sep 15 2023 14:35:24
  驱动器 1-6 固件：FR_SERVO_FV5.020.03，Oct 20 2023 15:33:16
  末端板固件：FR05_End_FV2.010.04，May 4 2023 20:01:17
  控制箱板硬件：FR-CB-V0.5

“通用设置”网络页面（仅查看，未修改）：
  控制箱：FRC100 集成式 mini 控制箱
  网卡 0：192.0.2.57 / 255.255.255.0；WebRecovery 选择网卡 0
  网卡 1：192.0.2.2 / 255.255.255.0；WebAPP 选择网卡 1
  页面同时显示默认网关 192.0.2.1、DNS 服务器 192.0.2.1
  页面示意图注明：网卡 0 出厂默认 IP 192.0.2.57，网卡 1 出厂默认 IP 192.0.2.2

页面出现零点校准提示：“请在技术人员指导下谨慎操作，在矫正零点前请先去除机器人伺服使能。”
本次只查看页面，没有执行零点校准、伺服使能、程序运行或任何参数修改。
登录凭据未记录。
```

### 6. 本地备份、许可证与 Fairino SDK

```text
备份中有 12 个 package.xml：
  pymoveit2：BSD（LICENSE 为 BSD 3-Clause，Copyright (c) 2022, Andrej Orsula）
  fairino3_v6_moveit2_config：BSD
  fairino3mt_v6_moveit2_config：BSD
  fairino5_v6_moveit2_config：BSD
  fairino10_v6_moveit2_config：BSD
  fairino16_v6_moveit2_config：BSD
  fairino20_v6_moveit2_config：BSD
  fairino30_v6_moveit2_config：BSD
  fairino_description：TODO: License declaration
  fairino_msgs：TODO: License declaration
  fairino_hardware：TODO: License declaration
  fairino_mtc_demo：TODO: License declaration

Fairino SDK 文件：
  头文件：robot.h、robot_error.h、robot_types.h
  库文件：libfairino.so.2.2.2、libfairino.so.2.2.3（均为 x86-64 ELF 动态库，带 debug_info，未 strip）
  libfairino.so -> .so.2、libfairino.so.2 -> .so.2.2.3 的符号链接仍指向 {{LEGACY_PC_HOME}}，当前断开
  libfairino.so.2.2.3 SHA-256：4273db4cfa10b0b0a4c61379757d6a49790a99697e5848faccb24eb859a0c521
  动态依赖：libstdc++.so.6、libm.so.6、libgcc_s.so.1、libc.so.6
  备份中未见 Fairino SDK 的 LICENSE/授权说明文件

新工作区当前内容：
  fr_auto_stack/docs/{REFACTORING.md, steps/...}
  fr_auto_stack/src/.gitkeep
  尚未创建 ROS 2 包或构建产物。
```

### 7. 结论与下一步

```text
验收结果：步骤 003 通过。系统、ROS 2、Python、RealSense、控制器只读信息和本地备份
均已取得可复现输出；未安装软件、未编译、未创建包、未打开相机流、未启动 ROS 节点、
未连接 Fairino RPC、未使能或运动机械臂。

当前可用基础：
  ROS 2 Humble、MoveIt 2、ros2_control、controller_manager、
  joint_state_broadcaster、joint_trajectory_controller 已安装；
  RealSense 435i USB 可见，/dev/video0..5 对 robot 用户可读写；
  控制器 FR5 可通过 192.0.2.2 访问；
  本地备份含 Fairino SDK 头文件和 2.2.2/2.2.3 库文件；
  yolo_venv 含 torch 2.2.2+cu121、ultralytics 8.3.0、numpy 1.26.4、OpenCV 4.11.0。

仍缺少或待解决：
  1. ROS 包：realsense2_camera、pymoveit2 不在当前环境；fairino_hardware 等需在新工程中设计/构建。
  2. 系统 Python 缺 torch、ultralytics、pyrealsense2、pymoveit2；
     yolo_venv 缺 transforms3d、pyrealsense2、pymoveit2。
  3. 诊断工具 v4l-utils（v4l2-ctl）未安装，不是当前阻塞项。
  4. Fairino SDK 再分发许可未见；fairino_hardware、fairino_msgs、fairino_description、
     fairino_mtc_demo 的 package.xml 许可证仍为 TODO，不能直接作为公开仓库内容发布。
  5. 尚无统一决定：后续 ROS 视觉节点使用系统 Python 还是 yolo_venv（或其他明确环境）。

下一步：先编写步骤 004“依赖与环境方案”，确定安装什么、从哪里获取、放在哪个环境，
以及第三方代码/许可证边界；步骤 004 验收前仍不创建新 ROS 2 包、不安装依赖。
```
