# 步骤 001：确认现行系统运行环境与文件来源

> 状态：已调整（旧运行机 `{{LEGACY_PC_HOME}}` 已确认不可用，不再等待其运行态信息）  
> 所属阶段：阶段 0（准备与基线）  
> 前置条件：能够访问当前可正常运行的旧系统终端  
> 执行方式：助手经授权在当前终端执行只读命令；项目负责人确认环境、安全并补充平时启动方式  
> 安全级别：只读；不启动机械臂运动  
> 最近更新：2026-12-19

## 目标

在机器人和旧程序保持原样的前提下，确认以下事实：

1. 平时启动旧系统前，终端加载了哪些环境和工作区？
2. `pymoveit2` 等包实际从哪个安装目录被找到？
3. 实际运行的程序使用哪个 Python 解释器、工作目录和脚本路径？
4. 备份目录中的候选脚本是否与安装副本或运行副本一致？
5. 哪些事实已经确认，哪些还需要下一步在运行态验证？

本步骤只建立“环境与文件来源清单”。摄像头识别输出、节点话题和参数基线在后续步骤采集。

## 非目标

本步骤明确不做以下操作：

- 不创建新包，不运行 `ros2 pkg create`；
- 不修改旧工程任何文件；
- 不重新编译、不删除文件、不执行 `git reset`；
- 不发送 `/goal_position`、`/cmd` 或任何控制命令；
- 不调用 MoveIt 规划、控制器或机器人服务；
- 不为了检查而重启系统、杀死进程或重新插拔设备；
- 不执行新的标定，不改变机械臂模式、速度、使能或伺服状态。

## 前置条件

- 旧系统可以在真机启动运行，摄像头识别链路工作正常。
- 你能够打开与平时运行该系统相同的机器人账户终端。
- 机械臂周围环境安全，并且知道急停位置。
- 本步骤不需要让助手连接机器人，也不需要提供 SSH 或远程权限。

## 要理解的概念

### 1. 环境加载和覆盖

ROS 2 终端通常会先执行类似命令，再加载项目安装环境：

```bash
source /opt/ros/humble/setup.bash
source <某个工作区>/install/setup.bash
```

`source` 会修改 `AMENT_PREFIX_PATH`、`PYTHONPATH` 等环境变量。后加载的工作区可能覆盖前面工作区的同名包，因此“源码目录里有这个包”不代表运行时一定使用它。

### 2. `ros2 pkg prefix` 的含义

```bash
ros2 pkg prefix pymoveit2
```

它返回当前终端为这个包找到的安装前缀，不是源码路径，也不保证系统中只有一个副本。它只说明当前环境会从哪个 overlay 找到该包。

### 3. 安装副本和源码副本可能不一致

旧工程的 `CMakeLists.txt` 会安装程序脚本，因此 `install/` 目录中存在可执行文件副本。如果修改了 `src/` 却没有重新构建，或者不同工作区保留了不同版本，实际运行的是哪一份取决于安装覆盖顺序和启动路径，必须通过路径与校验和确认。

### 4. Python 解释器

同一个脚本在系统 Python 和 conda 环境中运行时，`rclpy`、PyTorch、Ultralytics、OpenCV 的版本可能不同。本步骤需要记录实际使用的 `python3` 路径和版本，为后续整理依赖环境提供依据。

## 执行操作

以下操作默认由助手在当前终端执行。若当前环境无法直接访问真机终端，或命令必须在项目负责人的交互式环境、conda 环境中执行，则由助手给出命令、项目负责人运行并回传输出。

带有 `<...>` 的内容是占位符，执行前必须替换成实际路径或名称；不确定时先停下来确认，不要原样执行占位符。

### 1. 记录平时如何启动旧系统

不要启动新程序。把你平时让旧系统正常工作的过程按真实顺序写进下方“实际结果”：

1. 打开哪个终端、进入哪个工作目录；
2. 执行过哪些 `source`、`conda activate`、`export` 命令；
3. 最后执行了哪些 `ros2 launch` 或 `ros2 run` 命令；
4. 如果使用了 `.sh` 脚本，记录脚本完整路径，本步骤不修改脚本。

### 2. 在新的只读检查终端中复现环境加载

打开普通终端，只执行平时启动系统前的环境加载命令。**不要执行启动机械臂的 `ros2 launch` 命令。**

只有你的旧系统确实依赖相应环境时才执行对应行，实际路径以机器为准：

```bash
source /opt/ros/humble/setup.bash

# 仅当旧系统确实依赖该工作区时执行：
source <实际的工作区>/install/setup.bash

# 仅当视觉节点确实在 conda 环境运行时执行：
conda activate <实际的环境名>
```

记录基础环境：

```bash
which ros2
which python3
python3 --version

printf 'ROS_DISTRO=%s\n' "$ROS_DISTRO"
printf 'ROS_DOMAIN_ID=%s\n' "$ROS_DOMAIN_ID"
printf 'RMW_IMPLEMENTATION=%s\n' "$RMW_IMPLEMENTATION"

printf '%s\n' "$AMENT_PREFIX_PATH" | tr ':' '\n'
printf '%s\n' "$PYTHONPATH" | tr ':' '\n'
```

检查相关包的安装前缀：

```bash
ros2 pkg prefix pymoveit2
ros2 pkg prefix realsense2_camera
ros2 pkg prefix fairino_hardware
```

某个包找不到时记录报错即可，不要为此安装或卸载软件。

### 3. 如果旧系统当前已经在运行，只记录进程信息

只有旧系统已经处于平时的运行状态时才执行。不要为了让检查完整而重新启动系统。

```bash
ps -eo pid,args | grep -E 'ros2|camera\.py|New1\.py|verify_pipeline\.py|pose_goal_node\.py|move_group|ros2_control_node|realsense' | grep -v grep
```

从输出中找到与旧系统相关、正在运行脚本的进程。把 `<PID>` 替换成真实进程号，记录其工作目录和启动参数：

```bash
readlink -f /proc/<PID>/cwd
tr '\0' ' ' < /proc/<PID>/cmdline; echo
```

如果旧系统当前没有运行，这一步可以留空，并在实际结果中写“当前未运行，未检查”，不要擅自启动整套系统。

### 4. 检查脚本实际来自哪里

根据 `ros2 pkg prefix pymoveit2` 和进程启动参数，找到实际被加载的 `camera.py`、`New1.py`、`pose_goal_node.py`、`verify_pipeline.py` 路径。对确认存在的文件记录路径和 SHA-256：

```bash
sha256sum <实际文件路径1> <实际文件路径2>
```

如果有可访问的旧备份，也将备份中同名候选文件加入 `sha256sum` 对比：

```text
fr_auto_stack_backup1/fr_auto_stack_backup/src/camera_driver/camera.py
fr_auto_stack_backup1/fr_auto_stack_backup/src/fa_py_moveit_test/src/pymoveit2/examples/camera.py
fr_auto_stack_backup1/fr_auto_stack_backup/src/fa_py_moveit_test/src/pymoveit2/examples/New1.py
fr_auto_stack_backup1/fr_auto_stack_backup/src/fa_py_moveit_test/src/pymoveit2/examples/pose_goal_node.py
fr_auto_stack_backup1/fr_auto_stack_backup/src/fa_py_moveit_test/src/pymoveit2/examples/verify_pipeline.py
fr_auto_stack_backup1/fr_auto_stack_backup/src/fa_py_moveit_test/src/pymoveit2/examples/biaoding.py
fr_auto_stack_backup1/fr_auto_stack_backup/src/camera_driver/New1.py
```

不修改或删除任何文件。校验和一致只能说明内容相同，校验和不同则说明副本存在差异。

### 5. 查找模型文件引用

只阅读实际脚本或启动日志，不在本步骤运行推理：

```bash
grep -nE 'yolo[^" ]*\.pt|model_path|model\s*=' <实际使用的 camera.py 路径>
grep -nE 'yolo[^" ]*\.pt|model_path|model\s*=' <实际使用的 New1.py 路径>
```

记录路径及对应任务。当前不知道某个模型对应哪个已运行节点时写“待运行日志确认”，不要仅凭文件名下结论。

## 预期结果

- 能写清楚启动旧系统时的环境加载顺序和工作区路径；
- 能看到 `ros2 pkg prefix` 返回的安装目录，或明确记录“找不到包”的错误；
- 能看到脚本实际路径和 SHA-256；
- 能判断备份中的同名脚本和实际安装副本是否一致；
- 如果旧系统当时已运行，能看到对应进程、工作目录和启动参数；如果未运行，则明确标记为未检查；
- 没有创建新包、修改旧工程或触发机械臂运动。

## 验收标准

本步骤完成后，必须能具体回答：

1. 启动旧系统的环境和命令顺序是什么？
2. `pymoveit2` 当前从哪个安装前缀被找到？
3. 哪些同名脚本与安装副本一致，哪些不一致？
4. 实际视觉节点使用的 Python 路径和版本是什么？
5. 哪些运行态事实，例如节点、话题、参数和识别输出，还需要下一步确认？

缺少路径、把推测写成结论，或没有记录命令输出时，本步骤不算完成。

## 常见错误与排查

| 现象 | 可能原因 | 处理方式 |
| --- | --- | --- |
| `ros2: command not found` | 当前终端未加载 ROS 2 环境 | 按平时顺序执行 `source /opt/ros/humble/setup.bash` |
| `Package not found` | 未加载对应工作区，或环境顺序不同 | 记录完整报错和当前 `AMENT_PREFIX_PATH`，不自行安装 |
| `which python3` 指向不同环境 | conda/系统 Python 混用 | 记录实际路径并继续，本步不切换环境 |
| 实际文件路径不存在 | 命令或工作区记错，或文件位于另一个安装目录 | 用 `ros2 pkg prefix` 和进程参数定位，不猜测路径 |
| SHA-256 不一致 | 源码、安装副本、备份属于不同版本 | 原样记录差异，后续对照运行行为再确定基线 |
| 旧系统没有运行 | 当前只是打开终端 | 本步只做环境与文件检查，不擅自启动系统 |

## 安全说明

- 本步骤以只读检查为主，不向机械臂发送控制命令。
- 不要为了检查而运行 `demo.launch.py`、`ros2_control_node` 或任何会让硬件接口 `on_activate` 的启动命令。旧工程激活硬件接口时会连接控制器、使能机器人并进入伺服流程，不属于无副作用的检查。
- 如果旧系统正在运行，不要关闭、重启它，也不要向它发送话题消息、服务请求或 Action。
- 检查时确认机器人周围安全、急停可用，不要无人看护。
- 如果当前正在执行运动任务，等任务结束并确认安全后再读取进程信息，不要中断正在执行的任务。

## 实际结果

> 以下内容根据当前终端和真机的真实输出由助手回填，项目负责人可核对。未执行的部分保持“未检查”，不得猜测；不把未实际观察到的内容写成结论。

### 1. 平时启动方式与环境加载顺序

用户确认：旧系统正常运行时使用的是 `{{LEGACY_PC_HOME}}` 那台机器，不是当前会话主机 `WORKSTATION`。

源码中的旧启动脚本记录的环境顺序如下，但是否仍与真机当前启动习惯一致，需要在 `{{LEGACY_PC_HOME}}` 机器上复核：

```bash
source /opt/ros/humble/setup.bash
source {{LEGACY_PC_HOME}}/realsense_ws/install/setup.bash
source {{LEGACY_PC_HOME}}/moveit2_ws/install/setup.bash
source {{LEGACY_PC_HOME}}/fr_auto_stack_backup/install/setup.bash
```

对应的自动化脚本还依赖过 `{{LEGACY_PC_HOME}}/anaconda3` 下的 `ros2_env` 来运行视觉节点，但在当前主机未发现该 conda 环境。

### 2. 当前终端环境

```text
说明：以下是当前主机 WORKSTATION 在“只加载基础 ROS 2 Humble”后的新终端结果，不是旧运行时机器 {{LEGACY_PC_HOME}} 的结果。

which ros2: /opt/ros/humble/bin/ros2
which python3: /usr/bin/python3
python3 --version: Python 3.10.12
ROS_DISTRO: humble
ROS_DOMAIN_ID: 未设置（空）
RMW_IMPLEMENTATION: 未设置（空）

AMENT_PREFIX_PATH: /opt/ros/humble

PYTHONPATH: /opt/ros/humble/lib/python3.10/site-packages:/opt/ros/humble/local/lib/python3.10/dist-packages
```

当前主机 Python 模块只读探测结果：

```text
系统 /usr/bin/python3：有 rclpy、numpy、cv2、transforms3d、cv_bridge、tf2_ros；缺少 torch、ultralytics。
$HOME/yolo_venv：有 rclpy（需结合当前 ROS 环境）、numpy 1.26.4、cv2 4.11.0、torch 2.2.2+cu121、ultralytics 8.3.0、cv_bridge；缺少 transforms3d、pyrealsense2。
```

### 3. 包安装前缀

```text
说明：以下是当前主机 WORKSTATION 的结果。

ros2 pkg prefix pymoveit2: Package not found
ros2 pkg prefix realsense2_camera: Package not found
ros2 pkg prefix fairino_hardware: Package not found
```

当前主机的基础环境有 MoveIt、`ros2_control`、`controller_manager`、`joint_state_broadcaster` 等包，但没有旧的 `pymoveit2`、RealSense 驱动和 Fairino 硬件包。

如果临时设置 `COLCON_CURRENT_PREFIX` 指向备份的 `install` 目录，可以找到备份中的 `pymoveit2`、`fairino_hardware`、`fairino_msgs`、`fairino5_v6_moveit2_config`，但仍会报告：

```text
not found: "{{LEGACY_PC_HOME}}/realsense_ws/install/local_setup.bash"
not found: "{{LEGACY_PC_HOME}}/moveit2_ws/install/local_setup.bash"
Package not found: realsense2_camera
```

备份 `install/fairino_hardware/lib/libfairino.so` 的符号链接仍指向 `{{LEGACY_PC_HOME}}/...`，在当前主机上断开；这说明旧安装目录不是可搬运的部署包。

### 4. 已运行进程

```text
当前主机检查时没有发现 ros2、camera.py、New1.py、pose_goal_node.py、verify_pipeline.py、move_group、ros2_control_node、realsense 等相关运行进程；用户也说明旧程序没有启动。
```

### 5. 脚本路径与校验和

```text
当前主机上，旧备份与 {{LEGACY_SDK_ROOT}}/fr_auto_stack_backup1 的对应文件校验和一致：

camera.py:
  install/pymoveit2/lib/pymoveit2/camera.py
  src/fa_py_moveit_test/src/pymoveit2/examples/camera.py
  两者 SHA-256 = 99005a92a868be11ed08b6634e9a56d93f4641e8438d82982059d24bea9cfb52
  src/camera_driver/camera.py
  SHA-256 = 57d5fc4991b8c4e4a6d68769cdc365d45512886b3e0c26eaf447531e870800c6

New1.py、pose_goal_node.py、verify_pipeline.py 的 install 副本与 examples 副本校验和一致。

尚未在 {{LEGACY_PC_HOME}} 旧机器上核对真机实际加载的路径与校验和。
```

### 6. 模型文件引用

```text
备份中存在以下候选模型文件：

yolo_model98.pt     54,802,325 bytes   fr_auto_stack_backup1/.../src/camera_driver/
                    {{LEGACY_SDK_ROOT}}/04_models_data/fa_py_moveit_test/
yoloV8_segment.pt   6,781,698 bytes   fr_auto_stack_backup1/.../src/camera_driver/
yolov8m-seg.pt      54,921,020 bytes  fr_auto_stack_backup1/.../src/camera_driver/

脚本中当前识别到的模型路径指向旧机器的 {{LEGACY_PC_HOME}}/fa_py_moveit_test 和
{{LEGACY_PC_HOME}}/fr_auto_stack_backup/src/camera_driver；哪个权重实际对应哪个运行节点仍需在旧机器上通过启动日志或实际脚本确认。
```

### 当前主机硬件观察（仅作为旁证）

```text
RealSense 435i：USB 设备可见，/dev/video0 至 /dev/video5 存在。
控制器 192.0.2.2：检查当时当前主机 eno1 无 IPv4 地址、无 192.0.2.0/24 路由，ping 无响应；后续已在步骤 002 修复（2026-12-19：eno1 为 192.0.2.100/24，ping 3/3 成功，http://192.0.2.2 返回登录页 200 OK）。
```

### 7. 本步结论与待确认项

```text
1. 步骤 001 的“当前主机环境与文件来源”部分已完成只读记录。
2. 旧程序实际运行的机器是 {{LEGACY_PC_HOME}}；当前主机不是旧运行时，无法在这里完成真实运行版本和启动链路确认。
3. 当前主机发现的备份 install 目录带有 {{LEGACY_PC_HOME}} 的绝对路径和绝对符号链接，不能作为旧系统已可运行的证据。
4. 阻塞项：需要从 {{LEGACY_PC_HOME}} 机器获取运行态信息，方式二选一：
   - 在该机器上运行本步骤的只读检查并回传输出；或
   - 如果要在该机器上由助手直接执行，需要先确认助手能够访问那台机器的终端。
5. 在步骤 001 完成前，不创建新包，不修改旧工程，不把当前主机判断为真机运行基线。
```

## 路线调整（2026-12-19）

```text
用户确认：旧运行机 {{LEGACY_PC_HOME}} 已经不可用，无法再从该机器获取运行态输出。

本步骤处理：
1. 本步骤原先针对旧机器的运行态确认不再继续等待，状态改为“已调整”。
2. 旧机器的实际启动命令、实际加载路径、权重映射等运行态事实，标记为“无法确认”，
   后续不得凭猜测补全。
3. 替代基线改为：本地只读源码备份 + 新电脑 WORKSTATION 的可复现只读盘点 +
   控制器 Web UI 可见信息（FR5，软件版本 V3.9.7）+ 后续受控的真机只读与模拟验证。
4. 当前电脑已通过步骤 002 与控制器 192.0.2.2 建立网络连接；下一步执行
   docs/steps/003-new-pc-baseline.md，先完成新电脑只读环境和硬件盘点。
```
