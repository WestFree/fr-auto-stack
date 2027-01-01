# 步骤 034 单瓶抓取离线联调与现场交接

步骤 034 的离线实施与验收已完成。步骤 033 和 035 的现场记录待回填。

## 交付目标

面向固定工位、单个横放瓶子、固定抓取朝向和固定放置点。正式 `/task/run_stack_task` 入口消费 `base_link` 下的新鲜检测，经现有 8 阶段状态机驱动 `FollowJointTrajectory`、接收 `JointState` 并执行夹爪流程。离线一键启动时，机械臂由 `mock_components/GenericSystem` 提供，夹爪用假后端。现场配置改用已适配 FR5 的 `ros2_control` 和 Fairino 工具 DO 服务，任务继续使用同一 Action。

步骤 033 的静态实测与步骤 035 的低速真机验收仍在现场进行。仿真成功表示软件执行完成，实际放置计数为 0。没有夹持传感反馈的真实执行也只记录指令与到位结果，实际抓住、抬起和放下由现场观察确认。

## 软件范围

| 部件 | 实现及验收 |
| --- | --- |
| 任务入口 | 保留现有 `disabled`、`fake` 和消息定义，增加 `trajectory_mock`、`trajectory_real`。所有假硬件成功结果标注真实放置数为 0。 |
| 规划 | 用反馈中的六关节和已配置 TCP 求全程路径，首条夹爪或运动指令前检查完整路径。复用 FR5 FK/IK、相邻关节跳变和任务高度/工作区校验。真机模式还对轨迹采样使用工位的 MoveIt 状态有效性服务。 |
| 控制 | 复用标准轨迹 Action。检测目标接受、终态与新鲜关节到位反馈。取消或超时向控制器转发取消并等终态，终态不明时阻止后续任务。异常时终止剩余阶段并保留当前夹爪命令状态。 |
| 夹爪 | 假硬件沿用 `FakeGripperBackend`。可选真实模式复用互斥双路 DO 逻辑，经已运行的 Fairino ROS 服务送出 Tool DO，不在任务进程中创建厂商 RPC。 |
| 坐标与工位 | 任务配置可填写 TCP 平移和旋转、抓取朝向、瓶径、上下料位置和开合时间。离线 launch 发布关节、法兰、夹爪和 eye-in-hand 相机 TF。现场提供步骤 033 的只读静态观测工具，仍沿用临时标定的质量标记。 |

## 验收顺序

1. 构建受影响的 ROS 2 包并重跑任务、视觉和 TF 回归测试。
2. 隔离 ROS 域启动完整 mock launch，确认真实 `joint_trajectory_controller` 激活及 `base_link` 到 `gripper_tcp`、相机光学坐标系的 TF 可查询。
3. 从固定单瓶场景发布检测，运行正式 Action。dry-run 在有反馈时验证关节路径且发送零条轨迹。假硬件执行必须完成 8 阶段，控制器完成 6 条轨迹，反馈的位置和姿态在配置容差内，并留下夹爪 `open → close → open` 和真实放置数 0 的结果。
4. 注入过期检测、不可达放置目标、运动取消及运动超时。规划失败时轨迹数为 0，取消和超时后控制器进入终态，任务不进入后续阶段。验收复跑旧命令并确认退出后无测试进程残留。
5. 保存脚本、配置样例、实测报告与现场交接说明，逐项注明离线、现场静态或现场低速验证的证据。

## 现场交接

现场提供与当前 FR5 固件适配的厂商驱动、`FollowJointTrajectory`、关节反馈和工具 DO 服务，并核对 j1–j6 顺序、关节零位与法兰 FK。用 033 的记录填入手眼标定、TCP 安装角、工作区、夹爪有效开口及开合时间。将真实桌面、夹具、相机和夹爪外形纳入已核对的工位碰撞场景。验收低速单段、取消和停止之后，在同一工位做空跑，再做第一次单瓶抓取。单次抓取试验结果由现场负责人回填。

本地备份的 Fairino 驱动把机械臂轨迹和工具 DO 分别放在硬件插件与独立命令节点中，两者各自建立 SDK 连接。按项目已有的单 RPC 归属，提供一份可离线构建的同连接工具 DO 适配，应用到独立厂商源码副本。任务节点维持同一服务契约，夹爪只接受两路工具输出的四种限定写入。现场实际控制周期、驱动停机与工具开合仍需实测。

## 验收记录

### 复现离线验收

在工作区构建后，从仓库根目录运行。`fairino_description` 由已有的 Fairino 包提供机械臂碰撞网格。只启动模拟控制器时可省略 `--scene` 和 `--arm-srdf`。同时省略图像、权重和 Python 参数可运行固定检测消息用例。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
FR5_BACKUP="$PWD/../fr_auto_stack_backup1/fr_auto_stack_backup/src/fairino_test/src"
python3 training/verify_single_bottle_034.py \
  --eye-in-hand config/site/eye_in_hand.yaml \
  --scene config/single_bottle_scene.example.yaml \
  --arm-srdf "$FR5_BACKUP/fairino5_v6_moveit2_config/config/fairino5_v6_robot.srdf" \
  --rgb {{DATASET_INPUT_ROOT}}/Bottle/bottle1.jpg \
  --weights ../fr_auto_stack_training/bottle_yolo26/best.pt \
  --vision-python $HOME/yolo_venv/bin/python --synthetic-depth-m 0.205 \
  --output ../fr_auto_stack_training/single_bottle_034/full
```

### 已取得的证据

| 场景 | 离线结果 |
| --- | --- |
| 任务 Action、轨迹控制器和 TF | 两个控制器进入 `active`，`base_link → gripper_tcp` 与相机 TF 可查询。dry-run、过期检测、不可达检测均发送零条轨迹。 |
| 固定单瓶 | 8/8 阶段完成，6 条控制器轨迹均成功，夹爪 `open → close → open`，退避 TCP 为 `[0.40, 0.20, 0.35] m`。 |
| 生产视觉入口 | 本地瓶子照片和已训练的 YOLO26n 权重配合 `0.205 m` 合成深度，连续得到 3 帧基座系单瓶检测，置信度约 `0.960`。由该检测驱动的第二次任务也完成 8 阶段和 6 条轨迹。 |
| 在途取消、执行超时与退出 | 在途取消由实际模拟控制器确认 `CANCELED`。替身控制器用例覆盖超时、终态不明后拒绝重试、任务退出先取消轨迹。 |
| 工位碰撞 | MoveIt 使用机械臂网格、桌面和瓶体包络通过完整路径预检。加入挡块后检测到夹爪碰撞，发送零条轨迹。场景、控制器、任务与 TF 进程退出码正常。 |
| 驱动与工具 DO | 本地 Fairino 副本和同一 RPC 适配已编译。用真实控制 URDF 加载插件时保持 `unconfigured`，控制器和 DO 服务均未激活。厂商服务替身验证开合的六条 DO 命令和失败中止。独立 C++ 服务通过四条合法写入与两条拒绝用例。 |
| 现场工具 | 四个模拟姿态各采 30 帧完成统计。已知点模拟偏差最大 `3 mm`，与注入值一致。FK 工具通过一致性用例并拒绝 `9 mm` 的注入偏差。 |

工作区 7 个包完成构建。选定的任务、视觉、TF、标定和排样回归共 242 项通过，步骤 032 的独立验收 101 项通过。站点 launch 载入默认任务配置时，真实运动 Goal 返回 `ROBOT_NOT_READY`。

验收数据在 `../fr_auto_stack_training/single_bottle_034/`，完整用例的 `full/summary.json` 对应 `full/launch.log` 和 `full/vision_replay.log`。所有结果来自离线环境，`real_placed_count=0`。现场坐标对准、夹爪夹持余量、实际轨迹和实物放置由 [步骤 035](035-single-bottle-commissioning.md) 记录。
