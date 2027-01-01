# 步骤 035 单瓶真机接入与首次抓取

状态：正式 ROS 2 链路已在真机上完成多轮抓放命令执行，`place_1` / `place_2` / `place_3` 均有 8/8 阶段成功日志；`place_3 → place_1` 的近奇异衔接修复也已于 2026-12-30 21:46 真机复跑通过；手眼标定为完全版（正式真机多轮 8/8 验证）。现场签核、夹持力/负载保持、取消/急停和驱动停机生命周期仍需收口，见[步骤 037 的实施与验收要求](037-formal-single-bottle-integration.md)。本文保留早期临时 SDK 现场历史，并列出离线准备、正式执行证据与现场操作命令。

## 正式单瓶链路的验收顺序

使用现场记录固定以下回归输入：带时间戳的瓶轴观测、抓取和放置姿态、0.200 m 工具偏移、10 mm/s 轨迹计时。正式视觉在独立瓶轴话题发布基座系轴中点和水平轴方向。默认按首帧观测直接完成下降、抓取和放置，不在预抓点停等新帧；`require_pregrasp_recheck` 保留为可选的预抓重验开关。手眼标定为完全版（正式真机多轮 8/8 验证）。

从实读关节起点尝试规划抬升、收臂、经过工位指定的中间点、到达预抓点的分段路径。所有段在发出第一条轨迹前通过连续逆解、限位与 MoveIt 碰撞检查。2026-12-30 晚的当前状态是：底座、托盘、桌面和 `obstacle_5` 的实测几何已写入 `config/site/single_bottle_scene.yaml`，任务要求四个场景对象全部存在；任务 YAML 中 `site_motion_enabled` 和 `site_setup_verified` 默认仍为 `false`，只有 `bottle2_pick_place.launch.py mode:=execute confirm_execute:=true` 才会在本次运行中临时覆盖为 `true`，退出后恢复只读默认。下文“障碍物待测/场景草稿留空”等表述属于步骤 034 的早期离线阶段，不再是当前状态。

## 离线准备

1. 构建本项目。任务包通过标准 `FollowJointTrajectory`、`JointState` 和 Fairino ROS 服务接入硬件。
2. 使用本机已有的 Fairino 源码和 SDK。下述命令生成独立驱动工作区，保留原备份。遇到源码版本差异时，脚本会指出无法匹配的接口位置。现场使用同一 RPC 的工具 DO 服务，独立 `ros2_cmd_server` 与本接入方案不能同时启动。

```bash
FR5_BACKUP="$PWD/../fr_auto_stack_backup1/fr_auto_stack_backup/src/fairino_test/src"
FR5_DRIVER_WS="$PWD/build/fairino_driver_035"
python3 training/stage_fairino_driver_035.py "$FR5_BACKUP/fairino_hardware" \
  --output "$FR5_DRIVER_WS/src/fairino_hardware"
source /opt/ros/humble/setup.bash
colcon --log-base "$FR5_DRIVER_WS/log" build \
  --base-paths "$FR5_DRIVER_WS/src" "$FR5_BACKUP/fairino_msgs" "$FR5_BACKUP/fairino_description" \
  --build-base "$FR5_DRIVER_WS/build" --install-base "$FR5_DRIVER_WS/install" \
  --cmake-args -DBUILD_TESTING=OFF
source "$FR5_DRIVER_WS/install/local_setup.bash"
source install/local_setup.bash
```

当前工作区只维护驱动接入补丁、Tool DO 桥与构建说明。`fairino_hardware`、`fairino_msgs`、`fairino_description` 和二进制 SDK 从有授权的本地厂商副本构建，生成目录留在 `build/`。备份包的清单没有声明可再分发许可，交付包不携带厂商源码或共享库。备份 CMake 链接 SDK 2.2.3，现场临时 MoveL 使用 SDK 2.3.8。构建通过只证明当前备份可编译，现场激活前须确认 SDK 与控制器固件匹配。适配后的驱动激活前核对静止和故障状态，读到故障、碰撞、急停或实时反馈停滞时返回错误并请求停止，控制器本地停机效果仍需现场实测。

3. 核对站点文件。抓取与放置分别配置 `grasp_orientation_rpy_deg` 和 `place_orientation_rpy_deg`。抓取前核对夹爪张合方向与观测瓶轴的夹角，搬运时使用随 `gripper_tcp` 移动的方瓶包络，箱体长轴与观测瓶轴对齐。复核站点纯模型 URDF 的 `flange → gripper_tcp` 和工具碰撞外形。用 `base_link` 下的实测位置、姿态和尺寸配置桌面与障碍物 5，`required_scene_objects` 对应场景文件中的 `workbench` 和 `obstacle_5`。

| 站点文件 | 来源及用途 |
| --- | --- |
| `config/site/fairino5_v6_gripper_calibrated.urdf` | 夹爪 URDF 副本，更新 `gripper_tcp_fixed` 的 `origin xyz/rpy` 和实测碰撞外形。TF、FK、场景校验共用此模型。 |
| `config/site/eye_in_hand.yaml` | 步骤 022/028/033 的手眼标定及实测结论；已定为完全版（真机多轮 8/8 验证），离线残差数值保留作历史记录。 |
| `config/site/single_bottle_task.yaml` | 核对松爪位姿、抓取朝向、瓶轴到抓点的高度、方瓶尺寸、工位边界和开合时序。保持 `site_motion_enabled: false` 和 `site_setup_verified: false` 做现场预检。 |
| `config/site/single_bottle_scene.yaml` | 工位几何唯一数据源；当前已填入实测圆形底座包络、托盘、桌子与 `obstacle_5`，任务会核对四个对象均存在。 |
| `config/site/single_bottle_controllers.yaml` | 从位置接口样例创建，按已安装驱动核对控制器周期、关节接口和控制器名称。 |
| `config/site/single_bottle_vision.yaml` | 填现场台面拟合初值与瓶轴高度，启用 `base_link` 的 `/vision/bottle_axis`。 |

夹爪由螺杆驱动。真实任务使用同一 Fairino SDK 连接内执行的 `PulseToolDO`。工具服务先清零并回读两路输出，只给选定方向上电，脉冲结束或正常退出时优先撤掉活动方向，再清零另一方向并回读。任务收到清零确认后才开始机械稳定等待。`gripper_open_pulse_ms`、`gripper_close_pulse_ms` 必须填入空载标定值，默认 `0` 会拒绝启用真实任务。`gripper_open_time_s`、`gripper_close_time_s` 只表示撤除输出后的稳定等待时间。输出清零回读只反映 DO 电平。开口大小、负载保持、堵转保护和失联后的停止行为仍须按夹爪实测验收。现场记录已有短脉冲仍走到机械端位的情况，应先验证停止输出后是否真的停止驱动，以及开口对脉宽是否可重复。

4. 从纯模型生成站点 URDF 和控制描述。当前已记录 0.200 m 的法兰 +Z 偏移，夹指、支架及相机碰撞外形仍须复测。已有纯模型修订到位时，只传该模型及 `--output`，生成唯一同源控制描述。下例用于首次生成，工具保留已有输出文件。

```bash
python3 training/render_fairino_control_035.py \
  src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf \
  --tcp-z-m 0.200 --kinematics-output config/site/fairino5_v6_gripper_calibrated.urdf \
  --output config/site/fairino5_v6_gripper_control.urdf
check_urdf config/site/fairino5_v6_gripper_control.urdf
```

## 现场静态验收

按步骤 033 的现场条件执行。用户手动摆位，从多个姿态观测同一个已知参考目标，核对 TCP、法兰正运动学和跨姿态误差。`training/check_fr5_flange_033.py` 接收 `--urdf`、六个 `--joints-deg` 和六个 `--flange-mm-deg`（XYZ 毫米、RPY 度），按步骤 033 的门槛输出正运动学差值。准备至少四个姿态，每个采集 30 帧，使用 `vision_node` 的 `base_link` 输出。

```bash
python3 training/verify_single_bottle_static_033.py capture \
  --topic /vision/bottle_axis --min-confidence 0.70 \
  --pose p1 --output config/site/static_033/p1_bottle_axis.json
```

各姿态采完后，用 `summarize` 传入同一话题采集的 JSON。正式工位的 `/vision/bottle_axis` 对应独立测得的瓶轴中心，将该点的基座系 XYZ（米）填入 `--reference-m`。使用脚本默认话题 `/vision/detected_objects` 验证顶面检测时，独立参考点用瓶子顶面中心。`--reference-tolerance-mm` 按有效夹持余量确定。报告分别给出跨姿态一致性与已知点误差，两项均通过才计为本工具通过。复核夹爪有效净距、安装角、闭合保持及开合时序，并将测量填回站点配置。

记录每组有效帧的置信度范围，另用独立参考核对瓶轴方向。采样脚本汇总的是位置误差。

## 现场分段接入

1. 使用实测配置，启动站点 TF、场景和任务，先保留任务运动禁用。`arm_srdf` 可指向与当前 URDF 匹配的本体碰撞设定。场景节点只提供规划场景服务。

```bash
ros2 launch fr_auto_stack_task single_bottle_site.launch.py \
  kinematics_urdf:="$PWD/config/site/fairino5_v6_gripper_calibrated.urdf" \
  eye_in_hand_config:="$PWD/config/site/eye_in_hand.yaml" \
  task_params:="$PWD/config/site/single_bottle_task.yaml"
python3 training/configure_bottle_scene_035.py config/site/single_bottle_scene.yaml
```

2. 现场负责人核对控制器状态、手动停机手段和工作区后，才激活真实控制器。`single_bottle_fairino_control.launch.py` 默认将硬件留在未配置状态。显式激活时，本地 Fairino 插件会切换自动模式、使能并启动伺服。核对该插件所用 SDK、固件兼容性、控制器地址、工具 DO 的两路映射和实际读写周期。先走步骤 035 的受控低速单段、控制器取消和现场急停验证，确认停机后的关节反馈和夹爪状态。联合入口 `single_bottle_site.launch.py` 可同时接收控制描述、控制器和场景文件，核对控制 URDF 与纯模型同源。联合激活还要求已填完整场景和 `site_setup_verified: true`。

```bash
ros2 launch fr_auto_stack_task single_bottle_fairino_control.launch.py \
  control_urdf:="$PWD/config/site/fairino5_v6_gripper_control.urdf" \
  controller_config:="$PWD/config/site/single_bottle_controllers.yaml"
```

3. 用真实 D435 和瓶子权重启动 `vision_node`，输出 `base_link`。相机沿用步骤 025 的对齐深度、`640×480×15` 和 `publish_tf:=false` 参数，站点发布法兰到相机的 TF。

```bash
ros2 launch realsense2_camera rs_launch.py enable_color:=true enable_depth:=true \
  align_depth.enable:=true rgb_camera.color_profile:=640x480x15 \
  depth_module.depth_profile:=640x480x15 publish_tf:=false
```

在另一个加载了相同 ROS 工作区的终端启动视觉节点。

```bash
FR5_VISION_PYTHON=$HOME/yolo_venv/bin/python
FR5_BOTTLE_WEIGHTS="$PWD/../fr_auto_stack_training/bottle_yolo26/best.pt"
"$FR5_VISION_PYTHON" -m fr_auto_stack_vision.vision_node --ros-args \
  --params-file config/site/single_bottle_vision.yaml \
  -p model_path:="$FR5_BOTTLE_WEIGHTS"
```

同一工位的真实初始姿态必须能通过全程预检。下述 Goal 保持 dry-run，操作员对照预计抓取点、桌面高度和退避位置。

`dry_run` 需要新鲜视觉、同源模型、六轴反馈和场景检查服务，可以接收只读关节反馈或隔离的录制回放。预检本身无需激活轨迹 Action。执行模式在初始规划前要求控制器可用，随后直接完成下降、抓取、搬运和放置；站点默认不启用预抓新帧重验。若显式开启 `require_pregrasp_recheck`，则在预抓点等待一帧新瓶轴观测，框贴边或丢失、过期、位置偏差超过 10 mm、轴向漂移超过 10° 时停止下降。

```bash
ros2 action send_goal /task/run_stack_task fr_auto_stack_interfaces/action/RunStackTask \
  '{target_count: 1, dry_run: true}' --feedback
```

4. 首轮执行方瓶悬空试夹和空载转运。`hover_trial_above_detection_m: 0.10` 以瓶顶中心为基准，在 `base_link` 的 +Z 方向偏移 100 mm。`hover_trial_transfer_to_place: true` 时，夹爪到该点停稳闭合，保持闭合抬升并空载转运，到 `place_position_m` 后停稳张开，随后抬高退避。`place_position_m` 用示教器记录实际松爪时的 TCP XYZ（`base_link`，米），取放置区上方的悬空点。首轮保留全程 TCP 最低高度约束，松爪点须至少达到试夹点的高度。首轮同时以每轴 `0.04 rad/s`（约 `2.3°/s`）和 TCP `0.010 m/s` 的目标值给轨迹计时，现场低速单段以控制器反馈核对实际速度。

   正式瓶轴话题用观测高度的一半把轴心换算到瓶顶，先按静态验收核对轴心，再用实测瓶顶核对悬空高度。悬空松爪位另行示教，记录 XYZ 和 RPY。在试夹场景中把方瓶作为固定障碍，使用实测摆放位置和外形，并把其 ID 加入 `required_scene_objects`。100 mm 是 TCP 的目标偏移，按实测 TCP 和夹指外形核对夹爪开合时以及整条路径的实际间隙。保留 `hover_trial_transfer_to_place: false` 可做原位悬空试夹。

   演练时把方瓶留在原位，人员留在机械臂工作范围外。需要取瓶时先结束任务，由现场负责人按工位规程确认停机且不会自动恢复，再进入工作区。当前夹爪用开、闭机械端位执行，闭合阶段使用悬空路径。

5. 在低速单段、停机和两点悬空路径 dry-run 均通过后，现场负责人核对实测工位、同驱动夹爪脉冲清零、夹持力与保持情况，再填写 `site_setup_verified` 和 `site_motion_enabled` 并重启任务节点。完成后记录 TCP 偏差、夹爪开合位置和最小间隙，试夹的放置数为 `0`。确认可以接触瓶子后，将 `hover_trial_transfer_to_place` 设为 `false`，将 `hover_trial_above_detection_m` 设为 `0.0`，使用独立的实测松爪 XYZ/RPY，重新验收完整路径。当前站点接触配置中的 −0.505 m 和 0.98 m 是离线回放边界，根据实测桌面、夹具与整条路径复核后才可启用。控制器终态不明或任务在操作夹爪后中止时，核对现场状态后再重启任务节点。

假硬件验收复用了方瓶回放的虚拟瓶顶 `z=0.280 m`。试夹跑完 5 阶段、3 条轨迹，反馈 TCP 最低 `z=0.380 m`。把试夹目标设得高于初始 TCP 后，预检拒绝且没有发送轨迹。轨迹计时的关节速度上限通过测试，验收记录见 `../fr_auto_stack_training/single_bottle_034/hover_trial/summary.json`。

空载转运验收在假硬件与 MoveIt 场景中把方瓶保留为固定障碍。虚拟瓶顶 `z=0.280 m`，闭合时 TCP 为 `[0.40, -0.20, 0.38] m`，张开时为 `[0.40, -0.10, 0.40] m`。预检通过并发送零条轨迹，执行完成 8 阶段、6 条轨迹，共采集 525 个 TCP 反馈点。最低高度为 `0.380 m`，放置数为 `0`。验收记录见 `../fr_auto_stack_training/single_bottle_034/hover_transfer/summary.json`。

用 `0.04 rad/s` 和 `0.010 m/s` 重新计时后，同一假硬件场景通过预检并完成 6 条轨迹。564 个 TCP 反馈点的采样速度峰值约为 `10.07 mm/s`。验收记录见 `../fr_auto_stack_training/single_bottle_034/hover_transfer/slow_summary.json`。

现场记录回归使用 `src/fr_auto_stack_task/test/data/fr5_site_bottle_observation.json`。该文件保存已计算出的瓶轴观测、实读关节角和抓放目标，用于验证正式规划生成的法兰位姿。相机节点另用合成对齐深度检验台面拟合、瓶轴话题、直立/裁边兜底与无深度前景拒绝。该回归未验证这次成功动作所用原始 RGB-D 帧在正式视觉算法中的重现误差。

步骤 034 的离线阶段中，正式 Action 在记录的关节起点和瓶轴输入下通过了只规划的回放和六段假执行。场景拒绝、在途取消、取消终态不明后锁定以及可选预抓观测丢失和漂移均做了隔离测试。MoveIt 实际场景服务另跑通假硬件抓放，插入挡块时预检发送零条轨迹。驱动编译通过，联合启动时观察到 `FR5Fairino` 处于 `unconfigured`，无活动控制器或 Tool DO 服务；当轮未向真实硬件发送指令。2026-12-30 晚后续已切换到正式驱动与 `RunStackTask` 真机链路，见下文“正式 ROS 2 链路真机执行记录”。

使用本地厂商 overlay 运行 C++ 夹爪替身测试。它验证非法命令拒绝、脉冲方向互斥、故障后清零和清零无法确认时锁定。

```bash
cmake -S training/test_tool_do_bridge -B build/fairino_tool_do_test
cmake --build build/fairino_tool_do_test
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=126 ctest --test-dir build/fairino_tool_do_test --output-on-failure
```

## 现场记录

| 验收项 | 结果 |
| --- | --- |
| 放置区松爪 TCP（历史单点） | 早期单点记录为 `base_link` 下 `[REDACTED] m`，完整法兰位姿与关节角见 `config/site/static_033/place_pose_20261229.json`。当前运行已改为 `config/site/place_points.yaml` 中的 `place_1` / `place_2` / `place_3` 三个示教点，由 `place:=place_x` 选用 |
| 跨姿态和参考点误差、TCP 与法兰 FK | 待实测 |
| 有效夹持余量、开合时序、真实接口返回码 | 部分实测：正式驱动下完成过空载张开/闭合确认，正式任务日志记录夹爪事件 `open -> close -> open`；夹持力、负载保持和瓶身状态仍待现场验收 |
| 单段到位、取消、断链和急停 | 部分实测：正式驱动、控制器与多轮 8/8 真机轨迹已执行；取消、断链、急停和驱动停机生命周期仍待专项验收 |
| 同工位首次视觉夹持/抬升/放下（临时 SDK 直连） | 2026-12-30 已实际完成一次，详见下节。仅计现场可行性验证，不计正式任务链路验收 |
| 正式 `ros2_control` / `RunStackTask` 真实硬件链路 | 已执行多轮：`place_1`、`place_2`、`place_3` 均有正式 `execute` 的 8/8 阶段日志，详见下节；`placed_count=0` 是接口设计值，实物落位仍需现场确认 |

### 2026-12-30 临时 SDK 直连视觉抓放记录（非正式链路验收）

本次为了在真机上快速验证视觉抓放，现场执行没有经过项目正式的
`vision_node → task_node → TrajectoryMotionBackend → FollowJointTrajectory → ros2_control`
链路，而是使用了 `/tmp/fr5-stage033-check/` 中的临时 C++ 可执行程序：

- `move_linear_238`：直接链接 Fairino SDK `2.3.8`，调用 `FRRobot::MoveL`，
  使用物理速度模式 `velAccParamMode=1`，直线速度和加速度均为 `10 mm/s` 与
  `10 mm/s²`。它在运动前只检查当前控制器状态、逆解结果和最大关节变化，
  不读取 MoveIt 工位场景，也不执行项目中的碰撞预检。
- `probe_exit`：直接调用 Fairino SDK 读取关节、法兰、使能、故障、急停，
  以及工具 DO 输出和输入状态。
- `tools/fr5_gripper/fr5-gripper`：项目内工具，经 `SetToolDO` 发送两路互斥脉冲，
  每次脉冲后回读确认两路输出清零。

识别和抓取目标由临时 Python 脚本完成。D435 彩色图和对齐深度流运行在
`ROS_DOMAIN_ID=120`。YOLO26 仅保留 `bottle` 类别、置信度阈值 `0.60`，
远距帧稳定得到置信度约 `0.71–0.89`；抓取计算使用其中一帧
`confidence=0.8316` 的检测框 `[REDACTED]`、
桌面平面拟合、瓶体轮廓中心线、当前法兰位姿和完全版的
`config/site/eye_in_hand.yaml`。瓶体横向轴约 `-41.3°`，所选抓取姿态的
夹爪张合方向约 `+49.9°`，两者法向夹角约 `1.3°`。

实际运动参数和终点：

- 抓取 TCP：`[REDACTED] m`，位于拟合瓶轴高度上方约
  `11 mm`；抓取法兰目标为
  `[REDACTED] mm`，姿态
  `[REDACTED]°`。
- 先以 `10 mm/s` 移动到抓取点上方 `100 mm`，再以 `10 mm/s` 下降
  `100 mm`，闭爪脉冲请求 `1 ms`，上位机测得高电平撤除约 `14 ms`，
  期间 `DO=0x0A`，结束后回读 `0x08`。
- 闭爪后以 `10 mm/s` 抬升 `100 mm`，再以 `10 mm/s` 直线转运到固定放置法兰
  `[REDACTED] mm`，姿态 `[REDACTED]°`。
  到位后发送 `1 ms` 开爪脉冲，期间 `DO=0x09`，结束后回读 `0x08`。
- 最终控制器状态为已使能、静止、`fault=0/0`、无急停、无碰撞，
  法兰终点与记录的固定放置位姿位置差小于 `1 mm`。

现场发现和限制：

- 在抓取点上方 100 mm 的近距离画面中，瓶体占据大部分画面并部分越出下边缘，
  YOLO26 在该单帧没有输出高于 `0.6` 的完整检测框；下降使用的目标来自前一张
  远距检测帧的手眼变换，而非近距离闭环重检。因此本次成功不等于近距视觉闭环
  已验收。
- 临时执行器不包含项目中已有的 MoveIt 工位碰撞服务、正式轨迹预检、取消接口、
  断链停机或 `ros2_control` 控制器管理。`/tmp` 中的程序也不会随仓库保存，
  系统重启或被清理后无法直接复现。
- 同一批临时工具在更早一次跨区动作中直接下发 `MoveJ`，机械臂在最大伸展附近
  触发控制器自带碰撞保护并撞到障碍物 5，故障码曾为 `4/1`，随后变为 `5/1`
  且失能。该事件说明临时 SDK 路径不能替代正式的避障过渡规划。
- 当时正式配置的正 Z 限制挡住了负 Z 固定放置点。现已补齐软件所用有符号边界、完整放置姿态和脉冲参数。上述“真实任务仍关闭/现场待核对”是白天临时 SDK 阶段的状态；当晚已切换到正式 ROS 2 链路并在真机上执行，见下节。SDK 直连记录只作为可行性基线，不计入正式链路验收。

## 2026-12-30 晚：正式 ROS 2 链路真机执行记录

以下是步骤 035 现场记录之后的进度补充，不覆盖前面的临时 SDK 历史记录。

### 执行入口与链路

真机执行统一由项目根目录的 launch 编排：

```bash
ros2 launch fr_auto_stack_task bottle2_pick_place.launch.py \
  mode:=execute place:=place_1 speed:=10 joint_speed:=0.04 confirm_execute:=true
```

该入口启动 RealSense、`bottle_scene`、`robot_state_publisher`、视觉节点、任务节点和 `bottle2_runner`，并以 `activate:=true` 启动正式 `fairino_hardware` / `ros2_control` 控制器。执行路径为：

```text
D435 + YOLO26 → /vision/bottle_axis → RunStackTask
→ OMPL / 确定性笛卡尔轨迹预检
→ FollowJointTrajectory → ros2_control → FairinoHardwareInterface
→ 同一 SDK 连接内的 Tool DO 脉冲
```

### 正式真机成功证据

正式 `execute` 日志目录位于 `log/bottle2_pick_place/*_execute_launch/runner.log`。代表记录：

| 放置点 | 日志目录 | 结果 |
| --- | --- | --- |
| `place_1` | `20261230_184705_execute_launch`、`20261230_211643_execute_launch`、`20261230_211835_execute_launch`、`20261230_214609_execute_launch` | `Action 终态：SUCCEEDED`，`trajectory_real 完成 8/8 阶段` |
| `place_2` | `20261230_185035_execute_launch`、`20261230_214758_execute_launch`、`20261230_221849_execute_launch` | `Action 终态：SUCCEEDED`，`trajectory_real 完成 8/8 阶段` |
| `place_3` | `20261230_190813_execute_launch`、`20261230_212041_execute_launch` | `Action 终态：SUCCEEDED`，`trajectory_real 完成 8/8 阶段` |

这些日志同时记录 `站点栈已就绪：真实控制已激活` 和 `夹爪事件 open -> close -> open`。手眼标定经正式链路多轮真机 8/8 验证后定为完全版（2026-12-30）。真实执行接口的 `placed_count` 固定返回 `0`（当前没有瓶体在位/落位传感器），因此“日志完成 8/8”证明命令链与运动链走完，实物是否夹牢、放稳、瓶身完好仍需现场人工确认。

### ROB-10 真机复跑结果

- 2026-12-30 21:24 的 `20261230_212422_execute_launch` 在 `lifting → transporting` 衔接处仍报 `MOTION_FAILED`；
- 21:33 修改 `trajectory_backend.py` 的 `seed_match_metrics()` 与 `_wait_at_target()` 后，21:46 的 `20261230_214609_execute_launch` 从工作台 `place_3` 一侧观测 `pos=(+0.624, -0.521, +0.099) m` 抓取并放置到 `place_1`，完成 8/8 阶段，`Action 终态：SUCCEEDED`；
- 因此 ROB-10 的修复不再只是“单测通过、待真机复跑”，而是已有正式 `execute` 真机复跑成功证据；但整体现场验收仍有下列未闭环项。

### 仍未闭环

- `require_pregrasp_recheck` 当前为 `false`：正式流程从首帧观测直接下降，没有预抓点新帧闭环重验；
- `placed_count=0` 仅表示没有自动物体确认，夹持力、负载保持、松爪后瓶体位置与瓶身完整性需要现场签核；
- 取消、断链、急停以及 `ros2_control_node` 停机阶段曾出现的 Fairino SDK `stack smashing` 尚未完成专项复测；
- 放置点 3 的等价 180° 分支优化未实施、未真机验证。
