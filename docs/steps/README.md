# 步骤文档索引

本目录保存按顺序执行的可验收步骤。每个步骤都先写文档，再由项目负责人亲手执行，完成后把真实结果回填到对应文档。

状态说明：

- **待执行**：已写好步骤文档，尚未开始操作。
- **进行中**：项目负责人正在按文档执行，或正在排查问题。
- **已完成**：实际结果满足验收标准，并已回填证据。
- **已调整**：执行中发现假设错误或路线变化，已记录调整原因并更新文档。

| 步骤 | 所属阶段 | 状态 | 目标 |
| --- | --- | --- | --- |
| [001](001-runtime-baseline.md) | 阶段 0：准备与基线 | 已调整 | 旧运行机 `{{LEGACY_PC_HOME}}` 已确认不可用，不再等待；旧运行态事实改标为无法确认，改以本地备份和新电脑实测建立基线 |
| [002](002-network-on-new-pc.md) | 阶段 0：准备与基线 | 已完成 | 新电脑 `eno1` 已用“机械臂”连接配置 `192.0.2.100/24`，验证到 `192.0.2.2` 的 ping 和 HTTP 80 登录页可达 |
| [003](003-new-pc-baseline.md) | 阶段 0：准备与基线 | 已完成 | 已记录系统/ROS 2/Python/相机/控制器 FR5 与 SDK 基线；确认相机 ACL 可用、Fairino 包许可证待审计、realsense2_camera/pymoveit2/部分 Python 依赖缺失 |
| [004](004-install-dependencies.md) | 阶段 0：准备与基线 | 已完成 | `ros-humble-realsense2-camera 4.59.2` 与 `ros-humble-pymoveit2 5.1.0` 已安装，两个 ROS 2 包可定位且系统 Python 可导入；未触碰 `yolo_venv` |
| [005](005-vision-venv-dependency.md) | 阶段 0：准备与基线 | 已完成 | GPU 空闲后向 `$HOME/yolo_venv` 补装 `transforms3d==0.4.2` 并验证；torch/ultralytics/numpy/opencv 版本未变，未创建 `yolo_venv2` |
| [006](006-git-and-interface-package.md) | 阶段 1：接口与坐标系 | 已完成 | 已初始化 `main` 分支 Git 仓库，添加 Apache-2.0 `LICENSE`、`README.md`、`.gitignore`，创建并构建 `fr_auto_stack_interfaces` 空骨架；首次提交 `4aab787` |
| [007](007-interfaces-and-coordinates.md) | 阶段 1：接口与坐标系 | 已完成 | 已冻结坐标契约和第一批接口：5 个 msg、1 个 Action 均构建成功并通过 `ros2 interface show` 与 Python 导入检查；说明注释使用中文，标准 ROS 2 术语保留英文 |
| [008](008-vision-package-skeleton.md) | 阶段 2：感知 | 已完成 | 已用标准 `ros2 pkg create` 创建并构建 `fr_auto_stack_vision`（`ament_python`、Apache-2.0）骨架；只含基础依赖和空 `console_scripts`，无节点、相机或模型代码 |
| [009](009-geometry-and-tests.md) | 阶段 2：感知 | 已完成 | 已实现纯几何模块与 14 项合成数据单元测试：像素反投影、四元数、TF2 点变换、顶面位姿和 `DetectedObject`/`DetectedObjectArray` 字段校验；测试、风格检查和单包构建均通过 |
| [010](010-mock-vision-node.md) | 阶段 2：感知 | 已完成 | 已创建 CPU 模拟视觉节点 `mock_vision_node` 与发布/接收集成测试；15 项测试通过，隔离域内跨进程收到合法 `DetectedObjectArray`，不接相机、YOLO 或机械臂 |
| [011](011-real-camera-yolo-detection.md) | 阶段 2：感知 | 已完成（真实相机链路验收；模型精度未验收） | `detector.py`/`vision_node.py` 与 20 项测试通过；清场后旧权重以约 0.933 检出真实纸箱并发布 1 个目标（约 2Hz、21ms/帧）；仍有 6 个背景误检框被 `max_depth_m=1.8` 过滤，不能视为模型精度通过 |
| [012](012-synthetic-carton-dataset-and-yolo26.md) | 阶段 2：感知 | 已完成 | 用 6 张干净抠图生成 2000 张合成图与 YOLO 标注（1600/200/200，240 张负样本、2428 个框）；背景为 25% 脚本清理相机背景 + 75% 程序纹理，校验通过且无跨 split 泄漏；待步骤 013 训练 YOLO26n |
| [013](013-yolo26n-carton-training-and-real-test.md) | 阶段 2：感知 | 已完成 | 从用户已有的 `yolo26n.pt` 训练 `carton` 模型，最佳权重在 epoch 40（55 轮早停），`best.pt` 位于仓库外 `carton_yolo26/`；val/test mAP50=0.995；5 张真实图与 3 帧实时图新模型均 TP=全部、FP=0（旧模型实时 0.6 阈值 24 个误检），无纸箱背景 0 误检 |
| [014](014-best-pt-vision-node-acceptance.md) | 阶段 2：感知 | 已完成 | 项目负责人现场运行 `vision_node` 加载 `best.pt`；`/vision/detected_objects` 输出 3 条合法单箱消息，`frame_id=camera_color_optical_frame`，置信度 0.9875–0.9888，三维点均为有限值且随场景变化；连续 5 帧/空场景等原始明细未保留 |
| [015](015-fixed-arm-single-carton-simulation.md) | 阶段 4：任务 | 已完成 | 固定工位单箱 A→B 日志流程与假硬件仿真演练均通过：8 阶段、失败注入、非法参数、关节限位/假硬件反馈/末端到点及顶吸朝向验证通过，实际搬运数量 0 |
| [016](016-vision-base-link-tf.md) | 阶段 2：感知 | 已替换（历史记录） | 原 eye-to-hand 标定和 `base_link → camera_color_optical_frame` 静态 TF 因相机改到末端、工位变化而失效；见步骤 020 |
| [017](017-suction-gripper-multiclass-plan.md) | 阶段 2 / 4：后续扩展 | 已替换（未执行） | 放弃纸箱/吸盘后，原“共享 `T_base_camera`、吸盘与夹爪并存”规划被步骤 020 的夹爪 + eye-in-hand 方案取代 |
| [018](018-packing-algorithm.md) | 阶段 3：算法 | 已完成 | 用标准 `ros2 pkg create` 创建 `fr_auto_stack_packing`（`ament_python`、Apache-2.0），实现纯 Python 网格排样核心 `planner.py`：输入/边界/间距校验、方向选择、90° 旋转、托盘位姿变换、失败时 `placements=()` 和确定性输出；无 ROS 环境测试 25 项通过，`colcon test` 27 项通过/1 项模板版权检查跳过 |
| [019](019-minimal-goto-above.md) | 阶段 4：任务 | 已替换/暂停（历史原型） | 原吸盘最小定位入口保留代码与离线测试，但不再用于当前夹爪真机运动 |
| [020](020-hardware-baseline-eye-in-hand-gripper.md) | 阶段 0 / 2 / 4：方案切换与硬件基线 | 进行中（夹爪几何与 TCP 待实测） | 记录 FR5、D435 eye-in-hand、X1 8 芯夹爪和 `SetToolDO` 基线；废弃旧 eye-to-hand/吸盘假设；列出后续标定、TF、小物体模型、任务与假硬件步骤 |
| [021](021-paper-synthetic-dataset-and-yolo26.md) | 阶段 2：感知 | 已完成 | 用 `Paper/` 6 张原图/抠图生成 2000 张 `paper` 数据集（2148 框、240 负样本），加入桌边/工装难负样本重训后 `best.pt` 在 val/test mAP50=0.995，6 张真实图 6 TP/0 FP/0 FN、IoU 0.939–0.990；旧纸箱模型未覆盖，未操作机械臂/相机 |
| [022](022-eye-in-hand-calibration.md) | 阶段 2：感知与标定 | 已完成（手眼标定为完全版；正式真机多轮 8/8 验证） | 第二轮 session `20261221_210813` 采 45 组样本，PnP/平移/覆盖达标但旋转与算法平移差未达原门槛，离线残差数值保留；后续经正式真机多轮 8/8 抓放验证，`config/site/eye_in_hand.yaml` 定为完全版（`quality_passed: true`、`provisional: false`） |
| [023](023-paper-live-camera-preview.md) | 阶段 2：感知验证 | 已调整 | `paper_yolo26/best.pt` 实时预览出现手持运动误检（手和纸一起入框、置信度 0.74），项目负责人决定将目标切换为瓶子 |
| [024](024-bottle-synthetic-dataset-and-yolo26.md) | 阶段 2：感知 | 已完成 | 用 `Bottle/` 8 张原图/抠图生成 2000 张 `bottle` 数据集（2108 框、247 负样本），补充桌边/Charuco/鞋地难负样本重训；`best.pt` 在 val/test mAP50=0.995/0.9948，8 张真实图 8 TP/0 FP/0 FN、IoU 0.873–0.983 |
| [025](025-bottle-vision-node-camera-frame.md) | 阶段 2：感知 | 已完成（调试图边缘裁切待居中复拍） | `bottle` 模型接入 `vision_node`，增加 `max_targets=1` 与 `RELIABLE` 传感器 QoS；真实 D435 上连续 40/40 帧单瓶 `bottle`，`frame_id=camera_color_optical_frame`，置信度 0.989–0.991，x/y/z 极差 1.5/2.1/4.0 mm，z 均值 0.6007 m，调试图已保存 |
| [026](026-gripper-geometry-and-tcp.md) | 阶段 0 / 4：硬件基线与工具链 | 工具链已接入；夹持力/负载保持仍待签核 | 修正 `t_flange_tcp=[0,0,0.200] m`，后续确认夹爪安装偏航 `46.6°`、完成空载开闭与正式真机 8/8 抓放；短脉冲仍可能出现瞬间过载/嗡鸣和瓶身压扁风险，夹持力与保持行为须按步骤 035/037 现场验收 |
| [027](027-gripper-task-offline-simulation.md) | 阶段 4：任务与假硬件验证 | 已完成（离线/假硬件；真机待后续） | 新增夹爪接口、8 阶段状态机、离线日志演练和隔离假硬件演练；`colcon test` 为 33 项通过，假硬件 8 阶段完成、夹爪 `open->close->open`、最大位置误差 0.000 mm，下降/闭合/抬升失败注入均安全中止；使用 `T_flange_gripper_tcp=[0,0,0.175] m` 与开合时间占位值，未连接真机 |
| [028](028-eye-in-hand-recalibration.md) | 阶段 2 / 4：感知与标定 | 已完成（完全版定稿；TF 与正式真机链路均验证通过） | 手眼标定经正式真机多轮 8/8 验证后定为完全版，`eye_in_hand.yaml` 已更新为 `quality_passed: true`、`provisional: false`；`flange → camera` 静态 TF 与离线完整链路见步骤 030，正式 `execute` 已用该链路产生 `base_link` 瓶轴目标 |
| [029](029-gripper-urdf-model.md) | 阶段 0 / 4：硬件基线与工具链 | 已完成（已同步实测安装角与 TCP；不能替代夹持动力学验收） | 保留历史吸盘 URDF；现有夹爪模型包含本体、横梁、连杆座、四指四垫，后续已同步指尖夹持中心 `0.200 m` 和安装偏航 `46.6°`，并用于正式碰撞与可视化；仍未建模螺杆传动和真实开合曲线 |
| [030](030-eye-in-hand-tool-tf-chain.md) | 阶段 2 / 4：感知与标定工具链 | 已完成（离线验收 + 后续正式真机执行验证） | 新增 `eye_in_hand_config` 与 `eye_in_hand_tf_publisher`，从 `config/site/eye_in_hand.yaml` 发布唯一静态 TF `flange → camera_color_optical_frame`，provisional 配置输出 warning；离线验证静态发布、完整链路与非法配置退出码；后续正式真机 `execute` 已使用该链路产生 `base_link` 瓶轴目标 |
| [031](031-vision-to-gripper-target.md) | 阶段 2 / 4：感知 → 任务接口 → 假硬件 | 已完成（已被正式真机执行覆盖） | 新增纯 Python `vision_target_planner`，把 `base_link` 单瓶 `DetectedObjectArray` 校验并转换为抓取/放置目标；纯算法与假硬件 `8/8` 通过，后续正式真机 `execute` 已完成 `place_1/2/3` 多轮 8/8，`placed_count=0` 为无物体反馈设计值 |
| [032](032-task-node-and-run-stack-task-action.md) | 阶段 4：任务接口与状态机 | 已完成（隔离验收 + 后续正式真机执行） | 新增 `task_node` 与纯 Python `task_session`，订阅 `/vision/bottle_axis`/检测、提供 `/task/run_stack_task` Action，支持 dry-run、fake 8 阶段、取消、超时、拒绝与稳定错误码；后续正式 `ros2_control` 与 Fairino 驱动已通过该 Action 完成真机 8/8 |
| [033](033-real-hardware-static-acceptance.md) | 阶段 0 / 2 / 4：真机硬件基线、标定验收与夹爪实测 | 部分完成；完整静态验收记录待补 | 后续已实测 TCP/安装角、空载夹爪开闭并执行正式真机 8/8；步骤 033 要求的 4–6 个拖动示教姿态静态一致性、完整夹持力/保持记录仍需回填 |
| [034](034-single-bottle-offline-integration.md) | 阶段 4：单瓶完整软件链路 | 已完成（离线） | 正式 Action、视觉回放、轨迹控制器、带工位的 MoveIt 状态预检及同一 RPC 工具 DO 适配 |
| [035](035-single-bottle-commissioning.md) | 阶段 4：现场低速与首抓 | 正式真机链路已多轮执行；部分安全/签核项待收口 | 保留白天临时 SDK 可行性记录；晚间正式 ROS 2 `execute` 在 `place_1/2/3` 均完成 8/8，`place_3 → place_1` 近奇异修复于 21:46 真机复跑通过；手眼标定为完全版；近距重验、夹持力/负载保持、取消/急停与停机栈崩溃仍待验收 |
| [036](036-bottle2-dataset-and-yolo26.md) | 阶段 2：感知 | 已完成并接入正式链路 | 用 `Bottle2/` 7 张原图/抠图生成 500 张合成图（400/50/50、552 框、60 负样本），在 `yolo26n.pt` 上训练新模型；val/test mAP50 均 0.995，7 张真实图 7 TP/0 FN。`bottle2_pick_place.launch.py` 已默认加载 `bottle2_yolo26/best.pt` 并参与正式真机执行；白色鞋类等 FP 仍是后续补难负样本的边界 |
| [037](037-formal-single-bottle-integration.md) | 阶段 4：正式单瓶视觉抓放 | 正式真机 8/8 已有多轮日志；完整现场验收待签核 | 记录正式架构、实测工位场景、三个固定放置点、正式真机执行证据、剩余验收条件与现场记录回填 |

以下为截至步骤 037 编写时的历史演进摘要；各步骤最终状态以表格及最后一段 2026-12-30 更新为准：步骤 001 已因旧机器不可用而调整；步骤 002–015、018 的既有实现和测试保留。2026-12-21 项目方向发生重大变化：放弃纸箱、吸盘和 eye-to-hand 方案，改为 D435 安装在末端支架的 eye-in-hand + X1 8 芯工具接口夹爪，目标改为抓取小物体。步骤 016 的临时 eye-to-hand 标定、步骤 017 的双工具规划、步骤 019 的吸盘 `goto_above` 原语义均标记为已替换，仅保留历史和代码参考；旧 `config/site/hand_eye.yaml` 与静态 `base_link → camera` TF 禁止继续用于新链路。步骤 024 已完成 `bottle` 模型训练，步骤 025 已完成相机系三维定位验收；步骤 027 已在无真机条件下完成夹爪接口、状态机和假硬件演练；步骤 029 的现有夹爪 URDF 经后续现场确认仅能作为粗略可视化代理，旧吸盘 URDF 保留为历史回归模型；步骤 030 已完成 eye-in-hand 静态 TF 发布与离线完整工具链验收（真机 `vision_node target_frame:=base_link` 验收待后续）；步骤 031 已完成视觉单瓶快照到夹爪目标的纯 Python 规划与假硬件 `8/8` 闭环（真机目标联调待后续）；步骤 032 已完成 `/vision/detected_objects` 订阅、`RunStackTask` Action 任务节点、dry-run / 进程内 fake 8 阶段执行、拒绝 / 并发 / 取消 / 超时隔离验收（包内测试 `98 passed`，独立验收 `101` 项检查通过）。真机恢复可操作后，步骤 033 已调整为“真机静态验收 + 夹爪实测”（待执行），原 `FollowJointTrajectory` / `mock_components` 完整 launch 顺延至 034，真机低速运动顺延至 035；步骤 026 已把夹持中心更正为指尖 `0.200 m`，并补充项目内 Tool DO 脉宽工具，夹爪安装角、停止/失电保持、脉宽与开口曲线将在 033 一并确认。2026-12-30 晚的状态进一步更新为：正式 ROS 2 链路已通过 `bottle2_pick_place.launch.py mode:=execute` 在真机完成 `place_1/2/3` 多轮 8/8 命令执行，工位几何和三个放置点均已配置；手眼标定经真机多轮 8/8 验证定为完全版，近距重检关闭、物理签核与驱动停机生命周期仍是剩余验收项。
