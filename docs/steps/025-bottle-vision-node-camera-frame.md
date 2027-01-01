# 步骤 025：瓶子模型接入视觉节点并验收相机系三维定位

> 状态：已完成（定量验收通过；调试图中瓶子靠右边缘，待居中复拍）
> 所属阶段：阶段 2（感知）
> 前置条件：步骤 024 已完成 `bottle_yolo26/best.pt`；步骤 020 已确认 D435 为 eye-in-hand
> 安全级别：只启动 RealSense 和视觉节点；不连接 Fairino，不启动 MoveIt/`ros2_control`，不发送机械臂或夹爪命令
> 最近更新：2026-12-21

## 目标

把步骤 024 的 `bottle_yolo26/best.pt` 正式接入 `fr_auto_stack_vision.vision_node`，
完成从 RealSense 彩色图、对齐深度图和 `CameraInfo` 到 `/vision/detected_objects`
的相机光学系三维目标消息验收。

本步骤只验证：

```text
/camera/camera/color/image_raw
/camera/camera/aligned_depth_to_color/image_raw
/camera/camera/color/camera_info
        ↓
fr_auto_stack_vision.vision_node
        ↓
/vision/detected_objects
```

视觉输出保持在 `camera_color_optical_frame`，不发布或伪造 `base_link` 位置，
不叠加吸盘长度，也不叠加夹爪偏置。眼在手上的 `flange → camera` 变换留给后续手眼标定步骤。

## 本步骤修改

1. 给 `VisionNode` 增加 `max_targets` 参数：`0` 表示不限制，正整数表示每帧最多发布的
   目标数量；本步骤显式设置为 `1`；
2. 在按置信度排序后的检测结果上应用数量限制，使 `/vision/detected_objects` 和调试图
   使用同一组目标；
3. 给传感器订阅增加 `sensor_qos_reliability` 参数，默认 `reliable` 以匹配当前
   RealSense D435 发布端；避免 `BEST_EFFORT` 丢帧导致彩色/深度同步失败；
4. 增加单元测试，验证 `max_targets=1` 时只发布最高置信度目标；
5. 增加实时验收脚本，订阅视觉消息、彩色图 Header 和调试图，连续采集并保存：
   - `verification.json`：逐帧时间戳、类别、置信度、三维坐标和汇总统计；
   - `debug_*.png`：带检测框的调试图；
   - 验收日志；
6. 运行真实 RealSense + `vision_node`，人工检查调试图中的框是否贴合瓶子。

## 参数约定

视觉节点使用以下参数启动：

```text
model_path=<bottle_yolo26/best.pt>
target_class=bottle
target_frame=camera_color_optical_frame
confidence_threshold=0.9
max_targets=1
detect_rate_hz=5.0
min_depth_m=0.1
max_depth_m=1.8
publish_debug_image=true
sensor_qos_reliability=reliable
```

置信度阈值取 `0.9` 的原因：步骤 024 真实图命中置信度均不低于 `0.9676`，
而实时预览在 `0.6` 阈值下曾把 Charuco 标定板误检为 `bottle`（约 `0.68`）。
本步骤场景仍采用“单瓶、简单背景”的边界，不宣称模型已具备通用多目标能力。

## 执行命令

### 1. 构建与测试

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select fr_auto_stack_vision
source install/setup.bash
colcon test --packages-select fr_auto_stack_vision
colcon test-result --verbose
```

### 2. 启动 RealSense

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log
mkdir -p "$ROS_LOG_DIR"

ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true \
  enable_depth:=true \
  align_depth.enable:=true \
  rgb_camera.color_profile:=640x480x15 \
  depth_module.depth_profile:=640x480x15 \
  publish_tf:=false
```

### 3. 启动视觉节点

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log

TRAIN_DIR={{TRAINING_ROOT}}/bottle_yolo26
ULTRALYTICS_SRC={{ULTRALYTICS_SRC}}
export PYTHONPATH="$ULTRALYTICS_SRC:$TRAIN_DIR/_deps${PYTHONPATH:+:$PYTHONPATH}"
export YOLO_CONFIG_DIR="$TRAIN_DIR/.yolo_config"

$HOME/yolo_venv/bin/python -m fr_auto_stack_vision.vision_node --ros-args \
  -p model_path:="$TRAIN_DIR/best.pt" \
  -p target_class:=bottle \
  -p target_frame:=camera_color_optical_frame \
  -p confidence_threshold:=0.9 \
  -p max_targets:=1 \
  -p detect_rate_hz:=5.0 \
  -p min_depth_m:=0.1 \
  -p max_depth_m:=1.8 \
  -p publish_debug_image:=true \
  -p sensor_qos_reliability:=reliable
```

### 4. 运行验收脚本

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

EVAL_DIR={{TRAINING_ROOT}}/bottle_yolo26/runs/vision_node_live
python3 training/verify_vision_node.py \
  --class-name bottle \
  --frames 40 \
  --min-confidence 0.9 \
  --output-dir "$EVAL_DIR"
```

验收脚本从第一条有效单瓶消息开始计数，连续收到 40 条单瓶消息才算通过；
中途出现空目标、多目标、类别错误或不满足帧条件时重新计数并记录。

## 验收标准

| 检查项 | 通过条件 |
| --- | --- |
| 模型与类别 | 加载 `bottle_yolo26/best.pt`；输出类别全部为 `bottle` |
| 输出坐标系 | 数组和目标 `header.frame_id` 均为 `camera_color_optical_frame` |
| 时间戳 | 数组与目标时间戳相等；每条消息时间戳可在近期彩色图 Header 中精确匹配 |
| 单帧数量 | 连续 40 帧每帧 `objects` 数量恰好为 1，且从未超过 1 |
| 置信度 | 所有验收帧置信度均不低于 `0.9` |
| 三维点 | `x/y/z` 均为有限数值；所有帧 `z` 位于 `[0.1, 1.8] m` |
| 静止稳定性 | 40 帧内 `x`、`y` 极差均不超过 `0.05 m`，`z` 极差不超过 `0.03 m` |
| 调试图 | 保存至少一张调试图，人工确认检测框贴合瓶子且标签正确 |
| 资源清理 | 停止后无 RealSense、视觉节点或验收脚本残留进程 |

## 非目标

- 不进行 eye-in-hand 标定，不把结果转换到 `base_link`；
- 不估计瓶子高度、精确 yaw 或三维尺寸；
- 不连接 Fairino、不发送夹爪或机械臂控制命令；
- 不修改 `yolo_venv` 和训练目录中的模型文件；
- 不宣称当前阈值下的单瓶稳定性等于开放场景下的通用检测精度。

## 实际执行记录

- 执行时间：2026-12-21 20:32–20:40（北京时间）。
- 运行环境：RealSense D435（序列号 `{{CAMERA_SERIAL}}`），彩色与对齐深度均为
  `640×480@15`，`ROS_DOMAIN_ID=87`、`ROS_LOCALHOST_ONLY=1`；未连接 Fairino、
  MoveIt 或夹爪。
- 模型与参数：`bottle_yolo26/best.pt`，`cuda:0`，`target_class=bottle`，
  `confidence_threshold=0.9`，`max_targets=1`，`detect_rate_hz=5.0`，
  `target_frame=camera_color_optical_frame`，`min_depth_m=0.1`，
  `max_depth_m=1.8`。
- 视觉包测试：`colcon test --packages-select fr_auto_stack_vision` 通过；
  包内 `23 passed, 1 skipped`（跳过项为模板版权检查），flake8/pep257 通过；
  `colcon test-result --verbose` 汇总 `127 tests, 0 errors, 0 failures, 4 skipped`。

### QoS 问题与修复

- 首轮验收脚本在 90 秒内 `连续帧=0/40`、`尝试=48`、`重置=48`，全部失败点为
  `未找到时间戳完全一致的彩色图 Header`。
- 排查 `ros2 topic info -v /camera/camera/color/image_raw` 发现 D435 彩色发布端是
  `RELIABLE + TRANSIENT_LOCAL`，而视觉节点和验收脚本当时都使用 `BEST_EFFORT`。
  4 秒探针对比：`BEST_EFFORT` 订阅只收到 28 帧彩色图，视觉输出 11 条中只有 5 条能
  精确匹配；改为 `RELIABLE` 后收到 60 帧，15 条视觉输出中 13 条可匹配。
- 视觉节点改用 `RELIABLE` 订阅后，彩色/深度同步告警消失；5 秒窗口统计由原来的
  2–4 Hz 恢复到 `25 帧 / 5.0 s = 4.99 Hz`，平均推理约 `5.5–7 ms`，
  `深度无效=0`、`TF/构造失败=0`。
- 该修复写入 `vision_node.py` 的 `sensor_qos_reliability` 参数，默认 `reliable`，
  仍可通过参数切换为 `best_effort` 以兼容其它相机发布端。

### 最终 40 帧验收结果

- 运行 40 条连续消息：`40/40` 通过，`尝试=1`、`重置=0`、`最大目标数=1`、
  `violations=[]`；处理时长 `7.8057 s`，消息频率 `4.9963 Hz`。
- 全部消息的数组和目标 `header.frame_id` 均为 `camera_color_optical_frame`；
  每条输出时间戳与近期原始彩色图 Header 精确匹配，数组与目标时间戳一致。
- 类别全部为 `bottle`，置信度范围 `0.9891–0.9909`，均值 `0.9901`。
- 相机系三维点：
  - `x`：`0.2002–0.2017 m`，极差 `1.5 mm`，均值 `0.2009 m`；
  - `y`：`0.0264–0.0286 m`，极差 `2.1 mm`，均值 `0.0274 m`；
  - `z`：`0.5990–0.6030 m`，极差 `4.0 mm`，均值 `0.6007 m`。
- `z` 位于配置的 `0.1–1.8 m` 内，数值与当前 eye-in-hand 相机到瓶身的距离量级
  一致；本步骤未使用卷尺对绝对距离做独立复核。
- 证据文件（仓库外）：
  - `{{TRAINING_ROOT}}/bottle_yolo26/runs/vision_node_live/verification.json`
  - `debug_attempt01_001.png`、`debug_attempt01_020.png`、`debug_attempt01_040.png`
  - `vision_node.log`
  - 首轮失败产生的调试图移入 `failed_color_qos/` 保留作排查记录。
- 调试图人工复核：绿色框类别和置信度正确，左边、上边、下边与可见瓶身贴合；
  当前瓶子靠近画面右侧，瓶底部分超出图像边界，右侧框线落在图像边界上。
  因此本步骤定量验收通过，但建议后续把瓶子移到画面中央后补拍一张完整入镜的
  验收调试图。
- 退出检查：视觉节点和 RealSense 驱动均以 `Ctrl+C` 正常退出；验收后未发现相关
  残留进程，GPU 显存约 `108 MiB`。

## 后续衔接

- 用户已反馈 eye-in-hand 手眼标定完成，但本步骤结束时工作区尚未发现
  `config/site/eye_in_hand.yaml`；在进入 `base_link` TF 链路前需要核验实际标定
  产物和求解结果，不能自行编造矩阵。
- 下一步在确认 `eye_in_hand.yaml` 和 `flange → camera_color_optical_frame`
  静态 TF 后，验证视觉输出从相机系经机器人状态/URDF 动态变换到 `base_link`。
