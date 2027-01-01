# 步骤 014：接入 `best.pt`，验收箱顶三维候选点

> 所属阶段：阶段 2（感知）  
> 状态：已完成（项目负责人现场验收，关键输出已回填）  
> 执行人：项目负责人在 `WORKSTATION` 手动操作

## 本步目标

使用正式节点 `fr_auto_stack_vision.vision_node` 加载[步骤 013](013-yolo26n-carton-training-and-real-test.md)产出的 `best.pt`，从 RealSense 彩色图、对齐深度图和 `CameraInfo` 生成箱顶三维候选点，再通过 `/vision/detected_objects` 发布。单吸盘第一版沿用检测框中心像素，在对齐深度图上取邻域深度中值后反投影。

本次观察相机光学坐标系中的位置。机械臂保持停止，验收只启动相机驱动和视觉节点。基座坐标转换、工具姿态与实际吸取留给后续步骤。

## 1. 终端 A：构建并启动相机

先退出 `live_preview.py` 和其他占用相机的程序。将 RealSense 接到之前验证过的 USB 3 端口，固定相机，准备一只完整可见、无遮挡的纸箱。沿用步骤 011 的距离和布置时，可先将纸箱放在画面中央附近。以下命令在新终端执行，看到构建成功后继续。

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to fr_auto_stack_vision
```

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true enable_depth:=true align_depth.enable:=true \
  rgb_camera.color_profile:=640x480x15 \
  depth_module.depth_profile:=640x480x15
```

保持终端 A 运行。`640×480@15` 是本次 RGB-D 验收的起始配置，视觉节点以 `2 Hz` 为处理目标。

## 2. 终端 B：用 `best.pt` 启动正式节点

在另一个新终端执行。下面显式使用已有 `yolo_venv`、步骤 013 的 Ultralytics 源码和本地依赖。`device:=auto` 会让节点选择可用设备；若 GPU 正在训练，可在启动前将其改为 `device:=cpu`。

```bash
cd {{REPO_ROOT}}
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

TRAIN_DIR={{TRAINING_ROOT}}/carton_yolo26
ULTRALYTICS_SRC={{ULTRALYTICS_SRC}}
export PYTHONPATH="$ULTRALYTICS_SRC:$TRAIN_DIR/_deps${PYTHONPATH:+:$PYTHONPATH}"
export YOLO_CONFIG_DIR="$TRAIN_DIR/.yolo_config"

$HOME/yolo_venv/bin/python -m fr_auto_stack_vision.vision_node --ros-args \
  -p model_path:="$TRAIN_DIR/best.pt" \
  -p target_class:=carton \
  -p confidence_threshold:=0.6 \
  -p device:=auto \
  -p target_frame:=camera_color_optical_frame \
  -p detect_rate_hz:=2.0 \
  -p min_depth_m:=0.1 -p max_depth_m:=1.8 \
  -p publish_debug_image:=true
```

启动日志应显示模型路径以 `carton_yolo26/best.pt` 结尾，目标类别是 `carton`，目标坐标系是 `camera_color_optical_frame`。本次目标坐标系与彩色图源坐标系相同，节点直接发布反投影结果，可以独立核对视觉链路。

## 3. 终端 C：查看三维消息

```bash
cd {{REPO_ROOT}}
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

ros2 topic list -t
ros2 topic echo --once /vision/detected_objects \
  fr_auto_stack_interfaces/msg/DetectedObjectArray
```

连续观察时，将 `--once` 去掉，观察约 5 秒后按 `Ctrl+C`。如果想看画面，在终端 C 运行 `ros2 run rqt_image_view rqt_image_view`，选择 `/fr_auto_stack_vision/debug_image`。画面上的框对应原始检测，三维位置以 `objects[].pose.position` 为准。结合终端 B 的 `原始检测框`、`已发布目标` 和 `深度无效` 可判断是否有检测框被深度过滤。

| 检查项 | 预期结果 |
| --- | --- |
| 消息来源 | 数组与目标的 `header.frame_id` 都是 `camera_color_optical_frame`，两处 `stamp` 相同，连续帧时间戳向前推进。 |
| 单箱检测 | 纸箱静止且完整可见时，连续消息通常只有一个 `carton`，`confidence >= 0.6`，调试框中心落在可见箱顶内。 |
| 三维点 | `pose.position.x/y/z` 都是有限数值、单位为米。光学坐标系 `x` 向图像右、`y` 向图像下、`z` 向相机前方。`z` 应与当前相机到箱顶的轴向深度量级相符；沿用步骤 011 布置时，约 `1.6 m` 可作参考。 |
| 固定姿态 | 朝向来自 `default_yaw_rad`，尺寸来自检测框和深度的近似估算，`size.z` 默认 `0.10 m` 是占位值。本次验收仅核对位置。 |

### 三组现场检查

1. **静止检查**。相机与箱子都固定，采集至少 5 条连续非空消息。记录每轴的最小值和最大值，检查坐标没有明显跳变，并观察节点是否有持续的深度无效或同步告警。现场没有实测误差预算时，保留极差作为基线。
2. **方向与深度检查**。保持相机不动，将箱子在同一承载面上移到画面右侧，稳定后 `x` 应增大，再移到画面下方，`y` 应增大。再用稳固垫块把箱子垫高一点，尽量保持检测框中心在同一像素附近。顶面朝向相机靠近时 `z` 应减小。相机近似垂直俯视时，`z` 的变化量应与垫高量大致相符。
3. **移除目标检查**。拿走纸箱，保持相机画面继续更新。输出仍带有效且向前推进的 `header`，`objects` 应为 `[]`。检查调试图和原始框统计，确认没有持续把空场景当成纸箱。

### 如果结果异常

- **一直等待相机数据**：用 `ros2 topic list -t` 确认三个输入都出现，分别是 `/camera/camera/color/image_raw`、`/camera/camera/aligned_depth_to_color/image_raw` 和 `/camera/camera/color/camera_info`。核对三个终端都使用域 `87`。若相机日志报出帧失败，用 `lsusb -t` 检查相机是否以 USB 3 速率连接。
- **有框、`objects` 为空**：先看 `深度无效` 和同步告警。检查箱顶是否在 `0.1–1.8 m` 内、对齐深度是否有有效读数，或者彩色与深度是否持续不同步。若调整场景后仍然复现，保留日志再判断原因。
- **出现 TF 查询失败**：用 `ros2 topic echo --once --qos-reliability best_effort /camera/camera/color/camera_info --field header` 确认相机光学 `frame_id`，并用 `ros2 param get /fr_auto_stack_vision target_frame` 核对节点参数。两处应一致。

## 4. 收工与回填

按 `Ctrl+C` 停止终端 B 的视觉节点，再停止终端 A 的相机驱动，关闭终端 C 中的观察工具。若需要核对退出是否完成，可在终端 C 执行 `ros2 node list`，确认本次启动的 `/fr_auto_stack_vision` 和 `/camera/camera` 已消失。

| 验收记录 | 实测值 |
| --- | --- |
| 日期、模型路径、推理设备 | 2026-12-20 12:55–12:57（北京时间）；按步骤 014 约定使用 `carton_yolo26/best.pt`；粘贴记录未包含节点启动日志，推理设备未单独记录 |
| 单箱完整消息一条，另记处理频率 | 保存的 3 条输出均为单目标：`objects` 长度 1、`object_id=carton-0`、`class_name=carton`；置信度依次为 `0.9875`、`0.9884`、`0.9888`；处理频率未包含在本次记录中 |
| 静止至少 5 条消息的 `x/y/z` 范围 | 项目负责人确认现场测试整体通过；粘贴记录保存了 3 条间隔约 44.0 s、54.6 s 的独立采样，未保留连续 5 帧静止明细。3 条采样坐标为 `([REDACTED])`、`([REDACTED])`、`([REDACTED])` m，不能把这三条当作静止极差 |
| 右移、下移和垫高前后的坐标 | 3 条采样的 `x/y/z` 均有变化，说明节点随场景更新三维结果；粘贴记录未标明三条样本各自对应的移动顺序，不强行归因 |
| 空场景消息、原始框统计、异常日志 | 项目负责人确认现场测试整体通过；本次粘贴记录未包含空场景消息、原始框统计或异常日志明细 |
| 节点和相机退出结果 | 项目负责人确认测试完成；本次粘贴记录未包含退出日志 |

### 保存的关键输出样本

| 时间（北京时间） | `frame_id` | `x` (m) | `y` (m) | `z` (m) | `confidence` |
| --- | --- | --- | --- | --- | --- |
| 2026-12-20 12:55:27 | `camera_color_optical_frame` | `0.2225` | `-0.1201` | `1.5950` | `0.9875` |
| 2026-12-20 12:56:11 | `camera_color_optical_frame` | `0.2520` | `0.2801` | `1.7390` | `0.9884` |
| 2026-12-20 12:57:06 | `camera_color_optical_frame` | `0.1644` | `-0.1452` | `1.3740` | `0.9888` |

三条消息的数组 `header` 与目标 `header` 时间戳一致，`frame_id` 均为 `camera_color_optical_frame`；目标 `orientation` 均为 `(0, 0, 0, 1)`，`size.z` 均为 `0.100 m`，尺寸 `x/y` 分别约为 `0.388–0.404 m`、`0.348–0.362 m`。项目负责人确认步骤 014 现场测试通过，因此本步骤状态更新为“已完成”；未保留的连续帧、空场景和退出明细不作为本记录的实测数值，后续由 rosbag 回放步骤补充更严格的统计证据。

步骤 014 完成后，阶段 2 仍为“进行中”：仍待完成手眼静态 TF 接入 `base_link`、离线/rosbag 回放重复性和中心点稳定性验收，再进入后续算法与整链路联调。
