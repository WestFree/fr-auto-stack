# 步骤 011：真实相机接入与 YOLO 纸箱检测

> 状态：已完成（真实相机链路与清场复测通过；旧模型仍有背景误检，模型精度未验收）  
> 所属阶段：阶段 2（感知）  
> 前置条件：步骤 005 可执行（训练已结束）；RealSense 435i 已连接；`ros-humble-realsense2-camera` 与 `ros-humble-cv-bridge` 已安装；`fr_auto_stack_vision` 已通过步骤 009、010  
> 执行方式：按 D-025，由助手生成完整可运行代码并验证，项目负责人重点理解相机订阅、检测器适配和几何发布的数据流  
> 安全级别：只打开相机并运行 CPU/GPU 检测，不连接 Fairino、不运行 MoveIt、不发送任何机械臂运动命令；不修改旧备份和训练目录  
> 最近更新：2026-12-19

## 背景与路线调整

原计划步骤 011 为先做检测器适配边界和 CPU 离线回放。用户确认 `exp017` 训练已经结束，旧模型权重仍在本地备份中可用，并明确要求直接接入真实相机、调用旧权重检测纸箱并观察置信度等指标。因此本步骤直接做真实链路：

```text
realsense2_camera 驱动
  -> /camera/camera/color/image_raw
  -> /camera/camera/aligned_depth_to_color/image_raw
  -> /camera/camera/color/camera_info
  -> fr_auto_stack_vision（检测器适配 + 深度反投影 + TF2）
  -> /vision/detected_objects（DetectedObjectArray）
```

`mock_vision_node` 保留为无相机、无 GPU 的回归测试节点，不删除，也不接入真实启动链。

## 目标

1. 确认训练结束、GPU 空闲后完成步骤 005，只向 `$HOME/yolo_venv` 补装 `transforms3d==0.4.2`；
2. 启动 `realsense2_camera`，验证彩色图、对齐深度图、`CameraInfo` 和相机 TF 能够稳定发布；
3. 新增检测器适配模块 `detector.py`：
   - 用纯 Python 数据结构表达 2D 检测结果，隔离上游 Ultralytics 类型；
   - 延迟导入 `ultralytics`，使单元测试不依赖 GPU 或模型权重；
   - 从旧备份只读复用 `yolo_model98.pt`，模型路径、类别、置信度阈值、IoU 阈值、设备全部参数化；
   - 返回类别、置信度、边界框、可选分割掩码和推理耗时；
4. 新增真实视觉节点 `vision_node.py`：
   - 订阅彩色图、对齐深度图和 `CameraInfo`，检查时间戳同步和相机内参；
   - 运行 YOLO 检测，过滤目标类别、置信度和深度范围；
   - 用 `geometry.py` 完成像素反投影、TF2 变换和 `DetectedObjectArray` 构造；
   - 按接口契约向 `/vision/detected_objects` 发布结果；
   - 输出每帧与累计统计：检测框数量、置信度最小值/最大值/均值、推理耗时、处理帧数；
   - 可选发布带检测框的调试图像，便于人工核对；
5. 用真实相机运行节点一段时间，记录检测日志、置信度统计和调试图像；
6. 明确区分“模型置信度”和“准确率”：没有标注真值前不宣称 mAP/准确率，只报告实时置信度、检测数量和人工可见结果。

## 非目标

- 不连接或使能机械臂，不运行 MoveIt、`ros2_control`、Fairino RPC；
- 不修改旧备份中的任何文件，不把旧备份整体复制进新仓库；
- 不把 `yolo_model98.pt` 提交到 Git；模型权重先只读引用，公开前单独做许可证和来源审计；
- 不实现托盘排样、真实抓取运动或手眼标定重标；
- 不为了追求精度而立即重新训练或替换模型；
- 不直接宣称实时置信度等于准确率。

## 关键设计

### 1. 相机驱动与视觉节点分离

`realsense2_camera` 是第三方 ROS 2 驱动，只负责打开设备和发布原始话题；我们的 `vision_node.py` 只消费话题，不直接操作 USB 相机，也不复制 RealSense SDK 代码。

### 2. 检测器适配层

`detector.py` 对外只暴露普通 Python 数据和统一接口，后续若更换模型或推理后端，只需要实现同样的 `detect(image)` 接口，视觉节点和消息发布逻辑不用改。

### 3. 单帧时间一致性

彩色图、对齐深度图和 `CameraInfo` 分别到达。节点缓存最新帧，在处理时检查彩色图与深度图时间戳差不超过阈值；过期或缺失时不发布伪检测结果。

### 4. 3D 位置与尺寸的阶段性限制

- 3D 位置来自“像素中心 + 对齐深度 + `geometry.py` 反投影 + TF2 到 `base_link`”；
- 顶面朝向暂按参数给定（默认 0 yaw），等后续分割/姿态估计步骤再完善；
- `size` 由边界框像素宽高和深度估算平面尺寸，高度使用可配置的 `assumed_box_height_m`，仅用于链路验证，不作为最终码垛尺寸依据；
- 这一点在步骤文档和节点日志中明确标注，避免把近似值误当精确测量。

### 5. 置信度统计

节点持续累计本次运行周期内的检测框数量和置信度分布，按参数 `stats_log_period_sec` 周期打印：

- 已处理帧数、有检测帧数；
- 总检测框数、当前帧目标数；
- 置信度最小值、最大值、均值；
- 平均推理耗时和检测频率。

准确率（precision/recall/mAP）需要带标注的测试集，不属于本步骤实时运行能给出的指标。

## 本步骤分工

### 助手生成的核心代码（项目负责人审阅）

| 文件 | 作用 |
| --- | --- |
| `src/fr_auto_stack_vision/fr_auto_stack_vision/detector.py` | 检测器适配接口与 Ultralytics YOLO 封装 |
| `src/fr_auto_stack_vision/fr_auto_stack_vision/vision_node.py` | 真实相机订阅、检测、3D 定位与发布节点 |

### 助手直接生成的非核心文件

| 文件 | 改动 |
| --- | --- |
| `src/fr_auto_stack_vision/test/test_detector.py` | 不加载 torch 的检测结果转换与过滤测试 |
| `src/fr_auto_stack_vision/test/test_vision_node.py` | 假检测器 + 合成图像消息的节点链路测试 |
| `src/fr_auto_stack_vision/package.xml`、`setup.py` | 增加 `cv_bridge`、Python 依赖和 `vision_node` 入口 |
| `docs/steps/005-vision-venv-dependency.md` | 回填训练结束确认和 `transforms3d` 安装结果 |
| `docs/steps/011-real-camera-yolo-detection.md` | 本步骤文档和实际结果 |
| `docs/steps/README.md`、`docs/REFACTORING.md`、`README.md` | 同步路线、状态和运行记录 |

## 操作步骤

### 1. 确认训练结束并完成步骤 005

```bash
date
nvidia-smi
ps -eo pid,etime,cmd | grep -E 'yolo|ultralytics|train' | grep -v grep || true
```

确认无训练进程后：

```bash
$HOME/yolo_venv/bin/python -m pip install 'transforms3d==0.4.2'
```

再按步骤 005 文档做只读导入和版本验证，确认 `torch`、`ultralytics`、`numpy`、`opencv` 版本未变。

### 2. 验证 RealSense 驱动

```bash
source /opt/ros/humble/setup.bash

ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 \
ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log \
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
```

另一终端在相同隔离域下检查：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
ros2 topic list -t
ros2 topic info -v /camera/camera/color/image_raw
ros2 topic echo --once /camera/camera/color/camera_info
ros2 topic echo --once /camera/camera/color/image_raw --field header
ros2 topic echo --once /camera/camera/aligned_depth_to_color/image_raw --field header
```

检查要点：

- 三个话题均存在；
- 彩色图和深度图的 `header.frame_id` 与 `CameraInfo` 的 `header.frame_id` 能对应到光学坐标系；
- `CameraInfo.k` 中 `fx`、`fy` 为正，`cx`、`cy` 在图像范围内；
- 相机驱动能正常退出，不残留进程。

### 3. 构建感知包并运行单元测试

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select fr_auto_stack_vision --symlink-install
```

测试命令沿用隔离域与 `/tmp` 日志目录，不打开相机：

```bash
mkdir -p /tmp/fr_auto_stack_ros_log
ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 \
ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log \
python3 -m pytest -q \
  src/fr_auto_stack_vision/test/test_geometry.py \
  src/fr_auto_stack_vision/test/test_mock_vision_node.py \
  src/fr_auto_stack_vision/test/test_detector.py \
  src/fr_auto_stack_vision/test/test_vision_node.py
```

### 4. 运行真实视觉节点

驱动运行后，在另一终端使用 `yolo_venv` 的 Python 启动视觉节点（不要覆盖共享配置）：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log
export YOLO_CONFIG_DIR="$HOME/.config/ultralytics_arm"

$HOME/yolo_venv/bin/python -m fr_auto_stack_vision.vision_node --ros-args \
  -p model_path:={{LEGACY_WORKSPACE}}/fr_auto_stack_backup/src/camera_driver/yolo_model98.pt \
  -p confidence_threshold:=0.6 \
  -p target_class:=carton \
  -p device:=auto
```

在另一终端观察：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
ros2 node list
ros2 topic echo --once \
  --qos-reliability reliable --qos-durability volatile --qos-depth 1 \
  /vision/detected_objects fr_auto_stack_interfaces/msg/DetectedObjectArray
```

### 5. 收集现场指标

运行 10–20 秒，记录：

- 节点启动后加载的模型与推理设备；
- 相机内参、彩色/深度时间戳差是否正常；
- 每帧/累计检测框数量；
- 置信度最小值、最大值、均值；
- 推理耗时和检测频率；
- 至少一张带检测框的调试图像（人工看是否是纸箱、标签类别是否正确）。

## 预期结果

- `transforms3d==0.4.2` 安装成功，`yolo_venv` 现有大版本不变；
- RealSense 驱动能发布彩色图、对齐深度图、`CameraInfo`，并能正常退出；
- `detector.py` 和 `vision_node.py` 可导入，新增测试通过；
- 视觉节点能从 `/vision/detected_objects` 发布合法 `DetectedObjectArray`；
- 日志中能看到纸箱类别（模型实际类别名以 `model.names` 为准）的检测框置信度和累计统计；
- 没有连接机械臂、没有发送运动命令、没有修改旧备份或训练目录。

## 验收标准

- 训练结束确认与步骤 005 回填完成；
- 真实相机驱动 smoke test 通过，记录话题、frame_id 和 QoS；
- 新节点不把 Ultralytics 类型暴露给几何与消息层；
- 新增单元/集成测试通过，且不需要相机或 GPU；
- 真机相机 + 模型推理实测输出包含可核对的置信度统计和调试图像；
- 明确记录当前朝向、尺寸估计的阶段性限制和不能据此声称准确率的原因；
- 所有改动先写入文档，实际结果回填后再更新索引。

## 实际结果

### 0. 步骤 005 与依赖

```text
训练已结束确认：
  nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv
  -> 只有表头，无 GPU 计算进程
  ps -eo pid,etime,cmd | grep -E 'yolo|ultralytics|train' | grep -v grep
  -> 无输出

yolo_venv 补装：
  Successfully installed transforms3d-0.4.2
  torch 2.2.2+cu121、ultralytics 8.3.0、numpy 1.26.4、opencv-python 4.11.0.86 均未改变；
  rclpy、cv_bridge、tf2_ros、pymoveit2 在 source ROS 2 后可从 yolo_venv Python 导入。
```

### 1. RealSense 驱动检查（USB3 复测通过）

```text
历史阻塞：
  首次连接时相机在 Bus 01 Port 3（480M，USB 2.1），驱动报 Frames Timeout，
  彩色单流/424x240@6fps 都无帧；ffmpeg 直接抓 `/dev/video4` 为空，`/dev/video0..5`
  可打开且无其他进程占用，确认是 USB2 端口/线缆问题。

USB3 复测结果（用户换到 USB3 接口后）：
  lsusb -t -> Bus 02 Port 4，5000M，RealSense D435I（8086:0b3a）；
  驱动正常启动，节点 /camera/camera；
  默认 1280x720@30 彩色约 10Hz、对齐深度约 10Hz；
  选用 640x480@15 时：
    /camera/camera/color/image_raw [sensor_msgs/msg/Image]
    /camera/camera/aligned_depth_to_color/image_raw [sensor_msgs/msg/Image]
    /camera/camera/color/camera_info [sensor_msgs/msg/CameraInfo]
    color frame_id=camera_color_optical_frame，encoding=rgb8，640x480；
    aligned depth frame_id=camera_color_optical_frame，encoding=16UC1，640x480；
    彩色与对齐深度时间戳一致；
    CameraInfo：width=640，height=480，
      k=[607.65, 0.0, 333.97, 0.0, 607.52, 247.24, ...]；
    深度有效像素约 30 万（16UC1，单位 mm），纸箱/托盘区域约 1450–1603mm，
      地面约 1970–2200mm。
驱动可正常 SIGINT 退出，无残留进程。
```

### 2. 检测器与视觉节点实现

```text
新增：
  src/fr_auto_stack_vision/fr_auto_stack_vision/detector.py
    - Detection 纯 Python 数据结构：class_name、confidence、bbox_xyxy、可选 mask_xy
    - parse_yolo_result：类别/置信度过滤、按置信度降序、边界框归一化、掩码轮廓提取
    - YoloDetector：延迟导入 ultralytics，参数化模型路径/阈值/设备，启动时预热一次
  src/fr_auto_stack_vision/fr_auto_stack_vision/vision_node.py
    - 节点 fr_auto_stack_vision
    - 订阅彩色图、对齐深度图、CameraInfo（BestEffort，兼容 RealSense 传感器 QoS）
    - 校验彩色/深度时间戳差（默认 0.25s）、帧年龄（默认 1.0s）、内参合法性
    - 检测器结果经像素反投影、TF2 变换（target_frame 与源 frame 相同时可跳过 TF）
    - 发布 /vision/detected_objects（Reliable/KeepLast(1)/Volatile）
    - 调试图像话题 ~/debug_image（Reliable）
    - 累计置信度 min/max/avg、推理耗时、处理频率并周期打印统计
  package.xml 增加 cv_bridge、python3-numpy、python3-opencv 依赖；
  setup.py 注册 vision_node 可执行入口。

离线实测抓到的两个问题已修复：
  1) 属性 _publish_debug_image 与同名方法冲突导致 TypeError；已改名为 _debug_image_enabled
     和方法 _publish_debug_frame，并补充调试图像订阅测试；
  2) 调试图像发布器原用 BestEffort，和默认 Reliable 订阅不兼容；改为 Reliable。
另外补充了模型启动预热和跳过重复帧，避免首帧 CUDA 初始化阻塞统计。
```

### 3. 构建、风格与测试

```text
colcon build --packages-select fr_auto_stack_vision --symlink-install
  Summary: 1 package finished [0.81s]

ros2 pkg executables fr_auto_stack_vision
  fr_auto_stack_vision mock_vision_node
  fr_auto_stack_vision vision_node

python3 -m pytest -q \
  test_geometry.py test_mock_vision_node.py test_detector.py test_vision_node.py
  -> 20 passed in 1.36s

Flake8（max-line-length=99）与 pydocstyle 检查均通过。
```

### 4. 旧权重与离线模型验证

```text
模型路径（只读引用旧备份，未复制进新仓库）：
  {{LEGACY_WORKSPACE}}/fr_auto_stack_backup/src/camera_driver/yolo_model98.pt
  文件大小 54802325 bytes

模型加载结果：
  torch 2.2.2+cu121，cuda available=True
  YoloDetector device=cuda:0
  class_names={0: 'carton'}
  空白图像热推理约 16.9ms

真实节点 + 真实模型离线同进程喂帧（使用备份 tray_detection_result.jpg，仅验证链路，不是纸箱准确率测试）：
  连续处理 10–11 帧（5Hz），梯度预热后推理约 21.0–21.5ms；
  统计窗口输出示例：
    处理帧=11，有检测帧=11，已发布帧=11，原始检测框=121，已发布目标=121，
    置信度[min=0.694, max=0.944, avg=0.835]，平均推理=21.2ms，处理频率=5.06Hz，
    深度无效=0，TF/构造失败=0
  说明：该测试图是蓝色托盘/地面，不是纸箱标注集，模型仍输出 11 个 carton 框，
  只能证明“相机输入→检测→深度→消息→统计”链路工作，不能作为准确率结论。
  助手终端环境对 900KB 级图像消息的跨进程 DDS 传输有丢包/延迟，因此离线模型验证
  使用同进程喂帧；实际桌面终端 DDS 正常时按文档分开启动驱动和节点即可。
```

### 4.1 真实相机 + 旧权重实测（USB3）

```text
运行配置：
  相机 640x480@15，开启 align_depth；
  节点 fr_auto_stack_vision，yolo_model98.pt，cuda:0，target_class=carton，
  confidence_threshold=0.6，target_frame=camera_color_optical_frame，
  detect_rate_hz=2.0，stats_log_period_sec=3.0。

第一次运行（max_depth_m 默认 1.5）：
  每帧原始检测 6–8 个 carton，置信度约 0.64–0.95，平均推理约 20.5ms；
  但全部因“深度无效”未发布，原因是真实纸箱深度约 1.45–1.60m，
  而原默认 max_depth_m=1.5 将其全部过滤；已将默认值调整为 1.8m。

第二次运行（临时 max_depth_m=2.5，验证完整发布链路）：
  10 秒内收到 14 帧非空 DetectedObjectArray，共 84 个目标；
  置信度 min=0.723, max=0.946, avg=0.885；
  平均推理约 20.3ms，处理频率约 2.00Hz，深度无效=0，TF/构造失败=0；
  示例发布对象：carton 0.944，pose≈([REDACTED])m，
  size≈([REDACTED])m（目标坐标系 camera_color_optical_frame）。
  说明：此时 target_frame 与相机 frame 相同，未经过手眼 TF；3D 坐标是相机光学坐标系结果。

人工核对调试图（/tmp/fr_auto_stack_live_debug.jpg）发现严重问题：
  1) 模型输出的 6 个高置信度 carton 框全部落在地面背景，而不是蓝色托盘上的棕色纸箱；
  2) 真实纸箱没有被框住；把阈值降到 0.01 时，仅在 [472,0,640,180] 出现 0.161 的
     地面框，纸箱本体仍无有效框；
  3) 旧备份里的 yoloV8_segment.pt 是 pallet 模型（只检出蓝色托盘），
     yolov8m-seg.pt 是通用 COCO 模型，均不能替代 carton 模型；
  4) 用旧场景标定图 img0.jpg 测试 yolo_model98.pt，最高纸箱相关框置信度仅约 0.217
     （conf=0.01 时 5 个低分框），说明该权重本身泛化较弱。

首次复测结论（历史结果，已被下方清场复测更新）：
  - 相机、深度、ROS 话题、YOLO 推理、几何反投影、消息发布和统计链路全部打通；
  - 当前 yolo_model98.pt 在“蓝色托盘上的棕色纸箱 + 白色管件遮挡 + 约 1.6m 距离”
    场景下不可用：高置信度地面误检，真实纸箱漏检；
  - 因此当前不能给出有效准确率；置信度只是模型自评分，不能当成正确率；
  - 下一步优先让纸箱居中、无遮挡、靠近相机（约 0.8–1.2m）复测，确认是否为视角/遮挡问题；
    若复测仍漏检，需要用当前相机场景重新采集标注图片并训练/微调模型（或找到正确的旧权重）。
```

### 5. 清场后复测（2026-12-19 19:31）

```text
现场条件：
  机械臂和白色管件均已移出纸箱区域；
  蓝色托盘上的棕色纸箱无遮挡，位于相机光轴右侧约 1.60m；
  RealSense D435I 以 USB 3.2 连接，640x480@15，开启 align_depth；
  CameraInfo 内参保持不变：fx=607.646, fy=607.523, cx=333.968, cy=247.243。

运行配置：
  模型：旧备份 yolo_model98.pt（只读引用，不提交到仓库）；
  target_class=carton，confidence_threshold=0.6，iou_threshold=0.7；
  target_frame=camera_color_optical_frame，device=auto（实际 cuda:0）；
  detect_rate_hz=2.0，max_depth_m=1.8，stats_log_period_sec=3.0。

单帧原始检测核对（彩色与对齐深度时间差 0.00ms）：
  原始检测框=7；其中只有 1 个框落在真实纸箱上：
    conf=0.9326，bbox=[REDACTED]，
    center=(423.8,206.9)，深度=1.599m，处于 0.1–1.8m 范围内；
  其余 6 个框均落在背景/地面：
    conf=0.9316–0.7067，深度=1.979–2.018m，全部被 max_depth_m=1.8 过滤。

连续运行统计（约 100 秒，多个 3–5 秒统计窗口）：
  每帧原始检测 6–7 个，每帧发布 1 个目标，处理频率约 1.72–2.00Hz；
  平均推理约 21.0–21.4ms；原始检测框置信度约 0.61–0.94；
  真实纸箱在连续帧中均被检出，示例发布结果：
    frame_id=camera_color_optical_frame，
    pose≈([REDACTED])m，
    size≈([REDACTED])m，
    confidence=0.933（size.z=0.100 仍是 assumed_box_height_m 占位值）。

核对文件（仅保存在本机 /tmp，未提交仓库）：
  /tmp/fr_auto_stack_retest_raw.jpg：清场后的原始彩色图；
  /tmp/fr_auto_stack_retest_debug.jpg：带所有原始检测框的调试图。

遗留现象：
  连续运行时偶发“彩色图与深度图时间差过大: 0.267–0.934s”告警，节点会跳过对应周期；
  单帧诊断中两者时间差为 0.00ms。该同步告警不影响本次检测结论，但应在后续感知可靠性
  工作中继续排查。

结论：
  1) 清场后旧模型不再漏检真实纸箱，真实纸箱命中框置信度约 0.933；
  2) 旧模型仍然把地面背景误检为 carton，且误检置信度可高达约 0.932；
    本次只发布 1 个目标，是因为背景都位于 1.98–2.02m，被 max_depth_m=1.8 过滤，
    不能据此宣称模型已经可靠；
  3) 置信度仍不是准确率，模型精度需要独立标注集评估；
  4) 步骤 011 的真实相机、深度、推理、3D 发布和调试图验收通过，模型精度问题留待后续。
```

### 6. 结论与下一步

```text
步骤 011 状态改为“已完成”（真实相机链路验收通过）：
  - 代码、测试、模型加载、USB3 相机和端到端发布链路均已验证；
  - 清场后已验证真实纸箱可被检出并发布，不再把“旧模型漏检纸箱”作为当前阻塞；
  - 旧模型的高置信度背景误检仍未解决，目前依赖深度上限过滤，模型精度未验收；
  - 暂缓遮挡模型训练和数据采集；
  - 后续可选路线：先做模型误检治理/新数据训练，或在当前链路基础上进入阶段 3（排样算法）；
    具体选择需在下一步文档中确认。
```
