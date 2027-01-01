# 步骤 016：重新手眼标定并接入 `base_link`

> 2026-12-21 方案变更（步骤 020）：项目已改为 eye-in-hand 相机 + 夹爪，相机从外部支架移到机械臂末端，旧纸箱吸盘工位也已改变。本步骤的 eye-to-hand 标定结果、`config/site/hand_eye.yaml` 和静态 `base_link → camera_color_optical_frame` 发布链路全部失效，不能再用于当前运行链路；以下内容只保留为历史记录。

> 所属阶段：阶段 2（感知）
> 状态：已替换（历史记录；原 eye-to-hand 标定失效，后续由步骤 021 的 eye-in-hand 标定替换）
> 前置状态：[步骤 014](014-best-pt-vision-node-acceptance.md) 和[步骤 015](015-fixed-arm-single-carton-simulation.md)已完成
> 变更原因：2026-12-20 项目负责人确认机械臂和相机都已移动位置，旧手眼变换失效，本步从“整理旧标定”改为“重新采集并求解手眼标定”
> 执行方式：助手先实现并测试离线工具；项目负责人确认现场条件后操作真机采集；最后在不连接机械臂的情况下验收 `base_link` 视觉输出

> 2026-12-21 决定更新：用户因标定板非标准且只能双面胶固定，决定暂按第三轮结果继续，已写入不入库的 `config/site/hand_eye.yaml`（`metadata.quality_passed: false`、`acceptance_status: provisional_accepted_by_owner`，保留失败检查项）；后续条件具备时再补标定。三轮数据与原因见第 10 节。
>
> 2026-12-21 复测更新：项目负责人已把画面左侧的第二只纸箱移走；本轮真实相机验收将 `vision_node` 的 `confidence_threshold` 临时设为 `0.9`（不改模型权重和接口），复测严格单箱、移位/垫高与空场景。提高阈值只用于本次验证，仍以现场仅有一个纸箱为前提。

## 本步目标

重新建立“相机光学坐标系 → 机器人基座坐标系”的固定变换：

```text
T_base_camera：把 camera_color_optical_frame 下的点变换到 base_link
```

具体产物：

1. 采集一组“控制器法兰位姿 + 标定板识别结果 + 原始图像”的配对样本。
2. 解出新的 `T_base_camera`，检查残差、矩阵合法性和不同算法的一致性。
3. 把唯一有效的现场结果写入不入库的 `config/site/hand_eye.yaml`。
4. 由 `fr_auto_stack_bringup` 发布静态 TF：`base_link → camera_color_optical_frame`。
5. 用 `vision_node` 的 `target_frame:=base_link` 输出验收箱顶三维点。

第一版吸盘顶吸只验证箱顶中心三维点和固定 `yaw=0`，不估计箱子旋转框，不在视觉输出中叠加吸盘长度 `0.188 m`。吸盘偏置仍归任务/工具层处理。

## 1. 为什么必须重新标定

手眼标定描述的是相机和机器人基座之间的真实刚体关系。机械臂或相机固定位置发生变化后，旧矩阵不再对应当前物理工位。

- 旧工程里的 `manual_R` / `manual_T` 只保留为历史代码记录，不复制到新工程，不作为备选值，也不在此基础上“微调”。
- 由于旧标定来自已经失去的 `{{LEGACY_PC_HOME}}` 运行环境，且现场设备已移动，本步不再审计旧运行态究竟采用哪份矩阵。
- 新结果只来自本工位重新采集的数据；如果结果不合格，重新采集，不凭目测修改数字。
- 以后只要机械臂基座、相机支架或二者安装关系再次变化，本标定就作废并重做。

## 2. 标定方式与执行前确认

本步采用**眼在手外（eye-to-hand）**方案：

- 相机固定在机器人之外，与 `base_link` 保持相对静止；
- Charuco 标定板刚性固定在机械臂法兰或吸盘侧，移动机械臂时标定板随手爪一起运动；
- 标定板相对法兰的精确位置不需要预先知道，它会作为未知量 `T_flange_board` 一起求解。

执行前必须由项目负责人确认以下事项：

1. 相机确实没有装在机械臂末端，而是固定在外部支架上。做的眼在手外，相机在支架上面，机械臂在下面
2. 标定板刚性固定在法兰侧或吸盘侧均可；采集中不会滑动、弯曲或改变安装方向，采集前需按压复核刚性。读取的机器人位姿始终是法兰位姿，标定板相对法兰的固定偏移作为未知量 `T_flange_board` 一起求解。
3. 相机视野内有足够空间让标定板完成平移和多轴倾斜，不会碰撞桌面、相机或机械臂本体。确认
4. 标定板表面无强反光，光线不过暗，标定板图案完整、未折损。确认
5. 采集中机械臂只由人工在拖动示教模式下移动，采集程序不发送运动命令。确认

### 2.1 标定板参数确认

当前实体标定板对应 `{{LEGACY_SDK_ROOT}}/biaoding1.jpg`，板面印字为
`www.calib.io | 10x7 | Checker Size: 25 mm | Marker Size: 18 mm | Dictionary: ArUco DICT_5X5`。
`biaoding2.jpg` 和 `biaoding3.jpg` 带卷尺，仅用于核对实物尺寸，不是完整标定板样本。

2026-12-20 已离线检查 `biaoding1.jpg`：

- 分辨率 `1280 × 1706`；
- 可识别出 `35` 个 ArUco marker（编号 `0–34`）和 `54` 个 Charuco 内角点；
- 与 `DICT_5X5_100`、OpenCV `CharucoBoard((7, 10), ...)`、`legacyPattern=True` 的板结构一致；
- 用当前示例配置的实际参数复核 `biaoding1.jpg`：只有 `squares_x=7`、`squares_y=10`、`legacy_pattern=true` 能识别出 35 个 marker 和 54 个角点；`(10, 7)` 或 `legacy_pattern=false` 均为 0 个角点；
- 因此配置必须按 OpenCV `CharucoBoard((7, 10))` 的语义填写，不能只根据纸张上“10x7”的印字顺序判断；
- 该检查只验证了图片结构，实际尺寸以现场实测为准。

现场实测结果（2026-12-20）：

- 10 个格子总长 `24.1 cm`，平均约 `24.1 mm/格`；
- 7 个格子总长 `16.7 cm`，平均约 `23.9 mm/格`；
- 综合取 `square_length = 0.0240 m`；
- 实测并确认 `marker_length = 0.0173 m`（Marker 黑色正方形最外轮廓边长）。

| 项目 | 确认结果 | 说明 |
| --- | --- | --- |
| 字典 | `DICT_5X5_100` | 已确认 |
| 方格布局 | OpenCV `(7, 10)`，纸面 `10 × 7` | 已确认 |
| `squares_x` / `squares_y` | `7` / `10` | 当前板图实测验证；与 `legacy_pattern=true` 必须同时使用 |
| `legacy_pattern` | `true` | 关闭时当前板图无法识别 Charuco 角点 |
| 方格边长 `square_length` | `0.0240 m` | 按 10 格 `24.1 cm`、7 格 `16.7 cm` 实测取整 |
| Marker 边长 `marker_length` | `0.0173 m` | 已实测确认，指黑色正方形最外轮廓边长 |
| 板面 | 已粘接固定 | 采集前按压复核，不得翘边、鼓包或相对法兰微动 |
| 安装方式 | 法兰侧或吸盘侧刚性固定 | 采集中不得滑动、变形或改变安装方向；偏移由 `T_flange_board` 一起求解 |

打印板相对纸面标称 `25 mm / 18 mm` 有缩放，必须按实测值写入站点配置，不能使用旧值 `0.0225 m / 0.016 m`。

## 3. 安全边界

本步只在采集阶段读取控制器法兰位姿，并可能进入人工拖动示教；没有任何自动运动指令。

### 3.1 已核实的连接行为

已检查当前开发机上的旧 `arm_control` 源码，其连接顺序是：

```text
RPC 连接控制器
→ Mode(0) 自动模式
→ RobotEnable(1) 上使能
→ SetSpeed(10)
→ 设置断线自动停车
→ 若传入 --dragteach：Mode(1) 手动模式、DragTeachSwitch(1) 打开拖动示教
```

因此启动 `arm_control --server --dragteach` **不是完全被动的只读连接**：它会短暂切换模式并给机械臂上使能。上使能后机械臂处于带电保持状态，不是可以随意碰撞的自由状态。

在连接前必须满足：

- 项目负责人明确同意本次连接和进入拖动示教；
- 机械臂周围清场，标定板安装牢固，线缆不会缠绕；
- 急停按钮可立即触及，项目负责人全程在设备旁；
- 示教器或 Web 面板无其他动作正在执行；
- 关闭可能同时占用控制器的 MoveIt、任务节点、其他 `arm_control` 或调试程序；
- 采集工具默认不连接机械臂，必须显式打开连接开关并完成以上确认。

若项目负责人不接受上述连接行为，则先停下，不进入采集；可以另行评审一个只读取法兰位姿、不切换模式/不上使能的 SDK 探针，但必须另写验证文档，不能在标定脚本里暗中替换。

### 3.2 禁止事项与停止条件

- 本步不运行 MoveIt、`ros2_control`，不发送 `MoveL`、`MoveJ`、夹爪 IO 或吸盘命令。
- 不启动任何自动扫描轨迹，所有姿态都由人工拖动或示教器手动调整。
- 出现异常抖动、碰撞风险、线缆拉扯、标定板松动、控制器报警或急停触发时立即停止，不继续采样本。
- 采集结束后不能把机械臂留在拖动示教状态。由项目负责人通过示教器/Web 面板关闭拖动示教并确认机器人处于安全状态，再关闭采集程序。
- 最终静态 TF + 视觉验收阶段不连接 Fairino 控制器。

## 4. 坐标系与求解约定

### 4.1 每张样本对应两个已知位姿

对第 `i` 张样本：

- `T_base_flange_i`：控制器 `GetActualToolFlangePose` 给出的法兰位姿。旧 `arm_control --pose` 使用的就是这个接口，不是工具 TCP，也不是 URDF/MoveIt 正解。
- `T_cam_board_i`：通过 `CameraInfo` 内参和 Charuco 角点 `solvePnP` 得到的标定板位姿。

未知常量：

- `T_flange_board`：标定板相对法兰的固定位姿；
- `T_base_camera`：相机相对机器人基座的固定位姿，也就是本步最终需要的结果。

所有样本满足：

```text
T_base_flange_i · T_flange_board · T_board_cam_i = T_base_camera
```

其中 `T_board_cam_i` 是 `T_cam_board_i` 的逆。旧 `biaoding.py` 采用的就是这个 eye-to-hand 变换，不能直接套用 eye-in-hand 的目标位姿方向。

求解时把 `T_base_flange_i` 作为 OpenCV `calibrateHandEye` 的机器人位姿输入，把 `T_board_cam_i` 作为标定板输入，得到 `T_flange_board`，再逐样本重建 `T_base_camera` 并取一致结果。实现前要用合成变换单元测试确认方向没有转置或求逆错误。

### 4.2 输出变换和静态 TF 方向

最终 `T_base_camera` 的含义必须是：

```text
p_base = R_camera_to_base · p_camera_optical + t_camera_to_base
```

`p_camera_optical` 是 `geometry.py` 用像素和对齐深度反投影得到的点，坐标系为 `camera_color_optical_frame`：

- `x` 向右；
- `y` 向下；
- `z` 沿光轴向前。

静态 TF 写成：

```text
parent_frame_id = base_link
child_frame_id  = camera_color_optical_frame
translation     = t_camera_to_base
rotation        = R_camera_to_base 转换得到的单位四元数 (x, y, z, w)
```

注意：

- 不能改成 `camera_link`，也不能在光学坐标点上再乘一次光学轴旋转。
- 四元数必须归一化；旋转矩阵必须正交且行列式为 `+1`，不能保留镜像矩阵。
- 不能把 TF 父子方向写反。`base_link → camera_color_optical_frame` 表示把相机光学系下的点变换到基座系。
- 视觉输出中的箱顶三维点不包含吸盘长度；第一版 `pose.orientation` 固定为单位四元数，`default_yaw_rad=0.0`。

## 5. 实现方案

实现阶段只新建本步需要的包和文件，不同时改检测模型、接口或任务流程。

### 5.1 包与文件划分

1. 新增 `fr_auto_stack_calibration`（`ament_python`）：
   - 手眼样本采集工具；
   - 离线求解与残差检查工具；
   - 标定板位姿、变换方向、配置解析和求解一致性测试。
2. 新增 `fr_auto_stack_bringup`（`ament_python`）：
   - `hand_eye_tf_publisher` 节点；
   - 读取并校验站点 `hand_eye.yaml`，发布静态 TF；
   - 合法/非法配置与四元数单元测试。
3. 仓库内只放示例模板：
   - `config/hand_eye.example.yaml`：零平移、单位旋转，明确标注“示例，不是现场标定”；
   - `config/hand_eye_calibration.example.yaml`：空的控制器命令、IP、板参数和话题占位。
4. 本机实际配置放在 `.gitignore` 已忽略的目录：
   - `config/site/hand_eye_calibration.yaml`：现场控制器命令、IP、标定板实测参数、相机话题；
   - `config/site/hand_eye.yaml`：最终唯一有效的 `T_base_camera`；
   - `config/site/hand_eye_sessions/<时间戳>/`：原始图像、样本位姿和求解报告。

任何代码中都不写死当前控制器 IP、`$HOME/...` 工具路径或现场标定数值。

### 5.2 采集工具要求

采集工具使用 `$HOME/yolo_venv` 中带 `CharucoDetector` 的 OpenCV 4.11，订阅：

- 彩色图 `/camera/camera/color/image_raw`；
- 内参 `/camera/camera/color/camera_info`。

标定阶段不需要深度图。采集流程：

1. 默认离线启动，不连接机械臂；只有显式传入 `allow_robot_connection:=true` 才启动旧的 `run_arm_control.sh`，参数为 `fairino <IP> --server --dragteach`，并在日志中明确打印“已进入手动/拖动示教”。
2. 通过常驻 `arm_control` 发送 `--pose`，解析 `POSE x y z rx ry rz`。位置从毫米转为米，欧拉角按源码约定转为 `R = Rz · Ry · Rx`。
3. 按站点配置创建 Charuco 板并检测角点、执行 `matchImagePoints` 和 `solvePnP`，记录重投影误差和有效角点数。
4. 仅在以下条件同时满足时接受样本：
   - 标定板有效 Charuco 角点不少于 `20` 个；
   - PnP 成功，平均重投影误差不大于 `1.0 px`；
   - 控制器法兰位姿读取成功；
   - 连续两次位姿检查显示机械臂基本静止（建议位置差 `< 1 mm`、姿态差 `< 0.2°`），否则提示等待机械臂停稳；
   - 当前画面没有明显遮挡、拖影或标定板出界。
5. 保存每张原始 PNG、相机内参、标定板参数、机器人位姿、板位姿和拒绝原因；采集目标为 `25–30` 张有效样本，最少不少于 `20` 张。

采集样本的运动分布要求：

- 至少覆盖画面中央以及左、右、上、下不同区域；
- 实际距离与未来抓取工作距离接近，并有约 `0.2 m` 的距离变化；
- 标定板绕自身 `x`、`y` 和法向至少各做一组明显角度变化，不能只平移或只绕一根轴旋转；
- 至少一部分样本的最大相对旋转大于 `30°`；如果 FR5 工作空间或相机视野受限，先记录限制，再决定是否拆成两段安全姿态采集；
- 如果标定板或相机被碰到，立即废弃当前 session，重新开始，不能混用前后两组数据。

### 5.3 离线求解工具要求

求解器只读取已保存的 session，不连接相机或机械臂。执行内容：

1. 从每次样本重建 `T_cam_board_i`，并求逆得到 `T_board_cam_i`。
2. 运行 OpenCV `calibrateHandEye` 的 `TSAI`、`PARK`、`HORAUD`、`DANIILIDIS`、`ANDREFF` 五种方法。
3. 对每种方法得到 `T_flange_board` 后，逐样本计算：

```text
T_base_board_from_arm_i    = T_base_flange_i · T_flange_board
T_base_board_from_camera_i = T_base_camera · T_cam_board_i
```

比较两者的平移误差和旋转角误差，并输出每张样本的残差表。
4. 输出样本姿态覆盖诊断：位置跨度、相邻旋转角、相对旋转轴分布和可疑离群样本。
5. 至少做一次留一或分组重算，比较完整样本与子集结果的平移/旋转漂移。
6. 检查每个结果旋转矩阵的 `RᵀR ≈ I`、`det(R) = +1` 和四元数单位长度。

建议通过门槛：

| 检查项 | 通过门槛 |
| --- | --- |
| 单样本 PnP 平均重投影误差 | `≤ 1.0 px` |
| 样本手眼残差平移 RMS | `≤ 5 mm` |
| 样本手眼残差平移最大值 | `≤ 10 mm` |
| 样本手眼残差旋转 RMS | `≤ 0.5°` |
| 样本手眼残差旋转最大值 | `≤ 1.0°` |
| 五种算法之间的平移差异 | `≤ 10 mm` |
| 五种算法之间的旋转差异 | `≤ 1.0°` |
| 留一/分组重算平移漂移 | `≤ 5 mm` |

未达到门槛时先检查离群样本、标定板尺寸、PnP 误差和运动覆盖，再重新采集；不能在文档里悄悄放宽门槛或手动修改矩阵。

通过检查后，把选定的一致结果写入 `config/site/hand_eye.yaml`。文档只记录样本数、算法和误差摘要，不记录实际变换数值。

### 5.4 站点配置格式

`config/site/hand_eye.yaml` 至少包含：

```yaml
parent_frame: base_link
child_frame: camera_color_optical_frame
translation_m: [<tx>, <ty>, <tz>]
rotation_matrix:
  - [<r00>, <r01>, <r02>]
  - [<r10>, <r11>, <r12>]
  - [<r20>, <r21>, <r22>]
```

可以附加非敏感元数据：采集日期、有效样本数、采用方法、残差摘要和 session 相对目录；不能写账号、密码或真实内网 IP 到结果文件。

### 5.5 静态 TF 发布节点

`fr_auto_stack_bringup/hand_eye_tf_publisher` 只做一件事：读取站点 YAML、校验并以 `StaticTransformBroadcaster` 发布 `base_link → camera_color_optical_frame`。

非法情况必须非零退出，不发布任何 TF：

- 文件不存在或缺少字段；
- 平移不是 3 个有限数；
- 旋转矩阵不是 `3 × 3` 有限数；
- 旋转矩阵不正交或行列式接近 `-1`；
- frame 名不符合配置约定。

单元测试至少覆盖：合法矩阵转四元数并还原、非正交矩阵、镜像矩阵、非有限数、缺字段和错误的 frame。

## 6. 执行顺序与命令

### 6.1 第一步：只写代码和离线测试，不连接真机

实现 `fr_auto_stack_calibration` 和 `fr_auto_stack_bringup`，加入示例配置与单元测试。编译测试：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  fr_auto_stack_calibration fr_auto_stack_bringup
source install/setup.bash
colcon test --packages-select fr_auto_stack_calibration fr_auto_stack_bringup
colcon test-result --verbose
```

此步骤不启动相机、不启动 `arm_control`。

### 6.2 第二步：现场安全与标定板确认

项目负责人逐项确认第 2、3 节内容，填写标定板实测参数，把控制器命令、IP、Python/OpenCV 环境和话题写入不入库的 `config/site/hand_eye_calibration.yaml`。

确认站点文件不会进入 Git：

```bash
cd {{REPO_ROOT}}
git check-ignore -v config/site/hand_eye_calibration.yaml
git check-ignore -v config/site/hand_eye.yaml
git ls-files config/site
```

前两条应显示被 `config/site/` 忽略，第三条无输出。

### 6.3 第三步：启动彩色相机

关闭 `live_preview.py`、视觉节点和其他占用相机的程序，在隔离域 `87` 启动只含彩色流的 RealSense：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log

ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true enable_depth:=false \
  rgb_camera.color_profile:=640x480x15 \
  publish_tf:=false
```

### 6.3.1 相机预览（不连接机械臂，先做这一步）

先在仓库根目录准备不入库的站点配置：

```bash
cd {{REPO_ROOT}}
mkdir -p config/site
cp config/hand_eye_calibration.example.yaml \
  config/site/hand_eye_calibration.yaml
```

此时 `robot.arm_control_command` 和 `robot.arm_ip` 可以保持空值；不要启动 `arm_control`。启动 6.3 的彩色相机后，在终端 B 运行采集工具的默认预览模式：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log

$HOME/yolo_venv/bin/python \
  -m fr_auto_stack_calibration.hand_eye_collect --ros-args \
  -p site_config:=$PWD/config/site/hand_eye_calibration.yaml
```

默认 `allow_robot_connection=false`：程序只订阅相机，不启动 `arm_control`、不连接机械臂、不保存样本。按 Enter 打印当前标定板检测结果，按 `s` 查看状态，按 `q` 退出。预期看到：

```text
[预览] 检测成功: markers=35, corners=54, reprojection=...px
```

确认 35 个 marker、54 个 Charuco 角点且重投影误差不大于 `1.0 px` 后再进入下一步；如果角点数为 0，先检查本节配置中的 `(7, 10)`、`legacy_pattern=true` 和标定板是否完整进入视野，不要连接机械臂“试一下”。

### 6.4 第四步：采集手眼样本（需要安全确认）

仅在项目负责人明确同意连接并进入拖动示教后运行：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log

$HOME/yolo_venv/bin/python -m fr_auto_stack_calibration.hand_eye_collect \
  --ros-args \
  -p site_config:=$PWD/config/site/hand_eye_calibration.yaml \
  -p allow_robot_connection:=true
```

现场操作：

1. 程序启动并确认进入拖动示教后，项目负责人用手缓慢移动机械臂与标定板。
2. 每个姿态停稳后再按键采样；界面应实时显示标定板识别、角点数、PnP 误差和当前样本数。
3. 按第 5.2 节完成多位置、多方向、多距离的 `25–30` 组样本。
4. 结束采集后先停止采集程序，再通过示教器/Web 面板关闭拖动示教并确认机械臂安全，最后关闭相机。

### 6.4.1 首次求解失败后的重采覆盖方案（2026-12-21）

首次 session `20261221_122015` 的 25 组样本未通过质量门槛（详见 [问题记录 CAL-07](../PROBLEMS_AND_LESSONS.md)）：平移 RMS 8.76 mm、旋转 RMS 1.859°，五算法差 43.82 mm/6.296°。现场确认标定板用双面胶粘贴、每次停稳等待数秒；双面胶非刚性连接是首要怀疑，低倾角和旋转轴集中是放大因素。

在暂不能改用螺丝/刚性支架的条件下，再次采集按以下方案，目标是 **30–36 组有效样本**（启动时可用 `-p target_samples:=32`）：

| 组别 | 建议数量 | 姿态/位置要求 | 目的 |
| --- | --- | --- | --- |
| 中心基准 | 3 | 板完整居中，板面与相机光轴基本垂直（偏 5–10°）；分别放在约 0.60 / 0.75 / 0.90 m 三个距离 | 检查识别、重投影与基准位姿 |
| 平移覆盖 | 8–9 | 约 0.75 m 距离，图像内左/中/右 × 上/中/下九个位置；每个位置保持约 10–15° 小倾角 | 覆盖 x/y/z 平移和力臂 |
| 八方向倾斜 | 12–16 | 板面法线相对相机光轴倾斜 **25–45°**：上、下、左、右及四个斜向，每个方向至少 1–2 组；分布在不同位置和距离 | 强化平面 PnP 姿态约束，覆盖多旋转轴 |
| 多轴组合 | 6–8 | 在 30–45° 倾斜基础上叠加绕视轴旋转（手腕 roll 变化 ±20–30°），并交替位置和距离 | 打破旋转轴集中，约束 `T_base_camera` 全 6 自由度 |

执行要求：

1. 每组尽量让整块板完整进入画面（目标 `markers=35, corners=54`；站点配置已将 `min_charuco_corners` 提高到 `40`，低于 40 会被拒绝）；重投影尽量 `≤ 0.5 px`。
2. 等待时间不少于 2 秒，期间不碰机械臂和标定板，再按 Enter；按完等输出后再移动。
3. 优先转动腕部使机器人 `rx`、`ry`、`rz` 三个方向都有明显变化，不要只做同一方向的平移或只绕单轴转动。
4. 双面胶固定时，移动要缓慢，避免挤压、拉扯标定板；可在板和法兰/吸盘交界处画一条标记线，若发现错位立即停止并重贴。
5. 不混入旧 session；程序会自动在 `config/site/hand_eye_sessions/` 下新建时间戳目录。采完先 `q`，关闭拖动示教，再关闭相机。
6. 若覆盖达标后再次求解仍出现相近的 1–2°/cm 级残差，则应停止用双面胶方案继续重采，改用刚性支架后再标定；不得降低质量门槛强行写入 `hand_eye.yaml`。

#### 第二轮采集结果与修正（2026-12-21）

- 新 session `20261221_135615`：32 组有效样本，角点 46–54，最大 PnP 重投影 0.496 px；拒绝记录 21 次（多为角点不足 40，也有图像过期）。
- 求解结果：平移 RMS 4.56 mm、最大 8.56 mm **通过**；但旋转 RMS 1.867°、最大 3.851° 仍失败；五算法差 341.41 mm/51.118°，留一平移漂移 7.48 mm；仍未写入 `hand_eye.yaml`。
- 算法细分：PARK/HORAUD/DANIILIDIS 一致（`T_base_camera` 平移约 `[REDACTED] m`），TSAI 因旋转激励不足发散，算法间差异主要来自 TSAI。
- 实测板面倾角（`T_cam_board` 法线与光轴夹角）：**26/32 组小于 16°**，中位数 9.3°，仅 1 组达到 25°；上一轮仅为 17/25 小于 16°。
- 高倾角子集诊断：`tilt>=16°` 的 6 组旋转 RMS 0.534°/最大 0.666°；`tilt>=20°` 的 4 组 RMS 0.281°/最大 0.470°；倾角与残差相关系数约 -0.42。说明板面太接近正对相机、平面 PnP 姿态约束不足是主要放大因素。
- 采集工具修正：`hand_eye_collect` 增加实时打印板面倾角与距离，并新增 `min_board_tilt_deg` 参数（默认 0，不改变默认行为）；重采建议传 `-p min_board_tilt_deg:=20`，实际按 25–45° 采。

#### 第三轮采集结果（2026-12-21 14:14）

- session `20261221_141435`：32 组有效样本，角点 43–54，最大 PnP 重投影 0.585 px；板面倾角 25.6–46.2°（全部 ≥25°，中位数 37.0°）；拒绝记录 28 次（角点不足、图像过期及 1 次倾角 15.2° 被新门禁拒绝）。
- 求解（DANIILIDIS）：平移 RMS 4.63 mm **通过**、最大 10.16 mm（门槛 10 mm，差 0.16 mm）；旋转 RMS 0.880°（门槛 0.5°，仍未过）、最大 1.690°（门槛 1.0°）；五算法差 7.03 mm/0.598° **通过**；留一漂移 0.93 mm/0.135° **通过**；未写入 `hand_eye.yaml`。
- 诊断：去掉最差 1–3 个样本后旋转 RMS 仍 0.79–0.86°，非个别离群点；换 `SOLVEPNP_SQPNP`/`SOLVEPNP_IPPE` 后旋转 RMS 0.89°/0.92°，不是 PnP 求解器问题；扫描板平移尺度 0.98–1.02，最优仍在 1.0 附近，不像板尺寸比例错；残差与图像滞后、角点数、倾角无强相关；隐含 `T_flange_board` 随样本有约 0.8° RMS（最大 1.69°）的散布，误差轴多沿基座 Y 方向。
- 判断：采集姿态已基本正确，剩余误差最可能来自标定板/双面胶的柔性变形（或纸板翘曲、吸盘侧连接），而非采集角度或算法。下一步优先给标定板加刚性背板、改用薄型高剪切双面胶或尽量靠近法兰固定，再用相同 25–45° 方案复采。

### 6.5 第五步：离线求解和复核

关闭相机和机械臂连接后执行：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

$HOME/yolo_venv/bin/python -m fr_auto_stack_calibration.hand_eye_solve \
  --session config/site/hand_eye_sessions/<SESSION_TIMESTAMP> \
  --output config/site/hand_eye.yaml
```

先看求解报告的残差、五种算法一致性和留一/分组结果；项目负责人确认通过后，才把结果作为有效站点配置。

### 6.6 第六步：单独验证静态 TF（不打开相机和机械臂）

终端 A：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log

ros2 run fr_auto_stack_bringup hand_eye_tf_publisher --ros-args \
  -p site_config:=$PWD/config/site/hand_eye.yaml
```

终端 B：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame
```

预期：父子 frame 正确，平移与四元数和站点配置一致；`camera_color_optical_frame` 在该隔离域只有一个父节点。

### 6.7 第七步：`vision_node` 输出到 `base_link`

终端 A 启动带对齐深度的 RealSense，显式关闭驱动自带 TF：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log

ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true enable_depth:=true align_depth.enable:=true \
  rgb_camera.color_profile:=640x480x15 \
  depth_module.depth_profile:=640x480x15 \
  publish_tf:=false
```

终端 B 启动唯一站点静态 TF：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log

ros2 run fr_auto_stack_bringup hand_eye_tf_publisher --ros-args \
  -p site_config:=$PWD/config/site/hand_eye.yaml
```

终端 C 启动视觉节点：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log

TRAIN_DIR={{TRAINING_ROOT}}/carton_yolo26
ULTRALYTICS_SRC={{ULTRALYTICS_SRC}}
export PYTHONPATH="$ULTRALYTICS_SRC:$TRAIN_DIR/_deps${PYTHONPATH:+:$PYTHONPATH}"
export YOLO_CONFIG_DIR="$TRAIN_DIR/.yolo_config"

$HOME/yolo_venv/bin/python -m fr_auto_stack_vision.vision_node --ros-args \
  -p model_path:="$TRAIN_DIR/best.pt" \
  -p target_class:=carton \
  -p confidence_threshold:=0.6 \
  -p device:=auto \
  -p target_frame:=base_link \
  -p default_yaw_rad:=0.0 \
  -p detect_rate_hz:=2.0 \
  -p min_depth_m:=0.1 -p max_depth_m:=1.8 \
  -p publish_debug_image:=true
```

终端 D 观察输出：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

ros2 topic echo --once /vision/detected_objects \
  fr_auto_stack_interfaces/msg/DetectedObjectArray
```

## 7. 现场验收

### 7.1 标定数据与矩阵

- 有效样本不少于 `20` 张（目标 `25–30` 张），原始 session 已保存且未进入 Git。
- 标定板实体尺寸有实测记录，或由生成文件明确给出并已核对打印比例。
- 样本覆盖多个位置、距离和不同旋转轴，不是只绕单轴旋转。
- 五种算法结果一致，残差和留一/分组检查达到第 5.3 节门槛。
- `RᵀR ≈ I`、`det(R)=+1`，四元数为单位长度。
- 实际标定数值只存在于 `config/site/hand_eye.yaml`，仓库跟踪文件中没有现场矩阵。

### 7.2 `base_link` 坐标正确

- `/vision/detected_objects` 的数组 `header.frame_id` 和目标 `header.frame_id` 都是 `base_link`。
- 数组与目标时间戳相同，并随彩色图时间戳前进。
- 任取一条相机光学系下的反投影点，按站点矩阵手算 `p_base = R · p_camera + t`，结果与 `vision_node` 在 `base_link` 下发布的三维点一致（只允许浮点误差）。
- 箱顶 `z` 在 `base_link` 下对应现场真实高度；不包含吸盘长度 `0.188 m`。
- `default_yaw_rad=0.0` 时姿态为单位四元数 `(0, 0, 0, 1)`。
- `size.z` 仍为当前占位值 `0.100 m`，本步不改变目标尺寸语义。

### 7.3 静止、移动、空场景和退出

- 固定箱子和相机，采集至少 5 条连续 `base_link` 消息，记录 `x/y/z` 范围和帧间隔。
- 移动箱子并垫高，确认三维点随场景变化；保存至少 3 组前后数据。
- 拿走箱子时目标列表为空，不产生伪目标。
- 退出视觉节点、静态 TF 节点和 RealSense 后，检查无残留进程或节点。
- 此阶段未连接 Fairino，未启动 MoveIt、`ros2_control`，未发送运动命令。

## 8. 失败处理与回退

- 标定板识别不稳定或 PnP 误差超限：检查光线、反光、模糊、角点数量和板尺寸；不要通过删除大部分困难样本来“凑通过”。
- 五种算法差异大：优先检查旋转覆盖是否单一、标定板是否松动、机器人位姿来源是否为法兰位姿、`T_board_cam` 是否求逆正确。
- 残差大但旋转一致：检查板尺寸、相机内参、样本是否碰撞滑移和深度/标定板距离范围。
- 任何一项未达到门槛：不写 `config/site/hand_eye.yaml`，不发布静态 TF，重新采集。
- 标定过程中项目负责人决定停止：立即停止采集，安全退出拖动示教，当前 session 标记为未完成。

## 9. 离线工具实施与测试记录

2026-12-20 已完成以下离线实现，未连接机械臂、未启动 `ros2_control`/MoveIt、未发送运动命令：

- `fr_auto_stack_calibration`：刚体变换与矩阵校验、Charuco 配置/检测/PnP、站点配置校验、`arm_control --pose` 解析与常驻子进程客户端、session 原子读写、eye-to-hand 五算法求解、残差/覆盖/留一稳定性诊断、交互式采集工具（默认禁止连接，启用时需显式参数和终端 `YES` 确认）和离线求解 CLI；
- `fr_auto_stack_bringup`：站点 `hand_eye.yaml` 严格校验、旋转矩阵到单位四元数转换、`base_link → camera_color_optical_frame` 静态 TF 发布节点；
- 仓库只保留 `config/hand_eye_calibration.example.yaml` 和 `config/hand_eye.example.yaml`；现场配置目录 `config/site/` 被 `.gitignore` 忽略。

离线验证命令与结果：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  fr_auto_stack_calibration fr_auto_stack_bringup
source install/setup.bash
ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 \
  colcon test --packages-select fr_auto_stack_calibration fr_auto_stack_bringup
colcon test-result --verbose
```

实际结果：

- `fr_auto_stack_calibration`：`44 passed, 1 skipped`（跳过项是生成模板中待补版权头的版权检查）；
- 新增的拖动示教启动确认用例通过：即使收到 `READY`，只要没有明确看到“拖动示教已开启”确认，客户端也会拒绝继续；
- `fr_auto_stack_bringup`：`17 passed, 1 skipped`（同上）；
- 合计 `63 tests, 0 errors, 0 failures, 2 skipped`，普通终端构建/测试约 1.8 秒；
- 已用 `biaoding1.jpg` 离线复核标定板参数：`squares_x=7, squares_y=10, legacy_pattern=true` 时 marker=35、Charuco 角点=54；错误布局或关闭 legacy 时为 0 个角点；
- 已在隔离域做无硬件静态 TF 冒烟：发布节点读取示例配置并启动，`base_link -> camera_color_optical_frame` 可查询，退出无 `ExternalShutdownException` 堆栈；
- 已检查 `config/site/hand_eye_calibration.yaml`、`config/site/hand_eye.yaml` 和 session 目录都被 Git 忽略，仓库跟踪文件中无现场矩阵、IP、账号或绝对工具路径。

上述为离线实现阶段记录；后续现场采集与求解结果见第 10 节。

## 10. 实测记录

执行完成后填写；未保留的数据如实写“未记录”，不得编造。

### 三轮采集与求解汇总（2026-12-21）

采集质量：

| session | 有效/拒绝记录 | 角点数 | 最大重投影 | 板面相对相机倾角 |
| --- | --- | --- | --- | --- |
| `20261221_122015` | 25 / 23 | 21–54 | 0.433 px | 17/25 小于 16°，未做中位数统计 |
| `20261221_135615` | 32 / 21 | 46–54 | 0.496 px | 2.0–25.0°，中位数 9.3°，26/32 小于 16°，仅 1 组 ≥25° |
| `20261221_141435` | 32 / 28 | 43–54 | 0.585 px | 25.6–46.2°，中位数 37.0°，全部 ≥25°；1 次 15.2° 被倾角门禁拒绝 |

求解质量：

| session | 选用算法 | 平移 RMS / 最大 (mm) | 旋转 RMS / 最大 (°) | 五算法差 (mm / °) | 留一漂移 (mm / °) | 结论 |
| --- | --- | --- | --- | --- | --- | --- |
| `20261221_122015` | DANIILIDIS | 8.76 / 19.86 | 1.859 / 4.772 | 43.82 / 6.296 | 5.98 / 0.577 | 未过 |
| `20261221_135615` | PARK | 4.56 / 8.56 | 1.867 / 3.851 | 341.41 / 51.118（TSAI 因激励不足发散） | 7.48 / 0.909 | 未过 |
| `20261221_141435` | DANIILIDIS | 4.63 / 10.16 | 0.880 / 1.690 | 7.03 / 0.598 | 0.93 / 0.135 | 未过（平移最大、旋转 RMS、旋转最大 3 项） |

第三轮诊断：去掉最差 1–3 个样本后旋转 RMS 仍 0.79–0.86°；换 `SQPNP`/`IPPE` 后旋转 RMS 0.89°/0.92°；标定板平移尺度因子扫描 0.98–1.02，最优仍在 1.0 附近；残差与图像滞后、角点数、倾角无强相关；隐含 `T_flange_board` 随姿态散布约 0.8° RMS、最大 1.69°。采集姿态已基本正确，剩余误差最可能来自双面胶/纸板柔性或翘曲。

数据写入与临时接受：按用户 2026-12-21 决定（D-037），第三轮最佳解已写入被 `.gitignore` 忽略的 `config/site/hand_eye.yaml`；元数据显式保留 `quality_passed: false`、`acceptance_status: provisional_accepted_by_owner`、`failed_checks`（`translation_max`、`rotation_rms`、`rotation_max`）和 `known_issues`。该配置按临时标定使用，不作为原精度门槛通过的证据；后续条件具备时用刚性背板/薄型高剪切胶或刚性支架重新采集并替换。

静态 TF 离线冒烟（2026-12-21，不连接机械臂和相机）：用 `hand_eye_tf_publisher` 加载 `config/site/hand_eye.yaml`，在隔离域 87 中用 `tf2_echo base_link camera_color_optical_frame` 查到 `Translation [REDACTED] m`、`Quaternion (xyzw) [REDACTED]`，与站点配置一致，发布节点退出正常。

2026-12-21 真实相机 `base_link` 链路部分验收：

- 构建接口、启动、标定和视觉包成功；修正视觉包中文行内注释和模块 docstring 的 flake8/pep257 格式问题后，`colcon test` 合计 `88 tests, 0 errors, 0 failures, 3 skipped`（跳过项为生成模板的版权头占位检查）。
- 隔离域 87 启动真实 RealSense（彩色+对齐深度、640×480×15、`publish_tf:=false`）、`hand_eye_tf_publisher`（加载 `config/site/hand_eye.yaml`）和 `vision_node`（`model_path=carton_yolo26/best.pt`、`target_frame:=base_link`、`detect_rate_hz=2.0`）；未连接 Fairino，未启动 MoveIt/`ros2_control`。
- 静态 TF 查询返回平移 `[REDACTED] m`、四元数 `[REDACTED]`（xyzw），旋转行列式 `1.0000000000000007`。
- 固定纸箱时连续 12 秒采集 14 条非空消息；数组及对象 Header 均为 `base_link`，类别 `carton`，姿态均为单位四元数。独立读取同一时间戳彩色图/对齐深度图并离线检测：置信度 `0.9857137` 与发布值一致，像素中心 `(213.215, 367.624)`、深度 `0.974000 m`、`p_camera_optical=[REDACTED] m`；用站点配置手算 `p_base=[REDACTED] m`，与节点发布值误差 `2.72e-16 m`。
- 主纸箱（最高置信度目标）14 条样本的坐标范围：x `0.515162–0.516072 m`（跨度 `0.91 mm`）、y `-0.671250–-0.670142 m`（跨度 `1.11 mm`）、z `0.317841–0.321849 m`（跨度 `4.01 mm`）；置信度 `0.9858–0.9878`；唯一时间戳间隔 `0.2–1.60 s`。
- 当时现场画面左侧边缘仍有第二只局部纸箱，14 条中 13 条数组同时发布 2 个 `carton`（第二只约 `0.68–0.79`）；因此当时未把严格单箱和空场景记为通过，后续清场复测见本节末尾。
- 代码检查确认 `fr_auto_stack_vision`/`calibration`/`bringup` 没有 `0.188` 吸盘偏置；发布姿态为单位四元数 `(0,0,0,1)`，`size.z=0.100 m`。
- 退出检查：三个节点正常 Ctrl-C 退出；确认 `realsense2_camera`、`vision_node`、`hand_eye_tf_publisher`、`rqt_image_view`、`move_group`、`ros2_control` 无残留进程，`/dev/video*` 无占用，GPU 显存恢复至 `72 MiB`。

清场后复测（2026-12-21，`confidence_threshold=0.9`）：项目负责人移走左侧纸箱后，在同一隔离域启动相机、静态 TF 和视觉节点。连续采到 10 条唯一时间戳消息，`DetectedObjectArray.objects` 长度全部为 1；所有数组和对象 Header 均为 `base_link`，唯一类别为 `carton`，置信度 `0.9833–0.9894`，姿态为单位四元数 `(0,0,0,1)`，`size.z=0.100 m`。代码路径仍未叠加吸盘偏置；后续移位/垫高与拿走纸箱空场景继续按本步验收。

最终三组坐标与空场景（2026-12-21，`confidence_threshold=0.9`，均未连接 Fairino）：

1. 单箱基线（地面右侧，10 条单目标消息）：均值约 `([REDACTED]) m`，x/y/z 跨度 `7.76/3.72/21.15 mm`，置信度 `0.9833–0.9894`。
2. 垫高约 7 cm（移到台面并垫高，16 条单目标消息）：均值 `([REDACTED]) m`，x/y/z 跨度 `0.44/0.59/1.00 mm`，置信度 `0.9335–0.9643`。
3. 直接放台面（同位置直接放台面，16 条单目标消息）：均值 `([REDACTED]) m`，x/y/z 跨度 `1.19/3.89/13.98 mm`，置信度 `0.9868–0.9876`。相对垫高时 `z` 下降 `67.25 mm`（约 6.7 cm），与约 7 cm 垫高一致。
4. 拿走纸箱空场景：11 条消息全部 `objects=[]`，数组 `frame_id=base_link`，无对象、无伪目标；调试图确认画面无纸箱。
5. 退出检查：vision、静态 TF、RealSense 均正常退出；`pgrep` 无相关残留进程，`/dev/video*` 无占用，GPU 显存恢复 `72 MiB`。

| 验收记录 | 实测值 |
| --- | --- |
| 标定板实体尺寸与安装方式 | `DICT_5X5_100`，`(7, 10)`，`legacy_pattern=true`，`square_length=0.0240 m`，`marker_length=0.0173 m`（沿用确认值）；三轮均为双面胶粘贴，非刚性固定 |
| 现场安全确认与拖动示教授权 | 项目负责人现场确认后采集三轮；采集程序按大写 `YES` 交互确认启动 `arm_control --server --dragteach` 并读取法兰位姿 |
| session 路径与有效样本数 | `config/site/hand_eye_sessions/20261221_122015`（25）、`20261221_135615`（32）、`20261221_141435`（32） |
| PnP 重投影误差摘要 | 三轮最大分别为 0.433、0.496、0.585 px |
| 样本位置/旋转覆盖摘要 | 见上表；第三轮全部板面倾角 25.6–46.2°，中位数 37.0° |
| 五种算法平移/旋转一致性 | 第三轮 7.03 mm/0.598° 通过；第二轮 TSAI 发散导致 341.41 mm/51.118° |
| 样本手眼残差 RMS 与最大值 | 第三轮 平移 4.63 mm/10.16 mm，旋转 0.880°/1.690°；仅平移 RMS 与算法/留一通过 |
| 留一/分组重算漂移 | 第三轮 平移 0.93 mm、旋转 0.135°（通过） |
| `hand_eye.yaml` 忽略检查 | 已写入 `config/site/hand_eye.yaml`，`git check-ignore` 确认被 `.gitignore:32 config/site/` 忽略；`metadata.quality_passed=false`，按用户决定临时接受 |
| 静态 TF 的 frame、平移、四元数 | 离线冒烟通过：`base_link → camera_color_optical_frame`，平移 `[REDACTED] m`，四元数 `[REDACTED]`（xyzw）；未连接机械臂/相机 |
| `/vision/detected_objects` 的 frame_id、时间戳 | 通过（`confidence_threshold=0.9`）：清场后 10/10、垫高后 16/16、台面 16/16 条消息均为单目标，数组和对象 Header 均为 `base_link`；空场景 11/11 条 `objects=[]` |
| 静止 ≥5 条的 `base_link` x/y/z 范围 | 通过：单箱基线 10 条 x/y/z 跨度 `7.76/3.72/21.15 mm`；垫高 16 条 `0.44/0.59/1.00 mm`；台面 16 条 `1.19/3.89/13.98 mm`；置信度分别 `0.9833–0.9894`、`0.9335–0.9643`、`0.9868–0.9876` |
| 移动/垫高前后三维点 | 通过：垫高均值 `([REDACTED]) m`，直接台面均值 `([REDACTED]) m`，`z` 下降 `67.25 mm`（约 6.7 cm），与约 7 cm 垫高一致；共保存 3 组非空坐标数据 |
| 手算点与 TF 输出一致性 | 通过：同帧彩色/深度独立手算 `[REDACTED] m`，与发布值误差 `2.72e-16 m`；离线检测置信度与发布值一致 |
| 吸盘偏置、yaw、尺寸检查 | 代码与消息检查通过：视觉/标定/启动包无 `0.188` 常量，姿态为单位四元数，`size.z=0.100 m` |
| 空场景与退出检查 | 通过：拿走纸箱后 11 条消息全部 `objects=[]`，无伪目标；节点正常退出，无残余进程/设备占用，GPU 恢复 `72 MiB` |
| 无真机运动确认 | 采集程序只读取 `arm_control --pose`，未包含运动命令；三轮采集未发送机械臂运动命令 |

## 验收标准

- 旧标定已明确作废且未用于当前工位。
- 实体标定板参数确认，重新采集至少 20 个多样有效样本。
- 新 `T_base_camera` 通过方向、矩阵合法性、多算法一致性和残差检查。
- 站点配置是唯一有效手眼数据源，实际矩阵不入库。
- `base_link → camera_color_optical_frame` 静态 TF 正确，且相机光学 frame 只有一个父节点。
- `vision_node` 以 `target_frame:=base_link` 输出合法单箱消息，时间戳、坐标和姿态语义正确。
- 视觉输出不包含 `0.188 m` 吸盘偏置，未改动检测模型和接口。
- 采集阶段只由人工拖动/示教，程序未发送运动命令；最终验证阶段不连接 Fairino。

## 本阶段学习点

- 为什么机械臂或相机移动后，旧手眼变换必须整体作废而不是小幅修正。
- eye-to-hand 与 eye-in-hand 的方程区别，以及为什么需要把 `T_cam_board` 求逆。
- `base_link → camera_color_optical_frame` 静态 TF 的方向和旋转矩阵/四元数关系。
- 旋转覆盖为什么比“多按几次采集”更重要，以及如何用残差和不同算法交叉验证标定质量。
- “上使能 + 拖动示教”的真实含义和安全边界，以及采集程序不发送运动命令不等于对机械臂毫无状态影响。
- 标定结果为什么必须与检测算法、吸盘工具偏置和源码分离，并放在不入库的站点配置中。
