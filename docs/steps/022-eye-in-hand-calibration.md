# 步骤 022：Eye-in-hand 手眼标定文档与离线工具

> 所属阶段：阶段 2（感知与标定）
> 状态：已完成（2026-12-30 按完全版定稿：正式真机多轮 8/8 验证通过；以下保留第二轮 45 组离线求解与当时临时接受的历史记录）
> 前置条件：步骤 020 已确认 D435 安装在机械臂末端支架，随法兰运动
> 安全级别：离线代码与合成测试不接触硬件；现场采集只读取法兰位姿，不发送机械臂运动命令
> 最近更新：2026-12-21

## 1. 本步骤目标

当前相机安装在机械臂末端，随机械臂一起运动，属于 **eye-in-hand（眼在手上）**。
本步骤要重新建立一套独立的 eye-in-hand 标定链路，求解：

```text
T_flange_camera = 相机相对机械臂法兰的固定变换
```

它回答的问题是：

```text
相机坐标系中的点 p_camera
→ 先变换到法兰坐标系
→ 再通过机器人运动学得到法兰在 base_link 下的位姿
→ 最终得到 base_link 下的三维点
```

本步骤只交付：

1. 一份可照着执行的 eye-in-hand 标定文档；
2. 标定包内的新采集工具 `eye_in_hand_collect`；
3. 标定包内的新离线求解工具 `eye_in_hand_solve`；
4. 合成数据单元测试，验证坐标方向和求解公式；
5. 真机采集时使用的站点配置模板与现场配置路径约定。

真机采集、求解和验收记录在本步骤后文继续回填。只有现场样本求解通过质量门槛后，
才写入 `config/site/eye_in_hand.yaml`。

## 2. 为什么不能沿用旧的 eye-to-hand 标定

旧步骤 016 的配置是：

```text
相机固定在外部支架
标定板固定在机械臂末端
求解 T_base_camera
```

对应输出是 `config/site/hand_eye.yaml` 和静态 TF：

```text
base_link → camera_color_optical_frame
```

现在相机已经安装到机械臂末端，标定板要固定在外部静止位置，二者关系完全反过来：

```text
相机随机械臂运动
标定板固定在外部
求解 T_flange_camera
```

因此：

- 旧 `hand_eye_collect.py`、`hand_eye_solve.py`、`solver.py`、`session_io.py` 保留，不删除；
- 旧 `config/site/hand_eye.yaml` 保留为历史记录，不改写、不冒充新结果；
- 新增一套独立的 eye-in-hand session 类型、采集工具和求解工具；
- 新结果写入 `config/site/eye_in_hand.yaml`；
- 后续静态 TF 应发布 `flange → camera_color_optical_frame`，不再发布
  `base_link → camera_color_optical_frame`。

## 3. 坐标系约定

### 3.1 使用的 frame 名称

当前 FR5 URDF 中法兰链接名是 `flange`，控制器 `arm_control --pose` 读取的是
`GetActualToolFlangePose`，即法兰安装面位姿。因此本步骤统一使用：

| 坐标系 | 含义 | 来源 |
| --- | --- | --- |
| `base_link` | 机械臂基座坐标系 | 机器人运动学 / URDF |
| `flange` | 机械臂法兰安装面坐标系 | 控制器 `GetActualToolFlangePose` |
| `camera_color_optical_frame` | 彩色相机光学坐标系，`x` 向右、`y` 向下、`z` 沿光轴向前 | RealSense 驱动 |

旧的 `tool0` 是泛称；当前代码和 URDF 使用 `flange`，本步骤不再混用两个名字。

### 3.2 数学关系

对第 `i` 组样本：

```text
T_base_flange_i：控制器读取的法兰在 base_link 下的位姿
T_cam_board_i：相机通过 Charuco PnP 得到的标定板在相机下的位姿
T_flange_camera：待求的相机相对法兰固定变换
T_base_board：固定在外部、采集过程中不变的标定板位姿
```

每组样本必须满足：

```text
T_base_flange_i · T_flange_camera · T_cam_board_i = T_base_board
```

OpenCV `cv2.calibrateHandEye` 的输入输出对应关系必须固定为：

```text
R_gripper2base = R_base_flange_i
t_gripper2base = t_base_flange_i
R_target2cam   = R_cam_board_i
t_target2cam   = t_cam_board_i

输出：
R_cam2gripper  = R_flange_camera
t_cam2gripper  = t_flange_camera
```

注意：eye-in-hand 直接使用 `T_cam_board`，不能再像旧 eye-to-hand 求解器那样把它求逆。
合成数据单元测试会显式验证这一方向，避免把平移、旋转或求逆方向写反。

## 4. 标定板与固定方式

### 4.1 当前标定板参数

继续使用当前已实测的 Charuco 板：

```yaml
dictionary: DICT_5X5_100
squares_x: 7
squares_y: 10
square_length_m: 0.0240
marker_length_m: 0.0173
min_charuco_corners: 20
max_reprojection_error_px: 1.0
legacy_pattern: true
```

说明：

- 纸张印字是 `10 × 7`，OpenCV 构造顺序是 `(squaresX=7, squaresY=10)`；
- 当前板必须设置 `legacy_pattern=true`，否则能识别 marker 但 Charuco 角点为 0；
- `0.0240 m` 和 `0.0173 m` 是当前板实测值；更换或重新打印标定板后必须重新测量并更新站点配置。

### 4.2 固定位置

eye-in-hand 采集时，**标定板固定在外部，机械臂带着相机运动**：

1. 将标定板放在机械臂工作空间内、相机容易从多个方向看到的位置；
2. 用硬质平板、夹具或支架固定标定板，采集过程中板面不能移动、弯曲或转动；
3. 标定板不能固定在机械臂本体、夹爪或相机支架上；
4. 板面尽量平整，不要用会翘边的单面胶带固定纸张；
5. 板面避免强反光、阴影遮挡和褶皱；
6. 相机支架、线缆和夹爪在运动过程中不能碰板或拉扯；
7. 夹爪处于安全状态，标定板与夹爪、机械臂保持足够间距。

标定板朝向只需让相机在多个姿态下都能完整看到即可，不要求与机械臂基座平行。

## 5. 采集前准备

### 5.1 站点配置

仓库只保留模板，现场路径和 IP 写入被 `.gitignore` 忽略的站点目录：

```bash
cd {{REPO_ROOT}}
cp config/eye_in_hand_calibration.example.yaml \
  config/site/eye_in_hand_calibration.yaml
```

在 `config/site/eye_in_hand_calibration.yaml` 中填写：

```yaml
robot:
  arm_control_command: {{LEGACY_SDK_ROOT}}/02_summer_camp_task/summer_camp_task/arm_control/run_arm_control.sh
  arm_ip: '192.0.2.2'
```

标定板和相机话题参数已经按当前硬件写好。站点文件不要提交到 Git。

### 5.2 编译与离线测试

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select fr_auto_stack_calibration
source install/setup.bash
colcon test --packages-select fr_auto_stack_calibration
colcon test-result --verbose
```

这一步只运行合成数据和代码风格检查，不连接相机和机械臂。

### 5.3 启动相机

终端 A：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log
mkdir -p "$ROS_LOG_DIR"

ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true \
  enable_depth:=false \
  rgb_camera.color_profile:=640x480x15 \
  publish_tf:=false
```

本步骤只需要彩色图和 `CameraInfo`，不需要深度流，也不需要发布相机 TF。

### 5.4 先做无机械臂预览

终端 B：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log

ros2 run fr_auto_stack_calibration eye_in_hand_collect \
  --ros-args \
  -p site_config:=$PWD/config/site/eye_in_hand_calibration.yaml
```

默认 `allow_robot_connection=false`：

- 不启动 `arm_control`；
- 不连接机械臂；
- 不保存样本；
- 按 Enter 只预览当前标定板检测结果；
- 按 `s` 查看状态；
- 按 `q` 退出。

预览时应看到：

- 彩色图 `frame_id=camera_color_optical_frame`；
- 标定板 marker、Charuco 角点数和重投影误差；
- 板面倾角和距离；
- 角点数量足够且重投影误差不超过 `1.0 px`。

## 6. 现场采集流程

### 6.1 安全确认

启动采集前必须由项目负责人确认：

- 机械臂周围清场，人员和线缆避开运动范围；
- 急停按钮可触及；
- 标定板已刚性固定，不会在拖动过程中移动；
- 相机支架、相机线和夹爪线缆不会缠绕；
- 夹爪为空载，且不会碰到标定板；
- 机械臂处于允许人工拖动示教的安全状态。

采集程序本身不发送任何机械臂运动命令，只读取法兰位姿。
但旧 `arm_control` 启动时会切换自动模式、上使能并开启拖动示教，
因此仍然必须在现场确认后执行。

### 6.2 启动采集

终端 B 中运行：

```bash
ros2 run fr_auto_stack_calibration eye_in_hand_collect \
  --ros-args \
  -p site_config:=$PWD/config/site/eye_in_hand_calibration.yaml \
  -p allow_robot_connection:=true \
  -p target_samples:=30 \
  -p min_board_tilt_deg:=15
```

程序会先显示即将执行的 `arm_control` 命令，并要求输入 `YES` 才继续。
连接成功后，按人工拖动示教方式移动机械臂；每到一个新姿态，停稳后按 Enter 采集。

### 6.3 采集姿态要求

建议采集 **25–30 组有效样本**，少于 20 组不能通过门槛。姿态要覆盖：

1. **位置覆盖**：标定板分别位于画面中央、偏左、偏右、偏上、偏下；
2. **距离覆盖**：相机到标定板约在 `0.35–0.70 m` 内有明显变化；
3. **姿态覆盖**：绕至少两个不同轴倾斜相机，不能只绕一个轴转；
4. **相对旋转**：至少部分样本相对姿态变化大于 `30°`；
5. **板面倾角**：建议相对相机光轴倾斜 `15–45°`，避免所有样本都正对相机；
6. **完整入镜**：标定板四个边和全部角点都在画面内，留有边距；
7. **停稳再采**：按 Enter 前让机械臂停稳，避免图像与法兰位姿不同步；
8. **不要重复位姿**：程序会拒绝与已有样本几乎完全相同的机器人位姿。

如果程序提示：

- `Charuco 角点不足`：让标定板完整入镜，避免反光和遮挡；
- `重投影误差超过`：检查板面是否弯曲、图像是否模糊、标定板参数是否填错；
- `标定板倾角小于要求`：改变相机/机械臂姿态，让板面相对光轴更倾斜；
- `机械臂未停稳`：等机械臂完全静止后重新按 Enter；
- `该机器人位姿与已有样本几乎相同`：换一个明显不同的位置或姿态。

采集结束后按 `q` 退出。程序会关闭 `arm_control` 子进程，但**不会自动退出拖动示教或下使能**，
必须人工通过示教器/Web 面板恢复安全状态。

## 7. 离线求解与质量门槛

### 7.1 求解命令

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run fr_auto_stack_calibration eye_in_hand_solve \
  --session config/site/eye_in_hand_sessions/<SESSION_TIMESTAMP> \
  --output config/site/eye_in_hand.yaml
```

也可以使用模块方式：

```bash
python3 -m fr_auto_stack_calibration.eye_in_hand_solve \
  --session config/site/eye_in_hand_sessions/<SESSION_TIMESTAMP> \
  --output config/site/eye_in_hand.yaml
```

### 7.2 求解器做什么

1. 读取 `session.json`，确认 `calibration_type=eye_in_hand`；
2. 对 TSAI、PARK、HORAUD、DANIILIDIS、ANDREFF 五种 OpenCV 方法分别求解
   `T_flange_camera`；
3. 对每组样本重建固定板位姿：

   ```text
   T_base_board_i = T_base_flange_i · T_flange_camera · T_cam_board_i
   ```

4. 计算所有重建板位姿相对平均板位姿的平移和旋转残差；
5. 比较五种算法结果之间的一致性；
6. 对选定算法做留一重算（每次去掉一个样本），统计结果漂移；
7. 检查机械臂运动覆盖是否足够，避免只平移或只绕单轴旋转；
8. 检查全部通过后才原子写入 `config/site/eye_in_hand.yaml`。

### 7.3 初始质量门槛

以下门槛作为第一版验收基线，后续可根据现场结果记录调整原因：

| 检查 | 门槛 |
| --- | --- |
| 有效样本数 | 至少 `20` |
| 最大 PnP 重投影误差 | `≤ 1.0 px` |
| 重建板平移残差 RMS | `≤ 5.0 mm` |
| 重建板平移残差最大 | `≤ 10.0 mm` |
| 重建板旋转残差 RMS | `≤ 0.5°` |
| 重建板旋转残差最大 | `≤ 1.0°` |
| 五算法最大平移差 | `≤ 10.0 mm` |
| 五算法最大旋转差 | `≤ 1.0°` |
| 留一重算平移漂移 | `≤ 5.0 mm` |
| 留一重算旋转漂移 | `≤ 1.0°` |
| 最大相对旋转 | `≥ 30°` |
| 旋转轴多样性（第二特征值占比） | `≥ 0.05` |

如果任何一项失败：

- 程序返回非零退出码；
- 不写入或覆盖 `config/site/eye_in_hand.yaml`；
- 终端打印失败项，按提示补采或重新检查标定板固定。

## 8. 输出配置格式

通过后写入的 `config/site/eye_in_hand.yaml` 结构：

```yaml
parent_frame: flange
child_frame: camera_color_optical_frame
translation_m: [x, y, z]
rotation_matrix:
  - [r00, r01, r02]
  - [r10, r11, r12]
  - [r20, r21, r22]
metadata:
  calibration_type: eye_in_hand
  method: ...
  sample_count: ...
  quality_passed: true
  ...
```

语义是：

```text
p_flange = R · p_camera + t
```

即 `translation_m` 和 `rotation_matrix` 描述 `flange` 坐标系下的
`camera_color_optical_frame` 位姿。

## 9. 本步骤不做什么

- 不删除或修改旧 eye-to-hand 的采集、求解、session 和 `hand_eye.yaml`；
- 不把旧 `hand_eye.yaml` 改名成 `eye_in_hand.yaml`；
- 不在本步骤发布最终 TF 树；
- 不连接 Fairino 或发送机械臂运动命令；
- 不修改夹爪 DO 映射、旧 `arm_control` 或视觉模型；
- 不把现场标定结果、session 图片或 IP 配置提交 Git。

## 10. 后续步骤

本步骤完成后，下一步进入 TF 与工具链改造：

1. 在 `fr_auto_stack_bringup` 中读取 `config/site/eye_in_hand.yaml`；
2. 发布静态 TF `flange → camera_color_optical_frame`；
3. 由机器人状态提供 `base_link → ... → flange` 动态 TF；
4. 验证 `base_link → camera_color_optical_frame` 的完整 TF 链；
5. 再处理 `flange → gripper_tcp` 与夹爪任务。

## 11. 实际执行记录

### 11.1 离线实现（2026-12-21）

新增文件：

```text
src/fr_auto_stack_calibration/fr_auto_stack_calibration/
├── eye_in_hand_session.py
├── eye_in_hand_collect.py
├── eye_in_hand_solver.py
└── eye_in_hand_solve.py

src/fr_auto_stack_calibration/test/
└── test_eye_in_hand_calibration.py

config/
├── eye_in_hand_calibration.example.yaml
└── eye_in_hand.example.yaml
```

新增命令行入口：

```text
fr_auto_stack_calibration eye_in_hand_collect
fr_auto_stack_calibration eye_in_hand_solve
```

旧的 eye-to-hand 文件 `hand_eye_collect.py`、`hand_eye_solve.py`、`solver.py`、
`session_io.py` 和旧站点配置 `config/site/hand_eye.yaml` 均未修改或删除。

### 11.2 离线测试结果

执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select fr_auto_stack_calibration
colcon test --packages-select fr_auto_stack_calibration
colcon test-result --verbose
```

结果：

- 构建成功；
- `colcon test`：`126 tests, 0 errors, 0 failures, 4 skipped`；
- 新增的 10 项 eye-in-hand 测试全部通过；
- 合成数据中 TSAI、PARK、HORAUD、DANIILIDIS、ANDREFF 五种方法均恢复出
  `T_flange_camera`，与真值误差小于 `1e-8`；
- 测试验证了固定板方程
  `T_base_flange · T_flange_camera · T_cam_board = T_base_board`；
- 测试验证了旧 session 缺少 `calibration_type=eye_in_hand` 时会被拒绝；
- 测试验证了样本不足或质量门槛失败时不会写入 `eye_in_hand.yaml`；
- `ros2 pkg executables fr_auto_stack_calibration` 可看到
  `eye_in_hand_collect` 和 `eye_in_hand_solve`。

另执行了一次无相机、无机械臂的预览模式启动检查，节点正常初始化并等待终端输入，
未连接相机、未启动 `arm_control`、未访问 Fairino。

### 11.3 首轮现场采集（2026-12-21）

session 目录：

```text
config/site/eye_in_hand_sessions/20261221_185458/
```

采集结果：

- 有效样本 `30` 组，拒绝记录 `30` 次；
- `calibration_type=eye_in_hand`；
- `parent_frame=flange`，`child_frame=camera_color_optical_frame`；
- PnP 重投影误差最小 `0.205 px`、中位数 `0.546 px`、最大 `0.918 px`；
- Charuco 角点数 `42–54`，marker 数 `30–35`；
- 板面倾角 `17.9°–41.6°`，距离约 `250–583 mm`；
- 拒绝原因主要是重投影误差超过 `1.0 px`、图像过期和少量倾角不足。

离线求解结果：

```text
有效样本数: 30
选定算法: DANIILIDIS
重建板残差: 平移 RMS 4.33 mm / 最大 11.31 mm；
            旋转 RMS 0.766° / 最大 1.463°
算法间差异: 平移 46.79 mm，旋转 0.123°
留一重算漂移: 平移 0.77 mm，旋转 0.120°
运动覆盖: 平移跨度 [REDACTED] m；
          最大相对旋转 92.0°；
          轴分布 [REDACTED]
```

失败项：

- `translation_max`：11.31 mm 超过 10.00 mm；
- `rotation_rms`：0.766° 超过 0.500°；
- `rotation_max`：1.463° 超过 1.000°；
- `method_translation_spread`：46.79 mm 超过 10.00 mm。

由于未达到质量门槛，求解器按设计拒绝写入 `config/site/eye_in_hand.yaml`。

### 11.4 首轮失败诊断

逐算法结果：

| 算法 | 平移 `t`（m） | 重建板平移 RMS / 最大 | 重建板旋转 RMS / 最大 |
| --- | --- | --- | --- |
| TSAI | `[REDACTED]` | 4.34 / 11.21 mm | 0.764 / 1.461° |
| PARK | `[REDACTED]` | 4.33 / 11.18 mm | 0.764 / 1.459° |
| HORAUD | `[REDACTED]` | 4.34 / 11.18 mm | 0.764 / 1.457° |
| DANIILIDIS | `[REDACTED]` | 4.33 / 11.31 mm | 0.766 / 1.463° |
| ANDREFF | `[REDACTED]` | 24.08 / 37.73 mm | 0.765 / 1.460° |

诊断结论：

1. **ANDREFF 是明显的算法离群项**：另外四种算法互相只差约
   `1.37 mm / 0.12°`，而 ANDREFF 平移偏离约 `46.8 mm`；
2. **不是 OpenCV 平面 PnP 标志问题**：改用 `SQPNP` 后残差几乎不变，
   `EPNP` 和 `IPPE` 更差；
3. **不是相机内参/畸变模型问题**：用同一批图重新做相机标定后再做手眼，
   旋转残差仍约 `0.80°`，没有改善；
4. **不是标定板尺寸缩放问题**：按实测 `24.1 cm / 16.7 cm` 的各向异性缩放板模型后，
   旋转残差仍约 `0.79°`；
5. **数据覆盖和稳定性本身很好**：最大相对旋转 `92°`、旋转轴分布
   `[REDACTED]`、留一平移漂移仅 `0.77 mm`；
6. 剩余的约 `0.76°` 旋转残差随机分布在样本之间，最可能来自
   **相机支架/夹爪转接板的机械柔性、标定板支座轻微晃动或机器人负载下的结构变形**，
   而不是求解公式或 PnP 参数。

当前状态：已按 11.6 的负责人决定写入临时配置 `config/site/eye_in_hand.yaml`
（`quality_passed: false`、`acceptance_status: provisional_accepted_by_owner`），
这不代表首轮结果通过了质量门槛。
下一步建议先检查并加强相机支架和标定板支座的刚性，再复采一轮；
若暂时无法加强，也可以把本轮作为“临时版本”记录失败项后人工决定是否接受，
但不能把临时版本标成质量通过。

### 11.5 项目负责人决定（2026-12-21）

- 暂停继续采集，暂不为了通过门槛而修改验收标准；
- 保留首轮 session：
  `config/site/eye_in_hand_sessions/20261221_185458/`；
- 本轮结果作为诊断数据和后续复采对照，**不写入**
  `config/site/eye_in_hand.yaml`；
- `config/site/eye_in_hand.yaml` 当前不存在，后续 TF/视觉链路不得把本轮结果
  当作已验收外参使用；
- 恢复标定前先解决标定板支座或相机支架的刚性/稳定性问题，再按本文件第 6 节复采；
- 若后续项目进度需要临时使用本轮结果，必须单独记录为临时接受，
  保留 `quality_passed: false` 和失败项，不能覆盖本记录。

### 11.6 临时接受决定与写入记录（2026-12-21）

项目负责人决定：**第一版先按首轮结果临时推进**，不修改质量门槛，
也不把结果伪造成通过。已执行：

```bash
PYTHONPATH="$PWD/src/fr_auto_stack_calibration${PYTHONPATH:+:$PYTHONPATH}" \
  /usr/bin/python3 -m fr_auto_stack_calibration.eye_in_hand_solve \
  --session config/site/eye_in_hand_sessions/20261221_185458 \
  --output config/site/eye_in_hand.yaml \
  --accept-provisional
```

写入内容摘要：

- `parent_frame: flange`、`child_frame: camera_color_optical_frame`；
- 算法 `DANIILIDIS`，样本数 `30`；
- `translation_m: [REDACTED]`；
- `metadata.quality_passed: false`；
- `metadata.acceptance_status: provisional_accepted_by_owner`；
- `metadata.provisional: true`；
- `metadata.known_failed_checks`：
  `translation_max`、`rotation_rms`、`rotation_max`、`method_translation_spread`；
- `metadata.known_issues` 保留四条失败原因原文；
- 配置文件已被 `.gitignore` 的 `config/site/` 规则忽略，不提交 Git。

使用边界：该外参只作为第一版低速、低风险验证的临时版本；
正式精度验收和公开版本发布前，仍需按第 6 节重新采集并通过全部门槛。

### 11.7 第二轮复采与最终临时接受（2026-12-21）

首轮临时配置保留后，项目负责人重新组织了第二轮采集：

```text
session：config/site/eye_in_hand_sessions/20261221_210813/
有效样本：45 组
拒绝记录：49 次
PnP 重投影误差：0.302–0.946 px
标定板倾角：17.6°–44.3°
标定板距离：215–502 mm
```

严格求解（不带 `--accept-provisional`）结果：

- 选定算法：`TSAI`；
- 重建板平移残差 RMS `3.87 mm` / 最大 `8.76 mm`（通过）；
- 重建板旋转残差 RMS `0.812°` / 最大 `2.772°`（未通过）；
- 五算法最大平移差 `27.33 mm`（未通过，主要来自 ANDREFF 离群）；
- 五算法最大旋转差 `0.073°`（通过）；
- 留一重算漂移 `0.77 mm / 0.067°`（通过）；
- 运动覆盖最大相对旋转 `105.7°`，轴分布 `[REDACTED]`（通过）。

失败项仍然为：

```text
rotation_rms
rotation_max
method_translation_spread
```

逐样本检查发现 `sample_0000`（旋转 `2.772°`、平移 `8.76 mm`）和
`sample_0013`（旋转 `1.599°`、平移 `6.37 mm`）是明显离群点，但去掉后
旋转残差仍有 `RMS 0.667° / 最大 1.35°`，说明还存在系统性旋转误差，
不是简单删样本可以解决。

项目负责人决定：**停止继续标定，按第二轮结果写入并作为后续第一版使用**。
已执行：

```bash
cd {{REPO_ROOT}}
PYTHONPATH="$PWD/src/fr_auto_stack_calibration${PYTHONPATH:+:$PYTHONPATH}" \
  /usr/bin/python3 -m fr_auto_stack_calibration.eye_in_hand_solve \
  --session config/site/eye_in_hand_sessions/20261221_210813 \
  --output config/site/eye_in_hand.yaml \
  --accept-provisional
```

当前写入的 `config/site/eye_in_hand.yaml` 摘要：

- `parent_frame: flange`、`child_frame: camera_color_optical_frame`；
- 算法 `TSAI`，样本数 `45`；
- `translation_m: [REDACTED]`；
- `metadata.quality_passed: false`；
- `metadata.acceptance_status: provisional_accepted_by_owner`；
- `metadata.provisional: true`；
- `metadata.known_failed_checks`：
  `rotation_rms`、`rotation_max`、`method_translation_spread`；
- `metadata.known_issues` 保留三条失败原因；
- `metadata.source_session` 指向 `config/site/eye_in_hand_sessions/20261221_210813`；
- 首轮 session `20261221_185458` 保留作历史对照，首轮临时配置已被本轮覆盖。

使用边界：后续按这一版展开 TF、视觉和任务验证，但必须继续记住它
尚未通过步骤 022 的全部质量门槛，只能用于第一版低速、小范围、低风险验证；
正式发布或需要更高精度时，再按第 6 节复采替换。
