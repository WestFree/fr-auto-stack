# 步骤 031：视觉瓶子检测到夹爪目标生成与假硬件闭环

> 状态：已完成（纯离线目标生成、单元测试和隔离假硬件闭环；真机联调待后续）
> 所属阶段：阶段 2 / 4（感知 → 任务接口 → 假硬件验证）
> 前置条件：步骤 025 已完成 `bottle` 模型相机系验收；步骤 026 已冻结“瓶子横放 + 上方竖直抓取”；步骤 027 已完成夹爪 8 阶段状态机与假硬件演练；步骤 030 已完成 eye-in-hand TF 离线链路
> 安全级别：只运行纯 Python 模块、单元测试和 `mock_components/GenericSystem` 假硬件；不连接 Fairino、不启动真实相机、不启动 MoveIt 或真实 `ros2_control`，不发送任何机械臂或夹爪命令
> 最近更新：2026-12-26

## 背景与目标

步骤 027 的夹爪状态机已经能接收 `base_link` 下的 `grasp_tcp_base` 和
`place_tcp_base`，但这两个点目前由 CLI 手工输入，还没有从视觉消息生成。
本步骤补齐这条最短可验证链路：

```text
DetectedObjectArray（bottle）
  → 纯 Python 目标校验与几何生成
  → grasp_tcp_base / place_tcp_base
  → 夹爪 8 阶段任务状态机
  → mock_components/GenericSystem 假硬件
```

本步骤的目的不是完成真机抓取，而是先在没有真机的情况下证明：

1. 视觉消息只要不满足单目标、类别、置信度、坐标系、时间戳和安全空间条件，
   会在任何运动或夹爪动作之前被明确拒绝；
2. 合法瓶子检测能按已确认的第一版几何生成确定的抓取 / 放置 TCP 目标；
3. 生成的目标能直接驱动现有 8 阶段状态机，完成假硬件 `open → close → open`
   闭环和到位验收；
4. 第一版固定朝向和 `yaw_mount` 占位值不会被冒充为实测结果。

## 1. 已确认前提与边界

- 第一版只处理场景中恰好一个 `bottle` 目标；
- 瓶子横放，从上方竖直抓取；
- 瓶子第一版固定朝向摆放，不做瓶身 `yaw` 估计；
- 抓取和放置姿态继续使用现有 `top_down_rotation()`，即夹爪局部 `+Z` 朝
  `base_link` 的 `-Z`、局部 `+X` 与 `base_link +X` 平行；
- `yaw_mount` 继续沿用步骤 026 的离线占位值，不把当前旋转矩阵写成实测结果；
- `T_flange_gripper_tcp` 继续使用步骤 026/029 的占位平移
  `[0, 0, 0.175] m` 和单位旋转，结果中保留
  `transform_placeholder=true`、`timing_placeholder=true`；
- 不修改视觉节点，`vision_node` 仍只发布相机系或经 TF 变换后的
  `DetectedObjectArray`，不加入夹爪偏置；
- 本步骤不连接 Fairino、相机、MoveIt 或真实 `ros2_control`。

## 2. 输入契约

输入对象与 `fr_auto_stack_interfaces/msg/DetectedObjectArray.msg` 等价：

- 数组 `header.frame_id` 必须等于 `base_link`；
- 数组内恰好有 1 个目标；
- 目标 `class_name == bottle`；
- 目标 `confidence >= 0.9`；
- 目标 `header.frame_id` 与数组头一致，`header.stamp` 与数组头一致；
- 目标 `pose.position`、`pose.orientation`、`size`、`confidence` 必须是有限数值；
- 四元数模长不能为 0，`size` 各轴必须大于 0；
- 检测时间戳必须有效，相对当前时间不得未来超限，也不得过期；
- 检测点、抓取 TCP 和放置 TCP 必须位于离线配置的工作空间半径内，
  且高于最低安全高度；
- `size` 字段当前由视觉节点按固定 `assumed_box_height_m` 估算，本步骤
  **不使用 `size` 作为瓶身直径**，只校验其为合法有限尺寸。

离线默认配置：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `expected_frame` | `base_link` | 目标生成结果所在坐标系 |
| `target_class` | `bottle` | 第一版唯一允许类别 |
| `min_confidence` | `0.9` | 与步骤 025 现场阈值一致 |
| `bottle_diameter_m` | `0.060` | 项目负责人提供的瓶身直径 |
| `grasp_depth_below_detection_m` | `0.030` | 初版取瓶身半径，即检测点向 `base_link -Z` 下移 30 mm；待真机复核 |
| `max_detection_age_s` | `1.0` | 过期阈值 |
| `max_future_skew_s` | `0.05` | 允许的微小时间偏差 |
| `workspace_radius_m` | `0.85` | 与步骤 027 状态机默认值一致 |
| `min_safe_z_m` | `0.05` | 与步骤 027 状态机默认值一致 |

## 3. 目标生成公式

本步骤把检测位姿中的 `pose.position` 视为瓶子上表面附近中心，第一版生成：

```text
grasp_position_base = detection_position_base + [0, 0, -grasp_depth_below_detection_m]
grasp_rotation_base = top_down_rotation()

place_position_base = 调用方提供的演练放置位置
place_rotation_base = top_down_rotation()
```

说明：

- 抓取点在 `base_link` 下沿 `-Z` 下移 `0.030 m`，对应直径 `0.060 m` 瓶子的
  半径，是当前第一版几何假设，后续必须结合真实检测点和夹爪接触位置复核；
- 不读取检测框朝向计算瓶子 `yaw`，第一版固定朝向；
- 放置位置不由视觉推导，必须由调用方显式提供；假硬件演练中由 CLI
  `--place` 提供，并明确记录为 `place_source=caller_configuration`；
- 视觉目标内的方向四元数只用于输入合法性校验，不参与第一版姿态计算。

## 4. 错误码与安全策略

新增纯 Python 目标规划模块，所有拒绝都抛出带 `code` 的 `VisionTargetError`：

| 错误码 | 触发条件 |
| --- | --- |
| `CONFIG_INVALID` | 规划配置非有限、阈值越界或参数组合非法 |
| `SNAPSHOT_JSON_INVALID` | 离线 JSON 无法读取或结构非法 |
| `DETECTION_SCHEMA_INVALID` | 消息字段缺失、类型错误、数值非有限或尺寸非正 |
| `HEADER_MISMATCH` | 目标头与数组头的 `frame_id` 或时间戳不一致 |
| `FRAME_MISMATCH` | 数组头 `frame_id` 不是 `base_link` |
| `NO_TARGET` | 数组为空 |
| `MULTIPLE_TARGETS` | 目标数不为 1 |
| `CLASS_MISMATCH` | 目标类别不是 `bottle` |
| `LOW_CONFIDENCE` | 置信度低于 `0.9` |
| `TIMESTAMP_INVALID` | 检测时间戳非法 |
| `TARGET_STALE` | 检测帧过期 |
| `TARGET_FUTURE` | 检测时间戳明显晚于当前时间 |
| `OUT_OF_WORKSPACE` | 检测点、抓取点或放置点超出工作空间半径 |
| `BELOW_SAFE_Z` | 抓取点或放置点低于最低安全高度 |
| `PLACE_INVALID` | 调用方提供的放置位置缺失、长度不对或含非有限数值 |

规划函数在任何夹爪或运动动作之前完成全部检查；规划失败时不得打开控制器、
不得调用夹爪 `open/close`、不得发送轨迹 Goal。

## 5. 代码边界与改动范围

### 5.1 `fr_auto_stack_task/vision_target_planner.py`

- 纯 Python，不导入 `rclpy` 或 ROS 消息类型；
- `DetectionSnapshot`、`DetectionArraySnapshot`：与视觉消息字段一一对应的纯数据；
- `VisionTargetConfig`：参数与校验；
- `VisionTargetError`：错误码与中文消息；
- `snapshot_from_detected_object_array()`：把 ROS 消息按属性转换为纯数据，
  使用鸭子类型，便于单元测试；
- `snapshot_from_dict()`、`load_detection_snapshot_json()`：读取离线快照；
- `plan_pick_place_targets()`：校验单瓶输入并生成 `grasp_tcp_base`、
  `place_tcp_base`；
- `VisionTargetPlan.to_dict()`：记录 selected object、时间戳、偏置、占位标记等。

### 5.2 `fr_auto_stack_task/gripper_pick_place_sim.py`

- 新增 `--detections-json`：传入离线检测快照时，由目标规划器生成抓取 / 放置目标，
  忽略手工 `--grasp`；
- 新增可选参数 `--target-class`、`--min-confidence`、`--max-detection-age`、
  `--bottle-diameter`、`--grasp-depth`、`--now-s`；
- 不改变原手工 `--grasp/--place` 模式，保证步骤 027 回归命令继续可用；
- 在启动 `ros2_control_node` 之前完成快照加载和目标规划，失败时直接退出；
- 结果 JSON 增加 `target_source`、`vision_target_plan` 和视觉模式验收检查项；
- 结果中继续保留 `transform_placeholder=true`、`timing_placeholder=true`、
  `real_placed_count=0`、`confirmed_state=unconfirmed`。

### 5.3 测试

新增 `test/test_vision_target_planner.py`，至少覆盖：

1. 合法单个 `bottle` 检测生成正确抓取点、固定姿态和放置点；
2. 空目标、多目标、错误类别、低置信度、错误坐标系分别被拒绝；
3. 目标头与数组头的 `frame_id`/时间戳不一致被拒绝；
4. NaN/Inf、零四元数、非正尺寸被拒绝；
5. 过期、未来和非法时间戳被拒绝；
6. 抓取/放置点超出工作空间或低于安全高度被拒绝；
7. 非法输入时运动后端零调用、夹爪事件为零；
8. 合法规划结果输入 `run_pick_place()` 后完成 8 阶段，夹爪序列
   `open → close → open`，`real_placed_count=0`；
9. JSON 快照读取和异常 JSON 拒绝；
10. ROS 消息属性适配函数正确映射头部、位姿、尺寸和置信度。

## 6. 验收标准与运行步骤

### 6.1 包内构建与单元测试

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select fr_auto_stack_task
colcon test --packages-select fr_auto_stack_task
colcon test-result --test-result-base build/fr_auto_stack_task
```

通过条件：

- 构建成功；
- 单元测试全部通过（新增目标规划测试 + 既有夹爪/运动学/URDF 测试）；
- 修改文件 `flake8` 和 `pep257` 无新增告警。

### 6.2 假硬件闭环

按下述离线 JSON 格式生成快照。为保证时间戳不过期，`stamp_s` 应取当前
Unix 秒（可用 `time.time()`）；抓取点使用已验证可达的
`grasp=[0.40, -0.20, 0.25]`，对应检测点
`[0.40, -0.20, 0.28]`，放置点 `[0.40, 0.20, 0.25]`。

离线快照字段：

```json
{
  "frame_id": "base_link",
  "stamp_s": 1800000000.0,
  "objects": [
    {
      "frame_id": "base_link",
      "stamp_s": 1800000000.0,
      "object_id": "bottle-0",
      "class_name": "bottle",
      "position_m": [0.40, -0.20, 0.28],
      "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
      "size_m": [0.23, 0.06, 0.06],
      "confidence": 0.99
    }
  ]
}
```

生成带当前时间戳的基线快照并运行假硬件演练：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log_031
mkdir -p "$ROS_LOG_DIR"

OUT={{TRAINING_ROOT}}/vision_grasp_031
/usr/bin/python3 -c "import json, time; from pathlib import Path; out=Path('$OUT'); out.mkdir(parents=True, exist_ok=True); stamp=time.time(); payload={'frame_id':'base_link','stamp_s':stamp,'objects':[{'frame_id':'base_link','stamp_s':stamp,'object_id':'bottle-0','class_name':'bottle','position_m':[0.40,-0.20,0.28],'orientation_xyzw':[0.0,0.0,0.0,1.0],'size_m':[0.23,0.06,0.06],'confidence':0.99}]}; (out/'detection_snapshot.json').write_text(json.dumps(payload, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')"

/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_sim \
  --urdf src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf \
  --detections-json "$OUT/detection_snapshot.json" \
  --place 0.40 0.20 0.25 \
  --output "$OUT/success"
```

通过条件：

- `status=completed`，完成全部 `8/8` 阶段；
- 夹爪序列为 `open → close → open`；
- `descending_to_grasp` 的实际 TCP 与规划抓取点一致；
- 假硬件到位位置误差 `≤ 1 mm`、姿态误差 `≤ 0.5°`；
- `real_placed_count=0`、`simulated_placed_count=1`；
- `transform_placeholder=true`、`timing_placeholder=true`；
- 结果 JSON 中 `target_source=detections_json`，包含
  `vision_target_plan`、`selected_object_id=bottle-0`；
- 控制器正常停止，无残留进程。

### 6.3 非法视觉目标安全验收

使用过期时间戳或低置信度快照运行同一命令，要求退出码非零、
不启动 `ros2_control_node`、结果目录不产生成功演练结果。

### 6.4 回归验收

- 不带 `--detections-json` 的步骤 027 原有假硬件命令继续成功；
- 旧吸盘 URDF 和步骤 015 回归不受影响。

## 7. 安全边界与待确认项

- 全程不连接 Fairino，不启动 RealSense，不启动 MoveIt，不启动真实
  `ros2_control`；
- 不修改 `$HOME/yolo_venv`，不重新训练模型；
- 未写入任何真实站点配置或凭据，不执行 `git commit`；
- 待真机/现场确认项：
  - 检测点相对瓶身实际中心的高度偏差；
  - `yaw_mount` 与夹爪张开方向相对瓶身轴线的真实安装角；
  - 25 mm 深处有效开口和真实夹持稳定性；
  - 夹爪开合时间与保持行为；
  - 真实 `vision_node target_frame:=base_link` 输出到本规划器的联调。

## 实际执行记录

2026-12-26 在无真机条件下完成步骤 031；只执行纯 Python 规划、单元测试、
隔离 `mock_components/GenericSystem` 假硬件演练和文档回填，未连接 Fairino、
未启动真实相机、MoveIt 或真实 `ros2_control`，未发送任何真实机械臂或夹爪命令。

### 1. 实现与代码边界

- 新增 `src/fr_auto_stack_task/fr_auto_stack_task/vision_target_planner.py`：
  - 纯 Python，不导入 ROS；
  - 提供 `DetectionSnapshot`、`DetectionArraySnapshot`、`VisionTargetConfig`、
    `VisionTargetError`、`VisionTargetPlan`；
  - 提供 `snapshot_from_detected_object_array()` 消息属性适配、
    `snapshot_from_dict()` / `load_detection_snapshot_json()` 离线快照读取，以及
    `plan_pick_place_targets()` 单瓶校验与目标生成；
  - 生成 `grasp_tcp_base = detection_position + [0, 0, -0.030] m` 和固定
    `top_down_rotation()` 姿态；不使用 `DetectedObject.size` 作为瓶径，不估计
    `yaw`，不使用旧吸盘 `0.188 m` 偏置；
  - 结果保留 `fixed_orientation=true`、`yaw_mount_placeholder=true`、
    `transform_placeholder=true`、`timing_placeholder=true`。
- 修改 `gripper_pick_place_sim.py`：
  - 新增 `--detections-json` 和视觉参数入口；传入快照时忽略手工 `--grasp`；
  - 在启动 `ros2_control_node` 之前完成快照加载和规划；
  - 结果 JSON 增加 `target_source`、`vision_target_plan` 及视觉模式验收检查项；
  - 保留不带 `--detections-json` 的原手工模式和步骤 027 回归兼容。
- 新增 `src/fr_auto_stack_task/test/test_vision_target_planner.py`，覆盖合法目标、
  参数覆盖、空/多目标、错误类别、低置信度、错误 frame、头不一致、NaN/Inf、
  零四元数、非正尺寸、过期/未来时间戳、工作空间与安全高度、非法配置、
  规划失败时零动作、合法规划接离线 8 阶段状态机、JSON 读取和异常拒绝，
  以及 ROS 消息属性适配。

### 2. 构建、测试与风格

- `colcon build --symlink-install --packages-select fr_auto_stack_task`：成功；
- 包内 `pytest -q test`：`56 passed`；
- `colcon test --packages-select fr_auto_stack_task` 后
  `colcon test-result`：`56 tests, 0 errors, 0 failures, 0 skipped`；
- 新增规划模块与测试 `flake8 --max-line-length=79` 通过；
  新增模块与测试 `pydocstyle --convention=pep257` 通过；
  `gripper_pick_place_sim.py` 通过 `flake8`，保留其既有中文句号 docstring 基线。

### 3. 假硬件成功闭环

输入离线快照：`frame_id=base_link`，单个 `bottle`，检测位置
`[0.40, -0.20, 0.28] m`，置信度 `0.99`，放置点 `[0.40, 0.20, 0.25] m`。
运行 `fr_auto_stack_task.gripper_pick_place_sim --detections-json ...`：

- `target_source=detections_json`，`selected_object_id=bottle-0`；
- 规划抓取点 `grasp_tcp_base=[0.40, -0.20, 0.25] m`，姿态为
  `top_down_rotation()`；
- 任务 `status=completed`，完成 `8/8` 阶段
  （`approaching_above → descending_to_grasp → closing_gripper → lifting →
  transporting → descending_to_place → opening_gripper → retreating`）；
- 夹爪事件序列 `open → close → open`；
- 最大位置误差 `1.77e-12 m`（显示 `0.000 mm`），最大姿态误差 `0.000°`；
- `simulated_placed_count=1`、`real_placed_count=0`；
- `transform_placeholder=true`、`timing_placeholder=true`、
  `yaw_mount_placeholder=true`；
- `acceptance.passed=true`，所有视觉链路、占位标记和控制器停止检查均通过；
- 控制器退出返回码 `0`，无 `ros2_control_node`、`controller_manager`、
  相机、视觉或 MoveIt 进程残留。

### 4. 非法视觉目标与回归

- 过期快照（时间戳比当前早约 `5.2 s`）：退出码 `2`，输出
  `[TARGET_STALE]`，未创建结果目录，未启动控制器；
- 低置信度快照（`0.5 < 0.9`）：退出码 `2`，输出 `[LOW_CONFIDENCE]`，
  未创建结果目录，未启动控制器；
- 不带 `--detections-json` 的步骤 027 原手工假硬件回归：
  `8/8` 阶段完成、`open → close → open`、最大误差 `0.000 mm / 0.000°`，
  `acceptance.passed=true`。

### 5. 产物与遗留项

- 验收产物位于仓库外
  `{{TRAINING_ROOT}}/vision_grasp_031/`：
  `detection_snapshot.json`、`stale_snapshot.json`、
  `low_confidence_snapshot.json`、`success/`、`reject_stale.log`、
  `reject_low_confidence.log`、`regression_manual_027/`；
- 未修改 `config/site/`、`$HOME/yolo_venv` 和任何模型权重，未执行 `git commit`；
- 当前仅完成离线/假硬件验证；真实 `vision_node target_frame:=base_link`
  输出接入本规划器、检测点高度偏差、`yaw_mount`、25 mm 深处有效开口、
  夹爪开合时间与真实夹持稳定性仍待真机恢复后验证。
