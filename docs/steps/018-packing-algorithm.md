# 步骤 018：`fr_auto_stack_packing` 纯 Python 排样算法包

> 所属阶段：阶段 3（算法）
> 状态：已完成
> 前置状态：[步骤 016](016-vision-base-link-tf.md) 已完成（按 D-037 临时接受手眼标定），[步骤 017](017-suction-gripper-multiclass-plan.md) 为后续规划
> 变更原因：阶段 2 视觉与 `base_link` 链路已验收，进入阶段 3，先抽出不依赖 ROS、相机和机械臂的排样核心
> 执行方式：助手先创建步骤文档和纯 Python 包，再运行不依赖 ROS 的单元测试和 `colcon` 构建测试

## 本步目标

创建 `fr_auto_stack_packing`，把旧 `New1.py` 中“网格排样”的纯计算部分重构为有类型、可校验、可离线测试的 Python 包。

本步只实现算法库和单元测试，不启动相机、不连接机械臂、不启动 MoveIt/`ros2_control`，也不修改接口消息。

## 1. 输入与输出契约

核心算法遵循 `docs/INTERFACES.md` 第 2.3、4.4、4.5、8 节的约定：

- 尺寸单位均为米，所有尺寸必须为有限数值；
- 托盘顶面 `size.x` 沿长边、`size.y` 沿短边，要求 `x >= y > 0`，`z >= 0`；
- 箱子顶面 `size.x` 沿长边、`size.y` 沿短边、`size.z` 为箱高，要求 `x >= y > 0`、`z > 0`；
- 排样结果中的 `pose` 是箱子**顶面中心**位姿，`z` 相对托盘顶面抬升等于箱高 `item.size.z`；
- `rotated = true` 表示箱子绕托盘 `+z` 轴旋转 `+90°`，此时箱子局部 `x` 轴与托盘 `y` 轴平行；
- 输出顺序固定为“先左到右、再从上到下”，`index` 连续为 `0..N-1`；
- 任何失败结果都必须 `placements=()`，不能返回部分有效目标。

核心数据类（`fr_auto_stack_packing.planner`）：

```text
Size3D(x, y, z)
Pose3D(x, y, z, qx, qy, qz, qw)
PackingRequest(tray_pose, tray_size, item_size, item_count, min_gap_m=0.0)
PlacementPlan(index, pose, rotated)
PackingResult(success, error_code, message, placements)
```

## 2. 错误语义

核心复用 `docs/INTERFACES.md` 第 6 节的稳定错误码：

| 场景 | `success` | `error_code` | 说明 |
| --- | --- | --- | --- |
| 排样成功 | `true` | `OK` | 返回完整 `placements` |
| 尺寸非法、数量非正、间距为负、位姿四元数非法、非有限数或箱数超过安全上限 | `false` | `INVALID_GOAL` | 明确拒绝错误输入 |
| 输入合法但托盘容不下全部箱子 | `false` | `PACKING_FAILED` | `placements=()` |

“相机/视觉没有检测到托盘”应由任务层返回 `NO_TRAY` 或 `STALE_DETECTION`，不混入排样算法错误。

## 3. 算法规则

1. 校验所有输入；非法输入返回 `INVALID_GOAL`。
2. 分别计算原方向（箱子 `x/y` 沿托盘 `x/y`）与旋转 90° 方向的网格容量：

```text
列数 = floor((托盘.x + gap + eps) / (箱子.x + gap))
行数 = floor((托盘.y + gap + eps) / (箱子.y + gap))
容量 = 列数 * 行数
```

   `eps = 1e-9` 只用于吸收浮点误差；任意方向容量为 0 时不能强行放 1 个。

3. 方向选择保持确定性：
   - 原方向能容纳 `item_count` 时优先使用原方向；
   - 否则，旋转方向能容纳且容量大于原方向时使用旋转方向；
   - 都放不下时返回 `PACKING_FAILED`。
4. 摆放块在托盘上居中：
   - `used_cols = min(capacity_cols, item_count)`；
   - `used_rows = ceil(item_count / used_cols)`；
   - 行内从左到右、行间从上到下填充，末行未满时仍按同一起点排列；
   - 间距为相邻箱子边缘间的净空 `min_gap_m`。
5. 用托盘位姿变换局部点：`p_parent = R_tray * [x_local, y_local, item.size.z] + t_tray`；
6. 输出朝向：`q_parent = q_tray * Rz(0 或 +90°)`；输入四元数非零时归一化，零/非有限四元数返回 `INVALID_GOAL`。
7. 对生成结果做不变量校验：数量等于请求值、`index` 连续、边界不越出托盘、互不重叠且间距满足要求；任一项不满足属于内部错误，不能悄悄输出。

与旧 `New1.py` 的已知差异：

- 旧函数使用厘米且没有类型化输入/错误码；新函数全部使用米并返回结构化结果；
- 旧函数对超出托盘的箱子会用 `max(nc, 1)` 强行为 1，新实现修正为容量 0 并失败；
- 旧函数在请求数量小于网格容量时按完整容量网格居中，导致单行箱子可能偏心；新实现按实际使用的块居中。

## 4. 包结构与依赖边界

```text
src/fr_auto_stack_packing/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/fr_auto_stack_packing
├── fr_auto_stack_packing/
│   ├── __init__.py
│   └── planner.py
└── test/
    ├── test_copyright.py
    ├── test_flake8.py
    ├── test_pep257.py
    └── test_packing.py
```

- `planner.py` 只使用 Python 标准库（`dataclasses`、`math`、`typing`），禁止导入 `rclpy`、ROS 消息或相机/机器人依赖；
- 本步不创建 ROS 消息转换层，后续任务包接线时直接把 `PackingResult`/`PlacementPlan` 映射为 `PackingPlan`/`Placement`，不重复计算公式；
- 包本身仍是标准 `ament_python` ROS 2 包，便于后续构建和依赖管理。

## 5. 单元测试计划

使用纯 pytest（不依赖 ROS 运行）覆盖：

1. `docs/INTERFACES.md` 第 8 节的合成算例：2 个 `0.355 × 0.300 × 0.260 m` 箱子在 `0.80 × 0.60 m` 托盘上、间距 `0.020 m`，得到顶面中心 `(0.8125, 0.3000, 1.0600)` 和 `(1.1875, 0.3000, 1.0600)`；
2. 原方向放不下、旋转 90° 才放得下时 `rotated=true` 且朝向为绕 `+z` `+90°`；
3. 原方向能放下时不因旋转容量更大而随意切换；
4. 正好贴边、零间距的精确容量；
5. 部分网格居中；
6. 托盘旋转和平时放置点的刚体变换结果；
7. 放不下时返回 `PACKING_FAILED` 且 `placements=()`；
8. 非正尺寸、长宽顺序错误、非法间距、非正数量、非有限数、零四元数、非单位四元数归一化、数量上限；
9. 所有成功结果均在边界内、无重叠、间距满足要求且重复调用完全一致；
10. `planner.py` 不导入 ROS/rclpy 依赖；
11. 箱数安全上限（`MAX_ITEM_COUNT = 10000`）避免异常输入占满内存。

## 6. 执行步骤

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash

ros2 pkg create fr_auto_stack_packing \
  --build-type ament_python \
  --license Apache-2.0 \
  --maintainer-name "WORKSTATION" \
  --maintainer-email "maintainer@example.com" \
  --description "Pure Python packing algorithms for FR Auto Stack" \
  --destination-directory src

colcon build --symlink-install --packages-select fr_auto_stack_packing
colcon test --packages-select fr_auto_stack_packing
colcon test-result --verbose
```

另外用不 source ROS 的普通终端直接运行核心单元测试，确认算法测试确实不依赖 ROS：

```bash
cd {{REPO_ROOT}}
PYTHONPATH=src/fr_auto_stack_packing python3 -m pytest \
  src/fr_auto_stack_packing/test/test_packing.py -q
```

## 7. 验收标准

- `fr_auto_stack_packing` 是标准 `ament_python` 包，许可证为 Apache-2.0；
- `planner.py` 不导入 ROS、相机或机器人模块；
- 合法输入生成确定性、完整、连续编号的 `placements`；
- 放不下和非法输入均明确失败且不返回部分目标；
- 所有单元测试、flake8、pep257、版权检查通过；
- 不启动相机、不连接机械臂、不发运动命令。

## 8. 执行记录

2026-12-21 实际执行结果：

- 使用标准命令创建包：

```bash
source /opt/ros/humble/setup.bash
ros2 pkg create fr_auto_stack_packing \
  --build-type ament_python \
  --license Apache-2.0 \
  --maintainer-name "WORKSTATION" \
  --maintainer-email "maintainer@example.com" \
  --description "Pure Python packing algorithms for FR Auto Stack" \
  --destination-directory src
```

- 生成 `package.xml`、`setup.py`、`setup.cfg`、`resource/fr_auto_stack_packing` 和 Apache-2.0 `LICENSE`；
- 实现 `fr_auto_stack_packing/planner.py`：纯标准库数据类、输入校验、方向选择、居中网格、托盘位姿变换、边界检查和确定性输出；
- 核心 `planner.py` 不导入 `rclpy`、`geometry_msgs`、`std_msgs`、`sensor_msgs`、`tf2_ros`、`cv2`、`fr_auto_stack_interfaces` 或相机/机器人模块；
- 不 source ROS 的普通 Python 测试：

```bash
cd {{REPO_ROOT}}
PYTHONPATH=src/fr_auto_stack_packing python3 -m pytest \
  src/fr_auto_stack_packing/test/test_packing.py -q
```

  结果：`25 passed in 0.03s`；

- `colcon build --symlink-install --packages-select fr_auto_stack_packing` 创建成功，安装前缀为 `{{REPO_ROOT}}/install/fr_auto_stack_packing`；
- `colcon test --packages-select fr_auto_stack_packing`：`27 passed, 1 skipped`（跳过项为 `ros2 pkg create` 模板中等待版权头的 `test_copyright`；`test_flake8.py`、`test_pep257.py` 和 `test_packing.py` 均通过）；
- 安装环境导入示例：输入 `docs/INTERFACES.md` 第 8 节合成参数，输出 `success=True, error_code=OK`，两个顶面中心为 `(0.8125, 0.3000, 1.0600)` 和 `(1.1875, 0.3000, 1.0600) m`，`rotated=False`；
- 覆盖测试包括：方向选择、旋转 90°、精确贴边、部分网格居中、托盘姿态变换、容量不足、箱子大于托盘、非法尺寸/间距/数量/四元数、非单位四元数归一化、确定性、边界/无重叠检查、核心无 ROS 导入检查；
- 过程中未启动相机，未连接机械臂，未启动 MoveIt/`ros2_control`，未发送运动命令；未执行 `git commit`。
