# 步骤 032：任务节点、`RunStackTask` Action 与视觉假执行闭环

> 状态：已完成（隔离域 dry-run / 假执行 / 取消 / 超时 / 并发验收通过；真机后端与 `ros2_control` 适配待后续）
> 所属阶段：阶段 4（任务接口与状态机）
> 前置条件：步骤 027 已完成夹爪 8 阶段状态机；步骤 031 已完成
> `DetectedObjectArray` 单瓶目标规划与离线/假硬件闭环；步骤 007 已定义
> `RunStackTask.action`
> 安全级别：只启动隔离 ROS 域中的任务节点和进程内假执行后端；不连接
> Fairino、真实相机、MoveIt 或真实 `ros2_control`，不发送任何真实机械臂或
> 夹爪命令
> 最近更新：2026-12-26

## 背景与目标

步骤 031 已经完成：

```text
base_link 单瓶 DetectedObjectArray
  → vision_target_planner
  → grasp_tcp_base / place_tcp_base
  → run_pick_place
  → mock_components/GenericSystem 假硬件
```

但任务流程还没有正式接入 ROS 2 任务接口：当前仍然通过独立脚本读取离线
JSON，而不是由任务节点订阅 `/vision/detected_objects`，也没有通过
`RunStackTask` Action 提供 Goal、Feedback 和 Result。

本步骤补齐这一层接口：

```text
/vision/detected_objects（DetectedObjectArray）
  → fr_auto_stack_task_node 缓存最新视觉快照
  → 接收 RunStackTask Goal（/task/run_stack_task）
  → 调用步骤 031 的目标规划器
  → dry_run 时只校验和规划
  → dry_run=false 且 execution_backend=fake 时运行 8 阶段状态机
  → Feedback（等待/校验/规划/8 阶段/进度）
  → Result（success、placed_count、error_code、message）
```

本步骤的核心目标：

1. 在 `fr_auto_stack_task` 中新增一个真正可启动的 ROS 2 任务节点；
2. 让任务节点订阅视觉输出并调用步骤 031 的纯 Python 规划器；
3. 实现 `RunStackTask` Action 的 Goal、Feedback、Result、取消和超时；
4. 同一时间只允许一个活动任务，保证不会并发执行运动；
5. 通过 `dry_run` 和进程内假执行后端验证接口，不接触真实机器人；
6. 为后续接入 `ros2_control`/MoveIt 运动适配器保留清晰边界。

## 1. 本步骤做与不做

### 1.1 要做

- 新增任务会话的纯 Python 逻辑：Goal 校验、错误码映射、dry-run、
  Feedback 回调、取消传递；
- 新增 ROS 2 节点 `fr_auto_stack_task_node`，可执行入口名为 `task_node`；
- 订阅 `/vision/detected_objects`，使用与视觉发布端匹配的
  `RELIABLE + KEEP_LAST(1) + VOLATILE` QoS；
- 提供 `/task/run_stack_task` Action 服务；
- 默认 `execution_backend=disabled`：只允许 `dry_run`，非 dry-run 返回
  `ROBOT_NOT_READY`；
- `execution_backend=fake` 仅供隔离测试：使用进程内 `RecordingMotionBackend`
  和 `FakeGripperBackend` 跑 8 阶段状态机，不启动真实或模拟控制器；
- 提供单元测试和 ROS 集成测试，覆盖成功、拒绝、超时、重复 Goal 和取消；
- 同步更新接口文档中的错误码和当前夹爪阶段名。

### 1.2 不做

- 不修改 `RunStackTask.action` 或任何 `.msg` 字段；
- 不在本步骤把任务节点接入 `mock_components/GenericSystem`；
  `mock_components` 的 8 阶段假硬件闭环保留在步骤 031 的
  `gripper_pick_place_sim` 回归入口中；
- 不接 MoveIt、`pymoveit2`、真实 `ros2_control` 或 Fairino；
- 不启动真实 RealSense，不修改 `vision_node`；
- 不实现多目标任务；第一版只接受 `target_count == 1`；
- 不把 `execution_backend=fake` 的 `placed_count` 当成真机搬运成功；
- 不实现完整 IK/碰撞/轨迹规划可行性检查，`dry_run` 只完成本步骤约定的
  数据、目标、工作空间和安全高度校验；
- 不新增 launch 文件，启动暂时使用 `ros2 run` 和参数；launch 留到接
  `ros2_control`/MoveIt 适配时一起整理；
- 不执行 `git commit`。

## 2. 对外接口与坐标约定

### 2.1 输入 Topic

| 项目 | 约定 |
| --- | --- |
| Topic | `/vision/detected_objects` |
| 消息 | `fr_auto_stack_interfaces/msg/DetectedObjectArray` |
| QoS | `Reliable`、`KeepLast(1)`、`Volatile` |
| `frame_id` | 必须为 `base_link` |
| 第一版目标 | 恰好一个 `bottle`，`confidence >= 0.9` |

节点收到消息后只缓存最新快照，不在订阅回调中执行运动或规划。
旧消息是否过期由收到 Goal 后调用步骤 031 的规划器统一判断。

### 2.2 Action 接口

继续使用步骤 007 已定义的 `/task/run_stack_task`：

```text
# Goal
uint32 target_count
bool dry_run
---
# Result
bool success
uint32 placed_count
string error_code
string message
---
# Feedback
string phase
uint32 current_index
uint32 total
float32 progress
```

本步骤不新增或重命名任何字段，字段语义如下：

| 字段 | 本步骤实现 |
| --- | --- |
| `Goal.target_count` | 第一版只允许 `1`；`0`、`2` 及以上返回 `INVALID_GOAL` |
| `Goal.dry_run` | `true` 只校验和规划；`false` 只有假测试后端才能完成 8 阶段 |
| `Result.success` | 校验、规划或假执行按约定完成后为 `true` |
| `Result.placed_count` | dry-run 时为已验证的规划数量；假执行时只表示假后端完成数量；真实搬运数量必须为 `0` 并在 message/内部记录中标明 |
| `Result.error_code` | 成功为 `OK`，其他见第 3 节映射 |
| `Result.message` | 中文诊断，必须包含是否使用假后端及真实放置数量为 `0` 的提示（如适用） |
| `Feedback.phase` | 当前等待、校验、规划或 8 阶段状态机阶段名 |
| `Feedback.current_index` | 第一版固定为 `0` |
| `Feedback.total` | 等于 `Goal.target_count`，第一版为 `1` |
| `Feedback.progress` | `0.0–1.0`，单调不减 |

### 2.3 允许的 Feedback 阶段名

第一版夹爪任务使用步骤 027 已冻结的 8 个执行阶段：

```text
approaching_above
descending_to_grasp
closing_gripper
lifting
transporting
descending_to_place
opening_gripper
retreating
```

并增加任务会话层的等待/校验阶段：

```text
waiting_for_observations
validating
planning
dry_run_complete
```

阶段顺序和 `progress` 规则：

1. 收到 Goal 后发送 `waiting_for_observations`，`progress=0.0`；
2. 已有缓存快照时立即进入 `validating`；没有缓存时等待第一条视觉消息，
   超时前收到后进入 `validating`；
3. `validating` 和 `planning` 均从 `progress=0.0` 开始；
4. `dry_run=true` 校验成功后发送 `dry_run_complete`，`progress=1.0`；
5. `fake` 执行时按 8 阶段顺序发送阶段反馈，进入第 `i` 个阶段（0 基）时
   `progress=i/8.0`；`retreating` 完成后发送同阶段 `progress=1.0`；
6. 任何失败都不得产生后续阶段的 Feedback，Result 给出稳定错误码。

现有的 `docs/INTERFACES.md` 第 5.2 节中的纸箱/吸盘阶段名保留为历史草案；
本步骤实现时同步把当前夹爪阶段列表和上述规则写入接口文档，不修改 Action
定义文件。

## 3. Goal 处理流程与错误码

### 3.1 Goal 校验

1. `target_count == 1`，否则 `INVALID_GOAL`；
2. 检查节点是否已有活动 Goal；有活动 Goal 时在 Goal 回调中返回
   `GoalResponse.REJECT`，不启动第二个任务，不打断正在执行的任务；
3. 无缓存视觉快照时等待 `/vision/detected_objects`，最多等待
   `observation_timeout_s`；等待期间响应取消；
4. 等待超时返回 `TIMEOUT`，不执行规划、不调用夹爪、不产生运动；
5. 取得快照后将其转换为步骤 031 的 `DetectionArraySnapshot`，调用
   `plan_pick_place_targets()`；
6. 规划结果再调用 `build_phase_targets()` 校验 8 阶段目标都位于工作空间和
   最低安全高度内；
7. `dry_run=true` 到此结束并返回成功；`dry_run=false` 仅允许
   `execution_backend=fake`，否则返回 `ROBOT_NOT_READY`。

不会因为已有缓存快照过期而无限等待新帧：如果缓存快照存在但时间戳过期，
直接映射为 `STALE_DETECTION`，让调用方明确重试或更新视觉数据。
如果最新帧合法但 `objects=[]`，映射为 `NO_OBJECTS`。

### 3.2 错误码映射

继续使用 `docs/INTERFACES.md` 第 6 节的稳定错误码，并补充一个文档级错误码
`INVALID_OBSERVATION`，不修改 Action 字段。

| 来源 | `Result.error_code` |
| --- | --- |
| Goal 合法且流程完成 | `OK` |
| `target_count` 不是 1 | `INVALID_GOAL` |
| 视觉快照 `NO_TARGET` | `NO_OBJECTS` |
| 视觉快照 `TARGET_STALE` | `STALE_DETECTION` |
| 视觉快照 `OUT_OF_WORKSPACE`、`BELOW_SAFE_Z` 或阶段目标越界 | `WORKSPACE_VIOLATION` |
| `DETECTION_SCHEMA_INVALID`、`HEADER_MISMATCH`、`FRAME_MISMATCH`、`CLASS_MISMATCH`、`LOW_CONFIDENCE`、`MULTIPLE_TARGETS`、`TIMESTAMP_INVALID`、`TARGET_FUTURE`、`PLACE_INVALID` 等其余视觉拒绝 | `INVALID_OBSERVATION` |
| 没有视觉数据且等待超时 | `TIMEOUT` |
| 非 dry-run 且后端未启用 | `ROBOT_NOT_READY` |
| 执行阶段 `TASK_CANCELLED` | `CANCELLED` |
| 运动或夹爪超时 | `TIMEOUT` |
| 不可达、目标非法或路径规划失败 | `PLANNING_FAILED` |
| 运动执行失败或夹爪故障 | `EXECUTION_FAILED` |
| 未归类内部异常 | `INTERNAL_ERROR` |

所有拒绝分支都必须在调用假夹爪或运动后端之前完成；调用中失败时沿用步骤 027
的安全策略：夹爪闭合后失败或被取消，不得自动张开。

## 4. 节点参数

节点名：`fr_auto_stack_task_node`  
可执行入口：`ros2 run fr_auto_stack_task task_node`

所有参数由节点声明并在启动时校验；非法参数启动失败并非零退出，不静默回退。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `detections_topic` | `/vision/detected_objects` | 订阅的检测 Topic |
| `action_name` | `/task/run_stack_task` | Action 服务名 |
| `execution_backend` | `disabled` | `disabled` 或测试用 `fake`；未知值启动失败 |
| `place_position_m` | `[0.40, 0.20, 0.25]` | 演练放置点，base_link 下 TCP 位置，单位米；真机部署前必须覆盖，不能当作现场配置 |
| `observation_timeout_s` | `2.0` | 等待第一条视觉消息超过该时间返回 `TIMEOUT` |
| `target_class` | `bottle` | 第一版检测类别 |
| `min_confidence` | `0.9` | 目标最低置信度 |
| `max_detection_age_s` | `1.0` | 缓存视觉快照允许的最大年龄 |
| `bottle_diameter_m` | `0.060` | 瓶子直径；抓取下移默认取半径 |
| `grasp_depth_below_detection_m` | `0.030` | 抓取点相对检测点向下距离，待真机复核 |
| `workspace_radius_m` | `0.85` | 目标工作空间半径 |
| `min_safe_z_m` | `0.05` | 最低安全高度 |
| `approach_height_m` | `0.10` | 接近高度 |
| `lift_height_m` | `0.10` | 抬升高度 |
| `retreat_height_m` | `0.10` | 撤离高度 |
| `motion_timeout_s` | `10.0` | 单段运动超时；假后端不用于真实等待 |
| `gripper_open_time_s` | `0.5` | 假夹爪占位张开时间 |
| `gripper_close_time_s` | `0.5` | 假夹爪占位闭合时间 |
| `fake_phase_delay_s` | `0.0` | 仅供隔离测试的每阶段等待时间，用来观察 Feedback 和取消 |

`fake_phase_delay_s` 只影响假执行后端，不会用于真实执行。节点启动时必须把
夹爪变换标记 `transform_placeholder=true`、时间参数标记
`timing_placeholder=true`，并记录 `real_placed_count=0`。

## 5. 并发、取消和反馈规则

1. 使用 `MultiThreadedExecutor` 和支持并发的回调组，保证 Action 执行期间
   视觉订阅、取消回调和 Goal 回调仍能及时处理；
2. 共享状态（最新视觉快照、活动 Goal、取消标志）由锁保护；
3. 活跃 Goal 存在时，新 Goal 在 `goal_callback` 直接返回 `GoalResponse.REJECT`；
   被拒绝的 Goal 不启动任务，不影响已运行 Goal；
4. `cancel_callback` 在活动 Goal 存在时返回 `CancelResponse.ACCEPT` 并设置取消标志；
   没有活动 Goal 时返回 `CancelResponse.REJECT`；
5. 取消在状态机阶段边界检查；假后端的阶段等待可分小块检查取消，避免测试
   中无法触发取消；本步骤不宣称可以中断真机正在执行的一条轨迹；
6. 取消时 Result 为 `success=false`、`placed_count=0`、`error_code=CANCELLED`；
   如果夹爪已经闭合，不自动张开；
7. Feedback 只能单调增加 `progress`，不得在取消或失败后继续发送后续成功阶段。

## 6. 代码边界与计划改动

### 6.1 纯 Python 任务会话模块

新增 `src/fr_auto_stack_task/fr_auto_stack_task/task_session.py`：

- `TaskGoalRequest`：`target_count`、`dry_run`；
- `TaskFeedback`：`phase`、`current_index`、`total`、`progress`；
- `TaskOutcome`：`success`、`placed_count`、`error_code`、`message`、可选的
  `plan`、`task_result` 和 `feedback_events`；
- `validate_goal_request()`：第一版只接受 `target_count == 1`；
- `map_vision_error()`、`map_task_error()`：稳定错误码映射；
- `run_dry_run()`：目标规划 + 8 阶段目标构造，不调用夹爪和运动后端；
- `run_fake_task()`：调用步骤 027 `run_pick_place()`，通过回调产生阶段 Feedback；
- 不导入 `rclpy`，便于纯 Python 测试。

### 6.2 状态机反馈与取消扩展

在 `gripper_task.py` 做最小扩展：

- `run_pick_place()` 增加可选 `phase_callback`（默认 `None`，保持步骤 027/031
  所有现有调用和结果不变）；
- 在进入阶段和阶段完成时向回调发送阶段名及完成状态；
- 继续使用现有 `cancel_requested` 回调，不改变已冻结的安全策略；
- 不对真机执行路径新增任何接口；运动适配器仍通过 `MotionBackend` 注入。

### 6.3 ROS 2 任务节点

新增 `src/fr_auto_stack_task/fr_auto_stack_task/task_node.py`：

- 节点 `fr_auto_stack_task_node`；
- 参数声明、校验和启动失败处理；
- QoS 匹配 `/vision/detected_objects` 的订阅与最新快照缓存；
- `RunStackTask` Action Server `/task/run_stack_task`；
- 用 `snapshot_from_detected_object_array()` 将 ROS 消息转换为步骤 031 纯数据；
- 调用 `task_session`，将纯 Python Feedback/Result 转成 ROS 消息；
- `execution_backend=fake` 注入 `RecordingMotionBackend` 与
  `FakeGripperBackend`，`execution_backend=disabled` 只允许 dry-run；
- `main()` 处理 `KeyboardInterrupt` / `ExternalShutdownException`，正常清理节点。

### 6.4 包配置

- `package.xml` 增加 `rclpy` 之外所需的 `fr_auto_stack_interfaces` 依赖；
- `setup.py` 增加入口：

```text
task_node = fr_auto_stack_task.task_node:main
```

- 不修改 `fr_auto_stack_interfaces` 的 `.msg`/`.action` 文件。

### 6.5 验证脚本与测试

- 新增 `src/fr_auto_stack_task/test/test_task_session.py`：
  - Goal 校验、错误码映射；
  - dry-run 零夹爪事件、零运动记录；
  - 假执行 8 阶段、夹爪 `open → close → open`、Feedback 顺序/进度；
  - 取消、超时、规划失败、执行失败；
  - 已闭合后取消不自动张开。
- 新增 `src/fr_auto_stack_task/test/test_task_node.py`：
  - 使用隔离 ROS 域启动节点测试；
  - 发布合法单瓶 `DetectedObjectArray`；
  - 发送 Action Goal，检查 Goal 接受/拒绝、Feedback、Result；
  - 覆盖 `dry_run`、`fake`、无消息超时、过期帧、空目标、并发 Goal 和取消；
  - 测试结束后无节点/进程残留。
- 新增 `training/verify_task_action_032.py`：
  - 独立发布单瓶检测快照并发送 `RunStackTask` Goal；
  - 记录 Feedback/Result 和隔离节点日志到仓库外验收目录；
  - 不修改视觉节点、不启动真实相机或机械臂。

## 7. 验收标准

| 检查项 | 通过条件 |
| --- | --- |
| 构建与测试 | `colcon build --symlink-install --packages-select fr_auto_stack_task` 成功；任务包所有旧测试和新增测试通过；`flake8`/`pep257` 对新增文件通过 |
| Topic 接入 | 隔离域发布合法单瓶 `DetectedObjectArray` 后，节点缓存并成功处理；`frame_id`、时间戳和置信度不符时按映射错误码拒绝 |
| dry-run | `dry_run=true` 返回 `success=true`、`placed_count=1`、`error_code=OK`；无假夹爪事件、无运动记录；Feedback 包含 `waiting_for_observations → validating → planning → dry_run_complete` |
| fake 执行 | `execution_backend=fake`、`dry_run=false` 时 8 阶段全部执行，Feedback 阶段顺序正确、`progress` 从 `0.0` 单调到 `1.0`，`current_index=0`、`total=1`；夹爪事件为 `open → close → open`；`real_placed_count=0`、`transform_placeholder=true`、`timing_placeholder=true` |
| 非法 Goal | `target_count=0` 或 `target_count=2` 返回 `INVALID_GOAL`，不执行规划后的运动 |
| 视觉拒绝 | 空目标、过期、低置信度、错误类别、错误 frame、NaN/Inf 等不触发夹爪和运动，错误码映射正确 |
| 后端禁用 | 默认 `execution_backend=disabled` 时 `dry_run=false` 返回 `ROBOT_NOT_READY`，不启动任何运动或夹爪动作 |
| 并发限制 | 活动 Goal 运行期间第二个 Goal 被拒绝，原 Goal 继续完成；不会并发运动 |
| 取消 | 在阶段边界取消返回 `CANCELLED`，不再发送后续阶段 Feedback；闭合后取消不自动张开 |
| 超时 | 没有视觉消息时等待 `observation_timeout_s` 后返回 `TIMEOUT`；已缓存过期快照返回 `STALE_DETECTION` |
| 安全边界 | 全程不连接 Fairino、真实相机、MoveIt 或真实 `ros2_control`；测试后无任务节点、假控制器、相机或视觉节点残留 |
| 文档回填 | 完成后回填本文档、`docs/steps/README.md`、`docs/REFACTORING.md`、`docs/INTERFACES.md` 和 `docs/COMMAND_CHEATSHEET.md` |

## 8. 运行与验收命令草案

以下命令在实现完成后执行，先使用隔离 ROS 域 `95`：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=95
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/fr_auto_stack_ros_log_032
mkdir -p "$ROS_LOG_DIR"

colcon build --symlink-install --packages-select fr_auto_stack_task
source install/setup.bash
colcon test --packages-select fr_auto_stack_task
colcon test-result --test-result-base build/fr_auto_stack_task
```

手动启动任务节点（仅隔离测试，不使用真机）：

```bash
ros2 run fr_auto_stack_task task_node --ros-args \
  -p execution_backend:=fake \
  -p place_position_m:="[0.40, 0.20, 0.25]" \
  -p fake_phase_delay_s:=0.2
```

在隔离测试域内由验证脚本发布单瓶 `DetectedObjectArray` 后发送 Goal：

```bash
ros2 action send_goal /task/run_stack_task \
  fr_auto_stack_interfaces/action/RunStackTask \
  "{target_count: 1, dry_run: true}" --feedback

ros2 action send_goal /task/run_stack_task \
  fr_auto_stack_interfaces/action/RunStackTask \
  "{target_count: 1, dry_run: false}" --feedback
```

预期：

- dry-run Result：`success=true`、`placed_count=1`、`error_code=OK`，无夹爪/运动记录；
- fake 执行 Result：`success=true`、`placed_count=1`、`error_code=OK`，
  message 明确 `fake backend` 和 `real_placed_count=0`；
- 默认 `execution_backend=disabled` 时非 dry-run 返回 `ROBOT_NOT_READY`。

## 9. 风险、回退与后续

### 9.1 主要风险

- **回调饥饿**：如果 Action 执行回调阻塞了订阅回调，节点收不到检测数据或取消；
  因此必须使用多线程执行器和并发回调组，并用集成测试验证；
- **结果语义**：`RunStackTask.Result` 没有模拟标志字段，fake 后端的
  `placed_count` 不能被当成真机搬运成功；日志、message 和任务记录必须保留
  `real_placed_count=0`；
- **只支持单目标**：`target_count > 1` 在第一版直接拒绝，不假装支持多目标；
- **dry-run 范围有限**：第一版只检查目标规划和工作空间/安全高度，不等同于
  MoveIt/IK/碰撞可行性；
- **取消粒度**：当前状态机只在阶段边界检查取消；真机 adapter 若需要中断
  正在执行的运动，必须在后续步骤中接入控制器取消并重新验收。

### 9.2 回退方式

- 新节点和测试都放在 `fr_auto_stack_task` 内，不修改接口生成文件；
- 不启用新节点时，步骤 027/031 的现有仿真入口和测试保持不变；
- 若任务节点测试发现并发或 Action 状态不一致，先停用节点入口，保留纯 Python
  `task_session` 和步骤 031 规划器，待问题定位后再启用。

### 9.3 下一步

步骤 032 验收后，下一步再做：

1. 实现 `ros2_control`/`FollowJointTrajectory` 适配器，把任务节点的
   `MotionBackend` 从进程内假后端换成 `mock_components/GenericSystem`；
2. 用 `robot_state_publisher`、`ros2_control` mock controller 和
   `task_node` 组成完整 launch；
3. 真机恢复后，再接入真实相机 `target_frame:=base_link` 和低速、急停可触达的
   真机联调。

## 实际执行记录

### 实现文件

- `src/fr_auto_stack_task/fr_auto_stack_task/task_session.py`
  - 纯 Python 任务会话，不导入 `rclpy`；
  - `TaskSessionConfig`、`TaskGoalRequest`、`TaskFeedback`、`TaskOutcome`、
    `TaskSessionError`、`validate_goal_request()`、`map_vision_error()`、
    `map_task_error()`、`plan_targets()`、`run_dry_run()`、`run_fake_task()`；
  - `dry_run` 不创建或调用夹爪/运动后端；`fake` 默认使用
    `FakeGripperBackend`、`RecordingMotionBackend` 与
    `placeholder_flange_tcp_transform()`；
  - 第一阶段校准到：Goal 校验、错误码映射、dry-run、fake 8 阶段、取消与超时，
    所有失败分支均在调用假夹爪/运动后端前返回。
- `src/fr_auto_stack_task/fr_auto_stack_task/task_node.py`
  - 节点 `fr_auto_stack_task_node`，入口 `ros2 run fr_auto_stack_task task_node`；
  - 订阅 `/vision/detected_objects`，QoS 为
    `RELIABLE + KEEP_LAST(1) + VOLATILE`；
  - 提供 `/task/run_stack_task` Action（`RunStackTask`）；
  - 使用 `ReentrantCallbackGroup` 与外部 `MultiThreadedExecutor`，
    保证 Action 执行期间订阅、取消和新 Goal 回调仍可处理；
  - 默认 `execution_backend=disabled`：`dry_run=true` 可执行，
    `dry_run=false` 立即返回 `ROBOT_NOT_READY`；
  - `execution_backend=fake` 仅用于隔离测试；
  - 同一时间只允许一个活动/待执行 Goal，第二个 Goal 在 `goal_callback`
    返回 `GoalResponse.REJECT`；
  - 共享状态由锁保护，取消请求通过共享事件在阶段边界生效；
  - Feedback 发布使用 `RELIABLE + KEEP_LAST(64) + VOLATILE`。
- `src/fr_auto_stack_task/fr_auto_stack_task/gripper_task.py`
  - `run_pick_place()` 增加可选 `phase_callback: Callable[[str, bool], None] | None = None`；
  - 进入阶段时以 `(phase, False)` 通知，阶段完成时以 `(phase, True)` 通知；
  - 回调异常只记 warning，不影响原状态机；旧调用方式保持不变。
- `src/fr_auto_stack_task/setup.py`
  - 增加入口 `task_node = fr_auto_stack_task.task_node:main`。
- `src/fr_auto_stack_task/package.xml`
  - 增加 `<exec_depend>fr_auto_stack_interfaces</exec_depend>`。
- `src/fr_auto_stack_task/test/test_task_session.py`
  - 覆盖 Goal 校验、错误码映射、dry-run 成功/失败、fake 8 阶段、
    夹爪 `open -> close -> open`、闭合后取消不自动张开、过期/空目标/
    低置信度/错误 frame/NaN/工作空间越界、disabled 后端拒绝等。
- `src/fr_auto_stack_task/test/test_task_node.py`
  - 使用隔离 ROS 域启动真实 `task_node` 入口，验证订阅缓存、Action
    Goal/Feedback/Result、无消息超时、过期帧、空目标、并发第二 Goal 拒绝、
    运行中取消、非法启动参数退出码与无残留进程。
- `training/verify_task_action_032.py`
  - 独立验收脚本，使用隔离域 `95`，通过 `ros2 run fr_auto_stack_task task_node`
    启动节点并发布合法/非法单瓶 `DetectedObjectArray` 快照，保存日志与汇总到
    仓库外验收目录。

### 构建与测试结果

- `colcon build --symlink-install --packages-select fr_auto_stack_task`：成功；
- 包内 `pytest -q test`：`98 passed`；
- `colcon test` 后 `colcon test-result`：
  `98 tests, 0 errors, 0 failures, 0 skipped`；
- 新增/修改文件通过 `flake8 --max-line-length=79` 与
  `pydocstyle --convention=pep257` 检查。

### 独立验收结果

- 验收环境：`ROS_DOMAIN_ID=95`、`ROS_LOCALHOST_ONLY=1`；
- 结果：`passed=True`，`total_checks=101`，`failed_checks=[]`；
- 产物目录：
  `{{TRAINING_ROOT}}/task_action_032/`，
  包含 `summary.json`、`node_disabled.log`、`node_fake.log` 和 `node_logs/`；
- 两个任务节点子进程退出码均为 `0`，验收结束后无任务节点残留；
- 验收场景覆盖：
  - 无视觉消息超时：`TIMEOUT`，`placed_count=0`；
  - `target_count=2`：`INVALID_GOAL`；
  - disabled 后端非 dry-run：`ROBOT_NOT_READY`；
  - 合法 dry-run：`OK`，`placed_count=1`，无夹爪/运动动作；
  - 过期检测：`STALE_DETECTION`；
  - 空 objects：`NO_OBJECTS`；
  - 低置信度/错误 frame/NaN 等：`INVALID_OBSERVATION`；
  - 工作空间越界：`WORKSPACE_VIOLATION`；
  - fake 成功执行：`OK`，`placed_count=1`，8/8 阶段完成，
    夹爪事件 `open -> close -> open`，`real_placed_count=0`，
    `transform_placeholder=true`、`timing_placeholder=true`；
  - 活动 Goal 期间并发第二 Goal：第二个 Goal 返回 `accepted=False`；
  - 运行中取消：`CANCELED`，`error_code=CANCELLED`，`placed_count=0`，
    不再发送后续阶段 Feedback。

### 实现与草案的差异

1. `execution_backend=disabled` 且 `dry_run=false` 时，在等待视觉观测之前
   直接返回 `ROBOT_NOT_READY`，避免无意义等待；
2. Action Feedback 使用 `KEEP_LAST(64)`，而非 `ActionServer` 默认深度 10；
   原因是 fake 执行瞬间会产生 12 条 Feedback，默认深度会丢失最早的
   `waiting_for_observations` 与 `validating`；
3. 取消时对 Goal 句柄调用 `goal_handle.canceled()`，Result 的
   `success=false`、`error_code=CANCELLED`；
4. `rclpy` 的 `ActionClient` 在被拒绝时不返回 `None`，而是返回
   `ClientGoalHandle(accepted=False)`，测试按 `accepted` 字段判断；
5. 阶段 Feedback 的 `progress`：进入 8 个执行阶段中的第 `i` 个（0 基）时为
   `i/8.0`，`retreating` 完成后发送同阶段 `progress=1.0`；`current_index=0`，
   `total=1`。

### 遗留项与下一步

- 未接入 `ros2_control` / `FollowJointTrajectory`，也未把任务节点接到
  `mock_components/GenericSystem` 的完整 launch；`fake` 的
  `placed_count=1` 只代表假后端完成 8 阶段，不代表真实搬运；
- 未做 MoveIt/IK/碰撞可行性检查；`dry_run` 只覆盖数据、目标、工作空间与
  最低安全高度校验；
- 未连接 Fairino、真实相机、MoveIt 或真实 `ros2_control`；
- 下一步：实现 `FollowJointTrajectory` / `ros2_control` 运动适配器与
  `mock_components` 完整 launch 回归；真机恢复后再做真实相机
  `vision_node target_frame:=base_link` 的低速联调。
