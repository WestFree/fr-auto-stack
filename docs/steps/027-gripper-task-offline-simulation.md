# 步骤 027：夹爪接口抽象与夹爪搬运任务状态机（离线 / 假硬件）

> 状态：已完成（离线/假硬件；真机验证待后续）
> 所属阶段：阶段 4（任务）与假硬件验证
> 前置条件：步骤 026 已给出 `T_flange_gripper_tcp` 平移部分，旋转和开合时序暂用离线占位；步骤 015 的假硬件/日志演练框架可复用
> 安全级别：只在离线环境和 `mock_components/GenericSystem` 假硬件上运行；不连接 Fairino，不启动真实相机，不向真机发送任何机械臂或夹爪命令
> 最近更新：2026-12-22
> 后续变更：步骤 029 已新增当前真机夹爪版 `fairino5_v6_gripper.urdf`；本步骤历史记录保留，后续复跑夹爪假硬件演练使用新 URDF

## 背景与目标

现有 `fr_auto_stack_task` 仍保留纸箱/吸盘时代的原型：

- 旧公式使用 `0.188 m` 吸盘偏置；
- 旧流程是顶吸/释放，没有夹爪张开、闭合和保持阶段；
- 直接操作机器人 RPC 或 DO 会把硬件细节混进任务逻辑。

当前末端已换成由 Fairino 工具 DO 控制的两指夹爪，因此需要把任务层改成夹爪版本。
本步骤的目标是：

1. 在任务包中建立与硬件解耦的夹爪接口；
2. 用假的夹爪实现和假硬件完成整套“抓取—搬运—放置”状态机；
3. 验证阶段顺序、夹爪指令时序、失败注入和清理逻辑；
4. 为后续真实视觉目标接入预留统一接口。

## 1. 本步骤边界

### 1.1 本步骤要做

- `GripperBackend` 抽象接口：`open()`、`close()`、状态查询；
- `FakeGripperBackend`：记录开合事件、支持故障注入，不访问任何硬件；
- `FairinoToolDOGripper`：按 `DO0/DO1` 映射实现，但只通过 mock RPC 做单元测试，
  本步骤不连接真机；
- 夹爪搬运任务状态机：从抓取上方接近到撤离的 8 个阶段；
- 夹爪任务在假硬件上的日志演练、失败注入和单元测试；
- 结果日志、验收记录和文档回填。

### 1.2 本步骤不做

- 不连接 Fairino，不运行 `arm_control`，不发送真实 RPC/DO 命令；
- 不启动 RealSense，不把 YOLO 输出直接接入任务执行；
- 不做 eye-in-hand 标定，不使用 `base_link → camera` 静态 TF；
- 不验证真实夹持是否成功（夹爪没有夹持反馈，见第 4 节）；
- 不修改或删除步骤 015 的 `single_carton_demo.py`、`single_carton_sim.py` 等历史原型。

## 2. 数据流与模块边界

目标数据流：

```text
目标位姿（base_link 下的 gripper_tcp 位姿）
        │
        ▼
夹爪搬运任务状态机（fr_auto_stack_task）
        │                      │
        │ 运动目标（flange 位姿）│ 开/合指令
        ▼                      ▼
运动执行器接口             GripperBackend
        │                      │
        ▼                      ▼
假硬件 ros2_control      FakeGripperBackend（本步骤）
                           或 FairinoToolDOGripper（真机步骤才启用）
```

边界要求：

1. 任务状态机只调用抽象接口，不直接调用 Fairino RPC，也不直接写 DO；
2. 唯一持有 Fairino RPC 的硬件适配层负责 `SetToolDO`；
3. 步骤 027 的演练入口只实例化 `FakeGripperBackend`；`FairinoToolDOGripper`
   只在单元测试中注入 mock RPC，不创建真实连接；
4. 目标位姿和放置位姿由外部注入，假硬件演练使用固定测试值，
   不从相机或未验收的标定结果读取。
5. 步骤 026 的 `yaw_mount` 和夹爪开合时间尚未实测，离线演练使用可注入的
   `T_flange_gripper_tcp` 与占位时间；日志和结果中必须标明
   `transform_placeholder=true` / `timing_placeholder=true`，不得用于真机。

模块划分：

```text
src/fr_auto_stack_task/fr_auto_stack_task/
├── gripper_interface.py        # 夹爪抽象、FakeGripperBackend、Fairino DO 适配
├── gripper_task.py             # 夹爪搬运状态机和阶段定义
├── gripper_pick_place_demo.py  # 离线日志演练入口
└── gripper_pick_place_sim.py   # 假硬件 ros2_control 演练入口
```

测试放在 `src/fr_auto_stack_task/test/`。

## 3. 夹爪接口定义

### 3.1 命令状态

夹爪没有位置、电流或夹持反馈，因此接口中的状态只能表示“最近一次成功下发的命令”，
不能表示“真实夹住了”：

```text
GripperCommandState:
    UNKNOWN  # 尚未下发过指令
    OPEN     # 最近一次成功下发张开指令
    CLOSED   # 最近一次成功下发闭合指令
    FAULT    # 指令下发失败或夹爪适配层报错
```

### 3.2 抽象接口

```python
class GripperBackend:
    def open(self) -> bool: ...
    def close(self) -> bool: ...
    def commanded_state(self) -> GripperCommandState: ...
    def settle_time_s(self) -> tuple[float, float]: ...
```

语义约定：

- `open()`：下发张开指令并等待 `T_open`，成功返回 `True`；
- `close()`：下发闭合指令并等待 `T_close`，成功返回 `True`；
- 返回 `True` 只代表指令已被底层接受且等待了设定时间，不代表夹住了物体；
- 底层异常、超时或 RPC 返回错误时抛出明确的异常/返回失败，任务层必须进入失败处理。

### 3.3 `FakeGripperBackend`

- 不进行任何网络、串口、RPC 或 DO 操作；
- 记录每一次命令事件：`时间戳、命令（open/close）、调用阶段、结果`；
- 支持测试注入：`fail_on_command`、超时、返回 `False`；
- 测试结束后可直接导出事件列表，供断言和日志报告使用。

### 3.4 `FairinoToolDOGripper`

按已实测的映射实现：

```text
张开：SetToolDO(0, 1)，SetToolDO(1, 0)
闭合：SetToolDO(0, 0)，SetToolDO(1, 1)
```

两路信号必须互斥写入，不能同时为 1；写入顺序和失败回滚策略在实现中固定并测试。
本步骤只注入 mock RPC 对象做单元测试，禁止在测试或演示入口中创建真实 RPC 连接。

### 3.5 `T_flange_gripper_tcp` 与目标位姿转换

步骤 026 得到的 `T_flange_gripper_tcp` 用于把任务层的 TCP 目标转换为法兰目标：

```text
T_base_tcp   = 目标夹持中心在 base_link 下的位姿
T_base_flange = T_base_tcp · inverse(T_flange_gripper_tcp)
```

任务层只规划和记录 `gripper_tcp` 的目标轨迹；运动层最终执行法兰位姿。
禁止再使用 `0.188 m` 吸盘偏置或旧的顶面中心公式。

## 4. 夹爪任务状态机

### 4.1 阶段顺序

第一版固定为 8 个执行阶段：

| 序号 | 阶段名 `phase` | 目标 | 夹爪命令/状态 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | `idle` | 等待开始 | 初始化前状态未知 | 启动时先显式执行张开并等待稳定 |
| 1 | `approaching_above` | 移动到抓取点上方安全高度 | 张开 | 目标为 `grasp_tcp + [0, 0, H_approach]`，姿态与抓取姿态一致 |
| 2 | `descending_to_grasp` | 垂直到达抓取位姿 | 保持张开 | 目标为 `grasp_tcp` |
| 3 | `closing_gripper` | 闭合夹爪 | 发送闭合，等待 `T_close` | 无夹持反馈，只能记录“已下发闭合” |
| 4 | `lifting` | 垂直抬升到搬运安全高度 | 保持闭合 | 目标为 `grasp_tcp + [0, 0, H_lift]` |
| 5 | `transporting` | 平移到放置点上方安全高度 | 保持闭合 | 目标为 `place_tcp + [0, 0, H_approach]` |
| 6 | `descending_to_place` | 垂直到达放置位姿 | 保持闭合 | 目标为 `place_tcp` |
| 7 | `opening_gripper` | 张开夹爪释放物体 | 发送张开，等待 `T_open` | 释放后不再夹持 |
| 8 | `retreating` | 垂直到达撤离安全高度 | 保持张开 | 目标为 `place_tcp + [0, 0, H_retreat]` |

全部成功后进入 `completed`；任一阶段失败或取消进入 `aborted`。

### 4.2 伪代码

```text
def run_pick_place(grasp_tcp_base, place_tcp_base, params):
    # 1. 显式初始化：先张开，避免夹具带着未知状态开始
    gripper.open()
    wait(gripper.open_settle_s)

    # 2. 从上方接近抓取点
    move_tcp("approaching_above", above(grasp_tcp_base, params.approach_height))
    move_tcp("descending_to_grasp", grasp_tcp_base)

    # 3. 闭合夹爪：只确认指令下发和等待时间，不确认物理夹持
    set_phase("closing_gripper")
    if not gripper.close():
        abort("GRIPPER_TIMEOUT", phase="closing_gripper")
    wait(gripper.close_settle_s)

    # 4. 抬起并搬运
    move_tcp("lifting", above(grasp_tcp_base, params.lift_height))
    move_tcp("transporting", above(place_tcp_base, params.approach_height))
    move_tcp("descending_to_place", place_tcp_base)

    # 5. 释放并撤离
    set_phase("opening_gripper")
    if not gripper.open():
        abort("GRIPPER_TIMEOUT", phase="opening_gripper")
    wait(gripper.open_settle_s)
    move_tcp("retreating", above(place_tcp_base, params.retreat_height))

    return success(phases=8, real_placed_count=0, simulated_placed_count=1)
```

### 4.3 失败与安全策略

| 失败发生位置 | 夹爪处理 | 运动处理 | 错误码示例 |
| --- | --- | --- | --- |
| 在 `closing_gripper` 之前 | 保持张开 | 立即停止，不上报搬运成功 | `MOTION_TIMEOUT`、`UNREACHABLE`、`INVALID_TARGET` |
| `closing_gripper` 指令失败 | 标记 `FAULT`，不再继续 | 停止在当前位姿 | `GRIPPER_TIMEOUT`、`GRIPPER_FAULT` |
| 已闭合、尚未释放（`lifting`/`transporting`/`descending_to_place`） | **保持闭合，不自动张开** | 停止并上报失败阶段 | `MOTION_TIMEOUT`、`TASK_CANCELLED`、`GRASP_UNCONFIRMED` |
| 已释放之后（`opening_gripper`/`retreating`） | 保持张开 | 停止或仅在确认安全时继续撤离 | `MOTION_TIMEOUT`、`GRIPPER_TIMEOUT` |

补充规则：

- 取消任务（cancel）与失败按相同安全策略处理，不能在半空自动松开夹爪；
- 物体可能已被夹住时，程序只能停止并交给现场人员处理，不能假设“再开一次就安全”；
- 每个阶段结束时记录：阶段名、目标位姿、实际位姿、时间戳、夹爪命令状态、结果；
- 失败时明确输出失败阶段、错误码和最后已知夹爪命令状态。

### 4.4 “开环夹持”限制

当前夹爪通过 Fairino 工具 DO 开环控制，**没有夹持位置、电流、力矩或接触反馈**。
因此必须遵守：

1. `close()` 返回成功不等于夹住了瓶子；
2. 第一版任务状态机只能宣称“已执行闭合命令”，不能宣称“抓取成功”；
3. 日志里必须区分：
   - `commanded_state`：最近成功下发的夹爪命令状态；
   - `confirmed_state`：真实夹持结果（本步骤始终为 `unconfirmed`）；
4. 若后续需要确认真实抓取结果，需在抬升后增加视觉复检或人工确认；
5. 真实抓取测试不能依赖“程序显示成功”判断，必须由项目负责人现场确认。

## 5. 参数定义

### 5.1 来自步骤 026 的实测参数

| 参数 | 含义 | 来源 |
| --- | --- | --- |
| `T_flange_gripper_tcp` | 法兰到夹持中心的平移/旋转 | 步骤 026 |
| `T_open` | 张开稳定时间 | 步骤 026 的 G20 |
| `T_close` | 闭合稳定时间 | 步骤 026 的 G21 |

在 G20/G21 未实测前，假硬件演练可以使用占位值（例如 `0.5 s`），
但占位值必须在日志中标记为 `placeholder=true`，不得用于真机。

### 5.2 任务路径参数

| 参数 | 含义 | 单位 | 假硬件演练示例值（仅演示） |
| --- | --- | --- | --- |
| `grasp_tcp_base` | 抓取时 `gripper_tcp` 在 `base_link` 下的位姿 | m / rad | `[0.40, -0.20, 0.25]`，姿态竖直向下 |
| `place_tcp_base` | 放置时 `gripper_tcp` 在 `base_link` 下的位姿 | m / rad | `[0.40, 0.20, 0.25]`，姿态与抓取一致 |
| `approach_height` | 抓取/放置点上方接近高度 | m | `0.10` |
| `lift_height` | 闭合后的抬升高度 | m | `0.10` |
| `retreat_height` | 释放后的撤离高度 | m | `0.10` |

示例值只用于假硬件场景，不代表真实桌面的安全高度；真实参数必须由现场确认。
姿态约定：任务层用 `gripper_tcp` 的目标姿态表示抓取姿态，不直接使用吸盘顶吸的固定 `yaw=0` 公式。

## 6. 离线演练与假硬件演练

### 6.1 两种运行模式

1. **离线日志演练**：不启动 ROS，不启动假硬件；用 `FakeGripperBackend` +
   内存运动执行器检查状态机顺序、日志和失败注入；
2. **假硬件演练**：复用步骤 015 的 `mock_components/GenericSystem` 与
   `joint_state_broadcaster` / `joint_trajectory_controller`，加入
   `FakeGripperBackend`，检查从 TCP 目标到关节轨迹、假硬件反馈、实际 TCP 到位误差、
   夹爪命令事件顺序和失败注入。

### 6.2 实际命令

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

# 离线日志演练（成功流程）
OUT="$PWD/../fr_auto_stack_training/gripper_sim_027"
/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_demo \
  --output "$OUT/offline_demo/success.json"

# 阶段失败注入
/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_demo \
  --fail-at lifting \
  --output "$OUT/offline_demo/fail_lifting.json"

# 假硬件演练（脚本内使用 ROS_DOMAIN_ID=104、ROS_LOCALHOST_ONLY=1）
/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_sim \
  --urdf src/fr_auto_stack_task/urdf/fairino5_v6.urdf \
  --output "$OUT/success"

# 假硬件失败注入（预期任务中止、退出码 1）
/usr/bin/python3 -B -m fr_auto_stack_task.gripper_pick_place_sim \
  --urdf src/fr_auto_stack_task/urdf/fairino5_v6.urdf \
  --open-time 0.05 --close-time 0.05 \
  --fail-at lifting \
  --output "$OUT/fail_lifting"
```

失败注入命令返回码 `1` 表示任务按预期中止，并不表示测试框架崩溃；判断失败注入是否
通过应查看结果 JSON 中 `acceptance.passed`、`task.failed_phase` 和
`task.final_commanded_state`。

### 6.3 输出记录

演练输出必须包含：

- 8 个阶段的完成顺序和每阶段目标/实际 TCP 位姿；
- 夹爪事件序列：`open → close → open`；
- 位置/姿态误差；
- `simulated_placed_count` 与 `real_placed_count`（真实计数恒为 `0`）；
- 失败注入时：失败阶段、错误码、已执行阶段、夹爪最后命令状态；
- 假硬件节点和进程清理情况。

## 7. 测试与验收标准

### 7.1 单元测试

| 测试项 | 通过条件 |
| --- | --- |
| DO 映射 | `open` 产生 `DO0=1, DO1=0`；`close` 产生 `DO0=0, DO1=1`；两路互斥 |
| 抽象边界 | 任务状态机只依赖接口；假硬件演练中不创建 Fairino RPC 连接 |
| 阶段顺序 | 成功流程的 8 个阶段严格按顺序执行，无跳步、重复或遗漏 |
| 夹爪命令时序 | 完整流程事件序列为 `open → close → open`，且分别发生在接近前、夹取时、释放时 |
| 坐标转换 | 由 `T_flange_gripper_tcp` 反算法兰目标正确；代码中不再出现旧 `0.188 m` 偏置 |
| 失败注入 | 8 个阶段逐一注入失败，均进入 `aborted`，错误码和失败阶段正确，且不继续后续阶段 |
| 安全策略 | 闭合后失败不自动张开；取消任务与失败处理一致 |
| 超时 | 运动超时、夹爪指令超时能被识别并上报，不会无限等待 |
| 非法目标 | NaN、不可达、超出工作空间或低于安全高度的目标在运动前被拒绝 |
| 日志真实性 | 日志包含 `commanded_state` 与 `unconfirmed`，不把闭合命令成功写成真实抓取成功 |

### 7.2 假硬件演练验收

| 检查项 | 通过条件 |
| --- | --- |
| 成功流程 | 8 个阶段全部完成，假硬件末端 TCP 到位误差位置 `≤ 1 mm`、姿态 `≤ 0.5°` |
| 夹爪事件 | FakeGripper 记录恰为 `open → close → open`，`T_open/T_close` 使用步骤 026 值或标记为 placeholder |
| 失败流程 | 至少验证 `descending_to_grasp`、`closing_gripper`、`lifting` 三处失败注入，全部按安全策略停止 |
| 坐标链 | 末端实际位姿验证 `gripper_tcp` 偏差在允许范围内，不使用吸盘偏置 |
| 进程清理 | 假硬件/演示结束后无残留 ROS 进程 |
| 安全边界 | 全程未连接 Fairino、未打开真实相机、未发送真实运动/夹爪命令 |

## 8. 后续衔接

- 步骤 027 完成后，任务层已经能接收 `base_link` 下的 `gripper_tcp` 目标并输出夹爪动作；
- 无真机阶段可以继续做：eye-in-hand 工具链与 TF 的离线配置校验、视觉目标到任务目标
  的纯数据接口测试，以及不依赖硬件的安全策略回归；
- 真实机械臂低速验证、真实夹持确认、夹爪安装角和开合时间实测、放置精度验证留到
  真机可用后的独立步骤，不在本步骤中执行；
- 步骤 026 仍为“进行中”，本步骤的 `[0, 0, 0.175] m` 平移和单位旋转只是离线占位，
  `yaw_mount` 与 `T_open/T_close` 未确认前不得带入真机控制。

## 实际执行记录

2026-12-22 在无真机条件下完成步骤 027：

- 新增/完善模块：
  - `gripper_interface.py`：`GripperBackend` 抽象、`FakeGripperBackend`、
    `FairinoToolDOGripper` 注入式 mock RPC 适配，以及 `GripperTimeoutError`；
  - `gripper_task.py`：`RigidTransform`、8 阶段状态机、取消策略、占位标记和
    失败/超时错误码映射；
  - `gripper_pick_place_demo.py`：纯离线日志演练；
  - `gripper_pick_place_sim.py`：隔离 `mock_components/GenericSystem` 假硬件演练；
  - `fr5_kinematics.py`：支持显式 `terminal_link` / `tip_offset`、目标姿态 IK 和
    笛卡尔关节路径采样，原有吸盘调用保持向后兼容。
- 构建与单元测试：
  - `colcon build --symlink-install --packages-select fr_auto_stack_task` 成功；
  - `pytest -q src/fr_auto_stack_task/test`：`33 passed`；
  - `colcon test --packages-select fr_auto_stack_task` 后
    `colcon test-result`：`33 tests, 0 errors, 0 failures, 0 skipped`；
  - 对本次修改的 8 个 Python 文件运行 `flake8`，无报错。
- 纯离线演练：
  - 成功流程：`completed`，`8/8` 阶段，夹爪命令序列 `open -> close -> open`，
    `simulated_placed_count=1`、`real_placed_count=0`，
    `confirmed_state=unconfirmed`，`transform_placeholder=True`、
    `timing_placeholder=True`，退出码 `0`；
  - `lifting` 失败注入：在 `lifting` 中止，错误码 `MOTION_TIMEOUT`，
    最终夹爪保持 `closed`，未自动张开，退出码 `1`。
- 假硬件成功流程（`mock_components/GenericSystem`，ROS 域 `104`，仅本机）：
  - 8 个阶段全部完成，6 个运动阶段均有 `JointState` 反馈；
  - 夹爪事件为 `open -> close -> open`，`simulated_placed_count=1`、
    `real_placed_count=0`；
  - 6 段实际法兰/TCP 到位位置误差最大值 `1.77e-12 m`（显示 `0.000 mm`），
    姿态误差 `0.000°`，达到步骤要求的 `≤1 mm / ≤0.5°`；
  - 结果 JSON 中 `transform_placeholder=True`、`timing_placeholder=True`、
    `confirmed_state=unconfirmed`，`acceptance.passed=True`；
  - 控制器收到 SIGINT 后完成控制器停用、硬件 deactivate/shutdown，
    `controller_returncode=0`。
- 假硬件失败注入（均按预期中止，退出码 `1`，`acceptance.passed=True`）：
  - `descending_to_grasp`：完成 `1/8`，错误码 `MOTION_TIMEOUT`，夹爪保持 `open`；
  - `closing_gripper`：完成 `2/8`，错误码 `GRIPPER_FAULT`，最终状态 `fault`；
  - `lifting`：完成 `3/8`，错误码 `MOTION_TIMEOUT`，最终保持 `closed`，未自动张开。
- 回归与清理：
  - 步骤 015 `single_carton_sim` 复跑通过，8 阶段末端误差均为 `0.00 mm`；
  - 结束时检查无 `ros2_control_node`、`controller_manager`、spawner、相机或视觉节点残留；
  - 全程未连接 Fairino、未启动 MoveIt 或真实机器人驱动，未发真实运动或夹爪命令。
- 过程中发现并修复一个假硬件时序问题：轨迹 Action 返回成功后立即读取
  `JointState`，会读到前一个 100 Hz 周期的反馈，曾出现约 `1.19 mm` 的瞬态误差；
  改为在 Action 返回后记录当前计数，等待新一帧并确认进入容差后再判定到位。
  复盘已记录在 `docs/PROBLEMS_AND_LESSONS.md` 的 `SIM-02`。
- 验收产物位于仓库外
  `../fr_auto_stack_training/gripper_sim_027/`：
  `offline_demo/`、`success/`、`fail_descending_to_grasp/`、`fail_closing_gripper/`、
  `fail_lifting/` 和 `regression_step015/`。
