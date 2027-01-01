# 步骤 028：Eye-in-hand 外参复采与 `flange → camera` 验收

> 状态：已完成（2026-12-30 按完全版定稿：正式真机多轮 8/8 验证通过；`config/site/eye_in_hand.yaml` 当前为 `quality_passed: true`、`provisional: false`，以下为标定与临时接受过程的历史记录）
> 所属阶段：阶段 2 / 4（感知与标定，真实抓取前置）
> 前置条件：步骤 026 已定义 `T_flange_gripper_tcp`；步骤 027 已完成离线/假硬件夹爪流程；步骤 022 的采集与求解工具可复用
> 安全级别：采集阶段由项目负责人确认现场安全后人工拖动示教移动机械臂；采集程序只读取法兰位姿与识别标定板，不发送运动命令；TF 验收阶段不发送任何机械臂或夹爪命令
> 最近更新：2026-12-25

## 背景与目标

要做“相机看到瓶子 → 机械臂夹爪抓取”，必须知道相机相对机械臂法兰的固定变换：

```text
T_flange_camera：把 camera_color_optical_frame 下的点变换到 flange
```

首轮 eye-in-hand 采集已经完成，但求解结果未通过步骤 022 的质量门槛，
因此**没有写入** `config/site/eye_in_hand.yaml`。本步骤要在不修改验收门槛的前提下，
先解决导致残差偏大的现场刚性问题，复采并求解出可验收的 `T_flange_camera`；
若项目负责人决定临时接受首轮结果，则按显式、可追溯的临时方案处理。

通过后需要形成：

1. 通过质量门槛的现场标定 session 和 `config/site/eye_in_hand.yaml`（不提交 Git）；
2. 静态 TF：`flange → camera_color_optical_frame`；
3. 与步骤 026 的静态 TF：`flange → gripper_tcp` 一起组成完整工具链；
4. 验收 `camera → flange → base_link` 的三维点变换和 `gripper_tcp` 目标换算。

## 1. 坐标系与数学关系

沿用步骤 022 的坐标系命名，不混用泛称 `tool0`：

| 坐标系 | 含义 | 来源 |
| --- | --- | --- |
| `base_link` | 机械臂基座坐标系 | 机器人运动学 / URDF |
| `flange` | 机械臂法兰安装面坐标系 | 控制器法兰位姿 / URDF |
| `camera_color_optical_frame` | 彩色相机光学坐标系，`x` 向右、`y` 向下、`z` 沿光轴向前 | RealSense |
| `gripper_tcp` | 夹爪有效夹持中心 | 步骤 026 实测 |

各帧之间的关系：

```text
base_link
   │  T_base_flange（机器人状态，随时间/位姿变化）
   ▼
 flange
   ├── T_flange_camera（本步骤标定的固定静态变换）
   │        ▼
   │   camera_color_optical_frame
   │
   └── T_flange_gripper_tcp（步骤 026 实测的固定静态变换）
            ▼
        gripper_tcp
```

关键公式：

```text
# 相机点到 base_link
p_base = T_base_flange · T_flange_camera · p_camera

# 相机点到 flange
p_flange = T_flange_camera · p_camera

# 抓取目标：base_link 下的 TCP 目标换算为 flange 目标
T_base_flange = T_base_tcp · inverse(T_flange_gripper_tcp)
```

`config/site/eye_in_hand.yaml` 中 `translation_m` 和 `rotation` 描述的是
`flange` 下 `camera_color_optical_frame` 的位姿，语义与步骤 022 第 8 节一致：

```text
p_flange = R · p_camera + t
```

不得再发布旧的 `base_link → camera_color_optical_frame` 静态 TF。

## 2. 首轮标定事实回顾

首轮 session：

```text
config/site/eye_in_hand_sessions/20261221_185458/
```

首轮数据质量本身并不差：

- 有效样本 `30` 组，PnP 重投影误差 `0.205–0.918 px`；
- 板面倾角 `17.9°–41.6°`，距离约 `250–583 mm`；
- 运动覆盖平移跨度 `[REDACTED] m`，最大相对旋转 `92.0°`；
- 留一重算漂移只有 `0.77 mm / 0.120°`。

求解结果与失败项：

| 检查/算法 | 结果 | 门槛/说明 |
| --- | --- | --- |
| 选定算法 | DANIILIDIS | 五算法中按当前规则选定 |
| 重建板平移残差 RMS | `4.33 mm` | 门槛 `≤ 5.0 mm`，通过 |
| 重建板平移残差最大 | `11.31 mm` | 门槛 `≤ 10.0 mm`，**未通过** |
| 重建板旋转残差 RMS | `0.766°` | 门槛 `≤ 0.5°`，**未通过** |
| 重建板旋转残差最大 | `1.463°` | 门槛 `≤ 1.0°`，**未通过** |
| 五算法最大平移差 | `46.79 mm` | 门槛 `≤ 10.0 mm`，**未通过** |

逐算法结果：

| 算法 | 平移 `t`（m） | 重建板平移 RMS / 最大 | 重建板旋转 RMS / 最大 |
| --- | --- | --- | --- |
| TSAI | `[REDACTED]` | `4.34 / 11.21 mm` | `0.764 / 1.461°` |
| PARK | `[REDACTED]` | `4.33 / 11.18 mm` | `0.764 / 1.459°` |
| HORAUD | `[REDACTED]` | `4.34 / 11.18 mm` | `0.764 / 1.457°` |
| DANIILIDIS | `[REDACTED]` | `4.33 / 11.31 mm` | `0.766 / 1.463°` |
| ANDREFF | `[REDACTED]` | `24.08 / 37.73 mm` | `0.765 / 1.460°` |

诊断结论（来自步骤 022）：

1. ANDREFF 是明显离群项；TSAI、PARK、HORAUD、DANIILIDIS 四者互相只差约 `1.37 mm / 0.12°`；
2. 不是 OpenCV PnP 标志、相机内参/畸变模型或标定板尺寸缩放问题；
3. 剩余约 `0.76°` 的随机旋转残差，最可能来自相机支架/转接板的机械柔性、
   标定板支座轻微晃动或机器人负载下的结构变形；
4. 当前 `config/site/eye_in_hand.yaml` 不存在，首轮结果不得被当作已验收外参。

## 3. 两条可选路线

### 3.1 路线 A（推荐）：解决刚性后复采

适用条件：希望得到真正通过质量门槛、可用于真实抓取的外参。

执行顺序：

1. **检查并加强相机支架刚性**
   - 检查相机支架、转接板、紧固螺钉和悬臂长度；
   - 若是塑料/3D 打印悬臂或细长支架，优先换成金属刚性支架，或增加三角筋/加厚转接板；
   - 给相机线缆做应力释放，避免线缆拉力通过支架传到相机；
   - 检查相机本体与支架之间是否有可见松动。
2. **检查并加强标定板支座刚性**
   - 标定板应贴在硬质平板（亚克力、铝板、木板等）上，不能只靠软纸或悬空胶带；
   - 标定板支座用夹具/螺钉/重物可靠固定在桌面上，不能轻碰就移动；
   - 采集期间不要用手接触标定板、相机支架或转接板。
3. **复采前的静态重复性诊断**
   - 机械臂和标定板都保持静止，相机连续采集约 `20` 帧（约 `1 s` 间隔）；
   - 观察同一标定板的 PnP 位姿是否稳定；
   - 建议诊断目标：同一静止位姿下，PnP 板位姿平移极差 `≤ 1.0 mm`、旋转极差 `≤ 0.2°`；
   - 再轻轻按压/拨动支架和标定板支座，确认不会产生明显位姿跳变；
   - 如果静止帧本身抖动或轻碰就变化，先修刚性，不要急着正式开始标定。
4. **正式复采**
   - 沿用步骤 022 的采集工具和 session 格式，新 session 不覆盖旧 session；
   - 有效样本建议 `35–50` 组（门槛至少 `20` 组）；
   - 姿态覆盖：绕多个轴旋转、板面倾角约 `15°–45°`、距离约 `250–600 mm`；
   - 让标定板出现在画面中心、边缘和不同象限，保证最大相对旋转与旋转轴多样性；
   - 每次移动到位后等机械臂和相机完全静止再触发采集，避免运动模糊和读取时刻不一致；
   - 采集过程保持光照稳定，避免强反光遮挡标记。
5. **离线求解**
   - 使用步骤 022 的五算法求解与质量检查工具；
   - 必须全部满足第 4 节门槛，才能原子写入 `config/site/eye_in_hand.yaml`；
   - 不为了通过而修改门槛；如果个别样本明显是采集失误（例如触碰、未停稳），
     可以离线诊断，但必须保留原始 session 和删除理由，不能无理由挑样本凑门槛。

### 3.2 路线 B（2026-12-21 已选择）：显式临时接受第二轮结果

只有项目负责人明确决定“暂不解决刚性、先用首轮结果推进”时才允许采用。

**当前决定**：项目负责人已选择路线 B，并在第二轮 45 组样本采集后决定
停止继续标定，按第二轮结果作为第一版外参推进。已写入的
`config/site/eye_in_hand.yaml` 保留了 `quality_passed: false`、
`acceptance_status: provisional_accepted_by_owner` 和全部失败检查项；
以下限制继续有效，后续正式版本仍需按路线 A 复采替换。

要求：

1. 写入的临时配置必须保留 `metadata.quality_passed: false` 和所有失败检查项，
   并标记 `acceptance_status: provisional_accepted_by_owner`；
2. 文档中明确说明当前第二轮临时版本局限：
   - 平移 RMS `3.87 mm`、最大 `8.76 mm`；
   - 旋转 RMS `0.812°`、最大 `2.772°`；
   - 五算法平移差 `27.33 mm`；
   - 在 `0.2 m` 力臂处，仅 `0.812°` 旋转误差就约对应 `2.8 mm` RMS 偏移，
     最大 `2.772°` 对应约 `9.7 mm` 偏移；叠加平移误差后末端定位可能达到厘米级；
3. 临时外参只能用于低速、小范围、低风险、有急停保护的验证；
   不得用于高速运动、精密放置或对外承诺精度；
4. 正式发布或更高要求前必须按路线 A 复采；
5. 不得把临时配置标成 `quality_passed: true`，也不得覆盖旧 session 记录。

> 当前状态：已按项目负责人决定写入第二轮临时配置
> `config/site/eye_in_hand.yaml`，后续第一版开发按这一版展开；
> 旧首轮 session 保留，首轮临时配置已被第二轮结果覆盖。

## 4. 质量门槛（不修改）

沿用步骤 022 的初始质量门槛，必须全部通过：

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

任一检查失败时：

- 求解器返回非零退出码；
- 不写入或覆盖 `config/site/eye_in_hand.yaml`；
- 根据失败项决定补采或修复刚性，不修改门槛凑通过。

## 5. TF 发布与链路验收

### 5.1 配置写入

路线 A 通过后，`config/site/eye_in_hand.yaml` 至少包含：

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
  session: ...
```

该文件位于 `config/site/`，已被 `.gitignore` 忽略，不提交 Git。
步骤 026 的 `config/site/gripper.yaml` 同样不入库。

### 5.2 静态 TF

在 `fr_auto_stack_bringup` 中发布：

```text
flange → camera_color_optical_frame   （来自 eye_in_hand.yaml）
flange → gripper_tcp                  （来自 gripper.yaml）
```

不再发布：

```text
base_link → camera_color_optical_frame（旧 eye-to-hand 静态 TF，已失效）
```

`base_link → flange` 必须来自机器人真实状态或假硬件状态（URDF/机器人状态发布），
不能写成常量静态 TF。

### 5.3 验收内容

1. **离线矩阵自检**
   - 用 session 中记录的 `T_base_flange_i` 与求得的 `T_flange_camera` 重算；
   - 独立手算与节点/脚本发布变换的矩阵乘结果误差应 `< 1e-6 m`；
   - 确认旋转矩阵正交、行列式为 `+1`、平移单位是米。
2. **假硬件/静态位姿下的 TF 链验收**
   - 用假硬件或固定机器人位姿提供 `base_link → flange`；
   - 发布 `flange → camera_color_optical_frame`；
   - 运行 `vision_node target_frame:=base_link`（瓶子放在视野中）；
   - 确认消息 `header.frame_id` 为 `base_link`；
   - 节点输出的三维点与独立按 `T_base_flange · T_flange_camera · p_camera` 手算结果误差 `≤ 1 mm`；
   - 确认没有叠加吸盘 `0.188 m` 偏置。
3. **夹爪 TCP 链路验收**
   - 检查 `T_flange_gripper_tcp` 与 `T_flange_camera` 同时可被 TF2 查询；
   - 对一个已知相机系点，分别计算其到 `flange`、到 `gripper_tcp`、到 `base_link` 的坐标，
     验证变换方向与步骤 026 定义一致；
   - 在 RViz 或调试输出中确认 `gripper_tcp` 位于两指夹持中心，而不是旧吸盘末端。
4. **可选的机器人状态只读验收**
   - 如需读取真实法兰位姿，必须先获得项目负责人确认并保持机械臂静止；
   - 只读取位姿，不发送运动命令；确认结束后恢复安全状态。

## 6. 安全要求

- 采集之前确认机械臂周围清场、急停可触达，由项目负责人确认后进入人工拖动示教；
- 采集程序只读法兰位姿和相机图像，不发送任何运动命令；
- 不在采集过程中触碰相机支架、转接板或标定板；
- 不运行 MoveIt / `ros2_control` 向真机发送运动；
- TF 验收阶段默认不连接 Fairino；若确需读取状态，按上一节要求执行；
- 测试结束后关闭相机、节点和求解脚本，确认无残留进程。

## 7. 验收标准

| 检查项 | 通过条件 |
| --- | --- |
| 标定配置 | 路线 A：`eye_in_hand.yaml` 存在、`quality_passed: true`、全部质量门槛通过；路线 B：明确标记 `provisional_accepted_by_owner` 和失败项 |
| 矩阵合法性 | 旋转矩阵正交、行列式 `+1`，平移单位米，`parent_frame=flange`、`child_frame=camera_color_optical_frame` |
| 矩阵复算 | 离线复算误差 `< 1e-6 m` |
| TF 发布 | 只发布 `flange → camera_color_optical_frame` 与 `flange → gripper_tcp`；无旧的 `base_link → camera` 静态 TF |
| 视觉输出 | `vision_node target_frame:=base_link` 的输出与独立手算一致（静态场景误差 `≤ 1 mm`），`frame_id` 正确 |
| 工具链 | `T_flange_gripper_tcp` 与 `T_flange_camera` 链路均通过 TF2 查询验证，无吸盘偏置 |
| 记录 | 新 session、求解结果和回填记录完整，未修改验收门槛，旧 session 保留 |

## 8. 项目负责人决定记录

2026-12-21 项目负责人先决定第一版选择路线 B；完成第二轮 45 组样本采集后，
进一步决定：**停止继续标定，按第二轮 `20261221_210813` 结果写入配置，
后续第一版开发按这一版展开**。

- 当前 `config/site/eye_in_hand.yaml` 来自第二轮 session，保留
  `quality_passed: false`、`provisional: true` 和全部失败项；
- 不修改质量门槛，不把临时版本标成通过；
- 该版本只用于第一版低速、小范围、低风险验证；
- 正式发布或需要更高精度时，仍按路线 A 解决系统残差后复采并通过全部门槛。

## 实际执行记录

### 2026-12-21 首轮临时配置写入（历史）

执行命令：

```bash
cd {{REPO_ROOT}}
PYTHONPATH="$PWD/src/fr_auto_stack_calibration${PYTHONPATH:+:$PYTHONPATH}" \
  /usr/bin/python3 -m fr_auto_stack_calibration.eye_in_hand_solve \
  --session config/site/eye_in_hand_sessions/20261221_185458 \
  --output config/site/eye_in_hand.yaml \
  --accept-provisional
```

求解摘要：

- 有效样本数：`30`；
- 选定算法：`DANIILIDIS`；
- `translation_m = [REDACTED]`；
- 重建板平移残差 RMS `4.33 mm` / 最大 `11.31 mm`；
- 重建板旋转残差 RMS `0.766°` / 最大 `1.463°`；
- 五算法最大平移差 `46.79 mm`，旋转差 `0.123°`；
- 留一重算漂移 `0.77 mm / 0.120°`。

写入状态：

- `config/site/eye_in_hand.yaml` 已存在，且被 `.gitignore` 的 `config/site/` 规则忽略；
- `metadata.quality_passed: false`；
- `metadata.acceptance_status: provisional_accepted_by_owner`；
- `metadata.provisional: true`；
- `metadata.known_failed_checks`：
  `translation_max`、`rotation_rms`、`rotation_max`、`method_translation_spread`；
- 新增求解器 `--accept-provisional` 选项及单元测试，测试文件
  `src/fr_auto_stack_calibration/test/test_eye_in_hand_calibration.py`
  11 项全部通过。

### 2026-12-21 第二轮复采与当前临时配置写入

第二轮 session：

```text
config/site/eye_in_hand_sessions/20261221_210813/
```

采集与严格求解摘要：

- 有效样本 `45` 组，拒绝 `49` 次；
- PnP 重投影误差 `0.302–0.946 px`；
- 标定板倾角 `17.6°–44.3°`，距离 `215–502 mm`；
- 选定算法 `TSAI`；
- 平移残差 RMS `3.87 mm` / 最大 `8.76 mm`（通过）；
- 旋转残差 RMS `0.812°` / 最大 `2.772°`（未通过）；
- 五算法最大平移差 `27.33 mm`（未通过），最大旋转差 `0.073°`（通过）；
- 留一重算漂移 `0.77 mm / 0.067°`（通过）；
- 运动覆盖最大相对旋转 `105.7°`，轴分布 `[REDACTED]`（通过）。

项目负责人确认停止标定后，执行：

```bash
cd {{REPO_ROOT}}
PYTHONPATH="$PWD/src/fr_auto_stack_calibration${PYTHONPATH:+:$PYTHONPATH}" \
  /usr/bin/python3 -m fr_auto_stack_calibration.eye_in_hand_solve \
  --session config/site/eye_in_hand_sessions/20261221_210813 \
  --output config/site/eye_in_hand.yaml \
  --accept-provisional
```

写入状态：

- `config/site/eye_in_hand.yaml` 已更新为第二轮结果，并继续被 `.gitignore` 忽略；
- `metadata.method: TSAI`、`metadata.sample_count: 45`；
- `translation_m = [REDACTED]`；
- `metadata.quality_passed: false`；
- `metadata.acceptance_status: provisional_accepted_by_owner`；
- `metadata.provisional: true`；
- `metadata.known_failed_checks`：
  `rotation_rms`、`rotation_max`、`method_translation_spread`；
- `metadata.source_session` 指向 `config/site/eye_in_hand_sessions/20261221_210813`；
- 首轮 session `20261221_185458` 保留作历史对照。

2026-12-25 步骤 030 已完成：

- `fr_auto_stack_bringup` 读取 `eye_in_hand.yaml` 并发布
  `flange → camera_color_optical_frame` 静态 TF；
- 与步骤 026/029 的 `flange → gripper_tcp` 一起完成离线 TF2 完整链路验收
  （`base_link → flange → camera/gripper_tcp`）；
- 临时结果发布时输出明确 warning，并保留 `quality_passed=false` 与三项失败检查。

仍待后续：

- 真机恢复后执行 `vision_node target_frame:=base_link` 的完整链路验收
  （静态场景误差 `≤ 1 mm`）；
- 正式版本仍需按路线 A 复采并通过全部质量门槛后替换临时外参。
