# 步骤 030：Eye-in-hand TF 工具链发布与离线验收

> 状态：已完成（离线发布与链路验收 + 后续正式真机多轮 8/8 执行验证；2026-12-30 手眼标定定为完全版，以下为当时离线验收记录）
> 所属阶段：阶段 2 / 4（感知与标定 → 任务工具链）
> 前置条件：步骤 028 已按项目负责人决定写入第二轮临时 `config/site/eye_in_hand.yaml`；步骤 029 已在 `src/fr_auto_stack_task/urdf/fairino5_v6_gripper.urdf` 中提供 `flange → gripper_tcp` 固定关节
> 安全级别：仅离线配置发布与 TF 校验，不连接 Fairino、相机、MoveIt 或真实 `ros2_control`
> 最近更新：2026-12-25

## 背景与目标

步骤 028 已把第二轮 eye-in-hand 标定结果写入不入库的
`config/site/eye_in_hand.yaml`，但该结果仍保留：

- `metadata.quality_passed: false`；
- `metadata.provisional: true`；
- `metadata.acceptance_status: provisional_accepted_by_owner`；
- 失败检查项 `rotation_rms`、`rotation_max`、`method_translation_spread`。

步骤 029 已在夹爪版 URDF 中固定 `flange → gripper_tcp = [0, 0, 0.175] m`。
本步骤补齐从标定配置到 TF2 的实际发布链路，只解决“可发布、可查询、可验收”，
不修改标定数值，也不解除临时结果的限制。

本步骤要完成：

1. 在 `fr_auto_stack_bringup` 中读取并严格校验 `config/site/eye_in_hand.yaml`；
2. 发布唯一静态 TF：`flange → camera_color_optical_frame`；
3. 校验 `flange → gripper_tcp` 仅由夹爪 URDF/robot_state_publisher 提供，不重复发布；
4. 在隔离 ROS 域中用虚拟关节状态验证完整 TF 链
   `base_link → flange → camera_color_optical_frame` 和
   `base_link → flange → gripper_tcp`；
5. 确认临时标定配置会输出明确警告，不能被静默当成高质量结果。

## 1. 边界与坐标约定

| frame | 含义 | 来源 |
| --- | --- | --- |
| `base_link` | 机械臂基座坐标系 | URDF / 机器人状态或假硬件 |
| `flange` | 机械臂法兰安装面坐标系，`+Z` 朝工具外伸方向 | URDF / 机器人状态或假硬件 |
| `camera_color_optical_frame` | 彩色相机光学坐标系，`x` 向右、`y` 向下、`z` 沿光轴向前 | eye-in-hand 标定配置 |
| `gripper_tcp` | 夹爪夹持中心，当前距指尖 `25 mm` | 夹爪版 URDF 固定关节 |

各段 TF 的所有者必须唯一：

```text
base_link
   │  T_base_flange（动态，来自机器人状态或假硬件；不能写成常量静态 TF）
   ▼
 flange
   ├── T_flange_camera（静态，来自 config/site/eye_in_hand.yaml）
   │        ▼
   │   camera_color_optical_frame
   │
   └── T_flange_gripper_tcp（静态，来自 fairino5_v6_gripper.urdf）
            ▼
        gripper_tcp
```

- 不再发布旧 eye-to-hand 的 `base_link → camera_color_optical_frame` 静态 TF；
- 不在 bringup 中重复发布 `flange → gripper_tcp`；
- 不把吸盘长度 `0.188 m`、夹爪 TCP `0.175 m` 写入相机外参或视觉坐标换算。

## 2. 配置格式与校验规则

`config/site/eye_in_hand.yaml` 描述法兰下相机光学坐标系的位姿：

```text
p_flange = R_flange_camera · p_camera + t_flange_camera
```

必填字段：

- `parent_frame` 必须精确等于 `flange`；
- `child_frame` 必须精确等于 `camera_color_optical_frame`；
- `translation_m` 必须是长度为 3 的有限数值向量，单位为米；
- `rotation_matrix` 必须是 3×3 有限数值矩阵，正交误差不超过 `1e-5`，行列式为 `+1`。

`metadata` 为可选映射；若存在则校验：

- `calibration_type`：若存在，必须为 `eye_in_hand`；
- `quality_passed`：若存在，必须是布尔值；
- `provisional`：若存在，必须是布尔值；
- `acceptance_status`：若存在，必须是非空字符串；
- `known_failed_checks`：若存在，必须是非空字符串列表。

节点启动时的质量提示规则：

- `quality_passed == true` 且 `provisional != true`：按正常通过状态记录日志；
- 缺少 `metadata`、`quality_passed != true` 或 `provisional == true`：
  发布配置中的 TF，但输出明确 warning，包含 `acceptance_status` 与失败检查项，
  并提示仅用于第一版低速、小范围、低风险验证；
- 配置缺失、YAML 非法、frame 错误、数值非有限或旋转矩阵非法时：
  直接报错并以非零退出码退出，不发布 TF、不静默回退。

`config/eye_in_hand.example.yaml` 仅作为格式示例，补上示例 metadata 并明确标为
`example_only`，不得当作现场标定配置使用。

## 3. 实现范围

在 `fr_auto_stack_bringup` 中新增/调整：

1. `transform_config.py`
   - 提供通用的有限数值、3 维向量、旋转矩阵校验；
   - 提供旋转矩阵与单位四元数 `(x, y, z, w)` 的互相转换；
   - 不依赖 ROS，便于单元测试。
2. `hand_eye_config.py`
   - 保留为旧 eye-to-hand 历史实现，API 与既有测试兼容；
   - 内部复用 `transform_config.py` 的通用校验；
   - 旧 `base_link → camera_color_optical_frame` 节点不参与当前启动链路。
3. `eye_in_hand_config.py`
   - 提供 `EyeInHandConfig`、`EyeInHandMetadata`、`EyeInHandConfigError`；
   - 严格校验 frame 与变换矩阵，解析并校验 `metadata`；
   - 提供 `load_eye_in_hand_config()`。
4. `eye_in_hand_tf_publisher.py`
   - 节点名 `eye_in_hand_tf_publisher`；
   - 参数 `site_config` 指定 `config/site/eye_in_hand.yaml`；
   - 使用 `tf2_ros.StaticTransformBroadcaster` 发布一次
     `flange → camera_color_optical_frame`；
   - 配置非法时输出 stderr 并返回非零退出码；
   - 收到 `KeyboardInterrupt` / `ExternalShutdownException` 时正常退出。
5. `setup.py`
   - 增加入口 `eye_in_hand_tf_publisher = fr_auto_stack_bringup.eye_in_hand_tf_publisher:main`。
6. `test/test_eye_in_hand_config.py`
   - 覆盖合法配置、缺失 metadata、错误 frame、NaN/Inf、非正交、镜像矩阵、
     metadata 类型错误、静态消息字段与四元数正确性。

## 4. 验收标准

| 检查项 | 通过条件 |
| --- | --- |
| 单元测试 | 新增配置测试与既有 `fr_auto_stack_bringup` 测试全部通过 |
| 构建与风格 | `colcon build --symlink-install --packages-select fr_auto_stack_bringup` 成功；`colcon test` 无失败；修改文件 flake8/pep257 通过 |
| 配置校验 | 缺字段、错误 frame、NaN/Inf、非正交或镜像矩阵、非法 metadata 均被拒绝 |
| 临时结果提示 | 加载当前 `config/site/eye_in_hand.yaml` 时输出 warning，保留 `provisional` 与失败项信息 |
| 静态 TF | 隔离域内 `tf2_echo flange camera_color_optical_frame` 的平移和四元数与配置换算一致（误差 `≤ 1e-6`） |
| 完整 TF 链 | 用 `robot_state_publisher` + 夹爪版 URDF、虚拟关节状态提供 `base_link → flange` 后，`flange → gripper_tcp`、`base_link → camera_color_optical_frame`、`base_link → gripper_tcp` 均可查询，且与矩阵手算一致 |
| 唯一发布者 | 未发布旧 `base_link → camera_color_optical_frame`；未在 bringup 重复发布 `flange → gripper_tcp` |
| 安全边界 | 不连接 Fairino、相机，不启动 MoveIt / 真实 `ros2_control`，不发送运动或夹爪命令；结束后无残留节点 |
| 记录 | 步骤 030 文档、`docs/steps/README.md`、`docs/REFACTORING.md`、`docs/COMMAND_CHEATSHEET.md` 回填实际结果 |

## 实际执行记录

2026-12-25 在无真机条件下完成步骤 030；仅执行本地代码、隔离 ROS 域离线验证
和文档回填。

### 1. 代码与配置

- 新增 `src/fr_auto_stack_bringup/fr_auto_stack_bringup/transform_config.py`：
  通用有限数值、3 维向量、旋转矩阵正交/行列式校验，以及旋转矩阵与四元数互转。
- `hand_eye_config.py` 保留旧 eye-to-hand 兼容接口并复用通用校验；
  旧 `hand_eye_tf_publisher` 仍只作历史实现，不参与当前启动链路。
- 新增 `eye_in_hand_config.py`：读取 `eye_in_hand.yaml`，强制
  `parent_frame=flange`、`child_frame=camera_color_optical_frame`，校验变换矩阵和
  `metadata`，并提供 `quality_warning()`。
- 新增 `eye_in_hand_tf_publisher.py` 和入口 `eye_in_hand_tf_publisher`：
  通过 `site_config` 参数加载站点 YAML，只发布一条静态 TF
  `flange → camera_color_optical_frame`。
- `config/eye_in_hand.example.yaml` 增加示例 `metadata`（`acceptance_status=example_only`）；
  `config/site/eye_in_hand.yaml` 未修改。
- 新增 `test/test_eye_in_hand_config.py`，覆盖合法配置、缺失 metadata、错误 frame、
  NaN/Inf、非正交/镜像矩阵、非法 metadata、静态消息字段与四元数正确性。

### 2. 构建、测试与配置加载

- `colcon build --symlink-install --packages-select fr_auto_stack_bringup`：成功；
  `ros2 pkg executables fr_auto_stack_bringup` 可见
  `eye_in_hand_tf_publisher` 和旧 `hand_eye_tf_publisher`。
- 包目录执行 `pytest -q test`：`54 passed, 1 skipped`（`test_copyright.py` 为模板跳过项），
  包含 `flake8` 和 `pep257` 通过。
- `colcon test --packages-select fr_auto_stack_bringup`：
  `55 tests, 0 errors, 0 failures, 1 skipped`。
- 加载 `config/site/eye_in_hand.yaml` 成功：`parent_frame=flange`、
  `child_frame=camera_color_optical_frame`、平移向量 `(3,)`、旋转矩阵 `(3, 3)`；
  保留 `metadata_present=true`、`quality_passed=false`、`provisional=true`、
  `acceptance_status=provisional_accepted_by_owner`，失败检查项
  `rotation_rms`、`rotation_max`、`method_translation_spread`。
- 发布器启动日志先输出临时标定 warning（包含上述状态与失败项，并提示仅用于第一版
  低速、小范围、低风险验证），随后输出
  `已发布静态 TF: flange -> camera_color_optical_frame`，没有把临时结果标成已通过。

### 3. 隔离域离线 TF 验收

在 `ROS_DOMAIN_ID=93`、`ROS_LOCALHOST_ONLY=1` 下用临时检查脚本验证，
结果 JSON 位于仓库外 `fr_auto_stack_training/tf_chain_030/`：

- **仅发布器阶段**：
  - `/tf_static` 只有 `flange → camera_color_optical_frame` 一条边；
  - TF2 查询平移与配置误差 `0.0 m`，旋转矩阵最大绝对误差 `3.33e-16`；
  - 没有 `base_link → camera_color_optical_frame`，也没有 `flange → gripper_tcp`。
- **完整工具链阶段**（加入 `robot_state_publisher` 加载夹爪版 URDF、
  `joint_state_publisher` 提供虚拟关节状态）：
  - `base_link → flange` 来自动态 TF，未出现在 `/tf_static`；
  - `flange → camera_color_optical_frame` 与配置一致：
    平移误差 `0.0 m`，旋转矩阵最大绝对误差 `3.33e-16`；
  - `flange → gripper_tcp` 与 URDF `gripper_tcp_fixed` 一致：
    平移误差 `0.0 m`，旋转误差 `0.0`；
  - `base_link → camera_color_optical_frame` 与
    `T_base_flange · T_flange_camera` 一致：
    平移误差 `1.67e-16 m`，旋转矩阵最大绝对误差 `4.44e-16`；
  - `base_link → gripper_tcp` 与
    `T_base_flange · T_flange_gripper_tcp` 一致：
    平移误差 `8.36e-17 m`，旋转误差 `0.0`；
  - `/tf_static` 中没有直接 `base_link → camera_color_optical_frame`、
    `base_link → gripper_tcp` 或 `base_link → flange`；
  - 检查项 `flange_camera_matches_config`、`flange_tcp_matches_urdf`、
    `base_camera_matches_chain`、`base_tcp_matches_chain` 及全部唯一发布检查均为
    `true`。
- **标准 CLI 复核**：用 `ros2 run tf2_ros tf2_echo` 依次查询
  `flange → camera_color_optical_frame`、`flange → gripper_tcp`、
  `base_link → camera_color_optical_frame`、`base_link → gripper_tcp`，
  四组均在 4 秒窗口内返回平移结果。

### 4. 非法配置检查

- 不传 `site_config`：退出码 `1`，stderr 输出
  `[ERROR] eye-in-hand 静态 TF 配置错误: 必须通过 site_config 指定 eye-in-hand 站点配置`。
- 临时把 `parent_frame` 改为 `base_link`：退出码 `1`，stderr 输出
  `[ERROR] eye-in-hand 静态 TF 配置错误: parent_frame 必须为 'flange'`。
- 以上两种情况均未发布任何 TF，也未静默回退。

### 5. 安全、清理与遗留项

- 未连接 Fairino、未启动 RealSense 相机、MoveIt 或真实 `ros2_control`，
  未发送任何机械臂或夹爪命令，未修改 `config/site/eye_in_hand.yaml`，未执行 `git commit`。
- 测试结束后检查进程表，无 `eye_in_hand_tf_publisher`、`robot_state_publisher`、
  `joint_state_publisher`、`step030_tf_check`、相机/视觉/控制器进程残留。
- 测试夹具日志备注：`robot_state_publisher` 对根 link 带惯量给出既有 KDL 警告；
  `joint_state_publisher` 在测试结束收到 SIGINT 时打印 `ExternalShutdownException`；
  两者不影响 TF 查询结果。
- 验收产物（仓库外 `fr_auto_stack_training/tf_chain_030/`）：
  `check_publisher_only.json`、`check_full_chain.json`、`publisher.log`、
  `robot_state_publisher.log`、`joint_state_publisher.log`、
  `invalid_missing_param.log`、`invalid_wrong_parent.log`。
- 仍待后续处理：
  - `config/site/eye_in_hand.yaml` 仍为临时接受版本，保留 `quality_passed=false`
    和三项失败检查，不能被当作通过质量门槛的正式标定；
  - 步骤 028 中依赖真实相机的 `vision_node target_frame:=base_link` 集成验收
    仍待真机恢复后执行；
  - 夹爪 `yaw_mount`、25 mm 深处有效开口、开合时序和真实夹持仍待实测。
