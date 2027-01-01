# 步骤 015：固定工位的单箱模拟搬运

> 所属阶段：阶段 4（任务），单箱最小链路  
> 状态：日志流程与固定 A/B 假硬件演练均通过  
> 前置状态：项目负责人已确认[步骤 014](014-best-pt-vision-node-acceptance.md)的视觉验收通过

## 本步目标

机械臂基座固定，模拟机械臂的关节改变姿态，让吸盘工具中心点从取箱位置 A 移到放置位置 B。A、B 都提前在仿真场景中设定。单个纸箱始终留在 A，吸盘到达 A 顶面时只模拟贴合。后续抬升、横移和放置均演练末端动作。

本步在离线测试和假硬件仿真中执行。流程直接读取两组预设位姿，可独立于相机、TF 标定和托盘排样进行验收。

## 预设位置与工具

| 项目 | 含义 |
| --- | --- |
| `base_link` | 固定机械臂的基座坐标系，A 和 B 统一使用该坐标系，位置单位为米。 |
| A | 单个虚拟纸箱顶面的候选贴合位姿。纸箱尺寸复用已有规格，A 由仿真场景预设。 |
| B | 固定工位的模拟放置位姿，表示假设纸箱放稳时吸盘所在的顶面位置。B 的高度对应箱顶，考虑承载面高度与箱高。 |
| `suction_tip` | 模拟吸盘的工具中心点。A、B 均描述这个点的位姿，仿真确认贴合时也观察这个点。 |
| 工具朝向 | 在仿真里设定顶吸姿态，让吸盘贴合面与箱顶对齐。A、B 位姿和朝向统一从模拟配置读取。 |

具体坐标在选定仿真场景后填写。实施时先确认虚拟机械臂模型能达到两个位置，且工具坐标关系符合[接口与坐标约定](../INTERFACES.md)。

## 动作顺序

| 阶段 | 预期行为 |
| --- | --- |
| `moving_to_pick` | 模拟末端到达 A 上方。 |
| `descending_to_pick` | 模拟末端向 A 接近，直到 `suction_tip` 到达箱顶预设位姿。 |
| `grasping` | 记录一次模拟贴合事件。箱子保持在 A，吸盘的真空输出保持关闭。 |
| `lifting` | 模拟末端抬离 A。 |
| `moving_to_place` | 模拟末端移到 B 上方。 |
| `descending_to_place` | 模拟末端到达 B。 |
| `releasing` | 记录一次模拟放置事件。 |
| `retreating` | 模拟末端离开 B，结束本次流程。 |

## 实现和验证顺序

1. 在 `fr_auto_stack_task` 中先实现 A、B 参数校验及动作顺序。用假的运动适配器记录目标阶段和位姿，验证完整顺序；缺少位姿或某段失败时，记录原因并结束当前任务。
2. 在固定基座模型和假硬件上演示同一流程。用 A、B 标记顶面接触位置，按模拟关节反馈重建 `suction_tip` 轨迹。A 顶面贴合与 B 放置均记录为模拟事件，场景中的纸箱位置保持在 A。
3. 保存阶段结果、控制器日志和轨迹图。把纯日志验证与假硬件反馈证据分别记录。

后续接入 `RunStackTask` 时，沿用现有的 `dry_run=true` 语义，只做校验和规划。假硬件中的动作演示使用独立的仿真入口，避免将规划校验与模拟动作完成混为一谈。

## 第一小步：复现日志验收

日志程序使用 `base_link` 下的 A `(0.40, -0.20, 0.25) m`、B `(0.40, 0.20, 0.25) m` 和 `0.10 m` 上方偏移。以下两次运行只需 Python 标准库。

```bash
cd {{REPO_ROOT}}
export PYTHONPATH="$PWD/src/fr_auto_stack_task${PYTHONPATH:+:$PYTHONPATH}"
python3 -B -m fr_auto_stack_task.single_carton_demo
python3 -B -m fr_auto_stack_task.single_carton_demo --fail-at lifting
```

正常运行依次完成表中的 8 个阶段，输出 `实际搬运数量=0` 并返回退出码 `0`。注入 `lifting` 失败时，执行到模拟贴合后在 `lifting` 停止，退出码为 `1`。可在失败命令后执行 `echo $?` 查看。

## 第二小步：复现假硬件演练

演练读取已复制到本工程 `src/fr_auto_stack_task/urdf/` 的纯 FR5 v6 URDF（原始文件来自旧备份的 `fairino_description`），吸盘 TCP 取模型圆柱外端，工具 `+Z` 指向基座 `-Z`。程序按 URDF 关节限位对直线段采样求解，通过 `mock_components/GenericSystem` 及模拟轨迹控制器执行，再从模拟关节反馈反算末端。程序使用 ROS 域 `103`、本机通信和独立命名空间，退出时一并停止模拟控制器。

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD/src/fr_auto_stack_task${PYTHONPATH:+:$PYTHONPATH}"
FR5_URDF=src/fr_auto_stack_task/urdf/fairino5_v6.urdf
SIM_OUTPUT=$(mktemp -d /tmp/fr5-step015.XXXXXX)
/usr/bin/python3 -B -m fr_auto_stack_task.single_carton_sim \
  --urdf "$FR5_URDF" --output "$SIM_OUTPUT"
```

输出目录包含 `mock_controller.log`、`fr5_sim_result.json` 与 `fr5_sim_path.png`。本次验收覆盖关节限位、假硬件反馈、分段末端到点和顶吸朝向，场景碰撞与接触力学留待后续验证。

## 验收标准

- 基座在仿真中保持固定，`suction_tip` 先到 A 箱顶，再经过抬升、横移、到达 B 和回撤。
- 日志记录模拟贴合和模拟放置，纸箱在整段演示中留在 A。验收结果填写「单箱模拟流程完成」。
- A 或 B 缺失、位姿非法或某一模拟运动段失败时，记录对应原因或阶段并结束任务，后续阶段不再执行。
- 演示只使用仿真或假的运动适配器，未向实体机械臂或吸盘控制器发命令。

## 实测记录

| 项目 | 结果 |
| --- | --- |
| 日志演练的 A、B 与上方偏移 | 使用本节给出的预设值，上方点的 `z=0.35 m` |
| 日志顺序与退出码 | 正常运行完成 8 个阶段。逐个注入 8 个阶段的失败，均在指定阶段退出，后续阶段均未执行 |
| 非法参数 | 非有限坐标、缺少坐标、零偏移、非有限偏移和未知阶段均在流程开始前被拒绝，退出码为 `2` |
| 假硬件配置与退出 | 只加载 `FR5Mock`，日志确认退激活并成功关闭模拟硬件 |
| 仿真末端轨迹 | 8 个阶段均有 `JointState` 反馈计算结果。A、B 的 `z=0.25 m`，横移段 `z=0.35 m`，完成回撤 |
| 末端到点与顶吸朝向 | 模拟阶段末端位置误差小于 `0.01 mm`，姿态误差小于 `0.01°`，来自假硬件反馈计算 |
| 实际搬运数量 | `0` |

模拟流程验收后，可单独验证用步骤 014 的箱顶三维点替换 A。届时先检查 `camera_color_optical_frame` 到 `base_link` 的 TF2 变换，B 继续使用预设位置。
