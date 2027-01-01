# 步骤 009：实现纯几何模块与合成数据单元测试

> 状态：已完成  
> 所属阶段：阶段 2（感知）  
> 前置条件：步骤 008 已完成；`fr_auto_stack_vision` 骨架可构建、可导入；用户报告实验仍在运行，不能干扰训练、GPU 和 `yolo_venv`  
> 执行方式：原定核心文件由项目负责人手输；用户反馈整文件手敲过慢、编程基础仍需加强后，按调整后的 D-025 改由助手生成可运行代码并负责讲解，项目负责人重点审阅关键逻辑，后续按需做小段手写练习  
> 安全级别：纯 Python 坐标计算、ROS 2 消息字段校验和合成数据单元测试；不启动节点、不打开相机、不加载模型、不访问 GPU、不修改虚拟环境或训练目录  
> 最近更新：2026-12-19

## 目标

在 `fr_auto_stack_vision` 开始写节点之前，先把最容易出错、也最需要亲自理解的几何与接口字段逻辑拆成可离线测试的纯 Python 模块：

1. 实现 `camera_color_optical_frame` 下的像素反投影；
2. 实现四元数归一化和绕 `+z` 轴的偏航角转四元数；
3. 使用 `tf2_geometry_msgs.do_transform_point` 做点坐标变换，不硬编码标定矩阵；
4. 按 `docs/INTERFACES.md` 的约定构造物体顶面中心 `Pose`；
5. 构造并校验 `DetectedObject` 和 `DetectedObjectArray` 的消息字段；
6. 用纯 CPU 合成数据单元测试覆盖正常值、边界和非法输入；
7. 不实现 ROS 节点，不接入 YOLO、相机或机械臂。

## 本步骤的实际分工

### 核心模块（助手落盘，项目负责人审阅）

| 文件 | 作用 |
| --- | --- |
| `src/fr_auto_stack_vision/fr_auto_stack_vision/geometry.py` | 感知几何计算和接口字段校验的核心模块；用户反馈整文件手敲效率低后，由助手补齐并通过测试，项目负责人重点阅读关键函数 |

### 助手直接生成的非核心文件

| 文件 | 改动 |
| --- | --- |
| `src/fr_auto_stack_vision/package.xml` | 为 TF2 点变换补充 `<depend>tf2_geometry_msgs</depend>` |
| `src/fr_auto_stack_vision/test/test_geometry.py` | 合成数据单元测试和边界/异常断言 |
| `docs/steps/009-geometry-and-tests.md` | 本步骤文档及执行结果回填 |
| `docs/steps/README.md`、`docs/REFACTORING.md` | 步骤索引、总纲状态和协作模式 D-025 |

## 要理解的概念

### 1. 像素反投影

相机彩色光学坐标系遵守 ROS 相机约定：`x` 向右、`y` 向下、`z` 沿光轴向前。对像素 `(u, v)` 和深度 `z`：

```text
x = (u - cx) * z / fx
y = (v - cy) * z / fy
z = depth_m
```

反投影结果必须先在 `camera_color_optical_frame` 下理解，再交给 TF2 变换到 `base_link`，不能直接当作 `camera_link` 下的点。

### 2. 四元数和顶面朝向

ROS 四元数顺序是 `(x, y, z, w)`。绕 `+z` 轴旋转 `yaw` 弧度的四元数是：

```text
(0, 0, sin(yaw / 2), cos(yaw / 2))
```

任何进入 `Pose.orientation` 的四元数都应先检查有限值和非零模长，再归一化；全零四元数必须报错。

### 3. TF2 点变换

`TransformStamped` 描述从 `child_frame_id` 到 `header.frame_id` 的变换。核心函数只接收调用方已经查询好的变换，不订阅 TF、不启动节点。节点阶段会在图像时间戳查询 `base_link <- camera_color_optical_frame` 后调用这个纯函数。

### 4. 物体顶面中心与消息约束

- `pose.position` 是物体顶面中心；
- `size.x/y/z` 必须为有限正数；
- `confidence` 必须在 `[0.0, 1.0]`；
- `header.frame_id` 非空，`header.stamp` 不能为零时间；
- `DetectedObjectArray` 中每个对象的 `header.frame_id` 和 `stamp` 必须与数组头一致。

## 执行过程

### 1. 生成核心模块

助手将核心模块写入：

```text
src/fr_auto_stack_vision/fr_auto_stack_vision/geometry.py
```

模块包含像素反投影、四元数归一化、TF2 点变换、顶面位姿构造以及
`DetectedObject`/`DetectedObjectArray` 构造与校验。说明注释使用中文，
标准 ROS 2 术语保留英文。

调整原因：用户反馈整文件手敲太慢、希望获得更多编程帮助；后续学习以
读懂关键逻辑、验证测试结果和做小段针对性修改为主，不要求机械重抄整文件。

### 2. 助手生成非核心文件

助手直接更新：

- `package.xml`：补充 `tf2_geometry_msgs` 依赖；
- `test/test_geometry.py`：添加合成数据单元测试；
- 相关步骤文档和总纲状态。

### 3. 构建和运行单元测试

助手在工作区执行以下 CPU 侧命令：

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash
source install/setup.bash

colcon build --packages-select fr_auto_stack_vision --symlink-install
python3 -m pytest -q src/fr_auto_stack_vision/test/test_geometry.py
```

只运行系统 Python 和 ROS 2 标准 Python 包；不打开相机、不导入 `ultralytics` 或 `torch`。

## 预期结果

- 核心模块可被 Python 导入；
- 反投影、四元数归一化、TF2 点变换、顶面位姿构造和消息校验均有单元测试覆盖；
- 合法输入计算正确，非法深度/内参/尺寸/置信度/四元数/Header 均抛出明确的 `ValueError`；
- `pytest` 全部通过；
- `fr_auto_stack_vision` 仍可单独构建；
- 没有新增节点可执行文件，没有启动 ROS 节点或访问真实硬件。

## 验收标准

- `src/fr_auto_stack_vision/fr_auto_stack_vision/geometry.py` 已生成并与测试保持一致，建议项目负责人阅读关键函数；
- `package.xml` 包含 `tf2_geometry_msgs` 依赖；
- `test/test_geometry.py` 的合成数据测试全部通过；
- `colcon build --packages-select fr_auto_stack_vision --symlink-install` 成功；
- 测试与模块不导入 GPU/训练依赖，不读取训练目录或 `yolo_venv`；
- 实际结果已回填，步骤索引和总纲状态已同步。

## 常见错误与排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| `ModuleNotFoundError: fr_auto_stack_vision.geometry` | 核心文件尚未生成或路径/文件名不一致 | 核对文件位于 `fr_auto_stack_vision/geometry.py`，再重新构建并 source |
| `ModuleNotFoundError: tf2_geometry_msgs` | 未 source `/opt/ros/humble/setup.bash` | 重新 source ROS 2，再运行测试 |
| 反投影测试的 `y` 符号不对 | 把像素 `v` 向下方向当成向上 | 光学坐标系 `y` 向下，使用 `y=(v-cy)*z/fy` |
| 四元数测试失败 | 忘记归一化或顺序写错 | 使用 `(x, y, z, w)` 顺序并先归一化 |
| TF2 变换结果偏差 | 旋转/平移顺序混淆 | 先施加旋转再施加平移，且使用单位四元数 |
| 修改了 GPU/训练相关文件 | 操作超出本步骤范围 | 立即停止并告知项目负责人，不尝试修复训练进程 |

## 安全说明

本步骤只允许 CPU 侧编辑、构建和单元测试：

- 不启动相机、RealSense、YOLO、MoveIt、`ros2_control` 或 Fairino 控制进程；
- 不执行 pip，不修改 `$HOME/yolo_venv`，不创建新虚拟环境；
- 不访问训练目录，不终止或重启训练进程；
- 构建和测试仅使用 `fr_auto_stack` 工作区与系统 ROS 2 Humble。

## 实际结果

### 0. 执行前状态

```text
提交 b26445b 已完成 007/008 基线；fr_auto_stack_vision 只有包骨架，
尚未创建 geometry.py；当前实验仍在运行，本步只使用 CPU 和系统 ROS 2。
```

### 1. 核心文件与非核心文件

```text
新增核心模块：
  src/fr_auto_stack_vision/fr_auto_stack_vision/geometry.py
  - pixel_to_optical_point：在 camera_color_optical_frame 中反投影
  - normalize_quaternion / yaw_to_quaternion：四元数校验与偏航角转换
  - transform_point：使用 tf2_geometry_msgs.do_transform_point 做点变换
  - make_top_face_pose：构造物体顶面中心 Pose
  - make_detected_object / make_detected_object_array：构造并校验接口消息
  - 使用 copy.deepcopy 避免 ROS 2 嵌套消息引用共享

非核心改动：
  package.xml 增加 tf2_geometry_msgs 依赖
  test/test_geometry.py 新增 14 项合成数据测试
  注释使用中文，标准 ROS 2 术语保留英文
```

### 2. 单元测试结果

```text
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest -q src/fr_auto_stack_vision/test/test_geometry.py

结果：
  .............. [100%]
  14 passed in 0.18s

风格检查：
  python3 -m flake8 --max-line-length=99 ...  -> 通过
  python3 -m pydocstyle ...                   -> 通过
```

### 3. 构建结果

```text
colcon build --packages-select fr_auto_stack_vision --symlink-install
  Starting >>> fr_auto_stack_vision
  Finished <<< fr_auto_stack_vision [30.8s]
  Summary: 1 package finished [31.0s]
  退出码为 0

ros2 pkg executables fr_auto_stack_vision -> 无输出（仍无节点，符合本步范围）
```

### 4. 结论与下一步

```text
步骤 009 验收通过：纯几何模块和 14 项 CPU 合成数据测试均完成，感知包可构建。
本步未启动相机、YOLO、MoveIt、ros2_control 或 Fairino，未修改 yolo_venv、
训练目录或旧备份。

阶段 2 仍为“进行中”，距离离线图像/rosbag 稳定输出检测结果还有节点与检测接入。
下一步建议编写步骤 010：创建视觉节点骨架和 mock 检测输入，在 CPU 上贯通
“检测结果构造 → DetectedObjectArray 发布/接收”的流程，仍不接相机、不加载
YOLO，不干扰正在运行的实验。
```
