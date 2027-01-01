# 步骤 006：初始化 Git 仓库并创建接口包骨架

> 状态：已完成  
> 所属阶段：阶段 1（接口与坐标系）的准备工作，与阶段 0 的步骤 005 并行  
> 前置条件：步骤 002、003、004 已完成；当前 `fr_auto_stack` 和其父目录都不是 Git 仓库；`exp017` 训练可以继续进行  
> 执行方式：由项目负责人在 `WORKSTATION` 执行并回传输出；本步骤不需要 GPU，也不需要打开 `yolo_venv`  
> 安全级别：Git 初始化、纯文本文件、创建空 ROS 2 包骨架和构建该单包；不运行视觉、相机、机械臂或 Fairino RPC  
> 最近更新：2026-12-19

## 目标

建立新工程的最小、可追溯骨架：

1. 在 `{{REPO_ROOT}}` 初始化独立 Git 仓库，不包含旧备份；
2. 添加 `.gitignore`、根 `README.md` 和 Apache-2.0 `LICENSE`；
3. 用标准 `ros2 pkg create` 创建第一个包 `fr_auto_stack_interfaces` 的空骨架；
4. 只构建这个包，确认 `colcon`、`install/` 和 `ros2 pkg prefix` 工作正常；
5. 通过本地提交形成第一个可回溯基线。

本步骤**不定义正式消息字段**。接口的字段、坐标语义和 Action 契约在下一步（步骤 007）先写成接口文档，再修改 CMakeLists/package.xml 并生成接口代码。

## 为什么现在可以做

用户确认 `exp017` 训练仍在进行，且训练使用 `$HOME/yolo_venv` 和 GPU。当前步骤：

- 不执行 pip，不改 `$HOME/yolo_venv`；
- 不运行 YOLO、相机或任何 GPU 程序；
- 只操作 `fr_auto_stack` 内的文档、Git 元数据和极小的空 ROS 2 包；
- 单包构建 `fr_auto_stack_interfaces` 不依赖视觉包和 Fairino SDK。

已核对：`fr_auto_stack` 和 `{{WORKSPACE_ROOT}}` 目前都不是 Git 仓库；Git 2.34.1；`/usr/share/common-licenses/Apache-2.0` 存在；`ros2 pkg create` 支持 `--license`、`--maintainer-name`、`--maintainer-email` 和 `--destination-directory`。

## 非目标

- 不创建 `fr_auto_stack_vision`、`fr_auto_stack_packing`、`fr_auto_stack_task`、`fr_auto_stack_bringup`；
- 不复制旧工程源码、旧 `install/`、日志、模型权重或 Fairino SDK；
- 不写消息/动作定义（留给步骤 007）；
- 不执行 pip，不运行 YOLO 推理，不打开相机流，不启动 `realsense2_camera` 节点；
- 不修改或终止 `exp017`，不触碰训练目录 `{{OTHER_TRAINING_DIR}}/`；
- 不配置公网 remote，不推送，不公开任何现场 IP、账号、密码、标定值或个人敏感路径；
- 不修改 `eno1`、默认路由或系统代理。

## 用户操作

以下操作都在 `WORKSTATION` 上执行。

### 0. 进入工作区并确认 Git 身份

```bash
cd {{REPO_ROOT}}

git rev-parse --show-toplevel 2>&1 || true
git config --get user.name || true
git config --get user.email || true
```

预期第一行显示 `fatal: 不是 git 仓库`；当前还没有初始化。`user.name` 和 `user.email` 若为空，可设置成**你愿意公开**的 Git 身份（本地仓库生效）：

```bash
git config user.name "<公开维护者名称>"
git config user.email "<公开联系邮箱>"
```

不要把真实密码或私人邮箱误当必要信息；如果暂时不想公开个人邮箱，可先填写一个项目用途邮箱。`fr_auto_stack_interfaces/package.xml` 也会包含维护者信息，因此请在初始化时确认公开身份。

### 1. 初始化仓库与基础文件

```bash
cd {{REPO_ROOT}}
git init -b main
cp /usr/share/common-licenses/Apache-2.0 LICENSE
```

在本目录创建 `.gitignore`，内容如下：

```gitignore
# ROS 2 / colcon build outputs
build/
install/
log/

# Python
__pycache__/
*.py[cod]
*.egg-info/
.pytest_cache/
.mypy_cache/
.ruff_cache/
.venv/
venv/

# IDE and local AI/tool settings
.vscode/
.idea/
*.swp
.claude/
.codex/

# Local logs and recordings
*.log
*.bag
*.mcap
*.db3

# Local / site-specific configuration and credentials
.env
config/local/
config/site/
```

在本目录创建最小 `README.md`，内容可先用：

```markdown
# FR Auto Stack

面向法奥 FR5 机械臂的 ROS 2 视觉、排样与任务重构工程。

当前状态：阶段 1（接口与坐标系）初始化中，功能尚未实现。

## 文档

- `docs/REFACTORING.md`：重构总纲、架构边界、路线图和决策记录；
- `docs/steps/README.md`：分步骤执行索引。

## 目录

- `src/`：第一方 ROS 2 包；
- `docs/`：设计、接口约定和执行记录。

## 许可证

第一方代码采用 Apache License 2.0，见根目录 `LICENSE`。
第三方代码、模型和 SDK 保留各自许可证，不因被本项目引用而改变。
```

说明：`LICENSE` 复制的是 Ubuntu 系统自带的完整 Apache-2.0 文本，不手工改写。

### 2. 检查忽略规则与初始文件

```bash
cd {{REPO_ROOT}}
git status --short
head -n 3 LICENSE
```

预期：

- Git 已初始化，当前在 `main` 分支；
- 只显示 `.gitignore`、`README.md`、`LICENSE` 和 `docs/` 等待跟踪文件；
- `LICENSE` 开头显示 `Apache License`；
- 不出现旧备份、构建产物或训练目录。

### 3. 创建 `fr_auto_stack_interfaces` 包骨架

先选择公开维护者名称和邮箱（替换成你的实际值），然后执行标准创建命令：

```bash
source /opt/ros/humble/setup.bash

ros2 pkg create fr_auto_stack_interfaces \
  --build-type ament_cmake \
  --license Apache-2.0 \
  --maintainer-name "<公开维护者名称>" \
  --maintainer-email "<公开联系邮箱>" \
  --description "Interfaces for FR Auto Stack" \
  --destination-directory src
```

注意：不要把 `<...>` 原样提交；如果 `src/fr_auto_stack_interfaces` 已存在，不要重复执行，先停下来检查。

检查生成文件：

```bash
find src/fr_auto_stack_interfaces -maxdepth 3 -type f -print | sort
grep -nE '<name>|<version>|<license>|maintainer' src/fr_auto_stack_interfaces/package.xml
sed -n '1,120p' src/fr_auto_stack_interfaces/CMakeLists.txt
```

预期：

- 存在 `package.xml`、`CMakeLists.txt`；
- `package.xml` 中包名为 `fr_auto_stack_interfaces`，许可证为 `Apache-2.0`；
- 当前包内**还没有**自定义 `.msg` / `.srv` / `.action`，这是本步骤的预期状态；
- 不需要在这一步手写或复制旧工程的任何接口文件。

### 4. 只构建接口包骨架

```bash
cd {{REPO_ROOT}}
source /opt/ros/humble/setup.bash

colcon build --packages-select fr_auto_stack_interfaces --symlink-install
```

仅当上一步成功后再加载并检查：

```bash
source install/setup.bash
ros2 pkg prefix fr_auto_stack_interfaces
ros2 pkg list | grep '^fr_auto_stack_interfaces$'
```

预期：

- `colcon` 报告 `Summary: 1 package finished`；
- `ros2 pkg prefix fr_auto_stack_interfaces` 返回
  `{{REPO_ROOT}}/install/fr_auto_stack_interfaces`（或等价的实际安装前缀）；
- `ros2 pkg list` 能找到 `fr_auto_stack_interfaces`；
- `build/`、`install/`、`log/` 被 `.gitignore` 忽略，不出现在 `git status` 中。

停止条件：若构建失败，保留完整错误输出，不删除文件或强行跳过；把完整输出贴回。

### 5. 首次本地提交

先检查将要纳入 Git 的文件：

```bash
cd {{REPO_ROOT}}
git status --short
git check-ignore build install log || true
```

确认没有 `build/`、`install/`、`log/`、备份目录、账号密码或现场标定值被跟踪后执行：

```bash
git add .gitignore README.md LICENSE docs src/fr_auto_stack_interfaces
git status --short
git commit -m "chore: bootstrap workspace and interface package"
git log -1 --oneline
git ls-files | head -n 30
```

说明：

- 这是本地提交，不配置 `git remote`，不推送；
- 若 Git 提示需要 `user.name`/`user.email`，回到第 0 节设置公开身份后再提交，不要使用伪造身份；
- `src/.gitkeep` 可以继续保留，也可以在确认 `src/fr_auto_stack_interfaces` 已存在后删除；本步骤不要求删除。

## 验收标准

- `fr_auto_stack/.git` 已存在，分支为 `main`，本地首次提交成功；
- 根目录存在 `.gitignore`、`README.md`、完整 Apache-2.0 `LICENSE`；
- `.gitignore` 忽略 `build/`、`install/`、`log/` 和常见本地敏感/缓存目录；
- 通过 `ros2 pkg create` 创建了 `fr_auto_stack_interfaces`，`package.xml` 标注 `Apache-2.0`；
- `colcon build --packages-select fr_auto_stack_interfaces --symlink-install` 成功；
- `ros2 pkg prefix fr_auto_stack_interfaces` 能找到安装前缀；
- Git 中没有旧备份、训练目录、账号密码、现场标定或构建产物；
- 本步骤没有修改 `yolo_venv`、训练进程、GPU、相机驱动或机械臂。

## 实际结果

### 0. 执行前状态

```text
git rev-parse --show-toplevel
  -> fatal: 不是 git 仓库（或者任何父目录）：.git
git config --get user.name
  -> WORKSTATION
git config --get user.email
  -> maintainer@example.com

执行前目录已有：
  .gitignore、LICENSE、Readme.md、docs/、src/.gitkeep
说明：Readme.md 在创建包前已重命名为标准名称 README.md。
```

### 1. Git 初始化与基础文件

```text
git init -b main
  -> 已初始化空的 Git 仓库于 {{REPO_ROOT}}/.git/
cp /usr/share/common-licenses/Apache-2.0 LICENSE
  -> 根 LICENSE 开头为 Apache License / Version 2.0, January 2004

检查 .gitignore：包含 build/、install/、log/、Python 缓存、IDE/本地工具目录、
日志与录制文件、.env 和 config/local、config/site。

重命名并补齐后，首次提交前的文件状态：
  .gitignore
  LICENSE
  README.md
  docs/
  src/fr_auto_stack_interfaces/
```

### 2. `ros2 pkg create` 结果

```text
执行命令：
  source /opt/ros/humble/setup.bash
  ros2 pkg create fr_auto_stack_interfaces \
    --build-type ament_cmake \
    --license Apache-2.0 \
    --maintainer-name "WORKSTATION" \
    --maintainer-email "maintainer@example.com" \
    --description "Interfaces for FR Auto Stack" \
    --destination-directory src

实际输出摘要：
  package name: fr_auto_stack_interfaces
  destination directory: {{REPO_ROOT}}/src
  package format: 3
  version: 0.0.0
  maintainer: ['WORKSTATION <maintainer@example.com>']
  licenses: ['Apache-2.0']
  build type: ament_cmake
  dependencies: []

生成文件：
  src/fr_auto_stack_interfaces/CMakeLists.txt
  src/fr_auto_stack_interfaces/LICENSE
  src/fr_auto_stack_interfaces/package.xml
  src/fr_auto_stack_interfaces/src/
  src/fr_auto_stack_interfaces/include/fr_auto_stack_interfaces/

package.xml 关键字段：
  <name>fr_auto_stack_interfaces</name>
  <version>0.0.0</version>
  <maintainer email="maintainer@example.com">WORKSTATION</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <test_depend>ament_lint_auto</test_depend>
  <test_depend>ament_lint_common</test_depend>

此时包内尚无自定义 .msg / .srv / .action，符合本步骤“只创建空骨架”的范围。
```

### 3. 构建和包发现结果

```text
colcon build --packages-select fr_auto_stack_interfaces --symlink-install
  -> Starting >>> fr_auto_stack_interfaces
  -> Finished <<< fr_auto_stack_interfaces [1min 0s]
  -> Summary: 1 package finished [1min 0s]

source install/setup.bash
ros2 pkg prefix fr_auto_stack_interfaces
  -> {{REPO_ROOT}}/install/fr_auto_stack_interfaces
ros2 pkg list | grep '^fr_auto_stack_interfaces$'
  -> fr_auto_stack_interfaces

build/ 和 install/ 已由 .gitignore 忽略，没有进入 Git。
```

### 4. 首次提交结果

```text
git check-ignore -v build install log
  -> 分别命中 .gitignore 的 build/、install/、log/ 规则

首次本地提交：
  4aab787c35a1b124739bf2a167c4006713c28ded
  4aab787 chore: bootstrap workspace and interface package
  作者：WORKSTATION <maintainer@example.com>

提交包含 14 个文件：
  .gitignore、README.md、LICENSE、docs/ 下全部文档、
  src/fr_auto_stack_interfaces/CMakeLists.txt、LICENSE、package.xml

确认包目录已存在后，已删除不再需要的 src/.gitkeep。
提交后 git status --short 为空；未配置远端、未推送。
```

### 5. 本步结论与下一步

```text
步骤 006 验收通过：
  - fr_auto_stack 已是独立 main 分支 Git 仓库；
  - Apache-2.0 LICENSE、README.md、.gitignore 已建立；
  - fr_auto_stack_interfaces 包骨架已创建并通过单包 colcon 构建；
  - ros2 pkg prefix 可定位安装前缀；
  - 本地首次提交 4aab787 已生成，工作区干净。

安全和隔离确认：
  - 本步骤没有修改 $HOME/yolo_venv，没有执行 pip；
  - 没有运行 YOLO、GPU 测试、相机节点或机械臂控制；
  - 没有修改、终止或触碰 exp017 训练目录与进程。

下一步：
  步骤 007 先编写接口与坐标约定文档，再定义第一批消息/动作并构建接口包。
  步骤 005 仍等待 exp017 训练结束后执行。
```
