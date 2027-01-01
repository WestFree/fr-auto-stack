# 步骤 021：卫生纸小物体合成数据集与 YOLO26n 训练

> 状态：已完成（数据集、两轮训练对比、val/test 与 6 张真实原图验收均通过）
> 所属阶段：阶段 2（感知）
> 前置条件：步骤 020 已确认当前目标为夹爪抓小物体；用户提供 `Paper/` 素材；GPU 可用
> 执行方式：助手编写生成、训练和评估工具并执行；项目负责人审阅数据集预览、训练指标和真实图结果
> 安全级别：只处理离线图片、合成训练数据和 GPU 训练；不连接机械臂、不启动相机、不发送任何机器人或夹爪命令
> 最近更新：2026-12-21

## 背景与目标

当前项目已经从纸箱 + 吸盘 + eye-to-hand 切换到小物体 + 夹爪 + eye-in-hand。
在重新进行 eye-in-hand 标定和夹爪任务改造之前，先利用用户提供的卫生纸素材训练
第一版小物体检测模型，给后续视觉节点和夹爪任务提供可用的检测权重。

本步骤目标：

1. 使用 `{{DATASET_INPUT_ROOT}}/Paper/` 中的 6 张原图和 6 张对齐抠图；
2. 沿用纸箱步骤 012 的合成数据思路，生成 2000 张带自动 YOLO 标注的合成图像；
3. 沿用纸箱步骤 013 的 YOLO26n 训练方式，从本地 `yolo26n.pt` 开始训练单类别 `paper` 模型；
4. 训练结束后在 `val`、`test` 和 6 张真实原图上评估，得到独立的 `paper_yolo26/best.pt`；
5. 不覆盖旧纸箱模型、旧数据集或旧训练目录。

## 素材与已验证事实

```text
素材目录：{{DATASET_INPUT_ROOT}}/Paper/
原图：paper1.jpg ~ paper6.jpg，1280×1706 RGB
抠图：paper_1.png ~ paper_6.png，1280×1706 RGBA
```

- 抠图与原图逐像素对齐，可用 alpha 自动生成原图真值框；
- alpha 基本为二值 0/255，可直接用于合成粘贴和最终 YOLO bbox 计算；
- 6 张抠图覆盖竖放、俯视、横放，适合随机旋转和尺度增强；
- 原始背景为蓝色垫面；
- `paper3`、`paper5`、`paper6` 各自存在完全不与卫生纸 alpha 重叠的 640×480 纯净蓝色垫面区域，
  分别作为 train、val、test 的真实背景来源，避免同一背景跨 split 泄漏；
- `paper2` 顶部设备/工装区域和 `paper4` 顶部米黄色桌边区域也不含卫生纸，可提取为 train
  难负样本背景；第一版模型在 `paper1` 顶部桌边出现 `0.9375` 误检后，已把这两张背景加入 train 并重训。

## 本步骤不做什么

- 不修改 `{{TRAINING_ROOT}}/carton_yolo26/`；
- 不修改 `$HOME/yolo_venv` 中的任何包；
- 不连接 Fairino、不启动 RealSense、不运行 MoveIt 或 `ros2_control`；
- 不直接把新权重写入视觉节点默认参数；
- 不专门训练遮挡场景；用户当前要求先完成非遮挡的小物体检测模型。

## 目录与输入输出

```text
仓库内生成器：
{{REPO_ROOT}}/training/generate_paper_synthetic_dataset.py

仓库内数据集检查器：
{{REPO_ROOT}}/training/inspect_yolo_dataset.py

训练目录（仓库外）：
{{TRAINING_ROOT}}/paper_yolo26/

数据集：
.../paper_yolo26/datasets/paper_synth_2000/

训练输出：
.../paper_yolo26/runs/paper_yolo26n/

最终权重：
.../paper_yolo26/best.pt
```

训练环境沿用纸箱训练：

```text
Python：$HOME/yolo_venv/bin/python
Ultralytics 本地源码：
{{ULTRALYTICS_SRC}}
基础权重：从 carton_yolo26/yolo26n.pt 复制一份到 paper_yolo26/yolo26n.pt
补充依赖：从 carton_yolo26/_deps 复制到 paper_yolo26/_deps，不改 yolo_venv
```

## 数据生成方案

- 类别名：`paper`，class id 为 `0`；
- 输出格式：Ultralytics detection，`data.yaml` 中 `nc: 1`；
- 图像尺寸：`640×480`；
- 总数：`2000`，其中 `train=1600`、`val=200`、`test=200`；
- 负样本比例：`12%`；
- 正样本目标数量：1–3 个，优先单目标，少量多目标，确保小目标检测鲁棒性；
- 目标尺寸：以抠图短边为目标，随机三角分布约 `55–340 px`，并自动限制在画面内；
- 随机增强：水平翻转、0–360° 旋转、轻微四角扰动、阴影、每张图的亮度/对比度/饱和度/噪声/模糊增强；
- 背景：
  - 约 25% 使用上述真实背景：train 为 `paper3` 纯净垫面 + `paper2/paper4` 桌边/工装难负样本，val 为 `paper5`，test 为 `paper6`；
  - 约 75% 使用程序生成背景，其中提高蓝色垫面风格背景比例，同时保留地面、桌面、木纹、织物、金属等泛化背景；
- 标注：直接根据粘贴后的最终 alpha mask 计算像素 bbox，再转成 YOLO 归一化 `cx cy w h`；
- 元数据：`metadata.csv` 记录图片、split、负样本、框数量、背景类别/来源、使用的抠图、角度和尺寸；
- 随机种子：沿用 `20261219`。

## 真实图评估方案

训练结束后使用 `best.pt`：

1. 在 `val`、`test` split 上读取 Precision、Recall、mAP50、mAP50-95；
2. 对 `Paper/paper1.jpg ~ paper6.jpg` 6 张真实原图推理，使用对应 alpha 抠图的 bbox 作为真值，
   按 IoU>=0.5 统计命中、误检和漏检；
3. 保存真实原图推理可视化，人工确认框是否贴合卫生纸；
4. 检查模型类别名为 `paper`，并确认旧 `carton_yolo26/best.pt` 未被覆盖。

## 验收标准

- 生成 2000 张图片和 2000 个标签，class id 全为 0，bbox 均在合法范围；
- 无损坏图片、无跨 split 重复图片、无背景 `background_id` 跨 split 泄漏；
- 抽样预览确认粘贴位置与标注框一致；
- 训练正常结束并生成 `paper_yolo26/best.pt` 与 `runs/paper_yolo26n/weights/best.pt`；
- 记录 val/test 指标和 6 张真实原图推理结果；
- 旧纸箱权重、旧数据集、`yolo_venv` 未被修改；
- 训练数据、权重、日志和 runs 均位于仓库外，未提交 Git。

## 实际执行记录

### 素材与工具

- 6 张抠图 alpha 裁剪尺寸：
  - `paper_1.png` 508×793、`paper_2.png` 387×730、`paper_3.png` 385×438；
  - `paper_4.png` 351×613、`paper_5.png` 821×301、`paper_6.png` 638×233。
- 新增仓库内生成器
  `training/generate_paper_synthetic_dataset.py`，复用纸箱生成器的背景/光照/数据划分工具，
  单独实现 `paper` 类别、真实背景提取、蓝色垫面程序背景和卫生纸粘贴逻辑。
- 扩展 `training/inspect_yolo_dataset.py`，增加 `--class-name`，默认仍兼容 `carton`。
- 训练目录统一为仓库外
  `{{TRAINING_ROOT}}/paper_yolo26/`；
  `yolo26n.pt` 从 `carton_yolo26` 复制，SHA256 仍为 `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`；
  `_deps/` 从 `carton_yolo26` 复制，未修改 `$HOME/yolo_venv`。

### 数据集实际生成与校验

- 背景全部来自不含目标 alpha 的真实区域，共提取 5 张：
  - `paper_clean_src03.jpg`、`paper_clean_src05.jpg`、`paper_clean_src06.jpg`：纯净蓝色垫面；
  - `paper_clean_src02_scene.jpg`、`paper_clean_src04_table.jpg`：设备/工装和桌边难负样本。
- 最终数据集：`paper_synth_2000`，生成耗时约 `203.3 s`：
  - 总数 2000：train 1600 / val 200 / test 200；
  - 负样本 240（12.0%）：train 192 / val 24 / test 24；
  - 标注框 2148：train 1733 / val 207 / test 208；
  - 背景分布：`blue_mat=811, camera_clean=497, scene_composite=155, tile_floor=127, blue_pallet=103, white_table=65, concrete=58, gradient=51, fabric=49, dark_metal=45, wood=39`。
- `inspect_yolo_dataset.py --class-name paper` 检查通过：图片/标签均为 2000，class id 全为 0，
  bbox 全部合法，无损坏图片、无重复图片、无背景 `background_id` 跨 split 泄漏；
  抽样预览 `previews/preview_{train,val,test}.jpg` 目检确认粘贴和标注框一致。

### 第一版训练与问题发现

- 第一版用仅包含 `paper3`（train）纯净真实背景的 2000 张数据训练：
  - 第 52 轮早停，最佳权重来自第 37 轮，约 `0.183 h`；
  - `val`：P=0.9946、R=1.0、mAP50=0.995、mAP50-95=0.995；
  - `test`：P=0.9905、R=0.9982、mAP50=0.9949、mAP50-95=0.9949；
  - 6 张真实图：6 个目标全部命中，但 `paper1.jpg` 多出 1 个框，位置为顶部米黄色桌边
    `[REDACTED]`，置信度 `0.9375`，判定为桌面边缘误检。
- 没有用提高推理阈值掩盖误检；根因是训练背景缺少“蓝色垫面 + 米黄色桌边/工装”难负样本。
  将 `paper2` 顶部设备/工装区域和 `paper4` 顶部桌边区域加入 train 真实背景后重新生成数据集并重训。
  第一版权重保留为 `paper_yolo26/best_v1.pt`，运行与评估移到 `runs/v1/`。

### 第二版训练结果

- 训练配置沿用 `epochs=60, imgsz=640, batch=16, workers=4, patience=15, seed=42, device=0, cache=True`。
- 第 59 轮早停，最佳权重来自第 44 轮；训练耗时 `0.210 h`（约 12.6 分钟），
  训练显存约 `2.42 GB`；最终融合模型 `122 layers, 2,375,031 parameters, 5.2 GFLOPs`。
- 权重：
  - `{{TRAINING_ROOT}}/paper_yolo26/best.pt`
  - `{{TRAINING_ROOT}}/paper_yolo26/runs/paper_yolo26n/weights/best.pt`
  - 两者 SHA256 均为 `ce498b4fea50f49ec02c2542120d173a7a6167fbed9d8cd048900f8761af348a`，约 `5.2 MB`；
  - 类别名 `paper`，class id `0`。
- 数据集评估：
  - `val`（200 图 / 207 框）：Precision 1.0、Recall 0.9951、mAP50 0.995、mAP50-95 0.995；
  - `test`（200 图 / 208 框）：Precision 1.0、Recall 0.9999、mAP50 0.995、mAP50-95 0.995。
- 6 张真实原图（`conf>=0.6`，真值框来自 alpha 抠图）：

| 图片 | 检测数 | TP/FP/FN | IoU | 最高置信度 |
| --- | --- | --- | --- | --- |
| `paper1.jpg` | 1 | 1/0/0 | 0.9387 | 0.9904 |
| `paper2.jpg` | 1 | 1/0/0 | 0.9854 | 0.9884 |
| `paper3.jpg` | 1 | 1/0/0 | 0.9897 | 0.9770 |
| `paper4.jpg` | 1 | 1/0/0 | 0.9560 | 0.9846 |
| `paper5.jpg` | 1 | 1/0/0 | 0.9841 | 0.9817 |
| `paper6.jpg` | 1 | 1/0/0 | 0.9829 | 0.9622 |

- 汇总：6 张真实图 **6 TP / 0 FP / 0 FN**，Precision 1.0、Recall 1.0，
  IoU 范围 `0.9387–0.9897`，最低最高置信度 `0.9622`。
- 证据文件：
  - `paper_yolo26/train.log`、`eval.log`；
  - `runs/paper_yolo26n/results.png`、`confusion_matrix.png`、`args.yaml`、`weights/`；
  - `runs/eval/evaluation.json`、`real_paper_predictions.jpg`；
  - 第一版对照：`train_v1.log`、`eval_v1.log`、`runs/v1/`、`best_v1.pt`。

### 边界与下一步

- 本步骤只完成离线数据、GPU 训练与真实图片评估；未连接 Fairino、未启动相机、未发送任何运动或夹爪命令。
- 新权重尚未接入 `fr_auto_stack_vision` 节点，也尚未在 eye-in-hand 安装视角下做实时相机验收；
  后续需在 eye-in-hand 标定完成后用真实相机验证检测框、深度、TF 和类别链路。
- 当前模型是非遮挡单类别 `paper` 模型，不代表能识别其他小物体；后续增加新类别时应使用独立模型版本和数据划分。
