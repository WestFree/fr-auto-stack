# 步骤 013：YOLO26n 纸箱模型训练与真机复测

> 状态：已完成（训练、离线评估与实时相机复测均通过）  
> 所属阶段：阶段 2（感知）  
> 前置条件：步骤 012 已完成；合成数据集 2000 张通过校验；GPU 空闲；旧权重保留只读  
> 执行方式：助手按本步骤编写训练/评估命令并执行；项目负责人审阅指标和真机结果  
> 安全级别：只处理离线数据集、GPU 训练和 RealSense 相机；不连接 Fairino、不运行 MoveIt、不发送机械臂运动命令  
> 最近更新：2026-12-19

## 背景与目标

步骤 011 证明真实相机、深度、TF2 和 `DetectedObjectArray` 链路可用，但旧权重
`yolo_model98.pt` 在当前场景有严重背景误检（清场图上 7 个框只有 1 个命中纸箱，
其余落在托盘/地面且置信度很高）。

步骤 012 已经用用户的 6 张干净纸箱抠图生成 2000 张合成数据集
`carton_synth_2000`（1600/200/200，240 张负样本，2428 个框）。

本步骤目标：

1. 从本地官方 COCO 预训练 `yolo26n.pt` 开始训练单类别 `carton` 检测模型；
2. 在 `val` 和 `test` split 上评估 mAP、precision、recall，并保存训练曲线和混淆矩阵；
3. 在 5 张 RealSense 实测图上逐帧比较新旧模型：是否命中真实纸箱、是否仍有高置信度
   背景误检、在清理后的无纸箱背景上是否误检；
4. 视情况打开 RealSense 相机做一次实时画面验证，不驱动机械臂；
5. 把权重、训练输出和对比图保存在仓库外，更新文档后再决定是否替换视觉节点模型路径。

## 本步骤不做什么

- 不继续训练旧权重 `yolo_model98.pt`，不覆盖它；
- 不修改 `$HOME/yolo_venv` 中的 torch、ultralytics、numpy、opencv 版本；
- 不把训练数据集、模型权重、runs 输出提交到 Git；
- 不连接 Fairino、不运行 MoveIt 或 `ros2_control`、不发送机械臂运动命令；
- 不专门训练遮挡纸箱模型；
- 暂不改动 `fr_auto_stack_vision` 的默认模型路径，先用离线对比验证新模型效果。

## 运行环境与输入

```text
Python 解释器：$HOME/yolo_venv/bin/python
GPU：NVIDIA GeForce RTX 3060（12288 MiB，启动前占用约 72 MiB）
torch：2.2.2+cu121，CUDA 可用
Ultralytics：本地源码 {{ULTRALYTICS_SRC}}（8.4.90）
配置隔离：YOLO_CONFIG_DIR=/tmp/fr_auto_stack_yolo_config
补充依赖：{{TRAINING_ROOT}}/carton_yolo26/_deps（polars 2.0.0 + polars-runtime-32 2.0.0，仅用于最终指标保存）
基础权重：{{TRAINING_ROOT}}/carton_yolo26/yolo26n.pt（由用户之前下载的本地 `yolo26n.pt` 复制，原文件保留）
数据集：{{TRAINING_ROOT}}/carton_yolo26/datasets/carton_synth_2000/data.yaml
训练脚本：{{TRAINING_ROOT}}/carton_yolo26/train.py
输出目录：{{TRAINING_ROOT}}/carton_yolo26/runs/carton_yolo26n
最终权重：{{TRAINING_ROOT}}/carton_yolo26/best.pt
```

通过训练脚本内部 `sys.path` 只读引用本地 Ultralytics 8.4.90 源码，不向 `yolo_venv` 安装或升级任何包。
首次试跑在 epoch 1 结束时因 `trainer.read_results_csv()` 缺少 `polars` 中断；随后把
`polars==2.0.0` 与 `polars-runtime-32==2.0.0` 安装到训练文件夹下的 `_deps/`，
统一收进 `carton_yolo26/` 目录，不改动 `yolo_venv`。

## 训练方案

- 任务：`detect`，单类别 `carton`；
- 初始化：官方 COCO 预训练 `yolo26n.pt`（约 2.57M 参数），不是随机初始化；
- 图像尺寸：`imgsz=640`，与数据集 640x480 和真机相机分辨率一致；
- epoch：`60`，`patience=15` 提前停止；
- batch：`16`（RTX 3060 12GB 保守配置）；
- 优化器、数据增强、学习率：使用 Ultralytics 默认策略，训练前固定随机种子 `seed=42`；
- 数据缓存：`cache=True`（数据集约 60 MB，可放入内存加速）；
- 设备：`device=0`；`workers=4`；
- 输出：`runs/carton_yolo26n/`，保留 `weights/best.pt`、`weights/last.pt`、
  `results.png`、`confusion_matrix.png`、`args.yaml` 等训练产物；训练结束后脚本自动把
  `weights/best.pt` 复制为训练目录根部的 `best.pt`。

计划命令：

```bash
cd {{TRAINING_ROOT}}/carton_yolo26
$HOME/yolo_venv/bin/python train.py
```

## 评估与真机复测方案

1. 读取训练目录根部的 `best.pt`（对应 `runs/carton_yolo26n/weights/best.pt`）；
2. 在 `val`、`test` split 上用 `imgsz=640`、`conf=0.001` 跑标准验证，记录
   precision/recall/mAP50/mAP50-95；
3. 用新模型与旧权重 `yolo_model98.pt` 对同一批真实 640x480 画面做离线推理：
   - 统计每帧 `conf>=0.6` 和 `conf>=0.25` 的检测框数量；
   - 用步骤 012 中提取的真实纸箱 bbox 作为人工真值，按 IoU>=0.5 判断命中/误检；
   - 用 `assets/backgrounds/camera_clean_*.jpg` 作为无纸箱背景，统计误检数；
4. 保存新旧模型对比可视化图到仓库外 `runs/` 目录；
5. 确认 GPU 训练进程结束后，再按需要启动 RealSense 做一次实时画面推理验证，
   完成后关闭相机驱动，不使能机械臂。

## 验收标准

- 训练正常结束并生成 `best.pt`/`last.pt`，无进程残留；
- `val`、`test` 指标被记录，且与训练曲线、混淆矩阵一起可复核；
- 新模型在真实纸箱图上命中真实纸箱，背景误检数量明显低于旧模型，或记录未达标原因；
- 旧权重、`yolo_venv` 和旧备份未被修改；
- 训练数据、权重和对比图均留在仓库外，已回填本文档并更新步骤索引和总纲。

## 实际结果

### 训练准备与目录

- 用户之前下载的本地 `yolo26n.pt` 已复制到训练目录，原文件保留未动：
  - 源文件：`{{ULTRALYTICS_SRC}}/yolo26n.pt`；
  - 训练副本：`{{TRAINING_ROOT}}/carton_yolo26/yolo26n.pt`；
  - 两者 SHA256 均为 `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`。
- 首次试跑在 epoch 1 结束时因 `trainer.read_results_csv()` 缺少 `polars` 中断；随后把
  `polars==2.0.0` 与 `polars-runtime-32==2.0.0` 安装到训练目录下的 `_deps/`，未修改
  `$HOME/yolo_venv`。
- 按用户要求把权重、训练脚本、评估脚本、依赖、数据集和 `runs/` 统一收进
  `{{TRAINING_ROOT}}/carton_yolo26/`：
  - `train.py`：读取本目录 `yolo26n.pt` 启动训练，结束后自动复制 `best.pt` 到根目录；
  - `evaluate.py`：val/test 指标、真实相机图新旧模型对比、无纸箱背景误检测试；
  - `live_captures/`：实时复测抓取的 3 帧画面；`train.log`、`eval.log`、`eval_live.log` 为运行日志。
- 实际训练命令：`cd .../carton_yolo26 && $HOME/yolo_venv/bin/python train.py`；
  配置为 `epochs=60`、`imgsz=640`、`batch=16`、`workers=4`、`cache=True`、`patience=15`、
  `seed=42`、`device=0`，Ultralytics 自动优化器选择 `AdamW(lr=0.002, momentum=0.9)`。

### 训练与数据集指标

- 第 55/60 轮早停（连续 15 轮无提升），最佳权重来自第 40 轮；训练耗时 `690.9 s`
  （约 11.5 分钟），训练显存约 `2.41 GB`。
- 融合后的模型规模：`122 layers`、`2,375,031` 参数、`5.2 GFLOPs`；RTX 3060 上单张推理约 `1.4 ms`。
- 最终权重：
  `{{TRAINING_ROOT}}/carton_yolo26/best.pt`
  （约 `5.2 MB`，SHA256 前缀 `df1b23f96abd2fb10677`）；`runs/carton_yolo26n/weights/` 中同时保留
  `best.pt` 与 `last.pt`。
- `val`（200 张 / 231 个框）：Precision `0.9957`、Recall `0.9998`、mAP50 `0.995`、mAP50-95 `0.995`；
- `test`（200 张 / 243 个框）：Precision `0.9918`、Recall `1.0`、mAP50 `0.995`、mAP50-95 `0.995`；
- 训练曲线和混淆矩阵：`runs/carton_yolo26n/results.png`、`confusion_matrix.png`、
  `BoxPR_curve.png`、`BoxF1_curve.png` 等。

### 真实相机离线对比（5 张 640x480 RealSense 截图）

真值框由棕色掩码从原图提取，IoU>=0.5 记为命中；每张图恰有 1 个真实纸箱。

| 指标 | 新模型 conf>=0.6 | 新模型 conf>=0.25 | 旧模型 `yolo_model98.pt` conf>=0.6 | 旧模型 conf>=0.25 |
| --- | --- | --- | --- | --- |
| 检测框总数 | 5 | 5 | 34 | 53 |
| TP / FP / FN | 5 / 0 / 0 | 5 / 0 / 0 | 5 / 29 / 0 | 5 / 48 / 0 |
| Precision / Recall | 1.0 / 1.0 | 1.0 / 1.0 | 0.1471 / 1.0 | 0.0943 / 1.0 |
| 每帧检测框数 | 1 | 1 | 6–7 | 10–12 |
| 命中框 IoU | 0.805–0.854 | 0.805–0.854 | 0.814–0.865 | 0.814–0.865 |
| 最高置信度 | 0.9875–0.9884 | 0.9875–0.9884 | 0.9369–0.9380 | 0.9369–0.9380 |

无纸箱干净背景（5 张 `assets/backgrounds/camera_clean_*.jpg`）：

- 新模型：`conf>=0.6` 与 `conf>=0.25` 均为 **0 个检测框 / 0 误检**；
- 旧模型：`conf>=0.6` 共 33 个误检框，`conf>=0.25` 共 50 个误检框。

对比可视化：

- `runs/eval/compare_old_vs_new.jpg`：左列为旧模型、右列为新模型（蓝框为人工真值）；
- `runs/eval/compare_clean_backgrounds.jpg`：无纸箱背景旧/新对比；
- 完整统计见 `runs/eval/evaluation.json`。

### 实时相机复测（3 帧）

- 用 RealSense D435I 重新抓取 3 帧 640x480 稳定画面（丢弃开流后前 2 秒曝光预热帧）；
  相机进程已正常关闭，未连接 Fairino、未发送任何机械臂运动命令。
- 新模型：每帧输出 1 个紧贴纸箱的框，3 TP / 0 FP / 0 FN，Precision=1.0、Recall=1.0，
  置信度 `0.9875–0.9884`，与真值框 IoU `0.885–0.910`。
- 旧模型：`conf>=0.6` 时每帧 8 个框，共 0 TP / 24 FP / 3 FN（最高 IoU 仅 `0.031–0.036`，
  真实纸箱全部未命中）；`conf>=0.25` 时共 2 TP / 32 FP / 1 FN。
- 对比图：`runs/eval_live/compare_old_vs_new.jpg`；完整统计见 `runs/eval_live/evaluation.json`。

### 校验与下一步

- 旧权重 `yolo_model98.pt`、`yolo_venv` 和旧备份未被修改；训练数据、权重、日志与评估图均留在仓库外，
  仓库 `git status` 中没有 `.pt`、数据集或 `runs/` 文件。
- 本步骤只验证了离线与独立推理脚本；尚未把 `best.pt` 路径接入 `fr_auto_stack_vision` 视觉节点，
  也未在 ROS 2 节点链路中运行新模型。
- 下一步编写步骤 014：通过视觉节点 `model_path` 参数加载 `carton_yolo26/best.pt`，
  在隔离 ROS 域内验证 `DetectedObjectArray` 输出和真实相机节点链路，再决定是否修改默认模型配置。
