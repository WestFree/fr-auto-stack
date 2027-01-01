# 步骤 024：瓶子 `bottle` 合成数据集与 YOLO26n 训练

> 状态：已完成（数据集、两轮训练对比、val/test 与 8 张真实原图验收均通过）
> 所属阶段：阶段 2（感知）
> 前置条件：步骤 023 判定 `paper` 实时检测效果不可用；用户提供 `Bottle/` 素材；GPU 可用
> 安全级别：只处理离线图片、合成训练数据和 GPU 训练；不连接机械臂、不启动相机、不发送任何机器人或夹爪命令
> 最近更新：2026-12-21

## 背景与目标

`paper` 模型在 6 张静态原图上表现良好，但真实相机实时预览时手持移动造成检测框覆盖手和物体、
置信度下降。项目负责人决定改用更刚性的塑料瓶，并按同一套合成训练流程重新训练独立模型。

本步骤目标：

1. 使用 `{{DATASET_INPUT_ROOT}}/Bottle/` 的 8 张原图和 8 张对齐 RGBA 抠图；
2. 生成 2000 张带自动 YOLO 标注的 `bottle` 合成图像；
3. 复用纸箱/卫生纸的 YOLO26n 训练流程，从本地 `yolo26n.pt` 开始训练单类别 `bottle` 模型；
4. 在 `val`、`test` 和 8 张真实原图上评估，得到独立的
   `{{TRAINING_ROOT}}/bottle_yolo26/best.pt`；
5. 不覆盖旧 `carton_yolo26`、`paper_yolo26` 数据集或权重。

## 素材事实

```text
素材目录：{{DATASET_INPUT_ROOT}}/Bottle/
原图：bottle1.jpg ~ bottle8.jpg，1280×1706
抠图：bottle01.png ~ bottle08.png，1280×1706 RGBA
```

- 8 组抠图与同名序号原图对齐，alpha 内区域与原图平均绝对像素差 < `0.51`；
- 抠图 alpha 连通域均为 1 个，无明显孤立噪点；
- 姿态覆盖竖放、俯视、斜放、近景和不同瓶型/角度；
- 背景为蓝色垫面，原图顶部含白色桌面/工装/蓝色垫面边缘；
- 可用纯净背景来源：`bottle3`（test）、`bottle5`（train）、`bottle6`（val）；
- 可用桌面/工装和鞋/地面难负样本：`bottle1/2/4/7/8` 顶部不含瓶子的区域，以及
  `bottle1/4/5` 底部不含瓶子的鞋、裤脚和地面区域；
- 当前工位实时画面中出现 Charuco 标定板，本步骤额外生成标定板背景作为 train 难样本。

## 数据生成方案

- 类别名：`bottle`，class id `0`；
- 输出：`bottle_yolo26/datasets/bottle_synth_2000`，格式同上一步；
- 数量：`2000` 张，train 1600 / val 200 / test 200；
- 负样本：`12%`；
- 图像尺寸：`640×480`；
- 目标数量：1–3 个，优先单目标；
- 目标尺度：随机旋转/翻转/缩放、轻微透视扰动、阴影、逐目标颜色增益、整图亮度/对比度/
  饱和度/噪声/模糊增强；
- 背景：
  - train：`bottle5` 纯净蓝垫 + `bottle1/2/4/7/8` 顶部桌边/工装难负样本 +
    `bottle1/4/5` 底部鞋/裤脚/地面难负样本 + 两张 Charuco 标定板背景；
  - val：`bottle6` 纯净蓝垫；
  - test：`bottle3` 纯净蓝垫；
  - 约 25% 使用真实/难负样本背景，其余由程序生成（提高蓝色垫面比例，保留地面、桌面、木纹、织物、金属等泛化背景）；
- 背景 `background_id` 按来源隔离，不跨 split；
- 标注根据最终 alpha 掩码生成 YOLO 归一化 bbox；
- 随机种子沿用 `20261219`。

## 训练与验收

- Python：`$HOME/yolo_venv/bin/python`（不修改 venv）；
- Ultralytics：本地源码 8.4.90；`_deps` 复制到 `bottle_yolo26/`；
- 基础权重：复制 `carton_yolo26/yolo26n.pt` 到 `bottle_yolo26/yolo26n.pt`；
- 默认训练：`epochs=60, imgsz=640, batch=16, workers=4, patience=15, seed=42, device=0, cache=True`；
- 训练后自动复制 `runs/bottle_yolo26n/weights/best.pt` 到 `bottle_yolo26/best.pt`；
- 评估：`val/test` Precision/Recall/mAP50/mAP50-95；
- 真实图：`bottle1.jpg ~ bottle8.jpg` 用对应 alpha bbox 作真值，按 IoU>=0.5 统计 TP/FP/FN，
  保存 `runs/eval/real_bottle_predictions.jpg` 和 `evaluation.json`。

## 验收标准

- 数据集 2000 张、标签完整、class id=0、bbox 合法、无重复图片和跨 split 背景泄漏；
- 抽样预览目检标注贴合瓶子；
- 训练生成独立 `bottle_yolo26/best.pt`，类别名为 `bottle`；
- `val/test` 指标和 8 张真实图结果已记录；
- 旧纸箱/卫生纸权重未被修改，训练产物全部在仓库外，不提交 Git；
- 本步骤不连接机械臂、不启动相机、不发送运动或夹爪命令。

## 实际执行记录

### 素材与工具

- 8 张抠图 alpha 外接框尺寸：
  - `bottle01.png` 172×560、`bottle02.png` 174×543、`bottle03.png` 248×441、`bottle04.png` 175×578；
  - `bottle05.png` 304×526、`bottle06.png` 231×229、`bottle07.png` 156×513、`bottle08.png` 370×749。
- 核对 8 组 `bottleN.jpg ↔ bottle0N.png`：alpha 内区域与原图平均绝对像素差 `0.36–0.51`，
  alpha 连通域均为 1 个，未发现错配或孤立噪点；透明瓶身保留半透明 alpha，合成时按
  `背景*(1-alpha) + 瓶身*alpha` 正确混合。
- 新增仓库内生成器
  `training/generate_bottle_synthetic_dataset.py`，复用纸箱生成器和卫生纸生成器的
  蓝色垫面/程序背景/粘贴逻辑，单独实现瓶子素材加载、真实背景提取与 Charuco 难负样本生成。
- 训练目录为仓库外
  `{{TRAINING_ROOT}}/bottle_yolo26/`；
  `yolo26n.pt` 从 `carton_yolo26` 复制，SHA256 保持
  `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`；
  `_deps/` 从纸箱训练目录复制，未修改 `$HOME/yolo_venv`。

### 数据集实际生成与校验

- 最终真实/难负样本背景共 14 张：
  - 纯净蓝垫：`bottle_clean_src03`（test）、`bottle_clean_src05`（train）、`bottle_clean_src06`（val）；
  - 顶部桌边/工装：`bottle_scene_src01/02/04/07/08`（仅 train）；
  - 底部鞋/裤脚/地面：`bottle_scene_src05_bottomL/bottomR`、`bottle_scene_src01_bottomL`、
    `bottle_scene_src04_bottomR`（仅 train）；
  - Charuco 标定板：`bottle_charuco_00`（白桌）、`bottle_charuco_01`（蓝垫），仅 train，
    来源于 `{{LEGACY_SDK_ROOT}}/charuco_10x7.png`。
- 最终数据集：`bottle_synth_2000`，生成耗时约 `193.0 s`：
  - 总数 2000：train 1600 / val 200 / test 200；
  - 负样本 247（12.3%）：train 197 / val 26 / test 24；
  - 标注框 2108：train 1701 / val 201 / test 206；
  - 背景分布：`blue_mat=811, camera_clean=497, scene_composite=155, tile_floor=127, blue_pallet=103, white_table=65, concrete=58, gradient=51, fabric=49, dark_metal=45, wood=39`。
- `inspect_yolo_dataset.py --class-name bottle` 检查通过：图片/标签均为 2000，class id 全为 0，
  bbox 合法，无损坏/重复图片，无背景 `background_id` 跨 split 泄漏；抽样预览目检通过，
  透明瓶身在蓝垫、木纹、灰面及 Charuco 背景上形态正常，标注框贴合。

### 第一版训练与问题发现

- 第一版真实/难负样本背景 10 张（不含鞋/地面难负样本）：
  - 57 轮早停，最佳权重第 42 轮，训练耗时 `0.200 h`（约 12 分钟）；
  - `val`：P=0.9996、R=1.0、mAP50=0.995、mAP50-95=0.995；
  - `test`：P=1.0、R=0.9989、mAP50=0.995、mAP50-95=0.9946；
  - 8 张真实图：8 个瓶子命中，但 `bottle5.jpg` 底部白色运动鞋被误检为 `bottle`，
    框 `[REDACTED]`、置信度 `0.8783`。
- 根因：`bottle5` 原图底部本来就有操作者白色运动鞋入镜，但第一版训练背景只截取顶部蓝垫；
  模型没有见过相似白鞋/地面负样本。处理：将 `bottle1/4/5` 不含瓶子的底部鞋/裤脚/地面
  区域加入 train 背景，重新生成数据并重训；第一版保留为 `best_v1.pt`，运行和评估移到 `runs/v1/`。

### 第二版训练结果

- 训练配置沿用 `epochs=60, imgsz=640, batch=16, workers=4, patience=15, seed=42, device=0, cache=True`。
- 第 60 轮结束，早停记录显示最佳权重来自第 45 轮；训练耗时 `0.211 h`（约 12.7 分钟），
  训练显存约 `2.42 GB`；最终融合模型 `122 layers, 2,375,031 parameters, 5.2 GFLOPs`。
- 权重：
  - `{{TRAINING_ROOT}}/bottle_yolo26/best.pt`
  - `{{TRAINING_ROOT}}/bottle_yolo26/runs/bottle_yolo26n/weights/best.pt`
  - 两者 SHA256 均为 `6aa92278c7e3fb6729f0b68cfbf6901c76b666f4a747ba5dd465779a5e2b07f1`，约 `5.2 MB`；
  - 类别名 `bottle`，class id `0`。
- 数据集评估：
  - `val`（200 图 / 201 框）：Precision 1.0、Recall 0.9981、mAP50 0.995、mAP50-95 0.995；
  - `test`（200 图 / 206 框）：Precision 0.9851、Recall 1.0、mAP50 0.9948、mAP50-95 0.9939。
- 8 张真实原图（`conf>=0.6`，真值来自 alpha 抠图）：

| 图片 | 检测数 | TP/FP/FN | IoU | 最高置信度 |
| --- | --- | --- | --- | --- |
| `bottle1.jpg` | 1 | 1/0/0 | 0.9721 | 0.9821 |
| `bottle2.jpg` | 1 | 1/0/0 | 0.9834 | 0.9877 |
| `bottle3.jpg` | 1 | 1/0/0 | 0.9465 | 0.9938 |
| `bottle4.jpg` | 1 | 1/0/0 | 0.9558 | 0.9859 |
| `bottle5.jpg` | 1 | 1/0/0 | 0.8997 | 0.9871 |
| `bottle6.jpg` | 1 | 1/0/0 | 0.8730 | 0.9676 |
| `bottle7.jpg` | 1 | 1/0/0 | 0.9757 | 0.9859 |
| `bottle8.jpg` | 1 | 1/0/0 | 0.9822 | 0.9910 |

- 汇总：8 张真实图 **8 TP / 0 FP / 0 FN**，Precision 1.0、Recall 1.0，
  IoU 范围 `0.8730–0.9834`，最低最高置信度 `0.9676`。
- 证据文件：
  - `bottle_yolo26/train.log`、`eval.log`；
  - `runs/bottle_yolo26n/results.png`、`confusion_matrix.png`、`args.yaml`、`weights/`；
  - `runs/eval/evaluation.json`、`real_bottle_predictions.jpg`；
  - 第一版对照：`train_v1.log`、`eval_v1.log`、`runs/v1/`、`best_v1.pt`。

### 边界与下一步

- 本步骤只完成离线数据、GPU 训练与静态原图评估；未连接 Fairino、未启动相机、
  未发送任何运动或夹爪命令。
- 旧 `carton_yolo26/best.pt` 与 `paper_yolo26/best.pt` 哈希未被修改；仓库内无 `.pt` 文件。
- 后续已在步骤 025 中把 `bottle_yolo26/best.pt` 接入正式 `vision_node` 并完成
  RealSense 相机光学系连续 40 帧单瓶验收；静态图 8/8 仍只作为离线数据证据，
  不能替代真实相机与 eye-in-hand 场景验收。
