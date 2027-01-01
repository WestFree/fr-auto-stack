# 步骤 036：Bottle2 合成数据集与 YOLO26 模型

> 所属阶段：阶段 2（感知）
> 状态：已完成（离线数据集与模型训练；尚未接入 `vision_node` 或真机）
> 输入素材：`{{DATASET_INPUT_ROOT}}/Bottle2`（7 张 `bottleN.jpg` + 7 张 `bottle_N.png` RGBA 抠图）
> 最近更新：2026-12-30

## 1. 数据集生成

使用 `training/generate_bottle_synthetic_dataset.py` 生成 500 张合成图并自动写出
YOLO 检测标签。脚本补充了 `bottle_N.png` / `bottleN.jpg` 命名的兼容处理，
旧 `Bottle/` 数据集的命名与行为保留。

生成命令核心参数：

```text
--bottle-dir {{DATASET_INPUT_ROOT}}/Bottle2
--total 500 --train 400 --val 50 --test 50
--negative-ratio 0.12 --camera-ratio 0.25 --blue-mat-ratio 0.55
--output-dir fr_auto_stack_training/bottle2_yolo26/datasets/bottle2_synth_500
```

生成结果：

- 总数 500：train 400 / val 50 / test 50；
- 负样本 60（12.0%）：train 48 / val 6 / test 6；
- 标注框 552：train 442 / val 56 / test 54；
- 背景分布：`blue_mat=218, camera_clean=111, blue_pallet=37, tile_floor=31,
  scene_composite=28, concrete=13, dark_metal=13, fabric=11, gradient=12,
  white_table=13, wood=13`；
- `training/inspect_yolo_dataset.py --class-name bottle` 检查通过：图片/标签各 500，
  class id 全为 0，bbox 合法，无损坏/重复图片，无 `background_id` 跨 split 泄漏；
  抽样预览保存在 `datasets/bottle2_synth_500/previews/`。

## 2. 模型训练

训练目录：`{{TRAINING_ROOT}}/bottle2_yolo26/`

- 基础权重：`yolo26n.pt`，SHA256
  `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`；
- 配置：`epochs=60, imgsz=640, batch=16, workers=4, patience=15, seed=42`，
  GPU 为 RTX 3060；
- 训练在第 56 轮早停，最佳权重来自第 41 轮，耗时约 `0.056 h`；
- 新权重：`fr_auto_stack_training/bottle2_yolo26/best.pt`，SHA256
  `b5f2bb0c1e9b2c8e4aac85c7fb7a3d07c6ecb49c0b3d46d652dae1a648dcd64d`。

验证指标：

| 数据 | Precision | Recall | mAP50 | mAP50-95 |
| --- | --- | --- | --- | --- |
| val（50 图 / 56 框） | 0.9998 | 1.0 | 0.995 | 0.995 |
| test（50 图 / 54 框） | 1.0 | 0.9977 | 0.995 | 0.9933 |

7 张 Bottle2 真实原图（`conf>=0.60`）：

- 7 个瓶子全部检出：`7 TP / 0 FN`；
- 最高置信度 `0.7924–0.9984`，IoU `0.918–0.984`；
- 存在 3 个背景误检，均为白色运动鞋/脚部区域：`bottle4.jpg` FP 置信度 `0.843`，
  `bottle5.jpg` FP 置信度 `0.974`，`bottle6.jpg` 对同一瓶身产生重复框；
  `bottle5` 的鞋子误检在较高阈值下仍会保留，`bottle6` 瓶子最高置信度约 `0.792`，
  低于当前视觉节点的 `0.9` 阈值。

证据位置：

```text
bottle2_yolo26/
├── datasets/bottle2_synth_500/
├── runs/bottle2_yolo26n/
├── runs/eval/evaluation.json
├── runs/eval/real_bottle_predictions.jpg
├── train.log
└── eval.log
```

## 3. 后续

本步骤只完成离线数据与模型，不修改 `vision_node` 默认权重、不连接相机或机械臂。
若要把模型用于当前工位，建议先补充白色鞋/裤脚/桌边难负样本重训，再在真实相机下
按步骤 025 的框架复验单瓶连续帧验收。
