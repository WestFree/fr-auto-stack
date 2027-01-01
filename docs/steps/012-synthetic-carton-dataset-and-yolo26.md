# 步骤 012：合成纸箱数据集与 YOLO26 重训准备

> 状态：已完成（2000 张合成数据集已生成并通过校验；YOLO26n 训练放入步骤 013）  
> 所属阶段：阶段 2（感知）  
> 前置条件：步骤 011 已完成；RealSense 可用；GPU 无其他训练任务；用户提供纸箱抠图素材  
> 执行方式：用户提供真实纸箱素材；助手生成合成数据集代码、运行生成与训练并负责验证；项目负责人审阅数据流和样本  
> 安全级别：只处理离线图片、本地模型和 GPU 训练；不连接 Fairino、不运行 MoveIt、不发送机械臂运动命令  
> 最近更新：2026-12-19

## 背景与目标

步骤 011 验证了 RealSense、深度、TF2 和 `DetectedObjectArray` 的完整链路，但旧权重
`yolo_model98.pt` 在当前场景仍有明显问题：清场后能检出真实纸箱（约 `0.933`），
但同一帧还有 6 个落在背景/地面的高置信度误检框（`0.707–0.932`），当前只是依靠
`max_depth_m=1.8` 把约 2 m 外的误检过滤掉，不能算模型精度通过。

用户提出重新训练一个全新的纸箱检测模型：

1. 用户拍摄真实纸箱照片，并抠出透明背景的纸箱素材；
2. 生成约 2000 张带不同纹理、背景和姿态的合成图片；
3. 随机旋转、正反面粘贴纸箱，自动写出 YOLO 标注；
4. 使用 YOLO26 重新训练，并在真机上检测对比。

本步骤的目标是把这件事做成**可复现、可检查、以真机为准**的数据集和训练流程：

- 生成 2000 张 `640x480` 合成图及对应 YOLO 检测标注；
- 用脚本清理的本场景相机背景和程序化纹理混合，避免纯纹理产生明显域偏差；
- 加入无纸箱负样本，专门抑制把地面、托盘和木桌误检成 `carton`；
- 自动生成 `0 cx cy w h` 格式标注，并做样本可视化和统计校验；
- 输出可在下一步直接训练 YOLO26n 的数据集；训练和真机复测另写步骤 013。

### 旧源码目录权重盘点（2026-12-19）

只扫描旧工程源码目录
`fr_auto_stack_backup1/fr_auto_stack_backup/src/`，其中只有 3 个权重：

| 权重 | 任务 | 类别 | 真机实测结论 |
| --- | --- | --- | --- |
| `camera_driver/yolo_model98.pt` | segment | `carton` | 唯一纸箱模型。清场图上 `conf>=0.6` 有 7 个框，仅 1 个命中真实纸箱（`conf=0.9348`，与人工纸箱框 IoU=0.985），另外 6 个是背景误检；GPU 纯推理约 17.6 ms/帧 |
| `camera_driver/yoloV8_segment.pt` | segment | `pallet` | 托盘分割模型，不是纸箱模型；清场图以 `0.9336` 检出蓝色托盘，GPU 约 4.3 ms/帧 |
| `camera_driver/yolov8m-seg.pt` | segment | COCO 80 类 | 无 `carton` 类；清场图在 `conf>=0.6` 下 0 个框，降到 `0.01` 最高也只有 `0.064` 的低分误检，不能替代纸箱模型 |

源码引用关系：

- `src/camera_driver/camera.py:129` 加载 `yolo_model98.pt` 作为纸箱检测器；
- `camera.py:422` 的 `find_best_target` 要求模型有分割掩码，按 `target_class=carton`、`confidence>0.6`
  取最高分目标，没有按深度范围或目标数量过滤；
- `src/camera_driver/New1.py:289` 加载 `yoloV8_segment.pt`，目标类别为 `pallet`，用于托盘分割；
- `yolov8m-seg.pt` 未被纸箱/托盘主流程作为目标模型使用。

结论：源码目录内不存在比 `yolo_model98.pt` 更合适的现成纸箱模型；另外两个权重分别是托盘分割
和 COCO 通用分割，不能直接解决纸箱漏检/背景误检问题，因此重训新模型有必要。

## 本步骤不做什么

- 本轮不专门做遮挡增强，也不采集遮挡数据集；
- 不使用网络上下载的无授权纹理或图片；
- 不覆盖旧权重 `yolo_model98.pt`，不把数据集或模型权重提交到 Git；
- 不修改 `$HOME/yolo_venv` 中原有 torch、ultralytics、numpy、opencv 版本；
- 不进入排样算法、MoveIt、`ros2_control` 或真机控制。

## 关键设计

### 1. 纸箱抠图素材要求

由用户提供透明背景 PNG（RGBA），建议 6–12 张，至少包含：

- 纸箱顶面正向视角；
- 纸箱顶面旋转 90°/180° 的视角；
- 1–2 个斜视/侧视角；
- 正面印刷面与背面素面（用于“正反贴”）。

每张素材要求：

- 透明背景，主体完整，背景残留和透明边缘毛刺尽量少；
- 抠图紧贴纸箱外轮廓，不带大片地面、托盘或阴影；
- 短边建议不小于 300 像素，避免放大后模糊；
- 保留原始彩色照片更好，便于后续核查和补充素材。

素材目录（仓库外）：

```text
{{TRAINING_ROOT}}/carton_yolo26/assets/cutouts_clean/
```

本次用户已提供 `Train_box/`：`ori/` 下 7 张原图、7 张 RGBA 抠图 `1.png`–`7.png`
和 1 张小尺寸 `box.png`。清理后实际使用 6 张：

- 使用：`2.png`、`3.png`、`5.png`、`6.png`、`7.png`、`box.png`；
- 排除：`1.png`、`4.png`（抠图把人的手也包含进去了，直接粘贴会让模型把“手”学成 `carton`）；
- `5.png` 的 alpha 在右边界有约 16 行像素贴边（纸箱最右角轻微被原图裁掉），清理后保留使用；
- 清理步骤：移除面积小于 80 像素的孤立 alpha 块、腐蚀 1 像素以去掉抠图毛边、裁到 alpha 外接框并保留 3 像素边距；
  结果保存为 `assets/cutouts_clean/cutout_{2,3,5,6,7,box}.png`。

### 2. 背景组成

2026-12-19 调整：原计划采集无纸箱的真实相机背景或手工 inpaint 去掉纸箱，
但实测时纸箱仍在托盘上，手工 inpaint 会出现明显三角形涂抹；用户确认背景可以直接由
Python 脚本生成。因此最终由生成脚本统一产生两类背景：

- **本场景清理背景（约 25%）**：脚本读取 5 张 RealSense D435I 640x480 实测图，
  用棕色阈值找到纸箱、用蓝色阈值找到托盘外轮廓，对托盘蓝色像素拟合二次光照曲面，
  在纸箱区域补上光滑托盘表面和轻微噪声；清理结果保存到
  `assets/backgrounds/camera_clean_00.jpg`–`camera_clean_04.jpg`，生成时再做翻转、
  旋转、缩放、裁切和全局光照增强；
- **程序纹理背景（约 75%）**：9 类程序化背景，包括瓷砖地面、蓝色托盘/桌面组合、
  白色桌板、水泥地面、深色木纹、织物、深色金属、平滑渐变；`scene_composite` 会用
  随机透视的蓝色托盘、白色桌板和线缆/深色小设备模拟实验室场景；
- **背景隔离**：训练集只使用 `camera_clean_00/01/02`，验证集只使用 `camera_clean_03`，
  测试集只使用 `camera_clean_04`；程序纹理背景按每张图片的独立随机种子生成，
  校验脚本确认没有 `background_id` 跨 split 重复。

最终比例：

- 全量 2000 张中：`camera_clean` 497 张（24.85%），程序纹理 1503 张（75.15%）；
- 无纸箱负样本 240 张（12.0%，训练/验证/测试分别为 192/24/24），对应空 `.txt` 标签；
- 背景类别分布见“实际结果”。

### 3. 粘贴与自动标注

每张合成图为 `640x480`：

- 每张正样本粘贴 1–3 个纸箱，默认互不重叠，不专门制造遮挡；
- 随机旋转角度（0–360°）、水平翻转、适度透视变换、缩放和位置抖动；
- 纸箱短边像素范围约 50–260 px，覆盖当前 1.4–1.8 m 场景以及更近/更远的变化；
- 随机亮度、对比度、饱和度、轻微高斯噪声、模糊和 JPEG 压缩，模拟真实相机；
- 可选加入柔和阴影，但阴影不参与标注；
- 根据粘贴后的 alpha 掩码计算边界框，裁剪到图像范围内，再转换为 YOLO 归一化标注：

```text
class_id cx cy w h
0       0.66 0.43 0.24 0.33
```

- 自动丢弃面积过小、被裁掉过多或数值异常的样本；
- 生成 `metadata.csv`，记录图片名、分割、粘贴素材、背景来源、角度、框数和是否负样本。

实际实现：

- 每张正样本粘贴 1–3 个纸箱，数量概率为 1/2/3 个 = `0.68/0.24/0.08`，默认互不重叠；
- 先对抠图随机水平翻转，再做 0–360° 旋转、轻微透视抖动（最多为长边的 3.5%）和缩放；
  合成时使用预乘 alpha 的双线性 `warpPerspective`，避免抠图透明边的黑边/白边；
- 纸箱下方加偏移、模糊的柔和阴影，阴影不参与标注；标注由最终 alpha 掩码的外接框计算；
- 整张合成图继续做亮度、对比度、饱和度、轻微色调偏移、Gamma、模糊、高斯噪声、
  暗角和 JPEG 压缩增强；
- 低分辨率 `box.png`（裁剪后 178x191）使用较低采样权重 `0.25`，且短边上限限制为素材短边的
  `0.8`（约 142 px），避免放大后明显模糊；
- 不使用纸箱被图像边界大量裁掉或相互遮挡的样本。

### 4. 数据集划分与存放

目标目录（仓库外）：

```text
{{TRAINING_ROOT}}/carton_yolo26/
├── assets/cutouts_clean/        # 清理后的 RGBA 抠图
├── assets/backgrounds/          # 脚本清理出的相机背景
├── datasets/carton_synth_2000/
│   ├── images/{train,val,test}/
│   ├── labels/{train,val,test}/
│   ├── metadata.csv
│   └── data.yaml
└── runs/                        # 训练输出，后续步骤生成
```

实际目录：

```text
{{TRAINING_ROOT}}/carton_yolo26/
├── assets/cutouts_clean/        # 清理后的 6 张 RGBA 纸箱素材
├── assets/backgrounds/          # camera_clean_00.jpg–camera_clean_04.jpg
├── datasets/carton_synth_trial_20/   # 20 张试运行数据集
├── datasets/carton_synth_2000/       # 最终 2000 张数据集（约 60 MB）
│   ├── images/{train,val,test}/
│   ├── labels/{train,val,test}/
│   ├── previews/                # preview_{train,val,test}.jpg 与 report.json
│   ├── metadata.csv
│   └── data.yaml
└── runs/
```

数量建议：

- `train`: 1600 张；
- `val`: 200 张；
- `test`: 200 张；
- 合计 2000 张，其中约 200–300 张为无纸箱负样本。

### 5. 代码边界

离线数据生成代码放在仓库 `training/` 目录，不放进运行时 ROS 2 包：

- `training/generate_carton_synthetic_dataset.py`：读取素材、生成图片与标注；
- `training/inspect_yolo_dataset.py`：检查图片/标注数量、标签范围并生成抽样网格图；
- 数据集和训练权重全部留在仓库外，不提交 Git。

`Train_box/` 是用户放入仓库根目录的原始素材，保持原样不修改；已在 `.gitignore` 中忽略，
避免误提交原始图片。生成脚本只读取仓库外 `assets/cutouts_clean/`，数据集写入仓库外
`assets/`、`datasets/`。

### 6. YOLO26 与运行环境

- 本地已有 `yolo26n.pt`，已用本地 `ultralytics 8.4.90` 源码和现有 `yolo_venv`
  的 `torch 2.2.2+cu121` 验证可加载，模型任务为 `detect`，参数量约 2.57M；
- `$HOME/yolo_venv` 已安装的 `ultralytics 8.3.0` 不含 YOLO26 代码；
- 本轮通过 `PYTHONPATH` 只读引用本地 `ultralytics 8.4.90` 源码，不修改原有
  `yolo_venv`；训练使用独立 `YOLO_CONFIG_DIR`；
- 训练从官方 COCO 预训练 `yolo26n.pt` 开始，得到新的 `carton` 单类别权重，
  不继续训练旧 `yolo_model98.pt`。这不是随机初始化，但在 2000 张小数据集上比
  随机初始化更稳定；
- Ultralytics 代码与权重的许可证（含 AGPL/商业许可边界）仍按 D-009、D-020
  在公开仓库前审计，本步骤只做本地训练，不公开发布权重。

## 本步骤分工

### 用户需要提供

1. 纸箱 RGBA 抠图和原图（已提供到 `Train_box/`，清理结果放到 `assets/cutouts_clean/`）；
2. 若有原始照片，一并保留；
3. 确认“先做 2000 张合成图、再单独训练 YOLO26n”的路线（已确认）。

### 助手直接生成

1. 用 Python 脚本清理相机背景并生成程序纹理背景；
2. 合成数据集生成脚本、标签校验脚本和抽样可视化；
3. 生成 2000 张图片和标注并报告统计；
4. 把结果回填本步骤文档，再编写步骤 013 的 YOLO26n 训练与真机复测。

## 操作步骤

### 1. 收集素材

用户已将原图和 RGBA 抠图放在 `Train_box/`。清理后的素材放在：

```bash
{{TRAINING_ROOT}}/carton_yolo26/assets/cutouts_clean/
```

### 2. 生成背景与数据集（实际执行命令）

运行环境使用 `$HOME/yolo_venv/bin/python`（已有 numpy/opencv，不修改环境）；
先运行 20 张试运行并目视检查，再运行 2000 张全量：

```bash
cd {{REPO_ROOT}}

# 20 张试运行（14/3/3，15% 负样本）
$HOME/yolo_venv/bin/python training/generate_carton_synthetic_dataset.py \
  --output-dir {{TRAINING_ROOT}}/carton_yolo26/datasets/carton_synth_trial_20 \
  --total 20 --train 14 --val 3 --test 3 --negative-ratio 0.15 --overwrite
$HOME/yolo_venv/bin/python training/inspect_yolo_dataset.py \
  --dataset-dir {{TRAINING_ROOT}}/carton_yolo26/datasets/carton_synth_trial_20 \
  --per-split 20 --cols 4

# 全量 2000 张（1600/200/200，12% 负样本）
$HOME/yolo_venv/bin/python training/generate_carton_synthetic_dataset.py \
  --output-dir {{TRAINING_ROOT}}/carton_yolo26/datasets/carton_synth_2000 \
  --overwrite
$HOME/yolo_venv/bin/python training/inspect_yolo_dataset.py \
  --dataset-dir {{TRAINING_ROOT}}/carton_yolo26/datasets/carton_synth_2000 \
  --per-split 16 --cols 4
```

### 3. 验收检查项

- 图片、标签数量一致，负样本为空标签；
- 所有标注坐标在 `(0, 1)` 范围内，宽高大于 0，框未越界；
- 图片可解码，无损坏文件和内容重复；
- 训练/验证/测试背景来源无跨 split 重复；
- 抽样网格图目视检查贴图边缘、标注框贴合和负样本。

### 5. 验收并进入步骤 013

本步骤只验收合成数据集；训练 YOLO26n、指标评估和真机复测放到步骤 013，
避免把“数据生成成功”和“模型在真机可用”混成一个结论。

## 预期结果

- 得到 1600/200/200 划分的 2000 张合成纸箱数据集；
- 每张图片都有格式正确的 YOLO 标注，约 10%–15% 是无纸箱负样本；
- 数据集包含真实场景背景和程序化纹理，且验证/测试背景与训练集隔离；
- 抽样可视化中纸箱和标注框贴合，正反面、旋转和尺度变化合理；
- 仓库中只增加生成/校验代码和文档，数据集、权重留在仓库外；
- `yolo_venv` 未被修改。

## 验收标准

- 20 张试运行样本已完成目视检查并修正发现的问题；
- 2000 张图片与 2000 个标签文件数量一致；
- 校验脚本检查无损坏图片、无非法标签、无空正样本；
- 抽样网格图经过人工目视检查并记录结果；
- 负样本和背景划分有明确统计；
- 已回填实际结果，并更新 `docs/steps/README.md` 与 `docs/REFACTORING.md`。

## 常见错误与排查

- **抠图边缘有白边/底色**：抠图带原背景或抗锯齿不干净，需要重新抠图；
- **标注框偏移**：alpha 合成时做了额外裁剪/缩放却没有同步变换框，统一由最终掩码重新计算；
- **验证指标虚高**：训练/验证用了相同背景或纹理种子，按背景分组重新划分；
- **真机误检仍高**：负样本不足或背景域偏差过大，增加真实负样本和真实背景比例后重训；
- **YOLO26 无法导入**：检查 `PYTHONPATH` 是否指向本地 8.4.90 源码，以及是否隔离了 `YOLO_CONFIG_DIR`。

## 安全说明

本步骤只读写图片和训练目录、运行离线生成/校验；不连接 Fairino、不运行 MoveIt、
不使能机械臂。采集背景时只打开 RealSense 相机，完成后关闭相机驱动并确认无残留进程。

## 实际结果

- **素材**：`Train_box/` 共 7 张原图、7 张抠图和 `box.png`；使用 `2/3/5/6/7/box.png` 6 张，
  排除含手的 `1.png`、`4.png`；清理后保存在仓库外 `assets/cutouts_clean/`。
- **背景**：RealSense 实时画面中纸箱仍在蓝色托盘上，无法直接得到无纸箱真实背景；
  手工 inpaint 有明显涂抹，按用户确认改为 Python 脚本生成背景：
  - 清理后的相机背景 5 张：`assets/backgrounds/camera_clean_00.jpg`–`camera_clean_04.jpg`；
  - 训练集使用 `00/01/02`，验证集使用 `03`，测试集使用 `04`；
  - 全量分布：`camera_clean` 497、`scene_composite` 304、`tile_floor` 259、
    `blue_pallet` 235、`white_table` 166、`concrete` 141、`wood` 118、
    `gradient` 113、`dark_metal` 97、`fabric` 70。
- **试运行（20 张）**：`14/3/3` 划分，负样本 4 张（20%），标注框 27 个；目视发现并调整了
  4 个问题：过亮渐变背景改为低饱和灰/蓝灰、织物纹理降对比、木纹改为深棕低对比、
  `box.png` 降采样权重并限制放大倍率。调整后重新生成并检查通过。
- **全量数据集（2000 张）**：生成耗时约 `247 s`；目录
  `{{TRAINING_ROOT}}/carton_yolo26/datasets/carton_synth_2000`
  （约 `60 MB`）；
  - `train=1600`（负样本 192，框 1954）、`val=200`（负样本 24，框 231）、
    `test=200`（负样本 24，框 243）；
  - 合计负样本 240（12.0%），标注框 2428；
  - 每张正样本框数分布：1 个 1215 张、2 个 422 张、3 个 123 张；
  - 纸箱短边实测范围：最小 52 px，p10=88 px，中位数 138 px，p90=202 px，最大 255 px；
  - 抠图使用次数：`cutout_2` 501、`cutout_3` 474、`cutout_5` 422、`cutout_6` 461、
    `cutout_7` 448、`cutout_box` 122。
- **校验**：`inspect_yolo_dataset.py` 返回通过，`previews/report.json` 中 `errors=[]`、
  `warnings=[]`；2000 张图片都有同名标签，负样本标签为空文件，所有标签格式和坐标范围合法，
  没有跨 split 重复图片或背景来源；抽样网格保存到
  `datasets/carton_synth_2000/previews/preview_{train,val,test}.jpg`，已目视检查贴图边缘和
  标注框贴合正常。
- **未做事项**：本步骤未训练模型、未修改 `yolo_venv`、未连接 Fairino、未运行 MoveIt 或发送
  机械臂运动命令；`data.yaml` 已就绪，下一步进入步骤 013（YOLO26n 训练与真机复测）。
