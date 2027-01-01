# 步骤 023：`paper` 模型真实相机实时预览

> 状态：已调整（`paper` 离线指标通过，但真实实时预览出现手持运动误检，任务目标改为 `bottle`）
> 所属阶段：阶段 2（感知验证）
> 前置条件：步骤 021 已生成 `paper_yolo26/best.pt`；RealSense 未被其他进程占用
> 安全级别：只打开 RealSense 彩色图并做离线 GPU 推理；不连接 Fairino、不启动 MoveIt、不发送机械臂或夹爪命令
> 最近更新：2026-12-21

## 目标

直接使用步骤 021 的 `paper_yolo26/best.pt` 对 RealSense 实时彩色画面做检测，
在桌面窗口显示检测框、类别、置信度、目标数量和推理 FPS，保存一张验收截图，
并观察真实工位下的检测效果。

## 运行方式

```bash
$HOME/yolo_venv/bin/python \
  {{TRAINING_ROOT}}/carton_yolo26/live_preview.py \
  --model {{TRAINING_ROOT}}/paper_yolo26/best.pt \
  --window-title "paper_yolo26 live (Q/ESC quit)" \
  --confidence 0.6 \
  --imgsz 640 \
  --device 0 \
  --fps 30 \
  --snapshot {{TRAINING_ROOT}}/paper_yolo26/runs/eval/live_preview_snapshot.jpg
```

按 `Q`、`Esc` 或 `Ctrl+C` 退出；脚本会自动关闭 RealSense 驱动，避免残留占用。

## 验收标准

- 实时窗口正常显示彩色画面与绿色 `paper` 检测框；
- 截图保存在 `paper_yolo26/runs/eval/live_preview_snapshot.jpg`；
- 退出后确认无 RealSense 驱动或预览进程残留；
- 全程不连接机械臂、不发送任何运动或夹爪命令。

## 实际结果

- 已启动 RealSense D435（序列号 `{{CAMERA_SERIAL}}`）彩色流，分辨率/帧率 `640×480×30`；
  驱动日志显示 RGB Camera 正常启动，实时预览进程与模型 `paper_yolo26/best.pt` 已加载。
- 最初抓取裸帧时镜头正对 Charuco 标定板，画面无卫生纸；后续现场移动卫生纸时实时预览
  保存了验收截图 `paper_yolo26/runs/eval/live_preview_snapshot.jpg`。
- 截图中出现 `targets: 1`、`max conf: 0.74`、`16.1 FPS`；检测框覆盖了手持移动中的
  手部与卫生纸，框不贴合纸卷，且置信度较静态原图的 0.96 明显下降。项目负责人判断
  实时效果不符合当前抓取需求，决定将目标物体切换为瓶子并重新训练 `bottle` 模型。
- 按 `Q/Esc` 结束后脚本正常关闭 RealSense 驱动，无相机/预览进程残留。
- 全程未连接 Fairino、未启动 MoveIt、未发送机械臂或夹爪命令。
