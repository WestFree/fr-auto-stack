"""检测器适配层，把上游 YOLO 结果转换为纯 Python 数据结构."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Mapping, Protocol, Sequence


@dataclass(frozen=True)
class Detection:
    """单个 2D 检测结果，边界框使用像素坐标."""

    class_name: str
    confidence: float
    bbox_xyxy: tuple[float, float, float, float]  # 左上角右下角的坐标值
    # 从 YOLO 分割结果提取轮廓，每个元组是一个点
    mask_xy: tuple[tuple[float, float], ...] | None = None

    @property
    def bbox_center(self) -> tuple[float, float]:
        """返回边界框中心像素坐标."""
        x1, y1, x2, y2 = self.bbox_xyxy
        return ((x1 + x2) * 0.5, (y1 + y2) * 0.5)

    @property
    def bbox_width(self) -> float:
        """返回边界框宽度（像素）."""
        return self.bbox_xyxy[2] - self.bbox_xyxy[0]

    @property
    def bbox_height(self) -> float:
        """返回边界框高度（像素）."""
        return self.bbox_xyxy[3] - self.bbox_xyxy[1]


class Detector(Protocol):
    """检测器统一接口，视觉节点只依赖这个接口."""

    def detect(self, image_bgr: Any) -> list[Detection]:
        """对 BGR 图像执行检测并返回 2D 结果列表."""
        ...


def _to_float(value: Any) -> float:
    """把标量、Tensor 或单元素数组转换为 float."""
    if hasattr(value, 'item'):
        try:
            return float(value.item())
        except (TypeError, ValueError):
            pass
    return float(value)


def _flatten_numbers(value: Any) -> list[float]:
    """把嵌套列表、ndarray 或 Tensor 展平为 float 列表."""
    if hasattr(value, 'detach'):
        value = value.detach().cpu().numpy()
    elif hasattr(value, 'cpu'):
        value = value.cpu().numpy()
    if hasattr(value, 'tolist'):
        value = value.tolist()

    numbers: list[float] = []

    def collect(item: Any) -> None:
        if isinstance(item, (list, tuple)):
            for sub_item in item:
                collect(sub_item)
        else:
            numbers.append(float(item))

    collect(value)
    return numbers


def _bbox_to_tuple(raw_xyxy: Any) -> tuple[float, float, float, float]:
    """把上游边界框转换为有序的 (x1, y1, x2, y2)."""
    values = _flatten_numbers(raw_xyxy)
    if len(values) < 4:
        raise ValueError('边界框至少需要 4 个数值')
    x1, y1, x2, y2 = values[:4]
    if not all(math.isfinite(value) for value in (x1, y1, x2, y2)):
        raise ValueError('边界框包含非有限数值')
    if x2 < x1:
        x1, x2 = x2, x1
    if y2 < y1:
        y1, y2 = y2, y1
    return (x1, y1, x2, y2)


def _resolve_class_name(
    class_names: Mapping[int, str] | Sequence[str],
    class_id: int,
) -> str:
    """根据类别编号取得类别名."""
    if isinstance(class_names, Mapping):
        return str(class_names.get(class_id, class_id))
    if 0 <= class_id < len(class_names):
        return str(class_names[class_id])
    return str(class_id)


def _extract_mask_xy(
    result: Any,
    index: int,
) -> tuple[tuple[float, float], ...] | None:
    """从 Ultralytics 结果中提取第 index 个目标的分割掩码轮廓."""
    masks = getattr(result, 'masks', None)
    if masks is None:
        return None
    try:
        raw_xy = masks.xy[index]
    except (AttributeError, IndexError, TypeError):
        return None
    try:
        points = _flatten_numbers(raw_xy)
    except (TypeError, ValueError):
        return None
    if len(points) < 6 or len(points) % 2 != 0:
        return None

    polygon = tuple(
        (points[offset], points[offset + 1])
        for offset in range(0, len(points), 2)
    )
    if any(not math.isfinite(value) for point in polygon for value in point):
        return None
    return polygon


def parse_yolo_result(
    result: Any,
    class_names: Mapping[int, str] | Sequence[str],
    confidence_threshold: float = 0.6,
    target_classes: set[str] | None = None,
    max_detections: int | None = None,
) -> list[Detection]:
    """把单个 Ultralytics Result 转为按置信度降序排列的 Detection 列表."""
    boxes = getattr(result, 'boxes', None)
    if boxes is None:
        return []

    detections: list[Detection] = []
    for index in range(len(boxes)):
        box = boxes[index]
        try:
            confidence = _to_float(box.conf)
            class_id = int(_to_float(box.cls))
        except (AttributeError, TypeError, ValueError):
            continue
        if not math.isfinite(confidence):
            continue
        if confidence < confidence_threshold:
            continue

        class_name = _resolve_class_name(class_names, class_id)
        if target_classes is not None and class_name not in target_classes:
            continue

        try:
            bbox_xyxy = _bbox_to_tuple(box.xyxy)
        except (AttributeError, TypeError, ValueError):
            continue
        if bbox_xyxy[2] <= bbox_xyxy[0] or bbox_xyxy[3] <= bbox_xyxy[1]:
            continue

        detections.append(
            Detection(
                class_name=class_name,
                confidence=confidence,
                bbox_xyxy=bbox_xyxy,
                mask_xy=_extract_mask_xy(result, index),
            )
        )

    detections.sort(key=lambda item: item.confidence, reverse=True)
    if max_detections is not None:
        detections = detections[:max_detections]
    return detections


class YoloDetector:
    """基于 Ultralytics YOLO 的延迟加载检测器."""

    def __init__(
        self,
        model_path: str,
        confidence_threshold: float = 0.6,
        iou_threshold: float = 0.7,
        device: str = 'auto',
        target_classes: set[str] | None = None,
    ):
        """加载模型并解析推理设备，参数非法时抛出异常."""
        path = Path(model_path).expanduser()
        if not str(path) or not path.is_file():
            raise FileNotFoundError(f'模型文件不存在: {model_path}')
        if not math.isfinite(confidence_threshold) or not (
            0.0 <= confidence_threshold <= 1.0
        ):
            raise ValueError('confidence_threshold 必须在 [0.0, 1.0] 之间')
        if not math.isfinite(iou_threshold) or not (
            0.0 <= iou_threshold <= 1.0
        ):
            raise ValueError('iou_threshold 必须在 [0.0, 1.0] 之间')

        from ultralytics import YOLO

        self._model_path = str(path)
        self._confidence_threshold = float(confidence_threshold)
        self._iou_threshold = float(iou_threshold)
        self._target_classes = target_classes

        if device == 'auto':
            import torch

            self._device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        else:
            self._device = str(device)

        self._model = YOLO(self._model_path)
        self._class_names = self._model.names

        # 首次推理包含 CUDA kernel 初始化开销，启动阶段先预热一次.
        import numpy as np

        warmup_image = np.zeros((480, 640, 3), dtype=np.uint8)
        self._model.predict(
            source=warmup_image,
            device=self._device,
            verbose=False,
        )

    @property
    def device(self) -> str:
        """返回实际推理设备."""
        return self._device

    @property
    def model_path(self) -> str:
        """返回模型路径."""
        return self._model_path

    @property
    def class_names(self) -> Mapping[int, str] | Sequence[str]:
        """返回模型类别表."""
        return self._class_names

    def detect(self, image_bgr: Any) -> list[Detection]:
        """调用 YOLO 推理并返回纯 Python 检测结果."""
        if image_bgr is None:
            return []
        results = self._model.predict(
            source=image_bgr,
            conf=self._confidence_threshold,
            iou=self._iou_threshold,
            device=self._device,
            verbose=False,
        )
        if not results:
            return []
        return parse_yolo_result(
            results[0],
            self._class_names,
            confidence_threshold=self._confidence_threshold,
            target_classes=self._target_classes,
        )
