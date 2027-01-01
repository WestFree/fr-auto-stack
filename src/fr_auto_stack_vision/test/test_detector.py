"""检测器适配层的纯 CPU 测试."""

from fr_auto_stack_vision.detector import parse_yolo_result


class _FakeScalar:
    def __init__(self, value):
        self._value = value

    def item(self):
        return self._value


class _FakeBox:
    def __init__(self, confidence, class_id, xyxy):
        self.conf = _FakeScalar(confidence)
        self.cls = _FakeScalar(class_id)
        self.xyxy = xyxy


class _FakeBoxes:
    def __init__(self, boxes):
        self._boxes = boxes

    def __len__(self):
        return len(self._boxes)

    def __getitem__(self, index):
        return self._boxes[index]


class _FakeMasks:
    def __init__(self, polygons):
        self.xy = polygons


class _FakeResult:
    def __init__(self, boxes=None, masks=None):
        self.boxes = None if boxes is None else _FakeBoxes(boxes)
        self.masks = masks


def test_parse_yolo_result_filters_sorts_and_extracts_mask():
    """应按类别和置信度过滤，按置信度降序并保留掩码轮廓."""
    masks = _FakeMasks([
        [[50, 60], [150, 60], [150, 140], [50, 140]],
        [[100, 100], [200, 100], [200, 180], [100, 180]],
        [[50, 60], [150, 60], [150, 140], [50, 140]],
        [[0, 0], [20, 0], [20, 20], [0, 20]],
    ])
    result = _FakeResult(
        boxes=[
            _FakeBox(0.72, 0, [[100, 100, 200, 180]]),
            _FakeBox(0.95, 1, [[10, 10, 50, 50]]),
            _FakeBox(0.91, 0, [[50, 60, 150, 140]]),
            _FakeBox(0.40, 0, [[0, 0, 20, 20]]),
        ],
        masks=masks,
    )

    detections = parse_yolo_result(
        result,
        class_names={0: 'carton', 1: 'person'},
        confidence_threshold=0.6,
        target_classes={'carton'},
    )

    assert len(detections) == 2
    assert detections[0].confidence == 0.91
    assert detections[1].confidence == 0.72
    assert detections[0].class_name == 'carton'
    assert detections[0].bbox_xyxy == (50.0, 60.0, 150.0, 140.0)
    assert detections[0].bbox_center == (100.0, 100.0)
    assert detections[0].bbox_width == 100.0
    assert detections[0].bbox_height == 80.0
    assert detections[0].mask_xy is not None
    assert len(detections[0].mask_xy) == 4
    assert detections[1].mask_xy is not None
    assert len(detections[1].mask_xy) == 4


def test_parse_yolo_result_accepts_all_classes_and_normalizes_bbox():
    """target_classes=None 时保留所有类别，并修正反向坐标."""
    result = _FakeResult(
        boxes=[
            _FakeBox(0.80, 1, [[200, 150, 100, 50]]),
            _FakeBox(0.99, 0, [[10, 10, 20]]),
            _FakeBox(0.70, 0, [[30, 30, 30, 40]]),
            _FakeBox(0.60, 0, [[0, 0, 40, 40]]),
        ]
    )

    detections = parse_yolo_result(
        result,
        class_names=('carton', 'person'),
        confidence_threshold=0.0,
        target_classes=None,
    )

    assert len(detections) == 2
    assert detections[0].class_name == 'person'
    assert detections[0].bbox_xyxy == (100.0, 50.0, 200.0, 150.0)
    assert detections[1].class_name == 'carton'
    assert detections[1].confidence == 0.60
    assert detections[1].mask_xy is None


def test_parse_yolo_result_handles_empty_and_missing_boxes():
    """没有检测框或 boxes 为 None 时应返回空列表."""
    assert parse_yolo_result(_FakeResult(boxes=None), {0: 'carton'}) == []
    assert parse_yolo_result(_FakeResult(boxes=[]), {0: 'carton'}) == []
