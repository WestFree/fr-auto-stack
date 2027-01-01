#!/usr/bin/env python3
"""检查单类别合成 YOLO 数据集并生成抽样可视化。

检查图片与标签数量、标签坐标范围、损坏图片、跨 split 重复图片和背景来源，
并输出每个 split 的抽样网格图供人工目视检查。
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np


def parse_args() -> argparse.Namespace:
    """解析命令行参数。"""
    repo_root = Path(__file__).resolve().parents[1]
    root = repo_root.parent / "fr_auto_stack_training/carton_yolo26"
    parser = argparse.ArgumentParser(description="检查 YOLO 数据集")
    parser.add_argument(
        "--dataset-dir",
        type=Path,
        default=root / "datasets/carton_synth_2000",
        help="数据集目录",
    )
    parser.add_argument(
        "--preview-dir",
        type=Path,
        default=None,
        help="可视化输出目录，默认 <dataset-dir>/previews",
    )
    parser.add_argument(
        "--per-split",
        type=int,
        default=12,
        help="每个 split 抽样展示的图片数量",
    )
    parser.add_argument("--cols", type=int, default=4, help="网格列数")
    parser.add_argument("--seed", type=int, default=20261219, help="抽样随机种子")
    parser.add_argument(
        "--class-name",
        type=str,
        default="carton",
        help="预览图上显示的类别名称",
    )
    return parser.parse_args()


def read_label(path: Path) -> tuple[list[tuple[float, float, float, float]], list[str]]:
    """读取并校验单个 YOLO 标签文件。"""
    boxes: list[tuple[float, float, float, float]] = []
    problems: list[str] = []
    text = path.read_text(encoding="utf-8").strip()
    if not text:
        return boxes, problems
    for line_no, line in enumerate(text.splitlines(), start=1):
        parts = line.strip().split()
        if len(parts) != 5:
            problems.append(f"{path}:{line_no} 字段数不是 5: {line!r}")
            continue
        try:
            class_id = int(parts[0])
            cx, cy, nw, nh = [float(v) for v in parts[1:]]
        except ValueError:
            problems.append(f"{path}:{line_no} 无法解析数值: {line!r}")
            continue
        if class_id != 0:
            problems.append(f"{path}:{line_no} class_id={class_id} 不是 0")
        if not (0.0 <= cx <= 1.0 and 0.0 <= cy <= 1.0):
            problems.append(f"{path}:{line_no} 中心点超出 [0,1]: {line!r}")
        if not (nw > 0.0 and nh > 0.0 and nw <= 1.0 and nh <= 1.0):
            problems.append(f"{path}:{line_no} 宽高非法: {line!r}")
        eps = 1e-3
        if cx - nw / 2.0 < -eps or cy - nh / 2.0 < -eps:
            problems.append(f"{path}:{line_no} 框超出左上边界: {line!r}")
        if cx + nw / 2.0 > 1.0 + eps or cy + nh / 2.0 > 1.0 + eps:
            problems.append(f"{path}:{line_no} 框超出右下边界: {line!r}")
        boxes.append((cx, cy, nw, nh))
    return boxes, problems


def load_metadata(dataset_dir: Path) -> tuple[list[dict] | None, list[str]]:
    """读取 metadata.csv；不存在时返回 None。"""
    path = dataset_dir / "metadata.csv"
    if not path.is_file():
        return None, [f"缺少 metadata.csv: {path}"]
    with path.open("r", newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    return rows, []


def build_preview(
    dataset_dir: Path,
    split: str,
    image_names: list[str],
    labels: dict[str, list[tuple[float, float, float, float]]],
    preview_dir: Path,
    per_split: int,
    cols: int,
    seed: int,
    class_name: str,
) -> Path | None:
    """生成某一 split 的抽样标注网格图。"""
    if not image_names:
        return None
    rng = np.random.default_rng(seed)
    positives = [n for n in image_names if labels.get(n)]
    negatives = [n for n in image_names if not labels.get(n)]
    picked: list[str] = []
    if len(image_names) <= per_split:
        picked = list(image_names)
    else:
        n_neg_pick = min(len(negatives), max(1, per_split // 5))
        n_pos_pick = min(len(positives), per_split - n_neg_pick)
        if negatives and n_neg_pick > 0:
            neg_idx = rng.choice(len(negatives), size=n_neg_pick, replace=False)
            picked.extend(negatives[int(i)] for i in neg_idx)
        if positives and n_pos_pick > 0:
            pos_idx = rng.choice(len(positives), size=n_pos_pick, replace=False)
            picked.extend(positives[int(i)] for i in pos_idx)
        picked = sorted(set(picked))

    cell_w, cell_h = 320, 240
    caption_h = 24
    rows = (len(picked) + cols - 1) // cols
    sheet = np.full(
        (rows * (cell_h + caption_h), cols * cell_w, 3),
        28,
        dtype=np.uint8,
    )
    for index, name in enumerate(picked):
        img_path = dataset_dir / "images" / split / name
        image = cv2.imread(str(img_path))
        if image is None:
            continue
        height, width = image.shape[:2]
        boxes = labels.get(name, [])
        for cx, cy, nw, nh in boxes:
            x0 = int(round((cx - nw / 2.0) * width))
            y0 = int(round((cy - nh / 2.0) * height))
            x1 = int(round((cx + nw / 2.0) * width))
            y1 = int(round((cy + nh / 2.0) * height))
            cv2.rectangle(image, (x0, y0), (x1, y1), (0, 230, 0), 2)
            cv2.putText(
                image,
                class_name,
                (x0, max(16, y0 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 230, 0),
                1,
                cv2.LINE_AA,
            )
        scale = min(cell_w / width, cell_h / height)
        new_w = max(1, int(round(width * scale)))
        new_h = max(1, int(round(height * scale)))
        thumb = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_AREA)
        row = index // cols
        col = index % cols
        ox = col * cell_w
        oy = row * (cell_h + caption_h)
        x_pad = (cell_w - new_w) // 2
        y_pad = (cell_h - new_h) // 2
        sheet[
            oy + y_pad : oy + y_pad + new_h,
            ox + x_pad : ox + x_pad + new_w,
        ] = thumb
        tag = f"{name}  boxes={len(boxes)}"
        cv2.putText(
            sheet,
            tag,
            (ox + 4, oy + cell_h + 17),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (230, 230, 230),
            1,
            cv2.LINE_AA,
        )
        if not boxes:
            cv2.putText(
                sheet,
                "negative",
                (ox + 4, oy + 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (30, 200, 255),
                2,
                cv2.LINE_AA,
            )
    preview_dir.mkdir(parents=True, exist_ok=True)
    out_path = preview_dir / f"preview_{split}.jpg"
    cv2.imwrite(str(out_path), sheet, [cv2.IMWRITE_JPEG_QUALITY, 92])
    return out_path


def main() -> int:
    """执行完整数据集检查。"""
    args = parse_args()
    dataset_dir = args.dataset_dir.resolve()
    preview_dir = (
        args.preview_dir.resolve()
        if args.preview_dir is not None
        else dataset_dir / "previews"
    )
    report: dict = {
        "dataset_dir": str(dataset_dir),
        "splits": {},
        "errors": [],
        "warnings": [],
    }
    errors: list[str] = report["errors"]
    warnings: list[str] = report["warnings"]
    hash_map: dict[str, list[str]] = defaultdict(list)
    total_images = 0
    total_negatives = 0
    total_boxes = 0
    all_box_counts: Counter[int] = Counter()
    all_families: Counter[str] = Counter()

    for split in ("train", "val", "test"):
        image_dir = dataset_dir / "images" / split
        label_dir = dataset_dir / "labels" / split
        if not image_dir.is_dir() or not label_dir.is_dir():
            errors.append(f"缺少目录: {image_dir} 或 {label_dir}")
            continue
        image_paths = sorted(
            p for p in image_dir.iterdir()
            if p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"}
        )
        label_paths = sorted(label_dir.glob("*.txt"))
        image_stems = {p.stem for p in image_paths}
        label_stems = {p.stem for p in label_paths}
        for stem in sorted(image_stems - label_stems):
            errors.append(f"{split}: 图片缺少标签: {stem}")
        for stem in sorted(label_stems - image_stems):
            errors.append(f"{split}: 标签缺少图片: {stem}")

        labels: dict[str, list[tuple[float, float, float, float]]] = {}
        negative_count = 0
        box_count = 0
        corrupt_count = 0
        for image_path in image_paths:
            raw = np.frombuffer(image_path.read_bytes(), dtype=np.uint8)
            image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
            if image is None:
                errors.append(f"{split}: 图片无法解码: {image_path.name}")
                corrupt_count += 1
                continue
            digest = hashlib.md5(image_path.read_bytes()).hexdigest()
            hash_map[digest].append(f"{split}/{image_path.name}")
            label_path = label_dir / f"{image_path.stem}.txt"
            if not label_path.is_file():
                continue
            boxes, problems = read_label(label_path)
            errors.extend(problems)
            labels[image_path.name] = boxes
            if not boxes:
                negative_count += 1
            else:
                box_count += len(boxes)
                all_box_counts[len(boxes)] += 1
        split_stats = {
            "images": len(image_paths),
            "labels": len(label_paths),
            "negatives": negative_count,
            "positives": len(image_paths) - negative_count,
            "boxes": box_count,
            "corrupt_images": corrupt_count,
        }
        report["splits"][split] = split_stats
        total_images += len(image_paths)
        total_negatives += negative_count
        total_boxes += box_count
        print(
            f"[{split}] 图片={len(image_paths)} 标签={len(label_paths)} "
            f"负样本={negative_count} 正样本={len(image_paths) - negative_count} "
            f"标注框={box_count}"
        )
        if image_paths:
            build_preview(
                dataset_dir,
                split,
                sorted(image_paths[i].name for i in range(len(image_paths))),
                labels,
                preview_dir,
                args.per_split,
                args.cols,
                args.seed,
                args.class_name,
            )

    for digest, entries in hash_map.items():
        if len(entries) > 1:
            errors.append(f"发现重复图片内容 {digest[:10]}: {entries}")

    metadata, meta_problems = load_metadata(dataset_dir)
    if metadata is not None:
        if len(metadata) != total_images:
            errors.append(
                f"metadata 行数 {len(metadata)} 与图片总数 {total_images} 不一致"
            )
        bg_splits: dict[str, set[str]] = defaultdict(set)
        for row in metadata:
            all_families[row.get("background_family", "")] += 1
            bg_splits[row.get("background_id", "")].add(row.get("split", ""))
        leaked = {
            bg_id: sorted(splits)
            for bg_id, splits in bg_splits.items()
            if len(splits) > 1
        }
        if leaked:
            errors.append(f"背景来源跨 split 重复: {leaked}")
        report["metadata"] = {
            "rows": len(metadata),
            "background_families": dict(sorted(all_families.items())),
            "background_leak_count": len(leaked),
        }
    else:
        warnings.extend(meta_problems)

    if total_negatives == 0:
        warnings.append("数据集中没有无目标负样本")
    if total_images == 0:
        errors.append("数据集中没有图片")

    report["total"] = {
        "images": total_images,
        "negatives": total_negatives,
        "positive_negative_ratio": round(
            total_negatives / max(1, total_images), 4
        ),
        "boxes": total_boxes,
        "boxes_per_positive": dict(sorted(all_box_counts.items())),
    }
    preview_dir.mkdir(parents=True, exist_ok=True)
    report_path = preview_dir / "report.json"
    report_path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    print(
        f"[总计] 图片={total_images} 负样本={total_negatives} "
        f"({100.0 * total_negatives / max(1, total_images):.1f}%) 标注框={total_boxes}"
    )
    print(f"报告: {report_path}")
    if args.preview_dir is None:
        print(f"抽样图: {preview_dir}/preview_{{train,val,test}}.jpg")
    if errors:
        print(f"检查失败，共 {len(errors)} 个错误:")
        for item in errors[:20]:
            print("  -", item)
        if len(errors) > 20:
            print(f"  ... 还有 {len(errors) - 20} 个错误")
        return 1
    print("数据集检查通过。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
