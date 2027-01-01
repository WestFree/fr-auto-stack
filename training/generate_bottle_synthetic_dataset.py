#!/usr/bin/env python3
"""生成瓶子 `bottle` 检测合成数据集。

脚本读取 `Bottle/` 中透明背景的瓶子 RGBA 抠图，在纯净背景、桌边/标定板难负样本
和程序生成背景上随机旋转、翻转、缩放并粘贴瓶子，根据最终 alpha 掩码自动写出
YOLO 检测标签。数据集和图片保存在仓库外的训练目录，不修改 ROS 2 运行时包。
"""

from __future__ import annotations

import argparse
import csv
import math
import time
from pathlib import Path

import cv2
import numpy as np

from generate_carton_synthetic_dataset import (
    IMAGE_H,
    IMAGE_W,
    Cutout,
    _camera_augment,
    _make_split_indices,
    _prepare_output_dirs,
    photometric_augment,
    procedural_background,
)
from generate_paper_synthetic_dataset import (
    _blue_mat_background,
    paste_papers as paste_bottles,
)

CLASS_NAME = "bottle"


def parse_args() -> argparse.Namespace:
    """解析命令行参数。"""
    repo_root = Path(__file__).resolve().parents[1]
    root = repo_root.parent / "fr_auto_stack_training/bottle_yolo26"
    parser = argparse.ArgumentParser(description="生成瓶子检测合成数据集")
    parser.add_argument(
        "--bottle-dir",
        type=Path,
        default=repo_root.parent.parent / "Bottle",
        help="原图与 RGBA 抠图所在目录",
    )
    parser.add_argument(
        "--backgrounds-dir",
        type=Path,
        default=root / "assets/backgrounds",
        help="提取的真实/难负样本背景保存目录",
    )
    parser.add_argument(
        "--charuco-image",
        type=Path,
        default=repo_root.parent.parent / "charuco_10x7.png",
        help="可选 Charuco 标定板图片，存在时生成 train 背景",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=root / "datasets/bottle_synth_2000",
        help="数据集输出目录",
    )
    parser.add_argument("--total", type=int, default=2000, help="图片总数")
    parser.add_argument("--train", type=int, default=1600, help="训练集数量")
    parser.add_argument("--val", type=int, default=200, help="验证集数量")
    parser.add_argument("--test", type=int, default=200, help="测试集数量")
    parser.add_argument(
        "--negative-ratio",
        type=float,
        default=0.12,
        help="无目标负样本比例",
    )
    parser.add_argument(
        "--camera-ratio",
        type=float,
        default=0.25,
        help="真实/难负样本背景比例，其余为程序生成背景",
    )
    parser.add_argument(
        "--blue-mat-ratio",
        type=float,
        default=0.55,
        help="程序背景中使用蓝色垫面风格的比例",
    )
    parser.add_argument("--seed", type=int, default=20261219, help="随机种子")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="覆盖输出目录中已有的数据集文件",
    )
    return parser.parse_args()


def _bottle_background(
    rng: np.random.Generator,
    blue_mat_ratio: float,
) -> tuple[np.ndarray, str]:
    """生成蓝色垫面或其他程序纹理背景。"""
    if rng.random() < blue_mat_ratio:
        return _blue_mat_background(rng), "blue_mat"
    return procedural_background(rng)


def load_cutouts(cutouts_dir: Path) -> list[Cutout]:
    """加载瓶子 RGBA 抠图并按 alpha 外接框裁剪。"""
    cutouts: list[Cutout] = []
    for path in sorted(cutouts_dir.glob("bottle*.png")):
        raw = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        if raw is None or raw.ndim != 3 or raw.shape[2] != 4:
            print(f"跳过非法抠图: {path}")
            continue
        alpha = raw[:, :, 3].astype(np.float32) / 255.0
        rgb = raw[:, :, :3].astype(np.float32)
        ys, xs = np.where(alpha > 0.02)
        if len(xs) == 0:
            print(f"跳过透明抠图: {path}")
            continue
        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        alpha = alpha[y0:y1, x0:x1]
        rgb = rgb[y0:y1, x0:x1]
        height, width = alpha.shape[:2]
        cutouts.append(
            Cutout(
                name=path.name,
                rgb=np.ascontiguousarray(rgb),
                alpha=np.ascontiguousarray(alpha),
                width=width,
                height=height,
                short_side=min(width, height),
                weight=1.0,
            )
        )
    if not cutouts:
        raise RuntimeError(f"未找到可用的瓶子抠图: {cutouts_dir}")
    return cutouts


def _find_bottle_mask(
    bottle_dir: Path,
    source_index: int,
) -> Path | None:
    """兼容 Bottle/ 与 Bottle2/ 的抠图命名。"""
    for name in (
        f"bottle{source_index:02d}.png",
        f"bottle_{source_index}.png",
        f"bottle{source_index}.png",
        f"bottle_{source_index:02d}.png",
    ):
        candidate = bottle_dir / name
        if candidate.is_file():
            return candidate
    return None


def _extract_auto_clean_plates(
    bottle_dir: Path,
    backgrounds_dir: Path,
) -> list[tuple[str, np.ndarray]]:
    """从 Bottle2/ 这类大图素材自动提取不含目标 alpha 的 640x480 背景."""
    backgrounds_dir.mkdir(parents=True, exist_ok=True)
    plates: list[tuple[str, np.ndarray]] = []
    source_paths: list[tuple[int, Path]] = []
    for path in sorted(bottle_dir.glob("bottle*.jpg")):
        digits = "".join(ch for ch in path.stem if ch.isdigit())
        if digits:
            source_paths.append((int(digits), path))
    for source_index, image_path in sorted(source_paths):
        mask_path = _find_bottle_mask(bottle_dir, source_index)
        if mask_path is None:
            print(f"跳过缺少抠图的背景来源: {image_path.name}")
            continue
        image = cv2.imread(str(image_path))
        mask_raw = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
        if (
            image is None
            or mask_raw is None
            or mask_raw.ndim != 3
            or mask_raw.shape[:2] != image.shape[:2]
        ):
            print(f"跳过无法配对的背景来源: {image_path.name}")
            continue
        height, width = image.shape[:2]
        if height < IMAGE_H or width < IMAGE_W:
            print(f"跳过尺寸过小的背景来源: {image_path.name}")
            continue
        alpha = mask_raw[:, :, 3]
        candidates: list[tuple[float, str, int, int, np.ndarray]] = []
        for y in range(0, height - IMAGE_H + 1, 80):
            for x in range(0, width - IMAGE_W + 1, 80):
                if int(alpha[y : y + IMAGE_H, x : x + IMAGE_W].max()) > 0:
                    continue
                crop = image[y : y + IMAGE_H, x : x + IMAGE_W]
                hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
                white_ratio = float(
                    ((hsv[:, :, 2] > 190) & (hsv[:, :, 1] < 70)).mean()
                )
                dark_ratio = float((hsv[:, :, 2] < 55).mean())
                blue_ratio = float(
                    (
                        (crop[:, :, 0].astype(np.int16) > crop[:, :, 2].astype(np.int16) + 25)
                        & (crop[:, :, 0].astype(np.int16) > crop[:, :, 1].astype(np.int16) + 8)
                    ).mean()
                )
                if blue_ratio < 0.90 or white_ratio > 0.03 or dark_ratio > 0.03:
                    continue
                score = blue_ratio - 4.0 * white_ratio - 2.0 * dark_ratio
                candidates.append((score, image_path.stem, x, y, crop))
        candidates.sort(key=lambda item: item[0], reverse=True)
        selected: list[tuple[int, int, np.ndarray]] = []
        for _, _, x, y, crop in candidates:
            if all(
                abs(x - sx) >= 160 or abs(y - sy) >= 120
                for sx, sy, _ in selected
            ):
                selected.append((x, y, crop))
            if len(selected) >= 2:
                break
        for rank, (x, y, crop) in enumerate(selected):
            background_id = f"bottle2_clean_src{source_index:02d}_{rank}"
            cv2.imwrite(
                str(backgrounds_dir / f"{background_id}.jpg"),
                crop,
                [cv2.IMWRITE_JPEG_QUALITY, 96],
            )
            plates.append((background_id, crop))
            print(
                f"自动提取背景 {background_id}: {image_path.name} "
                f"crop=({x},{y})"
            )
    return plates


def extract_clean_plates(
    bottle_dir: Path,
    backgrounds_dir: Path,
) -> list[tuple[str, np.ndarray]]:
    """从原图截取不含目标的纯净垫面和桌边/工装难负样本。"""
    candidates = [
        ("bottle_clean_src03", 3, (0, 1200, 640, 1680), "mat"),
        ("bottle_clean_src05", 5, (0, 0, 640, 480), "mat"),
        ("bottle_clean_src06", 6, (0, 120, 640, 600), "mat"),
        ("bottle_scene_src01", 1, (320, 0, 960, 480), "scene"),
        ("bottle_scene_src02", 2, (320, 0, 960, 480), "scene"),
        ("bottle_scene_src04", 4, (320, 0, 960, 480), "scene"),
        ("bottle_scene_src07", 7, (320, 0, 960, 480), "scene"),
        ("bottle_scene_src08", 8, (320, 0, 960, 480), "scene"),
        # 底部鞋/裤脚/地面区域不含瓶子，用于抑制白色运动鞋等背景误检
        ("bottle_scene_src05_bottomL", 5, (0, 1226, 640, 1706), "scene"),
        ("bottle_scene_src05_bottomR", 5, (640, 1226, 1280, 1706), "scene"),
        ("bottle_scene_src01_bottomL", 1, (0, 1226, 640, 1706), "scene"),
        ("bottle_scene_src04_bottomR", 4, (640, 1226, 1280, 1706), "scene"),
    ]
    backgrounds_dir.mkdir(parents=True, exist_ok=True)
    plates: list[tuple[str, np.ndarray]] = []
    for background_id, source_index, (x0, y0, x1, y1), kind in candidates:
        image_path = bottle_dir / f"bottle{source_index}.jpg"
        mask_path = _find_bottle_mask(bottle_dir, source_index)
        if mask_path is None:
            print(f"跳过缺少抠图的背景来源: bottle{source_index}")
            continue
        image = cv2.imread(str(image_path))
        mask_raw = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
        if image is None or mask_raw is None or mask_raw.ndim != 3:
            print(f"跳过无法读取的背景来源: bottle{source_index}")
            continue
        crop = image[y0:y1, x0:x1]
        mask = mask_raw[y0:y1, x0:x1, 3]
        if crop.shape[:2] != (IMAGE_H, IMAGE_W):
            print(f"跳过尺寸不匹配的背景来源: bottle{source_index}")
            continue
        if int(mask.max()) > 0:
            print(f"跳过包含目标 alpha 的背景区域: {background_id}")
            continue
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        white_ratio = float(
            ((hsv[:, :, 2] > 190) & (hsv[:, :, 1] < 70)).mean()
        )
        dark_ratio = float((hsv[:, :, 2] < 55).mean())
        blue_ratio = float(
            (
                (crop[:, :, 0] > crop[:, :, 2] + 25)
                & (crop[:, :, 0] > crop[:, :, 1] + 8)
            ).mean()
        )
        if kind == "mat":
            valid = (
                white_ratio < 0.01
                and dark_ratio < 0.001
                and blue_ratio > 0.95
            )
        else:
            valid = white_ratio < 0.70 and dark_ratio < 0.05
        if not valid:
            print(
                f"跳过不纯净背景 {background_id}: "
                f"white={white_ratio:.3f}, dark={dark_ratio:.3f}, blue={blue_ratio:.3f}"
            )
            continue
        out_path = backgrounds_dir / f"{background_id}.jpg"
        cv2.imwrite(str(out_path), crop, [cv2.IMWRITE_JPEG_QUALITY, 96])
        plates.append((background_id, crop))
    if not plates:
        print("未找到旧命名背景，改为从当前素材自动提取干净背景")
        plates = _extract_auto_clean_plates(bottle_dir, backgrounds_dir)
    return plates


def _make_charuco_plate(
    board_image: np.ndarray,
    rng: np.random.Generator,
    blue_mat: bool,
) -> np.ndarray:
    """把 Charuco 标定板以轻微透视放到桌面或蓝垫背景上。"""
    if blue_mat:
        base = _blue_mat_background(rng)
    else:
        base = np.full((IMAGE_H, IMAGE_W, 3), 228.0, np.float32)
        base += rng.normal(0.0, 1.5, base.shape).astype(np.float32)

    board_w = int(rng.integers(500, 570))
    board_h = int(round(board_w * board_image.shape[0] / board_image.shape[1]))
    board = cv2.resize(
        board_image, (board_w, board_h), interpolation=cv2.INTER_AREA
    )
    card_w, card_h = board_w + 36, board_h + 36
    card = np.full((card_h, card_w, 3), 245, np.float32)
    card[18 : 18 + board_h, 18 : 18 + board_w] = board.astype(np.float32)

    angle = float(rng.uniform(-12.0, 12.0))
    rad = math.radians(angle)
    cx = IMAGE_W / 2.0 + float(rng.uniform(-16.0, 16.0))
    cy = IMAGE_H / 2.0 + float(rng.uniform(-10.0, 10.0))
    local = np.array(
        [
            [-card_w / 2.0, -card_h / 2.0],
            [card_w / 2.0, -card_h / 2.0],
            [card_w / 2.0, card_h / 2.0],
            [-card_w / 2.0, card_h / 2.0],
        ],
        np.float32,
    )
    rot = np.array(
        [[math.cos(rad), -math.sin(rad)], [math.sin(rad), math.cos(rad)]],
        np.float32,
    )
    dst = local @ rot.T
    dst[:, 0] = np.clip(dst[:, 0] + cx, 2.0, IMAGE_W - 2.0)
    dst[:, 1] = np.clip(dst[:, 1] + cy, 2.0, IMAGE_H - 2.0)
    src = np.array(
        [[0, 0], [card_w, 0], [card_w, card_h], [0, card_h]],
        np.float32,
    )
    matrix = cv2.getPerspectiveTransform(src, dst)
    warped = cv2.warpPerspective(
        card,
        matrix,
        (IMAGE_W, IMAGE_H),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )
    mask = cv2.warpPerspective(
        np.ones((card_h, card_w), np.float32),
        matrix,
        (IMAGE_W, IMAGE_H),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )[..., None]
    out = base * (1.0 - mask) + warped * mask
    out = photometric_augment(rng, np.clip(out, 0.0, 255.0).astype(np.uint8))
    return out


def extract_charuco_plates(
    charuco_path: Path,
    backgrounds_dir: Path,
) -> list[tuple[str, np.ndarray]]:
    """生成两张 Charuco 标定板难负样本背景（仅用于 train）。"""
    if not charuco_path.is_file():
        print(f"未找到 Charuco 图片，跳过标定板背景: {charuco_path}")
        return []
    board = cv2.imread(str(charuco_path))
    if board is None:
        print(f"Charuco 图片无法读取，跳过: {charuco_path}")
        return []
    plates: list[tuple[str, np.ndarray]] = []
    for index in range(2):
        rng = np.random.default_rng(20261219 + 900 + index)
        plate = _make_charuco_plate(board, rng, blue_mat=(index == 1))
        background_id = f"bottle_charuco_{index:02d}"
        cv2.imwrite(
            str(backgrounds_dir / f"{background_id}.jpg"),
            plate,
            [cv2.IMWRITE_JPEG_QUALITY, 95],
        )
        plates.append((background_id, plate))
    return plates


def _write_data_yaml(output_dir: Path) -> None:
    """写出 Ultralytics 可直接读取的 data.yaml。"""
    content = (
        f"path: {output_dir.resolve()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "test: images/test\n"
        "nc: 1\n"
        "names:\n"
        f"  - {CLASS_NAME}\n"
    )
    (output_dir / "data.yaml").write_text(content, encoding="utf-8")


def main() -> None:
    """生成完整数据集并打印统计。"""
    args = parse_args()
    if args.total != args.train + args.val + args.test:
        raise ValueError("--total 必须等于 --train + --val + --test")
    if args.total <= 0:
        raise ValueError("--total 必须大于 0")

    cutouts = load_cutouts(args.bottle_dir)
    print(
        "已加载瓶子抠图:",
        ", ".join(f"{c.name}({c.width}x{c.height})" for c in cutouts),
    )
    plates = extract_clean_plates(args.bottle_dir, args.backgrounds_dir)
    plates.extend(
        extract_charuco_plates(args.charuco_image, args.backgrounds_dir)
    )
    plate_map = dict(plates)
    split_plate_ids = {
        "train": [
            "bottle_clean_src05",
            "bottle_scene_src01",
            "bottle_scene_src02",
            "bottle_scene_src04",
            "bottle_scene_src07",
            "bottle_scene_src08",
            "bottle_scene_src05_bottomL",
            "bottle_scene_src05_bottomR",
            "bottle_scene_src01_bottomL",
            "bottle_scene_src04_bottomR",
            "bottle_charuco_00",
            "bottle_charuco_01",
        ],
        "val": ["bottle_clean_src06"],
        "test": ["bottle_clean_src03"],
    }
    if not any(
        plate_id in plate_map
        for ids in split_plate_ids.values()
        for plate_id in ids
    ):
        # Bottle2/ 等素材使用自动提取背景：按来源图片隔离 split，
        # 避免同一背景图同时进入 train/val/test。
        auto_ids = [
            plate_id
            for plate_id in plate_map
            if plate_id.startswith("bottle2_clean_src")
        ]
        charuco_ids = [
            plate_id
            for plate_id in plate_map
            if plate_id.startswith("bottle_charuco")
        ]
        by_source: dict[int, list[str]] = {}
        for plate_id in auto_ids:
            try:
                source_index = int(
                    plate_id.split("_src", 1)[1].split("_", 1)[0]
                )
            except (IndexError, ValueError):
                continue
            by_source.setdefault(source_index, []).append(plate_id)
        sources = sorted(by_source)
        val_source = 4 if 4 in by_source else (sources[0] if sources else None)
        test_source = (
            7
            if 7 in by_source and 7 != val_source
            else next((s for s in sources if s != val_source), None)
        )
        split_plate_ids = {
            "train": list(charuco_ids),
            "val": [],
            "test": [],
        }
        for source_index in sources:
            if source_index == val_source:
                target_split = "val"
            elif source_index == test_source:
                target_split = "test"
            else:
                target_split = "train"
            split_plate_ids[target_split].extend(by_source[source_index])
    split_plates: dict[str, list[np.ndarray]] = {}
    for split, ids in split_plate_ids.items():
        split_plates[split] = [plate_map[i] for i in ids if i in plate_map]
    available = sum(len(items) for items in split_plates.values())
    print(f"已准备真实/难负样本背景: {available} 张，按来源隔离到 train/val/test")

    _prepare_output_dirs(args.output_dir, args.overwrite)
    split_counts = {"train": args.train, "val": args.val, "test": args.test}
    metadata_path = args.output_dir / "metadata.csv"
    fieldnames = [
        "image",
        "split",
        "is_negative",
        "box_count",
        "background_type",
        "background_family",
        "background_id",
        "cutouts",
        "angles_deg",
        "short_sides_px",
    ]
    rows: list[dict] = []
    family_count: dict[str, int] = {}
    start_time = time.time()
    split_list = ["train", "val", "test"]

    for split_index, split in enumerate(split_list):
        count = split_counts[split]
        split_rng = np.random.default_rng(args.seed + 10000 * (split_index + 1))
        negative_indices = _make_split_indices(
            split_rng, count, args.negative_ratio
        )
        plates = split_plates[split]
        plate_ids = [
            i for i in split_plate_ids[split] if i in plate_map
        ]
        for index in range(count):
            rng = np.random.default_rng(
                args.seed + split_index * 1_000_000 + index
            )
            is_negative = index in negative_indices
            use_camera = (
                bool(plates)
                and args.camera_ratio > 0.0
                and rng.random() < args.camera_ratio
            )
            if use_camera:
                plate_index = int(rng.integers(0, len(plates)))
                background_arr = _camera_augment(rng, plates[plate_index])
                bg_type = "camera_clean"
                family = "camera_clean"
                bg_id = plate_ids[plate_index]
            else:
                background_arr, family = _bottle_background(
                    rng, args.blue_mat_ratio
                )
                bg_type = "procedural"
                bg_id = f"{family}_{split}_{index:04d}"

            if is_negative:
                final_img = photometric_augment(rng, background_arr)
                boxes: list[dict] = []
            else:
                composed, boxes = paste_bottles(rng, background_arr, cutouts)
                if not boxes:
                    is_negative = True
                final_img = photometric_augment(rng, composed)

            stem = f"bottle_{split}_{index:04d}"
            image_rel = f"images/{split}/{stem}.jpg"
            label_rel = f"labels/{split}/{stem}.txt"
            quality = int(rng.integers(68, 96))
            cv2.imwrite(
                str(args.output_dir / image_rel),
                final_img,
                [cv2.IMWRITE_JPEG_QUALITY, quality],
            )
            label_lines = []
            for box in boxes:
                cx, cy, nw, nh = box["normalized"]
                label_lines.append(f"0 {cx:.6f} {cy:.6f} {nw:.6f} {nh:.6f}")
            (args.output_dir / label_rel).write_text(
                "\n".join(label_lines) + ("\n" if label_lines else ""),
                encoding="utf-8",
            )

            rows.append(
                {
                    "image": image_rel,
                    "split": split,
                    "is_negative": int(is_negative),
                    "box_count": len(boxes),
                    "background_type": bg_type,
                    "background_family": family,
                    "background_id": bg_id,
                    "cutouts": ";".join(b["cutout"] for b in boxes),
                    "angles_deg": ";".join(
                        f"{b['angle_deg']:.1f}" for b in boxes
                    ),
                    "short_sides_px": ";".join(
                        f"{b['short_side_px']:.0f}" for b in boxes
                    ),
                }
            )
            family_count[family] = family_count.get(family, 0) + 1

    with metadata_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    _write_data_yaml(args.output_dir)

    total_boxes = sum(int(row["box_count"]) for row in rows)
    total_negatives = sum(int(row["is_negative"]) for row in rows)
    elapsed = time.time() - start_time
    print(f"数据集已完成: {args.output_dir}")
    print(
        f"总数={len(rows)} (train={args.train}, val={args.val}, test={args.test}), "
        f"负样本={total_negatives} ({100.0 * total_negatives / len(rows):.1f}%), "
        f"标注框={total_boxes}"
    )
    print(
        "背景分布:",
        ", ".join(f"{k}={v}" for k, v in sorted(family_count.items())),
    )
    print(f"耗时: {elapsed:.1f} s")


if __name__ == "__main__":
    main()
