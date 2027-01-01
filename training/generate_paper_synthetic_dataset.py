#!/usr/bin/env python3
"""生成卫生纸小物体检测合成数据集。

脚本读取 `Paper/` 中透明背景的卫生纸 RGBA 抠图，在纯净背景或程序生成背景上
随机旋转、翻转、缩放并粘贴目标，根据最终 alpha 掩码自动写出 YOLO 标注。
数据集和图片保存在仓库外的训练目录，不修改 ROS 2 运行时包。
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
    _lighting_field,
    _make_split_indices,
    _prepare_output_dirs,
    _smooth_noise,
    photometric_augment,
    procedural_background,
)

CLASS_NAME = "paper"


def parse_args() -> argparse.Namespace:
    """解析命令行参数。"""
    repo_root = Path(__file__).resolve().parents[1]
    root = repo_root.parent / "fr_auto_stack_training/paper_yolo26"
    parser = argparse.ArgumentParser(description="生成卫生纸小物体合成数据集")
    parser.add_argument(
        "--paper-dir",
        type=Path,
        default=repo_root.parent.parent / "Paper",
        help="原图与 RGBA 抠图所在目录",
    )
    parser.add_argument(
        "--backgrounds-dir",
        type=Path,
        default=root / "assets/backgrounds",
        help="从原图提取的纯净背景保存目录",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=root / "datasets/paper_synth_2000",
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
        help="纯净真实背景比例，其余为程序生成背景",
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


def _blue_mat_background(rng: np.random.Generator) -> np.ndarray:
    """生成接近当前工位蓝色垫面的程序背景。"""
    base = np.array(
        [
            rng.uniform(150, 171),
            rng.uniform(122, 148),
            rng.uniform(98, 128),
        ],
        np.float32,
    )
    yy, xx = np.mgrid[0:IMAGE_H, 0:IMAGE_W].astype(np.float32)
    angle = rng.uniform(0.0, 2.0 * math.pi)
    grad = (xx / IMAGE_W - 0.5) * math.cos(angle) + (
        yy / IMAGE_H - 0.5
    ) * math.sin(angle)
    img = base[None, None, :] + grad[..., None] * rng.uniform(8.0, 24.0)
    img = img.astype(np.float32)
    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), rng.uniform(35.0, 85.0))[
        ..., None
    ] * 5.0
    img += rng.normal(0.0, 1.6, (IMAGE_H, IMAGE_W, 3)).astype(np.float32)

    # 模拟蓝色垫面的浅压点纹理
    spacing = rng.uniform(9.0, 17.0)
    theta = rng.uniform(0.0, math.pi)
    xr = xx * math.cos(theta) + yy * math.sin(theta)
    yr = -xx * math.sin(theta) + yy * math.cos(theta)
    dx = (xr + rng.uniform(0.0, spacing)) % spacing - spacing / 2.0
    dy = (yr + rng.uniform(0.0, spacing)) % spacing - spacing / 2.0
    sigma = rng.uniform(1.0, 1.7)
    dots = np.exp(-(dx * dx + dy * dy) / (2.0 * sigma * sigma))
    img -= dots[..., None] * rng.uniform(1.2, 4.0)

    for _ in range(int(rng.integers(1, 5))):
        p0 = np.array(
            [rng.uniform(0, IMAGE_W), rng.uniform(0, IMAGE_H)],
            np.float32,
        )
        p1 = p0 + rng.uniform(-180, 180, 2)
        delta = float(rng.choice([-14.0, 12.0]))
        color = np.clip(base + delta, 0, 255).tolist()
        cv2.line(
            img,
            tuple(np.round(p0).astype(int)),
            tuple(np.round(p1).astype(int)),
            color,
            1,
            cv2.LINE_AA,
        )
    for _ in range(int(rng.integers(2, 10))):
        cx = int(rng.integers(0, IMAGE_W))
        cy = int(rng.integers(0, IMAGE_H))
        radius = int(rng.integers(1, 4))
        if rng.random() < 0.65:
            color = [
                float(rng.uniform(185, 225)),
                float(rng.uniform(185, 225)),
                float(rng.uniform(185, 225)),
            ]
        else:
            color = [
                float(rng.uniform(35, 85)),
                float(rng.uniform(35, 85)),
                float(rng.uniform(35, 85)),
            ]
        cv2.circle(img, (cx, cy), radius, color, -1, cv2.LINE_AA)
    img *= _lighting_field(rng, IMAGE_H, IMAGE_W)[..., None]
    return np.clip(img, 0.0, 255.0).astype(np.float32)


def _paper_background(
    rng: np.random.Generator,
    blue_mat_ratio: float,
) -> tuple[np.ndarray, str]:
    """生成纸箱流程的多样化背景或蓝色垫面背景。"""
    if rng.random() < blue_mat_ratio:
        return _blue_mat_background(rng), "blue_mat"
    return procedural_background(rng)


def load_cutouts(cutouts_dir: Path) -> list[Cutout]:
    """加载卫生纸 RGBA 抠图并按 alpha 外接框裁剪。"""
    cutouts: list[Cutout] = []
    for path in sorted(cutouts_dir.glob("paper_*.png")):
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
        raise RuntimeError(f"未找到可用的卫生纸抠图: {cutouts_dir}")
    return cutouts


def extract_clean_plates(
    paper_dir: Path,
    backgrounds_dir: Path,
) -> list[tuple[str, np.ndarray]]:
    """从原图中提取完全不含目标的 640x480 纯净蓝色垫面背景。"""
    candidates = [
        ("paper_clean_src03", 3, (640, 120, 1280, 600), "mat"),
        ("paper_clean_src05", 5, (320, 250, 960, 730), "mat"),
        ("paper_clean_src06", 6, (320, 300, 960, 780), "mat"),
        # 桌边和工装区域不含卫生纸，作为难负样本背景抑制桌面边缘误检
        ("paper_clean_src02_scene", 2, (320, 0, 960, 480), "scene"),
        ("paper_clean_src04_table", 4, (320, 0, 960, 480), "scene"),
    ]
    backgrounds_dir.mkdir(parents=True, exist_ok=True)
    plates: list[tuple[str, np.ndarray]] = []
    for background_id, source_index, (x0, y0, x1, y1), kind in candidates:
        image_path = paper_dir / f"paper{source_index}.jpg"
        mask_path = paper_dir / f"paper_{source_index}.png"
        image = cv2.imread(str(image_path))
        mask_raw = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
        if image is None or mask_raw is None or mask_raw.ndim != 3:
            print(f"跳过无法读取的背景来源: paper{source_index}")
            continue
        crop = image[y0:y1, x0:x1]
        mask = mask_raw[y0:y1, x0:x1, 3]
        if crop.shape[:2] != (IMAGE_H, IMAGE_W):
            print(f"跳过尺寸不匹配的背景来源: paper{source_index}")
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
            valid = (
                white_ratio < 0.45
                and dark_ratio < 0.05
                and blue_ratio > 0.10
            )
        if not valid:
            print(
                f"跳过不纯净背景 {background_id}: "
                f"white={white_ratio:.3f}, dark={dark_ratio:.3f}, blue={blue_ratio:.3f}"
            )
            continue
        out_path = backgrounds_dir / f"{background_id}.jpg"
        cv2.imwrite(str(out_path), crop, [cv2.IMWRITE_JPEG_QUALITY, 96])
        plates.append((background_id, crop))
    return plates


def paste_papers(
    rng: np.random.Generator,
    background: np.ndarray,
    cutouts: list[Cutout],
) -> tuple[np.ndarray, list[dict]]:
    """在背景上随机粘贴 1-3 个卫生纸目标并返回最终框。"""
    max_boxes = int(rng.choice([1, 2, 3], p=[0.72, 0.22, 0.06]))
    canvas = background.copy()
    boxes: list[dict] = []
    used_names: list[str] = []
    weights = np.array([c.weight for c in cutouts], np.float64)
    weights /= weights.sum()

    for _box_index in range(max_boxes):
        placed = False
        for _attempt in range(5):
            chosen_index = int(rng.choice(len(cutouts), p=weights))
            cutout = cutouts[chosen_index]
            if cutout.name in used_names and len(used_names) < len(cutouts) - 1:
                continue
            target_short = float(rng.triangular(55.0, 175.0, 340.0))
            scale = target_short / float(cutout.short_side)
            source = np.dstack(
                [
                    cutout.rgb * cutout.alpha[..., None],
                    cutout.alpha[..., None] * 255.0,
                ]
            ).astype(np.float32)
            if rng.random() < 0.5:
                source = source[:, ::-1, :]
            color_gain = rng.uniform(0.90, 1.08, (1, 1, 3)).astype(np.float32)
            source[:, :, :3] = np.clip(source[:, :, :3] * color_gain, 0.0, 255.0)
            sw = source.shape[1]
            sh = source.shape[0]
            base_pts = np.array(
                [
                    [-sw / 2.0, -sh / 2.0],
                    [sw / 2.0, -sh / 2.0],
                    [sw / 2.0, sh / 2.0],
                    [-sw / 2.0, sh / 2.0],
                ],
                np.float32,
            ) * scale
            jitter = float(rng.uniform(0.0, 0.03) * max(sw, sh) * scale)
            if jitter > 0.5:
                corner_jitter = rng.uniform(-jitter, jitter, (4, 2)).astype(
                    np.float32
                )
                base_pts = base_pts + corner_jitter
            angle = float(rng.uniform(0.0, 360.0))
            rad = math.radians(angle)
            rot = np.array(
                [[math.cos(rad), -math.sin(rad)], [math.sin(rad), math.cos(rad)]],
                np.float32,
            )
            rotated = base_pts @ rot.T
            min_x, min_y = rotated.min(axis=0)
            max_x, max_y = rotated.max(axis=0)
            margin = 6.0
            if max_x - min_x > IMAGE_W - 2 * margin:
                scale *= (IMAGE_W - 2 * margin) / (max_x - min_x)
                rotated *= scale
            if max_y - min_y > IMAGE_H - 2 * margin:
                scale *= (IMAGE_H - 2 * margin) / (max_y - min_y)
                rotated *= scale
            min_x, min_y = rotated.min(axis=0)
            max_x, max_y = rotated.max(axis=0)
            if (
                max_x - min_x > IMAGE_W - 2 * margin
                or max_y - min_y > IMAGE_H - 2 * margin
            ):
                continue

            src_pts = np.array(
                [[0, 0], [sw, 0], [sw, sh], [0, sh]],
                np.float32,
            )
            for _pos_try in range(70):
                cx = rng.uniform(margin - min_x, IMAGE_W - margin - max_x)
                cy = rng.uniform(margin - min_y, IMAGE_H - margin - max_y)
                dst_pts = rotated + np.array([cx, cy], np.float32)
                x0 = int(math.floor(dst_pts[:, 0].min()))
                y0 = int(math.floor(dst_pts[:, 1].min()))
                x1 = int(math.ceil(dst_pts[:, 0].max()))
                y1 = int(math.ceil(dst_pts[:, 1].max()))
                overlap = False
                for existing in boxes:
                    ex0, ey0, ex1, ey1 = existing["bbox_xyxy"]
                    if not (
                        x1 <= ex0 - 3
                        or x0 >= ex1 + 3
                        or y1 <= ey0 - 3
                        or y0 >= ey1 + 3
                    ):
                        overlap = True
                        break
                if overlap:
                    continue
                matrix = cv2.getPerspectiveTransform(src_pts, dst_pts)
                warped = cv2.warpPerspective(
                    source,
                    matrix,
                    (IMAGE_W, IMAGE_H),
                    flags=cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT,
                    borderValue=0,
                )
                alpha = warped[:, :, 3]
                mask = alpha > 12.0
                area = int(mask.sum())
                if area < 350:
                    continue
                ys, xs = np.where(mask)
                bx0, bx1 = int(xs.min()), int(xs.max()) + 1
                by0, by1 = int(ys.min()), int(ys.max()) + 1
                if bx1 - bx0 < 18 or by1 - by0 < 18:
                    continue
                overlap = False
                for existing in boxes:
                    ex0, ey0, ex1, ey1 = existing["bbox_xyxy"]
                    if not (
                        bx1 <= ex0 - 3
                        or bx0 >= ex1 + 3
                        or by1 <= ey0 - 3
                        or by0 >= ey1 + 3
                    ):
                        overlap = True
                        break
                if overlap:
                    continue

                shadow_sigma = max(1.5, target_short * 0.035)
                shadow = cv2.GaussianBlur(alpha, (0, 0), shadow_sigma)
                shift_x = int(round(target_short * rng.uniform(0.03, 0.07)))
                shift_y = int(round(target_short * rng.uniform(0.04, 0.09)))
                shift_matrix = np.float32([[1, 0, shift_x], [0, 1, shift_y]])
                shadow = (
                    cv2.warpAffine(
                        shadow,
                        shift_matrix,
                        (IMAGE_W, IMAGE_H),
                        flags=cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT,
                        borderValue=0,
                    )
                    / 255.0
                )
                canvas *= (1.0 - 0.22 * shadow)[..., None]
                alpha_norm = warped[:, :, 3:4] / 255.0
                canvas = canvas * (1.0 - alpha_norm) + warped[:, :, :3]
                cx_norm = (bx0 + bx1) / 2.0 / IMAGE_W
                cy_norm = (by0 + by1) / 2.0 / IMAGE_H
                nw = (bx1 - bx0) / float(IMAGE_W)
                nh = (by1 - by0) / float(IMAGE_H)
                boxes.append(
                    {
                        "bbox_xyxy": (bx0, by0, bx1, by1),
                        "normalized": (cx_norm, cy_norm, nw, nh),
                        "cutout": cutout.name,
                        "angle_deg": angle,
                        "short_side_px": target_short,
                    }
                )
                used_names.append(cutout.name)
                placed = True
                break
            if placed:
                break
        if not placed:
            continue
    return canvas, boxes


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

    cutouts = load_cutouts(args.paper_dir)
    print(
        "已加载卫生纸抠图:",
        ", ".join(f"{c.name}({c.width}x{c.height})" for c in cutouts),
    )
    plates = extract_clean_plates(args.paper_dir, args.backgrounds_dir)
    plate_map = dict(plates)
    split_plate_ids = {
        "train": [
            "paper_clean_src03",
            "paper_clean_src02_scene",
            "paper_clean_src04_table",
        ],
        "val": ["paper_clean_src05"],
        "test": ["paper_clean_src06"],
    }
    split_plates: dict[str, list[np.ndarray]] = {}
    for split, ids in split_plate_ids.items():
        split_plates[split] = [plate_map[i] for i in ids if i in plate_map]
    available = sum(len(items) for items in split_plates.values())
    print(f"已提取纯净真实背景: {available} 张，按来源隔离到 train/val/test")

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
                background_arr, family = _paper_background(
                    rng, args.blue_mat_ratio
                )
                bg_type = "procedural"
                bg_id = f"{family}_{split}_{index:04d}"

            if is_negative:
                final_img = photometric_augment(rng, background_arr)
                boxes: list[dict] = []
            else:
                composed, boxes = paste_papers(rng, background_arr, cutouts)
                if not boxes:
                    is_negative = True
                final_img = photometric_augment(rng, composed)

            stem = f"paper_{split}_{index:04d}"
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
