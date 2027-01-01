#!/usr/bin/env python3
"""生成纸箱检测合成数据集。

脚本读取透明背景的纸箱 RGBA 抠图，在程序生成或清理后的背景上随机旋转、
翻转、缩放并粘贴纸箱，根据最终 alpha 掩码自动写出 YOLO 检测标签。
数据集和图片保存在仓库外的训练目录，不修改 ROS 2 运行时包。
"""

from __future__ import annotations

import argparse
import csv
import math
import shutil
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

IMAGE_W = 640
IMAGE_H = 480
CLASS_NAME = "carton"


@dataclass
class Cutout:
    """一张清理后的纸箱 RGBA 素材。"""

    name: str
    rgb: np.ndarray
    alpha: np.ndarray
    width: int
    height: int
    short_side: int
    weight: float


@dataclass
class Background:
    """一张生成好的背景图及其来源信息。"""

    image: np.ndarray
    bg_type: str
    family: str
    bg_id: str


def parse_args() -> argparse.Namespace:
    """解析命令行参数。"""
    repo_root = Path(__file__).resolve().parents[1]
    root = repo_root.parent / "fr_auto_stack_training/carton_yolo26"
    parser = argparse.ArgumentParser(description="生成纸箱合成数据集")
    parser.add_argument(
        "--cutouts-dir",
        type=Path,
        default=root / "assets/cutouts_clean",
        help="清理后的纸箱 RGBA 抠图目录",
    )
    parser.add_argument(
        "--camera-dir",
        type=Path,
        default=root / "assets/camera_captures",
        help="RealSense 原始相机截图目录；存在时用脚本清理成无纸箱背景",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=root / "datasets/carton_synth_2000",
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
        help="无纸箱负样本比例",
    )
    parser.add_argument(
        "--camera-ratio",
        type=float,
        default=0.25,
        help="清理后的真实相机背景比例，其余为程序纹理背景",
    )
    parser.add_argument("--seed", type=int, default=20261219, help="随机种子")
    parser.add_argument(
        "--backgrounds-dir",
        type=Path,
        default=root / "assets/backgrounds",
        help="清理后的相机背景保存目录",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="覆盖输出目录中已有的数据集文件",
    )
    return parser.parse_args()


def _smooth_noise(
    rng: np.random.Generator,
    shape: tuple[int, int],
    sigma: float,
) -> np.ndarray:
    """生成平滑后的零均值随机噪声。"""
    noise = rng.normal(0.0, 1.0, shape).astype(np.float32)
    return cv2.GaussianBlur(noise, (0, 0), max(0.3, float(sigma)))


def _lighting_field(rng: np.random.Generator, h: int, w: int) -> np.ndarray:
    """生成接近真实拍摄的缓慢光照变化场。"""
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    xn = xx / max(1, w - 1) - 0.5
    yn = yy / max(1, h - 1) - 0.5
    angle = rng.uniform(0.0, 2.0 * math.pi)
    grad = xn * math.cos(angle) + yn * math.sin(angle)
    low = _smooth_noise(rng, (h, w), 48.0)
    field = (
        1.0
        + grad * rng.uniform(0.05, 0.14)
        + low * 0.035
        + (xn * xn + yn * yn) * rng.uniform(-0.18, 0.05)
    )
    return np.clip(field, 0.72, 1.25).astype(np.float32)


def _perspective_crop(rng: np.random.Generator, img: np.ndarray) -> np.ndarray:
    """对背景做随机旋转、缩放和中心裁切，保持 640x480 输出。"""
    pad = 120
    padded = cv2.copyMakeBorder(
        img, pad, pad, pad, pad, cv2.BORDER_REFLECT_101
    )
    ph, pw = padded.shape[:2]
    angle = rng.uniform(-16.0, 16.0)
    scale = rng.uniform(1.0, 1.22)
    matrix = cv2.getRotationMatrix2D((pw / 2.0, ph / 2.0), angle, scale)
    matrix[0, 2] += rng.uniform(-16.0, 16.0)
    matrix[1, 2] += rng.uniform(-12.0, 12.0)
    warped = cv2.warpAffine(
        padded,
        matrix,
        (pw, ph),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REFLECT_101,
    )
    x0 = (pw - IMAGE_W) // 2
    y0 = (ph - IMAGE_H) // 2
    out = warped[y0 : y0 + IMAGE_H, x0 : x0 + IMAGE_W]
    return out.astype(np.float32)


def _add_dirt_marks(
    rng: np.random.Generator,
    img: np.ndarray,
    count: int,
    strength: float = 0.25,
) -> None:
    """叠加少量地面污点或划痕。"""
    h, w = img.shape[:2]
    mask = np.zeros((h, w), np.float32)
    for _ in range(count):
        cx = int(rng.integers(0, w))
        cy = int(rng.integers(0, h))
        rx = int(rng.integers(2, 16))
        ry = int(rng.integers(1, 5))
        angle = float(rng.uniform(0.0, 180.0))
        cv2.ellipse(mask, (cx, cy), (rx, ry), angle, 0, 360, 1.0, -1)
    mask = cv2.GaussianBlur(mask, (0, 0), 1.5)
    img *= (1.0 - strength * mask)[..., None]


def _tile_floor(rng: np.random.Generator) -> np.ndarray:
    """生成实验室风格的瓷砖地面背景。"""
    palette = np.array(
        [
            [168, 190, 206],
            [156, 178, 194],
            [176, 192, 201],
            [158, 162, 166],
            [176, 180, 184],
            [148, 170, 186],
        ],
        np.float32,
    )
    base = palette[rng.integers(0, len(palette))] + rng.uniform(-7, 7, 3)
    tile = int(rng.integers(96, 176))
    gap = int(rng.integers(2, 5))
    yy, xx = np.mgrid[0:IMAGE_H, 0:IMAGE_W]
    ox = int(rng.integers(0, tile))
    oy = int(rng.integers(0, tile))
    cell_x = (xx + ox) // tile
    cell_y = (yy + oy) // tile
    phase = float(rng.uniform(0.0, 50.0))
    hval = np.sin(cell_x * 127.1 + cell_y * 311.7 + phase) * 43758.5453
    frac = hval - np.floor(hval)
    gain = 1.0 + (frac - 0.5) * rng.uniform(0.05, 0.11)
    img = base[None, None, :] * gain[..., None].astype(np.float32)

    lx = (xx + ox) % tile
    ly = (yy + oy) % tile
    grout = (lx < gap) | (ly < gap)
    grout_color = base * 0.58 + rng.uniform(-5, 5, 3)
    img[grout] = grout_color + rng.normal(
        0.0, 3.0, (int(grout.sum()), 3)
    ).astype(np.float32)

    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), rng.uniform(18, 45))[..., None] * 4.0
    img += rng.normal(0.0, 1.5, (IMAGE_H, IMAGE_W, 3)).astype(np.float32)
    _add_dirt_marks(rng, img, int(rng.integers(3, 12)), strength=0.18)
    img = _perspective_crop(rng, img)
    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), 90.0)[..., None] * 5.0
    return img


def _blue_texture(rng: np.random.Generator, w: int, h: int) -> np.ndarray:
    """生成蓝色塑料托盘表面纹理。"""
    base = np.array(
        [
            rng.uniform(135, 190),
            rng.uniform(70, 110),
            rng.uniform(0, 32),
        ],
        np.float32,
    )
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    angle = rng.uniform(0.0, 2.0 * math.pi)
    grad = (xx / max(1, w) - 0.5) * math.cos(angle) + (
        yy / max(1, h) - 0.5
    ) * math.sin(angle)
    img = base[None, None, :] + grad[..., None] * rng.uniform(12, 32)
    img = img.astype(np.float32)
    img += _smooth_noise(rng, (h, w), max(10.0, min(h, w) * 0.14))[..., None] * 4.0
    img += rng.normal(0.0, 1.8, (h, w, 3)).astype(np.float32)
    for _ in range(int(rng.integers(4, 12))):
        x0 = int(rng.integers(0, w))
        y0 = int(rng.integers(0, h))
        length = int(rng.integers(18, max(30, int(min(w, h) * 0.4))))
        theta = rng.uniform(0.0, 2.0 * math.pi)
        x1 = int(x0 + math.cos(theta) * length)
        y1 = int(y0 + math.sin(theta) * length)
        delta = 26.0 if rng.random() < 0.5 else -26.0
        color = np.clip(base + delta, 0, 255).tolist()
        cv2.line(img, (x0, y0), (x1, y1), color, 1, cv2.LINE_AA)
    for _ in range(int(rng.integers(0, 8))):
        cx = int(rng.integers(0, w))
        cy = int(rng.integers(0, h))
        radius = int(rng.integers(2, 5))
        color = [
            float(rng.uniform(150, 215)),
            float(rng.uniform(150, 215)),
            float(rng.uniform(150, 215)),
        ]
        cv2.circle(img, (cx, cy), radius, color, -1, cv2.LINE_AA)
    return img


def _draw_quad_surface(
    rng: np.random.Generator,
    bg: np.ndarray,
    texture: np.ndarray,
    center: tuple[float, float],
    half_w: float,
    half_h: float,
    angle_deg: float,
    shadow_strength: float = 0.24,
    outline_strength: float = 0.30,
) -> np.ndarray:
    """把一张矩形表面纹理经旋转和轻微透视贴到背景上。"""
    th, tw = texture.shape[:2]
    rad = math.radians(angle_deg)
    cos_v, sin_v = math.cos(rad), math.sin(rad)
    local = np.array(
        [[-half_w, -half_h], [half_w, -half_h], [half_w, half_h], [-half_w, half_h]],
        np.float32,
    )
    rot = np.array([[cos_v, -sin_v], [sin_v, cos_v]], np.float32)
    dst_quad = local @ rot.T + np.array(center, np.float32)
    src_pts = np.array(
        [[0, 0], [tw, 0], [tw, th], [0, th]],
        np.float32,
    )
    matrix = cv2.getPerspectiveTransform(src_pts, dst_quad.astype(np.float32))
    warped_tex = cv2.warpPerspective(
        texture.astype(np.float32),
        matrix,
        (IMAGE_W, IMAGE_H),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )
    mask_src = np.ones((th, tw), np.float32)
    mask = cv2.warpPerspective(
        mask_src,
        matrix,
        (IMAGE_W, IMAGE_H),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )
    mask = np.clip(mask, 0.0, 1.0)
    if shadow_strength > 0.0:
        shift = np.array(
            [[1, 0, rng.uniform(2, 9)], [0, 1, rng.uniform(3, 10)]],
            np.float32,
        )
        shadow = cv2.warpAffine(
            mask,
            shift,
            (IMAGE_W, IMAGE_H),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=0,
        )
        shadow = cv2.GaussianBlur(shadow, (0, 0), rng.uniform(4.0, 10.0))
        bg *= (1.0 - shadow_strength * shadow)[..., None]
    if outline_strength > 0.0:
        edge = cv2.morphologyEx(
            (mask > 0.5).astype(np.uint8),
            cv2.MORPH_GRADIENT,
            np.ones((5, 5), np.uint8),
        ).astype(np.float32)
        edge = cv2.GaussianBlur(edge, (0, 0), 1.0)
        bg *= (1.0 - outline_strength * edge)[..., None]
    bg = bg * (1.0 - mask[..., None]) + warped_tex * mask[..., None]
    return bg


def _draw_pallet(rng: np.random.Generator, bg: np.ndarray) -> np.ndarray:
    """在背景上绘制一块带透视的蓝色塑料托盘。"""
    half_w = rng.uniform(IMAGE_W * 0.22, IMAGE_W * 0.40)
    half_h = rng.uniform(IMAGE_H * 0.20, IMAGE_H * 0.37)
    cx = rng.uniform(IMAGE_W * 0.35, IMAGE_W * 0.65)
    cy = rng.uniform(IMAGE_H * 0.35, IMAGE_H * 0.65)
    angle = rng.uniform(-28.0, 28.0)
    tw = max(96, int(round(2.0 * half_w)))
    th = max(96, int(round(2.0 * half_h)))
    texture = _blue_texture(rng, tw, th)
    return _draw_quad_surface(rng, bg, texture, (cx, cy), half_w, half_h, angle)


def _white_texture(rng: np.random.Generator, w: int, h: int) -> np.ndarray:
    """生成白色桌板或设备平台表面纹理。"""
    base = rng.uniform(196, 232)
    img = np.full((h, w, 3), base, np.float32)
    img += rng.uniform(-10, 10, 3)
    img += _smooth_noise(rng, (h, w), 30.0)[..., None] * 5.0
    img += rng.normal(0.0, 1.2, (h, w, 3)).astype(np.float32)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    streak = np.sin(xx * rng.uniform(0.05, 0.15) + yy * 0.03) * 2.0
    img += streak[..., None]
    for _ in range(int(rng.integers(0, 4))):
        cx = int(rng.integers(0, w))
        cy = int(rng.integers(0, h))
        cv2.circle(img, (cx, cy), int(rng.integers(2, 5)), (115, 118, 122), -1)
    return img


def _draw_white_table(rng: np.random.Generator, bg: np.ndarray) -> np.ndarray:
    """在画面边缘绘制白色平台/桌面一角。"""
    half_w = rng.uniform(IMAGE_W * 0.22, IMAGE_W * 0.42)
    half_h = rng.uniform(IMAGE_H * 0.14, IMAGE_H * 0.28)
    cx = rng.choice([0.18, 0.82, rng.uniform(0.35, 0.65)]) * IMAGE_W
    cy = rng.choice([0.10, 0.90, 0.14]) * IMAGE_H
    angle = rng.uniform(-12.0, 12.0)
    texture = _white_texture(rng, max(96, int(2 * half_w)), max(96, int(2 * half_h)))
    return _draw_quad_surface(
        rng, bg, texture, (float(cx), float(cy)), half_w, half_h, angle
    )


def _draw_dark_clutter(rng: np.random.Generator, bg: np.ndarray) -> np.ndarray:
    """绘制少量线缆和深色小设备，增加真实场景的负样本干扰。"""
    for _ in range(int(rng.integers(1, 4))):
        p0 = np.array(
            [rng.uniform(0, IMAGE_W), rng.uniform(0, IMAGE_H)],
            np.float32,
        )
        p1 = p0 + rng.uniform(-120, 120, 2)
        p2 = p0 + rng.uniform(-220, 220, 2)
        p3 = p0 + rng.uniform(-260, 260, 2)
        ts = np.linspace(0.0, 1.0, 30, dtype=np.float32)
        pts = []
        for t in ts:
            pt = (
                (1 - t) ** 3 * p0
                + 3 * (1 - t) ** 2 * t * p1
                + 3 * (1 - t) * t * t * p2
                + t**3 * p3
            )
            pts.append((int(np.clip(pt[0], -50, IMAGE_W + 50)),
                        int(np.clip(pt[1], -50, IMAGE_H + 50))))
        color = float(rng.uniform(15, 60))
        cv2.polylines(
            bg,
            [np.array(pts, np.int32)],
            False,
            (color, color, color * 0.95),
            int(rng.integers(2, 6)),
            cv2.LINE_AA,
        )
    if rng.random() < 0.55:
        cx = int(rng.choice([rng.integers(20, 140), rng.integers(500, 620)]))
        cy = int(rng.integers(20, 120))
        rw = int(rng.integers(28, 70))
        rh = int(rng.integers(18, 46))
        angle = float(rng.uniform(-15, 15))
        rect = cv2.boxPoints(((cx, cy), (rw, rh), angle)).astype(np.int32)
        cv2.fillPoly(bg, [rect], (38, 42, 45))
        cv2.polylines(bg, [rect], True, (20, 22, 25), 2, cv2.LINE_AA)
        led = (0, int(rng.uniform(150, 245)), int(rng.uniform(20, 90)))
        cv2.circle(bg, (cx + rw // 4, cy), 2, led, -1, cv2.LINE_AA)
    return bg


def _wood_background(rng: np.random.Generator) -> np.ndarray:
    """生成深色木纹背景。"""
    base = np.array(
        [
            rng.uniform(30, 48),
            rng.uniform(55, 78),
            rng.uniform(82, 112),
        ],
        np.float32,
    )
    yy, xx = np.mgrid[0:IMAGE_H, 0:IMAGE_W].astype(np.float32)
    warp = _smooth_noise(rng, (IMAGE_H, IMAGE_W), 26.0) * 20.0
    freq = rng.uniform(0.035, 0.085)
    wave = np.sin((xx + warp) * freq + np.sin(yy * rng.uniform(0.005, 0.02)) * 2.5)
    grain = 0.88 + 0.18 * (0.5 + 0.5 * wave)
    img = base[None, None, :] * grain[..., None].astype(np.float32)
    img += rng.normal(0.0, 2.0, (IMAGE_H, IMAGE_W, 3)).astype(np.float32)
    for _ in range(int(rng.integers(1, 4))):
        cx = int(rng.integers(0, IMAGE_W))
        cy = int(rng.integers(0, IMAGE_H))
        for k in range(3):
            cv2.ellipse(
                img,
                (cx, cy),
                (int(rng.integers(8, 18) + k * 4), int(rng.integers(4, 9) + k * 2)),
                float(rng.uniform(0, 180)),
                0,
                360,
                (base * 0.55).tolist(),
                1,
                cv2.LINE_AA,
            )
    img = cv2.GaussianBlur(img, (0, 0), 1.2)
    img = _perspective_crop(rng, img)
    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), 70.0)[..., None] * 5.0
    return img


def _concrete_background(rng: np.random.Generator) -> np.ndarray:
    """生成灰色水泥地面背景。"""
    base = rng.uniform(112, 166)
    img = np.full((IMAGE_H, IMAGE_W, 3), base, np.float32)
    img += rng.uniform(-5, 5, 3)
    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), 70.0)[..., None] * 9.0
    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), 16.0)[..., None] * 5.0
    img += rng.normal(0.0, 2.4, (IMAGE_H, IMAGE_W, 3)).astype(np.float32)
    for _ in range(int(rng.integers(1, 4))):
        pts = []
        x, y = rng.uniform(0, IMAGE_W), rng.uniform(0, IMAGE_H)
        for _ in range(int(rng.integers(3, 7))):
            pts.append([int(np.clip(x, 0, IMAGE_W - 1)), int(np.clip(y, 0, IMAGE_H - 1))])
            x += rng.uniform(-90, 90)
            y += rng.uniform(-70, 70)
        cv2.polylines(img, [np.array(pts, np.int32)], False, (78, 80, 82), 1, cv2.LINE_AA)
    img = _perspective_crop(rng, img)
    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), 70.0)[..., None] * 6.0
    return img


def _fabric_background(rng: np.random.Generator) -> np.ndarray:
    """生成织物或地毯纹理背景。"""
    palette = np.array(
        [
            [86, 86, 84],
            [96, 94, 90],
            [86, 96, 104],
            [92, 96, 90],
            [80, 82, 86],
        ],
        np.float32,
    )
    base = palette[rng.integers(0, len(palette))] + rng.uniform(-8, 8, 3)
    yy, xx = np.mgrid[0:IMAGE_H, 0:IMAGE_W].astype(np.float32)
    f1 = rng.uniform(0.65, 1.15)
    f2 = rng.uniform(0.65, 1.15)
    weave = (
        np.sin(xx * f1) * 0.5 + np.sin(yy * f2) * 0.5
    ) * rng.uniform(1.2, 2.6)
    img = base[None, None, :] + weave[..., None]
    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), 25.0)[..., None] * 5.0
    img += rng.normal(0.0, 2.6, (IMAGE_H, IMAGE_W, 3)).astype(np.float32)
    img = cv2.GaussianBlur(img, (0, 0), 1.1)
    return _perspective_crop(rng, img)


def _dark_metal_background(rng: np.random.Generator) -> np.ndarray:
    """生成深色金属或设备表面背景。"""
    base = rng.uniform(32, 82)
    small = rng.normal(0.0, 1.0, (IMAGE_H, max(8, IMAGE_W // 12))).astype(np.float32)
    streaks = cv2.resize(small, (IMAGE_W, IMAGE_H), interpolation=cv2.INTER_CUBIC)
    img = np.full((IMAGE_H, IMAGE_W, 3), base, np.float32)
    img += streaks[..., None] * rng.uniform(4.0, 10.0)
    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), 50.0)[..., None] * 7.0
    img += rng.normal(0.0, 1.5, (IMAGE_H, IMAGE_W, 3)).astype(np.float32)
    for _ in range(int(rng.integers(1, 5))):
        y = int(rng.integers(0, IMAGE_H))
        x0 = int(rng.integers(0, IMAGE_W // 2))
        x1 = int(rng.integers(IMAGE_W // 2, IMAGE_W))
        cv2.line(img, (x0, y), (x1, y + int(rng.integers(-3, 4))),
                 (base + 35, base + 35, base + 35), 1, cv2.LINE_AA)
    return _perspective_crop(rng, img)


def _gradient_background(rng: np.random.Generator) -> np.ndarray:
    """生成平滑渐变加噪声的墙面或桌面背景。"""
    palette = np.array(
        [
            [[170, 178, 184], [136, 146, 156]],
            [[182, 188, 194], [204, 208, 212]],
            [[148, 165, 178], [114, 132, 146]],
            [[188, 192, 196], [152, 154, 156]],
            [[164, 170, 175], [122, 127, 132]],
            [[176, 190, 200], [142, 160, 176]],
            [[150, 156, 150], [115, 122, 116]],
        ],
        np.float32,
    )
    pair = palette[int(rng.integers(0, len(palette)))] + rng.uniform(-6, 6, (2, 3))
    if rng.random() < 0.5:
        pair = pair[::-1]
    c1, c2 = pair[0], pair[1]
    yy, xx = np.mgrid[0:IMAGE_H, 0:IMAGE_W].astype(np.float32)
    angle = rng.uniform(0.0, 2.0 * math.pi)
    t = (xx / IMAGE_W - 0.5) * math.cos(angle) + (
        yy / IMAGE_H - 0.5
    ) * math.sin(angle)
    t = (t + 0.75) / 1.5
    t = np.clip(t, 0.0, 1.0)
    img = c1[None, None, :] * (1.0 - t[..., None]) + c2[None, None, :] * t[..., None]
    img += _smooth_noise(rng, (IMAGE_H, IMAGE_W), 60.0)[..., None] * 4.0
    img += rng.normal(0.0, 1.4, (IMAGE_H, IMAGE_W, 3)).astype(np.float32)
    return img.astype(np.float32)


def procedural_background(rng: np.random.Generator) -> tuple[np.ndarray, str]:
    """按权重生成一张程序纹理背景。"""
    families = [
        ("tile_floor", 0.18),
        ("blue_pallet", 0.16),
        ("scene_composite", 0.20),
        ("white_table", 0.10),
        ("concrete", 0.10),
        ("wood", 0.07),
        ("fabric", 0.06),
        ("dark_metal", 0.06),
        ("gradient", 0.07),
    ]
    names = [item[0] for item in families]
    probs = np.array([item[1] for item in families], np.float64)
    probs /= probs.sum()
    family = names[int(rng.choice(len(names), p=probs))]

    if family == "blue_pallet":
        if rng.random() < 0.75:
            img = _tile_floor(rng)
        else:
            img = _concrete_background(rng)
        img = _draw_pallet(rng, img)
        if rng.random() < 0.35:
            img = _draw_dark_clutter(rng, img)
    elif family == "scene_composite":
        base_choice = rng.random()
        if base_choice < 0.65:
            img = _tile_floor(rng)
        elif base_choice < 0.85:
            img = _concrete_background(rng)
        else:
            img = _wood_background(rng)
        img = _draw_pallet(rng, img)
        if rng.random() < 0.55:
            img = _draw_white_table(rng, img)
        if rng.random() < 0.60:
            img = _draw_dark_clutter(rng, img)
    elif family == "white_table":
        img = _tile_floor(rng) if rng.random() < 0.7 else _concrete_background(rng)
        img = _draw_white_table(rng, img)
        if rng.random() < 0.4:
            img = _draw_dark_clutter(rng, img)
    elif family == "tile_floor":
        img = _tile_floor(rng)
    elif family == "concrete":
        img = _concrete_background(rng)
    elif family == "wood":
        img = _wood_background(rng)
    elif family == "fabric":
        img = _fabric_background(rng)
    elif family == "dark_metal":
        img = _dark_metal_background(rng)
    else:
        img = _gradient_background(rng)

    img *= _lighting_field(rng, IMAGE_H, IMAGE_W)[..., None]
    return np.clip(img, 0.0, 255.0).astype(np.float32), family


def _clean_camera_plate(path: Path) -> np.ndarray | None:
    """把真实相机画面中的纸箱区域补成干净蓝色托盘，得到无纸箱背景。"""
    raw = cv2.imread(str(path))
    if raw is None or raw.shape[:2] != (IMAGE_H, IMAGE_W):
        return None
    img = raw.astype(np.float32)
    b, g, r = [img[:, :, i] for i in range(3)]
    tan = ((r - b > 18) & (g - b > 8) & (r > 75)).astype(np.uint8) * 255
    tan[:60, :] = 0
    tan[330:, :] = 0
    tan[:, :240] = 0
    tan[:, 560:] = 0
    tan = cv2.morphologyEx(tan, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    tan = cv2.morphologyEx(tan, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(tan)
    if n <= 1:
        return None
    idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    box_mask = (labels == idx).astype(np.uint8)
    if int(box_mask.sum()) < 1500:
        return None
    blue = ((b > r + 35) & (b > g + 20)).astype(np.uint8)
    blue = cv2.morphologyEx(blue, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    blue[:40, :] = 0
    blue[340:, :] = 0
    blue[:, :220] = 0
    blue[:, 580:] = 0
    contours, _ = cv2.findContours(blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    pallet = np.zeros((IMAGE_H, IMAGE_W), np.uint8)
    cv2.drawContours(pallet, [cv2.convexHull(contour)], -1, 1, -1)
    pallet_inner = cv2.erode(pallet, np.ones((21, 21), np.uint8))
    hole = cv2.dilate(box_mask, np.ones((29, 29), np.uint8)) & pallet_inner
    clean = pallet_inner & (1 - cv2.dilate(hole, np.ones((17, 17), np.uint8))) & blue
    ys, xs = np.where(clean > 0)
    if len(xs) < 1000:
        return None
    warm = img[ys, xs]
    median = np.median(warm, axis=0)
    keep = np.all(np.abs(warm - median) < 60, axis=1)
    ys, xs = ys[keep], xs[keep]
    xn = xs.astype(np.float32) / IMAGE_W
    yn = ys.astype(np.float32) / IMAGE_H
    design = np.stack(
        [np.ones_like(xn), xn, yn, xn * xn, xn * yn, yn * yn],
        axis=1,
    )
    yy, xx = np.mgrid[0:IMAGE_H, 0:IMAGE_W]
    xxn = xx.astype(np.float32) / IMAGE_W
    yyn = yy.astype(np.float32) / IMAGE_H
    terms = [np.ones_like(xxn), xxn, yyn, xxn * xxn, xxn * yyn, yyn * yyn]
    poly = np.zeros_like(img)
    for channel in range(3):
        mask_keep = np.ones(len(ys), dtype=bool)
        for _ in range(3):
            coef, *_ = np.linalg.lstsq(
                design[mask_keep],
                img[ys[mask_keep], xs[mask_keep], channel],
                rcond=None,
            )
            residual = np.abs(img[ys, xs, channel] - design @ coef)
            mask_keep = residual < max(6.0, float(np.percentile(residual, 85)))
        poly[:, :, channel] = sum(
            coef[i] * terms[i] for i in range(6)
        )
    rng = np.random.default_rng(20261219)
    noise = cv2.GaussianBlur(
        rng.normal(0.0, 1.0, (IMAGE_H, IMAGE_W, 3)).astype(np.float32),
        (0, 0),
        0.9,
    ) * 1.7
    synth = poly + noise
    alpha = cv2.GaussianBlur(hole.astype(np.float32), (0, 0), 2.5)[..., None]
    out = np.clip(img * (1.0 - alpha) + synth * alpha, 0.0, 255.0)
    return out.astype(np.uint8)


def prepare_camera_plates(
    camera_dir: Path,
    backgrounds_dir: Path,
) -> list[np.ndarray]:
    """清理原始相机截图，保存并返回无纸箱背景列表。"""
    if not camera_dir.is_dir():
        return []
    paths = sorted(camera_dir.glob("realsense_capture_*.jpg"))
    if not paths:
        return []
    backgrounds_dir.mkdir(parents=True, exist_ok=True)
    plates: list[np.ndarray] = []
    for index, path in enumerate(paths):
        cleaned = _clean_camera_plate(path)
        if cleaned is None:
            print(f"跳过无法清理的相机背景: {path}")
            continue
        out_path = backgrounds_dir / f"camera_clean_{index:02d}.jpg"
        cv2.imwrite(str(out_path), cleaned, [cv2.IMWRITE_JPEG_QUALITY, 95])
        plates.append(cleaned)
    return plates


def load_cutouts(cutouts_dir: Path) -> list[Cutout]:
    """加载清理后的纸箱 RGBA 抠图。"""
    cutouts: list[Cutout] = []
    for path in sorted(cutouts_dir.glob("*.png")):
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
        short_side = min(width, height)
        weight = 0.25 if "box" in path.stem and short_side < 300 else 1.0
        cutouts.append(
            Cutout(
                name=path.name,
                rgb=np.ascontiguousarray(rgb),
                alpha=np.ascontiguousarray(alpha),
                width=width,
                height=height,
                short_side=short_side,
                weight=weight,
            )
        )
    if not cutouts:
        raise RuntimeError(f"未找到可用的纸箱抠图: {cutouts_dir}")
    return cutouts


def _camera_augment(rng: np.random.Generator, plate: np.ndarray) -> np.ndarray:
    """对清理后的相机背景做翻转、旋转和缩放。"""
    img = plate.astype(np.float32)
    if rng.random() < 0.5:
        img = img[:, ::-1, :]
    pad = 80
    padded = cv2.copyMakeBorder(
        img, pad, pad, pad, pad, cv2.BORDER_REFLECT_101
    )
    ph, pw = padded.shape[:2]
    angle = rng.uniform(-10.0, 10.0)
    scale = rng.uniform(1.02, 1.20)
    matrix = cv2.getRotationMatrix2D((pw / 2.0, ph / 2.0), angle, scale)
    matrix[0, 2] += rng.uniform(-18.0, 18.0)
    matrix[1, 2] += rng.uniform(-14.0, 14.0)
    warped = cv2.warpAffine(
        padded,
        matrix,
        (pw, ph),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REFLECT_101,
    )
    x0 = (pw - IMAGE_W) // 2
    y0 = (ph - IMAGE_H) // 2
    return warped[y0 : y0 + IMAGE_H, x0 : x0 + IMAGE_W].astype(np.float32)


def paste_cartons(
    rng: np.random.Generator,
    background: np.ndarray,
    cutouts: list[Cutout],
) -> tuple[np.ndarray, list[dict]]:
    """在背景上粘贴 0-3 个纸箱，返回结果图和标注信息。"""
    max_boxes = int(
        rng.choice([1, 2, 3], p=[0.68, 0.24, 0.08])
    )
    canvas = background.copy()
    boxes: list[dict] = []
    used_names: list[str] = []
    weights = np.array([c.weight for c in cutouts], np.float64)
    weights /= weights.sum()

    for _box_index in range(max_boxes):
        placed = False
        for _attempt in range(4):
            chosen_index = int(rng.choice(len(cutouts), p=weights))
            cutout = cutouts[chosen_index]
            if cutout.name in used_names and len(used_names) < len(cutouts) - 1:
                continue
            target_short = float(rng.triangular(50.0, 118.0, 260.0))
            if cutout.short_side < 220:
                target_short = min(target_short, float(cutout.short_side) * 0.8)
            scale = target_short / float(cutout.short_side)
            source = np.dstack(
                [
                    cutout.rgb * cutout.alpha[..., None],
                    cutout.alpha[..., None] * 255.0,
                ]
            ).astype(np.float32)
            if rng.random() < 0.5:
                source = source[:, ::-1, :]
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
            jitter = float(rng.uniform(0.0, 0.035) * max(sw, sh) * scale)
            if jitter > 0.5:
                corner_jitter = rng.uniform(-jitter, jitter, (4, 2)).astype(np.float32)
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
            if max_x - min_x > IMAGE_W - 2 * margin or max_y - min_y > IMAGE_H - 2 * margin:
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
                    if not (x1 <= ex0 - 3 or x0 >= ex1 + 3 or y1 <= ey0 - 3 or y0 >= ey1 + 3):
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
                    if not (bx1 <= ex0 - 3 or bx0 >= ex1 + 3 or by1 <= ey0 - 3 or by0 >= ey1 + 3):
                        overlap = True
                        break
                if overlap:
                    continue

                shadow_sigma = max(1.5, target_short * 0.035)
                shadow = cv2.GaussianBlur(alpha, (0, 0), shadow_sigma)
                shift_x = int(round(target_short * rng.uniform(0.03, 0.07)))
                shift_y = int(round(target_short * rng.uniform(0.04, 0.09)))
                shift_matrix = np.float32([[1, 0, shift_x], [0, 1, shift_y]])
                shadow = cv2.warpAffine(
                    shadow,
                    shift_matrix,
                    (IMAGE_W, IMAGE_H),
                    flags=cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT,
                    borderValue=0,
                ) / 255.0
                canvas *= (1.0 - 0.22 * shadow)[..., None]
                alpha_norm = (warped[:, :, 3:4] / 255.0)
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


def photometric_augment(rng: np.random.Generator, img: np.ndarray) -> np.ndarray:
    """对整张合成图做亮度、对比度、颜色、模糊和噪声增强。"""
    out = img.astype(np.float32)
    mean = float(out.mean())
    contrast = rng.uniform(0.86, 1.14)
    brightness = rng.uniform(0.84, 1.18)
    out = (out - mean) * contrast + mean * brightness
    gray = out.mean(axis=2, keepdims=True)
    saturation = rng.uniform(0.85, 1.15)
    out = gray + (out - gray) * saturation
    tint = rng.uniform(-4.0, 4.0, (1, 1, 3)).astype(np.float32)
    out += tint
    if rng.random() < 0.30:
        gamma = float(rng.uniform(0.90, 1.10))
        out = np.power(np.clip(out, 0.0, 255.0) / 255.0, gamma) * 255.0
    if rng.random() < 0.25:
        sigma = float(rng.uniform(0.25, 0.75))
        out = cv2.GaussianBlur(out, (0, 0), sigma)
    if rng.random() < 0.70:
        sigma = float(rng.uniform(0.4, 2.2))
        out += rng.normal(0.0, sigma, out.shape).astype(np.float32)
    if rng.random() < 0.25:
        yy, xx = np.mgrid[0:IMAGE_H, 0:IMAGE_W].astype(np.float32)
        r2 = ((xx - IMAGE_W / 2) / (IMAGE_W / 2)) ** 2 + (
            (yy - IMAGE_H / 2) / (IMAGE_H / 2)
        ) ** 2
        out *= (1.0 - 0.10 * r2)[..., None]
    return np.clip(out, 0.0, 255.0).astype(np.uint8)


def _make_split_indices(
    rng: np.random.Generator,
    count: int,
    negative_ratio: float,
) -> set[int]:
    """为某一 split 选出负样本索引，至少保留 1 个负样本。"""
    n_neg = int(round(count * negative_ratio))
    if count > 0:
        n_neg = max(1, min(count, n_neg))
    chosen = rng.choice(count, size=n_neg, replace=False)
    return {int(i) for i in chosen}


def _prepare_output_dirs(output_dir: Path, overwrite: bool) -> None:
    """准备输出目录；存在旧文件时要求显式覆盖。"""
    if output_dir.exists() and any(output_dir.iterdir()):
        if not overwrite:
            raise RuntimeError(
                f"输出目录非空: {output_dir}\n如确认覆盖，请加 --overwrite"
            )
        for sub in ("images", "labels"):
            target = output_dir / sub
            if target.exists():
                shutil.rmtree(target)
        for name in ("metadata.csv", "data.yaml"):
            target = output_dir / name
            if target.exists():
                target.unlink()
    for sub in ("train", "val", "test"):
        (output_dir / "images" / sub).mkdir(parents=True, exist_ok=True)
        (output_dir / "labels" / sub).mkdir(parents=True, exist_ok=True)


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

    cutouts = load_cutouts(args.cutouts_dir)
    print(
        "已加载纸箱抠图:",
        ", ".join(f"{c.name}({c.width}x{c.height})" for c in cutouts),
    )
    camera_plates = prepare_camera_plates(args.camera_dir, args.backgrounds_dir)
    if camera_plates:
        print(f"已清理真实相机背景: {len(camera_plates)} 张")
    else:
        print("未找到可用相机背景，全部使用程序纹理背景")

    _prepare_output_dirs(args.output_dir, args.overwrite)
    split_counts = {"train": args.train, "val": args.val, "test": args.test}
    n_plates = len(camera_plates)
    if n_plates >= 3:
        plate_split_indices = {
            "train": list(range(0, n_plates - 2)),
            "val": [n_plates - 2],
            "test": [n_plates - 1],
        }
    elif n_plates == 2:
        plate_split_indices = {"train": [0], "val": [1], "test": []}
    elif n_plates == 1:
        plate_split_indices = {"train": [0], "val": [], "test": []}
    else:
        plate_split_indices = {"train": [], "val": [], "test": []}
    split_plates: dict[str, list[np.ndarray]] = {
        split: [camera_plates[i] for i in indices]
        for split, indices in plate_split_indices.items()
    }
    split_plate_ids: dict[str, list[str]] = {
        split: [f"camera_clean_{i:02d}" for i in indices]
        for split, indices in plate_split_indices.items()
    }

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
        plate_ids = split_plate_ids[split]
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
                background_arr, family = procedural_background(rng)
                bg_type = "procedural"
                bg_id = f"procedural_{split}_{index:04d}"

            if is_negative:
                final_img = photometric_augment(rng, background_arr)
                boxes: list[dict] = []
            else:
                composed, boxes = paste_cartons(rng, background_arr, cutouts)
                final_img = photometric_augment(rng, composed)

            stem = f"carton_{split}_{index:04d}"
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
    print("背景分布:", ", ".join(f"{k}={v}" for k, v in sorted(family_count.items())))
    print(f"耗时: {elapsed:.1f} s")


if __name__ == "__main__":
    main()
