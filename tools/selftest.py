#!/usr/bin/env python3
"""合成数据自检：不需要相机、不需要 ROS 环境，验证分割与三维估计是否自洽。

用法：
    python3 tools/selftest.py
退出码 0 表示全部通过，非 0 表示有失败项。
"""
from __future__ import annotations

import os
import sys

import cv2
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "src", "block_detector"))

from block_detector.geometry import GeometryConfig, backproject, detect  # noqa: E402
from block_detector.segmentation import (  # noqa: E402
    SegmentConfig,
    gate_by_depth,
    mask_ratio,
    white_mask,
)

W, H = 640, 480
FX = FY = 570.0
CX, CY = 319.5, 239.5
K = np.array([[FX, 0.0, CX], [0.0, FY, CY], [0.0, 0.0, 1.0]], dtype=np.float64)

OBJ_DEPTH_MM = 700.0
BG_DEPTH_MM = 1400.0
RECT_CENTER = (380.0, 260.0)
RECT_SIZE = (160.0, 100.0)
RECT_ANGLE = 17.0


class Checker:
    def __init__(self) -> None:
        self.failed = 0
        self.total = 0

    def check(self, name: str, ok: bool, detail: str = "") -> bool:
        self.total += 1
        if not ok:
            self.failed += 1
        print(f"[{'PASS' if ok else 'FAIL'}] {name}  {detail}")
        return ok

    def close(self, name: str, value: float, expected: float, tol: float) -> bool:
        return self.check(
            name, abs(value - expected) <= tol,
            f"value={value:.1f} expected={expected:.1f}±{tol:.1f}",
        )


def make_scene(rect_center=RECT_CENTER, rect_size=RECT_SIZE, rect_angle=RECT_ANGLE,
               obj_depth=OBJ_DEPTH_MM, bg_depth=BG_DEPTH_MM, corner_kernel=17):
    """返回 (bgr, depth_mm, truth_mask)：深灰背景 + 白色圆角矩形 + 对应深度。"""
    rng = np.random.default_rng(7)
    bg = np.full((H, W, 3), 70, dtype=np.int16)
    bg += rng.integers(-8, 8, bg.shape, dtype=np.int16)
    bgr = np.clip(bg, 0, 255).astype(np.uint8)

    obj = np.zeros((H, W), dtype=np.uint8)
    box = cv2.boxPoints((rect_center, rect_size, rect_angle)).astype(np.int32)
    cv2.fillConvexPoly(obj, box, 255)
    if corner_kernel > 1:
        # 开运算把直角削成圆角，模拟长方体圆角，同时保持外廓尺寸基本不变
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (corner_kernel, corner_kernel))
        obj = cv2.morphologyEx(obj, cv2.MORPH_OPEN, kernel)
    bgr[obj > 0] = (245, 245, 245)

    depth = np.full((H, W), bg_depth, dtype=np.float64)
    depth[obj > 0] = obj_depth
    depth += rng.normal(0.0, 6.0, depth.shape)
    depth = np.clip(depth, 0.0, 65535.0).astype(np.uint16)
    edge = cv2.morphologyEx(obj, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8))
    depth[edge > 0] = 0  # 物体边缘深度通常无效
    return bgr, depth, obj


def angle_diff_180(a: float, b: float) -> float:
    """两个"轴方向"夹角，等价的 a 与 a±180 视为相同。"""
    return abs(((a - b + 90.0) % 180.0) - 90.0)


def main() -> int:
    seg = SegmentConfig()
    geo = GeometryConfig()
    chk = Checker()

    # --- 场景 1：正常目标 ---
    bgr, depth, truth = make_scene()
    mask = white_mask(bgr, seg)
    ratio = mask_ratio(mask)
    chk.check("白色掩码不过曝", ratio < 0.5, f"mask_ratio={ratio:.3f}")

    inter = np.count_nonzero((mask > 0) & (truth > 0))
    union = np.count_nonzero((mask > 0) | (truth > 0))
    iou = inter / max(1, union)
    chk.check("掩码 vs 真值 IoU > 0.9", iou > 0.9, f"IoU={iou:.3f}")

    det = detect(mask, depth, K, geo)
    if not chk.check("检测到方块", det is not None):
        print("\n自检失败：正常场景未检出目标，后续断言跳过")
        return 1

    exp_long = max(RECT_SIZE) * OBJ_DEPTH_MM / FX
    exp_short = min(RECT_SIZE) * OBJ_DEPTH_MM / FY
    exp_x = (RECT_CENTER[0] - CX) * OBJ_DEPTH_MM / FX
    exp_y = (RECT_CENTER[1] - CY) * OBJ_DEPTH_MM / FY

    got = det
    chk.close("中心 Z", got.center_mm[2], OBJ_DEPTH_MM, 15.0)
    chk.close("中心 X", got.center_mm[0], exp_x, 10.0)
    chk.close("中心 Y", got.center_mm[1], exp_y, 10.0)
    chk.close("长边尺寸", max(got.size_mm), exp_long, 15.0)
    chk.close("短边尺寸", min(got.size_mm), exp_short, 15.0)
    chk.check("偏航角贴合 17°", angle_diff_180(got.yaw_deg, RECT_ANGLE) < 5.0,
              f"yaw={got.yaw_deg:.1f}°")
    chk.check("矩形填充率 > 0.85", got.fill_ratio > 0.85, f"fill={got.fill_ratio:.3f}")
    chk.check("四角三维点齐全", got.corners_mm.shape == (4, 3)
              and np.all(np.abs(got.corners_mm[:, 2] - OBJ_DEPTH_MM) < 40.0),
              f"z范围={got.corners_mm[:, 2].min():.0f}~{got.corners_mm[:, 2].max():.0f}")

    # --- 场景 2：纯深色背景，无目标 ---
    bgr_bg = np.full((H, W, 3), 70, dtype=np.uint8)
    depth_bg = np.full((H, W), int(BG_DEPTH_MM), dtype=np.uint16)
    mask_bg = white_mask(bgr_bg, seg)
    chk.check("深色背景无白色掩码", mask_ratio(mask_bg) == 0.0)
    chk.check("无目标时返回 None", detect(mask_bg, depth_bg, K, geo) is None)

    # --- 场景 3：目标太小（面积低于阈值）---
    bgr_s, depth_s, _ = make_scene(rect_size=(15.0, 10.0), corner_kernel=5)
    chk.check("小目标被面积阈值过滤",
              detect(white_mask(bgr_s, seg), depth_s, K, geo) is None)

    # --- 场景 4：目标超出深度量程 ---
    bgr_f, depth_f, _ = make_scene(obj_depth=2500.0)
    chk.check("超量程目标被过滤",
              detect(white_mask(bgr_f, seg), depth_f, K, geo) is None)

    # --- 场景 5：深度门限剔除远处白色区域（模拟背景白墙）---
    mask_full = np.full((H, W), 255, dtype=np.uint8)
    depth_split = np.full((H, W), 600, dtype=np.uint16)
    depth_split[:, W // 2:] = 1800
    gated, kept = gate_by_depth(mask_full, depth_split, geo.depth_min_mm, geo.depth_max_mm)
    chk.check(
        "深度门限剔除远处白色区域",
        abs(kept - 0.5) < 0.02
        and np.count_nonzero(gated[:, : W // 2]) > 0
        and np.count_nonzero(gated[:, W // 2:]) == 0,
        f"kept={kept:.2f}",
    )

    # --- 场景 6：反投影基本一致性 ---
    p = backproject(CX, CY, 1000.0, K)
    chk.check("光心反投影为 (0,0,z)", np.allclose(p, [0.0, 0.0, 1000.0], atol=1e-6))

    # --- 保存可视化结果，方便肉眼核对 ---
    vis = bgr.copy()
    cv2.drawContours(vis, [got.rect.astype(np.int32)], -1, (0, 255, 0), 2)
    center = (int(round(got.center_px[0])), int(round(got.center_px[1])))
    cv2.drawMarker(vis, center, (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
    cv2.putText(vis, f"z={got.center_mm[2]:.0f}mm {max(got.size_mm):.0f}x{min(got.size_mm):.0f}mm",
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    out_path = "/tmp/selftest_detect.png"
    cv2.imwrite(out_path, vis)
    print(f"\n调试图已保存：{out_path}")

    print()
    if chk.failed:
        print(f"自检失败：{chk.failed}/{chk.total} 项未通过")
        return 1
    print(f"全部 {chk.total} 项自检通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
