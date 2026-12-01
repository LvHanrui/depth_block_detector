"""从白色掩码 + 深度图估计方块的三维位姿与尺寸。

只依赖 numpy + OpenCV（本机没有 scipy/sklearn/open3d）：
1. 连通域枚举候选，用面积/深度有效性/矩形填充率/长宽比/尺寸范围做硬过滤；
2. 对通过筛选的候选做 minAreaRect 拟合旋转矩形；
3. 把矩形中心与四角反投影成三维点，得到真实尺寸（mm）与绕光轴偏航角。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class GeometryConfig:
    """几何筛选与估计参数，字段与 ROS 参数一一对应。"""

    min_area_px: int = 500             # 候选最小像素面积（0.8m 处 55mm 方块约 560px）
    max_area_px: int = 200000          # 候选最大像素面积
    depth_min_mm: float = 250.0        # 允许的深度下限（Astra 近端约 0.3m 才稳定）
    depth_max_mm: float = 1200.0       # 允许的深度上限（同时用于剔除远处白墙）
    min_depth_valid_ratio: float = 0.5  # 候选内有效深度像素占比下限
    min_rect_fill: float = 0.85        # 面积 / 最小外接旋转矩形面积，圆角矩形接近 1
    aspect_min: float = 0.35           # 短边/长边 下限，过滤细长白条
    size_min_mm: float = 10.0          # 物体短边下限
    size_max_mm: float = 300.0         # 物体长边上限（充电器头 ~60mm，留足余量）
    center_depth_radius: int = 5       # 中心取深度的邻域半径（像素）
    corner_depth_radius: int = 3       # 四角取深度的邻域半径（像素）
    corner_depth_shrink: float = 0.15  # 角点向矩形中心收缩比例，避开圆角外的背景


@dataclass
class Detection:
    """一次成功检测的结果（内部统一用 mm / 像素）。"""

    center_px: tuple[float, float]
    center_mm: tuple[float, float, float]
    size_mm: tuple[float, float]
    yaw_deg: float
    rect: np.ndarray
    area_px: int
    fill_ratio: float
    depth_valid_ratio: float
    depth_median_mm: float
    confidence: float
    corners_mm: np.ndarray = field(default_factory=lambda: np.zeros((4, 3), dtype=np.float64))


def _median_depth(depth_mm: np.ndarray, u: float, v: float, radius: int) -> float:
    """取 (u,v) 邻域内有效深度的中位数，抗飞点与反光。返回 0 表示无有效值。"""
    h, w = depth_mm.shape[:2]
    ui, vi = int(round(u)), int(round(v))
    u0, u1 = max(0, ui - radius), min(w, ui + radius + 1)
    v0, v1 = max(0, vi - radius), min(h, vi + radius + 1)
    if u0 >= u1 or v0 >= v1:
        return 0.0
    patch = depth_mm[v0:v1, u0:u1]
    values = patch[patch > 0]
    return float(np.median(values)) if values.size else 0.0


def backproject(u: float, v: float, z_mm: float, K: np.ndarray) -> np.ndarray:
    """像素 + 深度 -> 相机光学坐标系三维点（mm）。x 右、y 下、z 前。"""
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError("相机内参非法：fx/fy 必须为正")
    return np.array([(u - cx) * z_mm / fx, (v - cy) * z_mm / fy, z_mm], dtype=np.float64)


def detect(mask: np.ndarray, depth_mm: np.ndarray, K: np.ndarray,
           cfg: GeometryConfig) -> Detection | None:
    """在掩码里找最像"圆角长方体正面"的候选并估计三维信息。

    Args:
        mask: segmentation.white_mask 的输出（0/255）。
        depth_mm: 16UC1 深度图，单位 mm，0 表示无效。
        K: 3x3 相机内参。
        cfg: 几何参数。
    Returns:
        Detection 或 None（无合格候选）。
    """
    if mask is None or depth_mm is None or K is None or mask.size == 0:
        return None
    if mask.shape[:2] != depth_mm.shape[:2]:
        return None

    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    best: Detection | None = None
    best_key = -1.0

    for idx in range(1, count):
        area = int(stats[idx, cv2.CC_STAT_AREA])
        if area < cfg.min_area_px or area > cfg.max_area_px:
            continue

        comp = (labels == idx).astype(np.uint8)
        contours, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        contour = max(contours, key=cv2.contourArea)
        (rcx, rcy), (rw, rh), rect_angle = cv2.minAreaRect(contour)
        if rw < 3.0 or rh < 3.0:
            continue

        fill = float(area) / float(rw * rh)
        if fill < cfg.min_rect_fill:
            continue
        if min(rw, rh) / max(rw, rh) < cfg.aspect_min:
            continue

        comp_depths = depth_mm[comp > 0]
        valid = comp_depths[comp_depths > 0]
        if valid.size == 0:
            continue
        valid_ratio = float(valid.size) / float(comp_depths.size)
        if valid_ratio < cfg.min_depth_valid_ratio:
            continue
        z_median = float(np.median(valid))
        if not (cfg.depth_min_mm <= z_median <= cfg.depth_max_mm):
            continue

        z_center = _median_depth(depth_mm, rcx, rcy, cfg.center_depth_radius)
        if not (cfg.depth_min_mm <= z_center <= cfg.depth_max_mm):
            z_center = z_median

        boxes = cv2.boxPoints(((rcx, rcy), (rw, rh), rect_angle))
        corners3d = np.zeros((4, 3), dtype=np.float64)
        shrink = float(np.clip(cfg.corner_depth_shrink, 0.0, 0.5))
        for i, (u, v) in enumerate(boxes):
            # 圆角矩形的外接矩形角点常落在物体外的背景上，
            # 所以取深度时把采样点沿中心方向收缩，再用"是否接近中心深度"做一致性校验。
            su = rcx + (float(u) - rcx) * (1.0 - shrink)
            sv = rcy + (float(v) - rcy) * (1.0 - shrink)
            z = _median_depth(depth_mm, su, sv, cfg.corner_depth_radius)
            if z <= 0.0 or not (0.75 * z_center <= z <= 1.25 * z_center):
                z = z_center
            corners3d[i] = backproject(float(u), float(v), z, K)

        edges = [float(np.linalg.norm(corners3d[(i + 1) % 4] - corners3d[i])) for i in range(4)]
        size_a = 0.5 * (edges[0] + edges[2])
        size_b = 0.5 * (edges[1] + edges[3])
        if min(size_a, size_b) < cfg.size_min_mm or max(size_a, size_b) > cfg.size_max_mm:
            continue

        long_vec = corners3d[1] - corners3d[0] if edges[0] >= edges[1] else corners3d[2] - corners3d[1]
        yaw_deg = math.degrees(math.atan2(float(long_vec[1]), float(long_vec[0])))

        key = float(area) * fill
        if key <= best_key:
            continue
        best_key = key
        center_mm = backproject(rcx, rcy, z_center, K)
        best = Detection(
            center_px=(float(rcx), float(rcy)),
            center_mm=(float(center_mm[0]), float(center_mm[1]), float(center_mm[2])),
            size_mm=(float(size_a), float(size_b)),
            yaw_deg=float(yaw_deg),
            rect=boxes.astype(np.float32),
            area_px=area,
            fill_ratio=float(fill),
            depth_valid_ratio=float(valid_ratio),
            depth_median_mm=float(z_median),
            confidence=float(np.clip(fill * valid_ratio * min(1.0, area / (4.0 * cfg.min_area_px)), 0.0, 1.0)),
            corners_mm=corners3d,
        )

    return best
