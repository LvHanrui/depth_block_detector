"""白色目标分割：HSV颜色阈值 + 形态学清理 + 深度范围筛选过滤

需识别物体是一个白色圆角长方体（充电器头）；背景颜色（黄色桌面）跟它明显不同，
但反光加相机拍出来的颜色变化，桌面也容易被识别成白色；后面白墙也会进入摄像头视野范围。
因此先用"低饱和 + 高亮度"的白色先验初分割，
再由 geometry 模块用深度与形状约束筛选候选，避免把白墙/桌面反光当成目标
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class SegmentConfig:
    """分割参数，字段与 ROS 参数一一对应"""

    white_v_min: int = 160
    white_s_max: int = 60
    use_otsu: bool = False          #与Otsu亮区取交集
    morph_kernel: int = 5
    morph_iterations: int = 1


def white_mask(bgr: np.ndarray, cfg: SegmentConfig) -> np.ndarray:
    """返回0/255的白色方块掩码"""
    if bgr is None or bgr.size == 0:
        return np.zeros((0, 0), dtype=np.uint8)
    if bgr.ndim == 2:
        bgr = cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR)

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, int(cfg.white_v_min)), (180, int(cfg.white_s_max), 255))

    if cfg.use_otsu:
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        _, bright = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        mask = cv2.bitwise_and(mask, bright)

    k = max(1, int(cfg.morph_kernel))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    it = max(1, int(cfg.morph_iterations))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=it)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=it + 1)
    return mask


def gate_by_depth(mask: np.ndarray, depth_mm: np.ndarray,
                  depth_min_mm: float, depth_max_mm: float) -> tuple[np.ndarray, float]:
    """用深度范围裁剪掩码：剔除过远或过近的白色区域（如背景白墙、白线缆）"""
    if mask is None or mask.size == 0 or depth_mm is None:
        return mask, 0.0
    if mask.shape[:2] != depth_mm.shape[:2]:
        return mask, 0.0
    whitepixel = int(np.count_nonzero(mask))
    if whitepixel == 0:
        return mask, 0.0
    mask_inrange = ((depth_mm >= depth_min_mm) & (depth_mm <= depth_max_mm)).astype(np.uint8) * 255
    mask_filtered = cv2.bitwise_and(mask, mask_inrange)
    return mask_filtered, float(np.count_nonzero(mask_filtered)) / float(whitepixel)


def mask_ratio(mask: np.ndarray) -> float:
    """掩码中前景像素占比，用于判断是否整幅画面过曝"""
    if mask is None or mask.size == 0:
        return 0.0
    return float(np.count_nonzero(mask)) / float(mask.size)
