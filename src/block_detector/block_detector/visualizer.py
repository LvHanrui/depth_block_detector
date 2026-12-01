"""可视化与消息构造：调试图（BGR）+ RViz MarkerArray。"""
from __future__ import annotations

import math

import cv2
import numpy as np
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from visualization_msgs.msg import Marker, MarkerArray

from .geometry import Detection

CUBE_NS = "block_cube"
TEXT_NS = "block_text"


def draw_debug(bgr: np.ndarray, det: Detection | None, mask: np.ndarray | None = None) -> np.ndarray:
    """在彩色图上画检测结果（矩形、中心、数值），用于 /block/debug_image。"""
    out = bgr.copy() if bgr is not None else np.zeros((480, 640, 3), dtype=np.uint8)
    if mask is not None and mask.size == out.shape[0] * out.shape[1]:
        overlay = np.zeros_like(out)
        overlay[:, :, 2] = mask  # 掩码用红色叠加
        alpha = 0.30  # 两个权重必须互补，否则叠加区会被冲成接近纯白
        out = cv2.addWeighted(out, 1.0 - alpha, overlay, alpha, 0)
    if det is None:
        cv2.putText(out, "no block", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        return out

    cv2.drawContours(out, [det.rect.astype(np.int32)], -1, (0, 255, 0), 2)
    center = (int(round(det.center_px[0])), int(round(det.center_px[1])))
    cv2.drawMarker(out, center, (0, 0, 255), cv2.MARKER_CROSS, 18, 2)

    x, y, z = det.center_mm
    long_mm, short_mm = max(det.size_mm), min(det.size_mm)
    lines = [
        f"XYZ=({x:.0f}, {y:.0f}, {z:.0f}) mm",
        f"size={long_mm:.0f} x {short_mm:.0f} mm  yaw={det.yaw_deg:.1f} deg",
        f"conf={det.confidence:.2f} fill={det.fill_ratio:.2f} valid={det.depth_valid_ratio:.2f}",
    ]
    for i, text in enumerate(lines):
        cv2.putText(out, text, (10, 30 + i * 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    return out


def _yaw_quaternion(yaw_deg: float) -> Quaternion:
    half = math.radians(yaw_deg) * 0.5
    return Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))


def make_pose(det: Detection, frame_id: str, stamp) -> PoseStamped:
    """构造 PoseStamped：位置用米（ROS 约定），姿态为绕光轴的偏航角。"""
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.pose.position = Point(
        x=det.center_mm[0] / 1000.0,
        y=det.center_mm[1] / 1000.0,
        z=det.center_mm[2] / 1000.0,
    )
    msg.pose.orientation = _yaw_quaternion(det.yaw_deg)
    return msg


def make_markers(det: Detection, frame_id: str, stamp, thickness_mm: float) -> MarkerArray:
    """构造 MarkerArray：一个半透明立方体 + 一个文字标签。

    x 轴沿检测到的长边（yaw 即该轴相对相机 x 轴的夹角），
    z 轴厚度是未知量，用 thickness_mm 参数代替（充电器头高度方向朝相机时即为厚度）。
    """
    long_mm = max(det.size_mm)
    short_mm = min(det.size_mm)
    pose = make_pose(det, frame_id, stamp)

    cube = Marker()
    cube.header.frame_id = frame_id
    cube.header.stamp = stamp
    cube.ns = CUBE_NS
    cube.id = 0
    cube.type = Marker.CUBE
    cube.action = Marker.ADD
    cube.pose = pose.pose
    cube.scale.x = long_mm / 1000.0
    cube.scale.y = short_mm / 1000.0
    cube.scale.z = max(1.0, thickness_mm) / 1000.0
    cube.color.r = 1.0
    cube.color.g = 0.55
    cube.color.b = 0.0
    cube.color.a = 0.55
    cube.lifetime = Duration(sec=0, nanosec=500_000_000)

    text = Marker()
    text.header.frame_id = frame_id
    text.header.stamp = stamp
    text.ns = TEXT_NS
    text.id = 0
    text.type = Marker.TEXT_VIEW_FACING
    text.action = Marker.ADD
    text.pose = pose.pose
    text.pose.position.z -= max(1.0, thickness_mm) / 2000.0
    text.scale.z = 0.02
    text.color.r = 1.0
    text.color.g = 1.0
    text.color.b = 1.0
    text.color.a = 1.0
    text.text = f"{long_mm:.0f}x{short_mm:.0f}mm z={det.center_mm[2]:.0f}mm"
    text.lifetime = Duration(sec=0, nanosec=500_000_000)

    return MarkerArray(markers=[cube, text])
