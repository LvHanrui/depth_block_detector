"""block_detector 节点：订阅彩色 + 深度 + 内参，识别白色圆角长方体并发布位姿。

订阅（默认话题）：
    /camera/color/image_raw     sensor_msgs/Image      bgr8
    /camera/depth/image_raw     sensor_msgs/Image      16UC1（单位 mm）
    /camera/color/camera_info   sensor_msgs/CameraInfo 彩色内参
发布：
    /block/pose                 geometry_msgs/PoseStamped   物体中心（米）+ 绕光轴偏航
    /block/marker               visualization_msgs/MarkerArray  RViz 立方体 + 标签
    /block/debug_image          sensor_msgs/Image         调试图（矩形/中心/数值）
"""
from __future__ import annotations

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import MarkerArray

from .geometry import GeometryConfig, detect
from .segmentation import SegmentConfig, gate_by_depth, mask_ratio, white_mask
from .visualizer import draw_debug, make_markers, make_pose


class BlockDetectorNode(Node):
    """白色圆角长方体检测节点。"""

    def __init__(self) -> None:
        super().__init__("block_detector")
        self.bridge = CvBridge()
        self._frames = 0
        self._hits = 0
        self._shape_warned = False
        self._declare_parameters()

        self.pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, self.marker_topic, 10)
        self.debug_pub = self.create_publisher(Image, self.debug_topic, 1)

        # CameraInfo 通常只在参数变化时发布一次，不能放进时间同步器（会永远凑不齐），
        # 因此单独订阅并缓存最新内参
        self._K: np.ndarray | None = None
        self._default_K = np.array(
            [[525.0, 0.0, 319.5], [0.0, 525.0, 239.5], [0.0, 0.0, 1.0]], dtype=np.float64
        )
        self.info_sub = self.create_subscription(
            CameraInfo, self.camera_info_topic, self._on_camera_info, qos_profile_sensor_data
        )

        self.color_sub = Subscriber(self, Image, self.color_topic, qos_profile=qos_profile_sensor_data)
        self.depth_sub = Subscriber(self, Image, self.depth_topic, qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub],
            queue_size=self.sync_queue_size,
            slop=self.sync_slop,
        )
        self.sync.registerCallback(self._on_frames)

        self.get_logger().info(
            f"block_detector 已启动：color={self.color_topic} depth={self.depth_topic} "
            f"info={self.camera_info_topic} -> pose={self.pose_topic}"
        )

    def _declare_parameters(self) -> None:
        p = self.declare_parameter

        # --- 话题 ---
        self.color_topic = str(p("color_topic", "/camera/color/image_raw").value)
        self.depth_topic = str(p("depth_topic", "/camera/depth/image_raw").value)
        self.camera_info_topic = str(p("camera_info_topic", "/camera/color/camera_info").value)
        self.pose_topic = str(p("pose_topic", "/block/pose").value)
        self.marker_topic = str(p("marker_topic", "/block/marker").value)
        self.debug_topic = str(p("debug_topic", "/block/debug_image").value)

        # --- 同步与输出 ---
        self.sync_queue_size = int(p("sync_queue_size", 5).value)
        self.sync_slop = float(p("sync_slop", 0.05).value)
        self.publish_debug_image = bool(p("publish_debug_image", True).value)
        self.marker_thickness_mm = float(p("marker_thickness_mm", 20.0).value)
        self.log_every_n_frames = max(1, int(p("log_every_n_frames", 15).value))

        # --- 分割参数 ---
        self.max_mask_ratio = float(p("max_mask_ratio", 0.60).value)
        self.seg_cfg = SegmentConfig(
            white_v_min=int(p("white_v_min", 160).value),
            white_s_max=int(p("white_s_max", 60).value),
            use_otsu=bool(p("use_otsu", False).value),
            morph_kernel=int(p("morph_kernel", 5).value),
            morph_iterations=int(p("morph_iterations", 1).value),
        )

        # --- 几何参数 ---
        self.geo_cfg = GeometryConfig(
            min_area_px=int(p("min_area_px", 500).value),
            max_area_px=int(p("max_area_px", 200000).value),
            depth_min_mm=float(p("depth_min_mm", 250.0).value),
            depth_max_mm=float(p("depth_max_mm", 1200.0).value),
            min_depth_valid_ratio=float(p("min_depth_valid_ratio", 0.5).value),
            min_rect_fill=float(p("min_rect_fill", 0.85).value),
            aspect_min=float(p("aspect_min", 0.35).value),
            size_min_mm=float(p("size_min_mm", 10.0).value),
            size_max_mm=float(p("size_max_mm", 300.0).value),
            center_depth_radius=int(p("center_depth_radius", 5).value),
            corner_depth_radius=int(p("corner_depth_radius", 3).value),
            corner_depth_shrink=float(p("corner_depth_shrink", 0.15).value),
        )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        k = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        if k[0, 0] > 0.0 and k[1, 1] > 0.0:
            self._K = k

    def _on_frames(self, color_msg: Image, depth_msg: Image) -> None:
        """同步回调：分割 -> 几何筛选 -> 发布。"""
        try:
            bgr = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
            depth_mm = self._to_depth_mm(depth_msg)
        except Exception as exc:  # noqa: BLE001 - 回调里不允许抛出
            self.get_logger().warn(f"图像转换失败：{exc}", throttle_duration_sec=5.0)
            return

        if depth_mm.shape[:2] != bgr.shape[:2]:
            if not self._shape_warned:
                self._shape_warned = True
                self.get_logger().error(
                    f"彩色 {bgr.shape[1]}x{bgr.shape[0]} 与深度 "
                    f"{depth_mm.shape[1]}x{depth_mm.shape[0]} 分辨率不一致，说明深度未对齐到彩色。"
                    "请用 depth_align:=true 启动 astra_camera 后再运行本节点。"
                )
            return

        K = self._K
        if K is None:
            K = self._default_K
            self.get_logger().warn(
                f"尚未收到 {self.camera_info_topic}，暂用默认内参 fx=525, cx=319.5, cy=239.5",
                throttle_duration_sec=10.0,
            )
        self._frames += 1

        raw_mask = white_mask(bgr, self.seg_cfg)
        mask_ratio_value = mask_ratio(raw_mask)
        depth_valid_ratio = float(np.count_nonzero(depth_mm)) / float(depth_mm.size)
        # 先用深度范围剔除远处/过近的白色区域（白墙、白线缆），再做连通域
        mask, kept_ratio = gate_by_depth(
            raw_mask, depth_mm, self.geo_cfg.depth_min_mm, self.geo_cfg.depth_max_mm
        )
        det = None
        if mask_ratio_value <= self.max_mask_ratio:
            det = detect(mask, depth_mm, K, self.geo_cfg)

        frame_id = color_msg.header.frame_id or "camera_color_optical_frame"
        if det is not None:
            self._hits += 1
            self.pose_pub.publish(make_pose(det, frame_id, color_msg.header.stamp))
            self.marker_pub.publish(
                make_markers(det, frame_id, color_msg.header.stamp, self.marker_thickness_mm)
            )
            if self._hits % self.log_every_n_frames == 0:
                long_mm, short_mm = max(det.size_mm), min(det.size_mm)
                self.get_logger().info(
                    f"检测到方块 XYZ=({det.center_mm[0]:.0f}, {det.center_mm[1]:.0f}, "
                    f"{det.center_mm[2]:.0f}) mm 尺寸={long_mm:.0f}x{short_mm:.0f} mm "
                    f"yaw={det.yaw_deg:.1f}deg 置信度={det.confidence:.2f} "
                    f"命中={self._hits}/{self._frames}"
                )
        elif self._frames % self.log_every_n_frames == 0:
            hint = ""
            if depth_valid_ratio < 0.02:
                hint = " 深度几乎全无效：相机多半离目标太近(<0.3m)或被遮挡，请退到 0.4~1.0m"
            elif mask_ratio_value > self.max_mask_ratio:
                hint = " 白色区域占比过高（过曝/白墙），可提高 white_v_min 或降低 white_s_max"
            self.get_logger().info(
                f"未检出 mask_ratio={mask_ratio_value:.3f} 深度有效率={depth_valid_ratio:.3f}"
                f" 深度门限保留={kept_ratio:.2f} 帧={self._frames}{hint}"
            )

        if self.publish_debug_image:
            try:
                debug_img = draw_debug(bgr, det, mask)
                out_msg = self.bridge.cv2_to_imgmsg(debug_img, encoding="bgr8")
                out_msg.header = color_msg.header
                self.debug_pub.publish(out_msg)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"调试图发布失败：{exc}", throttle_duration_sec=5.0)

    def _to_depth_mm(self, depth_msg: Image) -> np.ndarray:
        """统一转成 16UC1、单位 mm。兼容 16UC1 与 32FC1（单位 m）两种编码。"""
        encoding = (depth_msg.encoding or "").lower()
        if encoding in ("16uc1", "mono16"):
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
            return np.ascontiguousarray(depth, dtype=np.uint16)
        if encoding == "32fc1":
            depth_m = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="32FC1")
            depth_m = np.nan_to_num(depth_m, nan=0.0, posinf=0.0, neginf=0.0)
            return np.clip(depth_m * 1000.0, 0.0, 65535.0).astype(np.uint16)
        raise ValueError(f"不支持的深度编码：{depth_msg.encoding}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BlockDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("收到 Ctrl-C，退出 block_detector")
    except ExternalShutdownException:
        pass  # 被 SIGTERM 关掉（scripts/run.sh stop），正常退出，不打印堆栈
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
