"""ROS2 image topic camera — subscribes to realsense2_camera node's publish stream.

D435Capturer 와 동일한 인터페이스 (`get_frame() → rgb, depth_m, K`) 를 제공해서,
realsense2_camera 가 D435 를 점유한 상태에서 GUI 가 같은 카메라 스트림 공유 가능.

기본 토픽 (realsense_multi.launch.py 의 front_cam 네임스페이스):
  /front_cam/front/color/image_raw                    sensor_msgs/Image  bgr8
  /front_cam/front/aligned_depth_to_color/image_raw   sensor_msgs/Image  16UC1 (mm)
  /front_cam/front/color/camera_info                  sensor_msgs/CameraInfo
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


DEFAULT_NS = "/front_cam/front"


class RosCameraCapturer:
    def __init__(
        self,
        node: Node,
        ns: str = DEFAULT_NS,
        color_topic: str | None = None,
        depth_topic: str | None = None,
        info_topic: str | None = None,
        wait_secs: float = 15.0,
    ):
        self.node = node
        ct = color_topic or f"{ns}/color/image_raw"
        dt = depth_topic or f"{ns}/aligned_depth_to_color/image_raw"
        it = info_topic or f"{ns}/color/camera_info"

        self._rgb: np.ndarray | None = None
        self._depth: np.ndarray | None = None
        self._K: np.ndarray | None = None

        from rclpy.qos import QoSProfile, QoSReliabilityPolicy
        # realsense2_camera default = BEST_EFFORT
        qos = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)

        self._sub_color = node.create_subscription(Image, ct, self._on_color, qos)
        self._sub_depth = node.create_subscription(Image, dt, self._on_depth, qos)
        self._sub_info = node.create_subscription(CameraInfo, it, self._on_info, qos)

        node.get_logger().info(
            f"RosCameraCapturer subscribing: {ct} | {dt} | {it}")

        deadline = time.time() + wait_secs
        while time.time() < deadline and (
            self._rgb is None or self._depth is None or self._K is None
        ):
            rclpy.spin_once(node, timeout_sec=0.1)

        missing = []
        if self._rgb is None:
            missing.append(f"color({ct})")
        if self._depth is None:
            missing.append(f"depth({dt})")
        if self._K is None:
            missing.append(f"info({it})")
        if missing:
            raise TimeoutError(
                f"no message in {wait_secs}s on: {', '.join(missing)}. "
                f"확인: `ros2 topic list | grep front_cam` / realsense2_camera 노드 상태")

    def _on_color(self, msg: Image):
        h, w = msg.height, msg.width
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
        if msg.encoding in ("bgr8", "8UC3"):
            self._rgb = arr[..., ::-1].copy()
        elif msg.encoding == "rgb8":
            self._rgb = arr.copy()
        else:
            self.node.get_logger().warn(f"unexpected color encoding: {msg.encoding}")
            self._rgb = arr.copy()

    def _on_depth(self, msg: Image):
        h, w = msg.height, msg.width
        if msg.encoding == "16UC1":
            d = np.frombuffer(msg.data, dtype=np.uint16).reshape(h, w)
            self._depth = d.astype(np.float32) / 1000.0
        elif msg.encoding == "32FC1":
            self._depth = np.frombuffer(msg.data, dtype=np.float32).reshape(h, w)
        else:
            self.node.get_logger().error(f"unsupported depth encoding: {msg.encoding}")

    def _on_info(self, msg: CameraInfo):
        self._K = np.asarray(msg.k, dtype=np.float32).reshape(3, 3)

    def get_frame(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        # spin a bit to ensure fresh data
        rclpy.spin_once(self.node, timeout_sec=0.05)
        if self._rgb is None or self._depth is None or self._K is None:
            raise RuntimeError("ROS camera not yet receiving")
        return self._rgb, self._depth, self._K

    def close(self):
        # subscribers cleaned up via node destruction
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
