"""RealSense D435 RGB-D capture (wrist-mounted assumed)."""

from __future__ import annotations

import numpy as np
import pyrealsense2 as rs


class D435Capturer:
    def __init__(self, width: int = 640, height: int = 480, fps: int = 30):
        self.width = width
        self.height = height
        self.fps = fps

        self.pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        self.profile = self.pipeline.start(cfg)

        self.align = rs.align(rs.stream.color)
        self.depth_scale = (
            self.profile.get_device().first_depth_sensor().get_depth_scale()
        )

        color_stream = self.profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = color_stream.get_intrinsics()
        self.K = np.array(
            [[intr.fx, 0.0, intr.ppx],
             [0.0, intr.fy, intr.ppy],
             [0.0, 0.0, 1.0]],
            dtype=np.float32,
        )

        # warm-up: drop first few frames so AE/AWB settle
        for _ in range(5):
            self.pipeline.wait_for_frames()

    def get_frame(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        frames = self.pipeline.wait_for_frames()
        frames = self.align.process(frames)

        color = frames.get_color_frame()
        depth = frames.get_depth_frame()
        if not color or not depth:
            raise RuntimeError("D435: missing color/depth frame")

        bgr = np.asanyarray(color.get_data())
        rgb = bgr[..., ::-1].copy()
        depth_raw = np.asanyarray(depth.get_data()).astype(np.float32)
        depth_m = depth_raw * self.depth_scale  # meters
        return rgb, depth_m, self.K

    def close(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
