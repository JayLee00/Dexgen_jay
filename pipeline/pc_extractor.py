"""mask + depth + intrinsics + cam→base extrinsics → object-centric point cloud (base frame)."""

from __future__ import annotations

import numpy as np
import open3d as o3d


class PointCloudExtractor:
    def __init__(
        self,
        num_points: int = 2048,
        outlier_nb_neighbors: int = 20,
        outlier_std_ratio: float = 2.0,
        depth_min: float = 0.10,
        depth_max: float = 2.0,
    ):
        self.num_points = num_points
        self.outlier_nb_neighbors = outlier_nb_neighbors
        self.outlier_std_ratio = outlier_std_ratio
        self.depth_min = depth_min
        self.depth_max = depth_max

    def extract(
        self,
        mask: np.ndarray,
        depth: np.ndarray,
        K: np.ndarray,
        T_cam_to_base: np.ndarray,
    ) -> np.ndarray:
        if mask.shape != depth.shape:
            raise ValueError(f"mask {mask.shape} != depth {depth.shape}")

        valid = mask & (depth > self.depth_min) & (depth < self.depth_max)
        ys, xs = np.where(valid)
        if xs.size == 0:
            return np.zeros((self.num_points, 3), dtype=np.float32)

        z = depth[ys, xs].astype(np.float32)
        fx, fy = float(K[0, 0]), float(K[1, 1])
        cx, cy = float(K[0, 2]), float(K[1, 2])
        x_cam = (xs.astype(np.float32) - cx) * z / fx
        y_cam = (ys.astype(np.float32) - cy) * z / fy
        pts_cam = np.stack([x_cam, y_cam, z], axis=-1)

        # cam → base
        ones = np.ones((pts_cam.shape[0], 1), dtype=np.float32)
        pts_h = np.concatenate([pts_cam, ones], axis=-1)  # (N,4)
        pts_base = (T_cam_to_base.astype(np.float32) @ pts_h.T).T[:, :3]

        # Open3D statistical outlier removal — paper §6.9: SAM mask boundary cleanup
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(pts_base)
        pcd, _ = pcd.remove_statistical_outlier(
            nb_neighbors=self.outlier_nb_neighbors,
            std_ratio=self.outlier_std_ratio,
        )
        pts = np.asarray(pcd.points, dtype=np.float32)

        if pts.shape[0] == 0:
            return np.zeros((self.num_points, 3), dtype=np.float32)

        return self._resample(pts)

    def _resample(self, pts: np.ndarray) -> np.ndarray:
        n = pts.shape[0]
        rng = np.random.default_rng(0)
        if n >= self.num_points:
            idx = rng.choice(n, size=self.num_points, replace=False)
            return pts[idx]
        # pad with random repetitions
        idx = rng.choice(n, size=self.num_points - n, replace=True)
        return np.concatenate([pts, pts[idx]], axis=0)
