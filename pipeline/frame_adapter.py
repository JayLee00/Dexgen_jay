"""GraspGen Robotiq TCP poses → FR3 flange poses (base_link frame).

Two transforms (both expressed in their respective TCP frames):
  T_robotiq_tcp_to_4f_hand_tcp : pose offset between Robotiq's TCP convention
                                 and our 4-finger hand TCP (closed grip centre).
  T_4f_hand_tcp_to_fr3_flange  : 4-finger hand TCP → FR3 flange (panda_link8).

Composed: T_robotiq_to_flange = T_robotiq_tcp_to_4f_hand_tcp @ T_4f_hand_tcp_to_fr3_flange

Given GraspGen poses are base_link → robotiq_tcp, we right-multiply:
  grasps_flange[i] = grasps_robotiq[i] @ T_robotiq_to_flange
which gives base_link → fr3_flange (the pose IK needs to plan to).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml


def _quat_xyzw_to_R(q: list[float] | np.ndarray) -> np.ndarray:
    x, y, z, w = q
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    s = 2.0 / n
    return np.array(
        [[1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
         [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
         [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]],
        dtype=np.float64,
    )


def transform_from_dict(d: dict) -> np.ndarray:
    t = np.asarray(d["translation"], dtype=np.float64).reshape(3)
    q = np.asarray(d["quaternion_xyzw"], dtype=np.float64).reshape(4)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = _quat_xyzw_to_R(q)
    T[:3, 3] = t
    return T


class FrameAdapter:
    def __init__(
        self,
        T_robotiq_tcp_to_4f_hand_tcp: np.ndarray,
        T_4f_hand_tcp_to_fr3_flange: np.ndarray,
    ):
        self.T_a = np.asarray(T_robotiq_tcp_to_4f_hand_tcp, dtype=np.float64)
        self.T_b = np.asarray(T_4f_hand_tcp_to_fr3_flange, dtype=np.float64)
        if self.T_a.shape != (4, 4) or self.T_b.shape != (4, 4):
            raise ValueError("transforms must be 4×4")
        self.T_robotiq_to_flange = self.T_a @ self.T_b

    @classmethod
    def from_yaml(cls, path: str) -> "FrameAdapter":
        if not Path(path).exists():
            raise FileNotFoundError(path)
        cfg = yaml.safe_load(open(path))
        T_a = transform_from_dict(cfg["T_robotiq_tcp_to_4f_hand_tcp"])
        T_b = transform_from_dict(cfg["T_4f_hand_tcp_to_fr3_flange"])
        return cls(T_a, T_b)

    def transform(self, grasps_robotiq: np.ndarray) -> np.ndarray:
        if grasps_robotiq.ndim != 3 or grasps_robotiq.shape[1:] != (4, 4):
            raise ValueError(f"expected (N,4,4), got {grasps_robotiq.shape}")
        if grasps_robotiq.shape[0] == 0:
            return grasps_robotiq.astype(np.float32)
        out = grasps_robotiq.astype(np.float64) @ self.T_robotiq_to_flange[None, :, :]
        out[:, 3, :] = [0.0, 0.0, 0.0, 1.0]
        return out.astype(np.float32)
