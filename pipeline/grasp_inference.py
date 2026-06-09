"""GraspGen Robotiq 2F-140 wrapper.

Default: graspgen_robotiq_2f_140 checkpoint (PointNet backbone, sm_89 OK).
Convention: input PC is base_link frame; output grasps are 4×4 SE(3) in the same
frame, ranked by discriminator score (descending). GraspGen internally
mean-centres the PC and re-applies the offset so output frame matches input.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import torch

from grasp_gen.grasp_server import GraspGenSampler, load_grasp_cfg


_DEFAULT_CFG = (
    "/mnt/grasp_data/graspgen/GraspGenModels/checkpoints/graspgen_robotiq_2f_140.yml"
)


class GraspGenInference:
    def __init__(
        self,
        gripper_config_path: str = _DEFAULT_CFG,
        num_grasps: int = 200,
        return_topk: int = 100,
        score_threshold: float = 0.8,
    ):
        if not Path(gripper_config_path).exists():
            raise FileNotFoundError(gripper_config_path)
        self.cfg = load_grasp_cfg(gripper_config_path)
        self.sampler = GraspGenSampler(self.cfg)

        self.num_grasps = num_grasps
        self.return_topk = return_topk
        self.score_threshold = score_threshold
        self.gripper_name = self.cfg.data.gripper_name

    def predict(self, pcd_obj: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        if pcd_obj.ndim != 2 or pcd_obj.shape[-1] != 3:
            raise ValueError(f"expected (N,3) PC, got {pcd_obj.shape}")

        grasps, scores = GraspGenSampler.run_inference(
            pcd_obj.astype(np.float32),
            self.sampler,
            grasp_threshold=self.score_threshold,
            num_grasps=self.num_grasps,
            topk_num_grasps=self.return_topk,
            remove_outliers=True,
        )
        if len(grasps) == 0:
            return np.zeros((0, 4, 4), dtype=np.float32), np.zeros((0,), dtype=np.float32)

        g = grasps.detach().cpu().numpy().astype(np.float32)
        s = scores.detach().cpu().numpy().astype(np.float32)

        # already sorted descending inside run_inference, but enforce to be safe
        order = np.argsort(-s)
        return g[order], s[order]
