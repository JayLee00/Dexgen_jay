"""SAM2-Large image predictor wrapper."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import torch

from sam2.build_sam import build_sam2
from sam2.sam2_image_predictor import SAM2ImagePredictor


_DEFAULT_CKPT = "/mnt/grasp_data/graspgen/sam2/checkpoints/sam2_hiera_large.pt"
_DEFAULT_CFG = "configs/sam2/sam2_hiera_l.yaml"


class SAM2Segmenter:
    def __init__(
        self,
        ckpt_path: str = _DEFAULT_CKPT,
        model_cfg: str = _DEFAULT_CFG,
        device: str | None = None,
    ):
        if not Path(ckpt_path).exists():
            raise FileNotFoundError(ckpt_path)

        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        sam2_model = build_sam2(model_cfg, ckpt_path, device=self.device)
        self.predictor = SAM2ImagePredictor(sam2_model)
        self._image_set_for: int | None = None  # id() of last RGB to skip re-embed

    def _set_image(self, rgb: np.ndarray) -> None:
        key = id(rgb)
        if key != self._image_set_for:
            self.predictor.set_image(rgb)
            self._image_set_for = key

    def _select_best(self, masks: np.ndarray, scores: np.ndarray) -> np.ndarray:
        i = int(np.argmax(scores))
        return masks[i].astype(bool)

    def segment_by_point(
        self, rgb: np.ndarray, point_xy: tuple[int, int], label: int = 1
    ) -> np.ndarray:
        self._set_image(rgb)
        pts = np.array([[point_xy[0], point_xy[1]]], dtype=np.float32)
        lbl = np.array([label], dtype=np.int32)
        with torch.inference_mode():
            masks, scores, _ = self.predictor.predict(
                point_coords=pts, point_labels=lbl, multimask_output=True
            )
        return self._select_best(masks, scores)

    def segment_by_box(self, rgb: np.ndarray, box_xyxy: tuple[int, int, int, int]) -> np.ndarray:
        self._set_image(rgb)
        box = np.asarray(box_xyxy, dtype=np.float32)
        with torch.inference_mode():
            masks, scores, _ = self.predictor.predict(
                box=box, multimask_output=False
            )
        # box prompt with multimask_output=False returns shape (1, H, W)
        return masks[0].astype(bool)

    def segment_by_text(self, rgb: np.ndarray, text: str) -> np.ndarray:
        """Text-prompt segmentation via GroundingDINO + SAM2.

        Activates only if `groundingdino` is importable AND `_gdino` model is
        loaded. To enable:
          uv pip install groundingdino-py
          (download GroundingDINO weights, set GDINO_CFG / GDINO_CKPT below)
        """
        if getattr(self, "_gdino", None) is None:
            raise NotImplementedError(
                "text prompt requires Grounded-SAM2 — not configured. "
                "See pipeline/segmenter.py:segment_by_text for setup."
            )
        # GroundingDINO predict box, then SAM2 by box
        from groundingdino.util.inference import predict as gdino_predict  # type: ignore
        boxes, logits, phrases = gdino_predict(
            model=self._gdino,
            image=self._gdino_transform(rgb),
            caption=text,
            box_threshold=0.35,
            text_threshold=0.25,
        )
        if len(boxes) == 0:
            raise RuntimeError(f"GroundingDINO found no box for '{text}'")
        # take highest-confidence box, scale to image px (DINO returns cxcywh normalized)
        i = int(logits.argmax())
        H, W = rgb.shape[:2]
        cx, cy, bw, bh = (boxes[i].cpu().numpy() * np.array([W, H, W, H])).tolist()
        box_xyxy = (int(cx - bw/2), int(cy - bh/2), int(cx + bw/2), int(cy + bh/2))
        return self.segment_by_box(rgb, box_xyxy)
