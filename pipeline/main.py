"""End-to-end pipeline: D435 frame → SAM2 mask → object PC (base) → GraspGen → FR3 flange poses.

`get_grasp_poses(prompt, T_cam_to_base)` returns grasps in FR3 base_link frame,
sorted by confidence (descending). Caller handles 4-finger hand closing.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from .capture import D435Capturer
from .frame_adapter import FrameAdapter
from .grasp_inference import GraspGenInference
from .pc_extractor import PointCloudExtractor
from .segmenter import SAM2Segmenter


REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_OFFSET_YAML = str(REPO_ROOT / "config" / "fr3_4f_hand_offset.yaml")
DEFAULT_EXTRINSICS_YAML = str(REPO_ROOT / "config" / "cam_to_base.yaml")


@dataclass
class PipelineComponents:
    capturer: D435Capturer
    segmenter: SAM2Segmenter
    extractor: PointCloudExtractor
    grasp_model: GraspGenInference
    adapter: FrameAdapter


def build_pipeline(
    offset_yaml: str = DEFAULT_OFFSET_YAML,
    capture: bool = True,
) -> PipelineComponents:
    return PipelineComponents(
        capturer=D435Capturer() if capture else None,  # type: ignore[arg-type]
        segmenter=SAM2Segmenter(),
        extractor=PointCloudExtractor(),
        grasp_model=GraspGenInference(),
        adapter=FrameAdapter.from_yaml(offset_yaml),
    )


def load_extrinsics(path: str = DEFAULT_EXTRINSICS_YAML) -> np.ndarray:
    if not Path(path).exists():
        raise FileNotFoundError(
            f"cam→base extrinsics not found at {path}. "
            "Run hand-eye calibration and save to this file (4×4 matrix)."
        )
    d = yaml.safe_load(open(path))
    return np.asarray(d["T_cam_to_base"], dtype=np.float64).reshape(4, 4)


def get_grasp_poses(
    components: PipelineComponents,
    prompt: tuple[int, int] | tuple[int, int, int, int],
    T_cam_to_base: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    if components.capturer is None:
        raise RuntimeError("pipeline built without D435 capture; pass rgb/depth manually")

    rgb, depth, K = components.capturer.get_frame()
    if T_cam_to_base is None:
        T_cam_to_base = load_extrinsics()

    if len(prompt) == 2:
        mask = components.segmenter.segment_by_point(rgb, prompt)  # type: ignore[arg-type]
    elif len(prompt) == 4:
        mask = components.segmenter.segment_by_box(rgb, prompt)  # type: ignore[arg-type]
    else:
        raise ValueError("prompt must be (x,y) or (x1,y1,x2,y2)")

    pc = components.extractor.extract(mask, depth, K, T_cam_to_base)
    grasps_robotiq, scores = components.grasp_model.predict(pc)
    grasps_flange = components.adapter.transform(grasps_robotiq)
    return grasps_flange, scores
