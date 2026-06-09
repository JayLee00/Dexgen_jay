"""Phase 3 verification: GraspGen + SAM2 + D435 + FrameAdapter end-to-end checks.

Subcommands (default = run all, no interactive viewer):

  graspgen   GraspGen sample-PC inference. Saves grasps/scores to docs/captures/.
  d435       D435 capture + SAM2 (point=image centre by default) + PC extract +
             GraspGen + FrameAdapter. Saves rgb/depth/mask/pc/grasps to disk.
  adapter    Sanity-check FrameAdapter on the d435 grasps (or graspgen sample).

Outputs go to docs/test_results.md and docs/captures/*.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

CAPTURES = REPO_ROOT / "docs" / "captures"
RESULTS_MD = REPO_ROOT / "docs" / "test_results.md"

SAMPLE_PC = (
    "/mnt/grasp_data/graspgen/GraspGenModels/sample_data/real_object_pc/"
    "1740787710_319213.json"
)
OFFSET_YAML = REPO_ROOT / "config" / "fr3_4f_hand_offset.yaml"

# FR3 (Franka Research 3) approximate reachable workspace from base_link:
# - max reach (flange) ~ 0.855 m, min ~ 0.10 m. We'll only sanity-check
# magnitudes; without hand-eye calibration we can't assert true reachability.
FR3_REACH_MAX = 0.855
FR3_REACH_MIN = 0.10


def append_md(line: str) -> None:
    RESULTS_MD.parent.mkdir(parents=True, exist_ok=True)
    with open(RESULTS_MD, "a") as f:
        f.write(line + "\n")


def reset_md() -> None:
    RESULTS_MD.parent.mkdir(parents=True, exist_ok=True)
    RESULTS_MD.write_text(
        f"# Phase 3 verification results\n\n"
        f"Run at: {time.strftime('%Y-%m-%d %H:%M:%S')}\n\n"
    )


# ─── Step 1 ─ GraspGen on bundled sample ────────────────────────────────────
def run_graspgen() -> dict:
    from pipeline.grasp_inference import GraspGenInference

    sample = json.load(open(SAMPLE_PC))
    pc = np.array(sample["pc"], dtype=np.float32)
    pc_centered = pc - pc.mean(axis=0, keepdims=True)

    gi = GraspGenInference(num_grasps=200, return_topk=100, score_threshold=0.8)
    t0 = time.time()
    grasps, scores = gi.predict(pc_centered)
    dt = time.time() - t0

    out_dir = CAPTURES / "graspgen_sample"
    out_dir.mkdir(parents=True, exist_ok=True)
    np.save(out_dir / "pc.npy", pc_centered)
    np.save(out_dir / "grasps.npy", grasps)
    np.save(out_dir / "scores.npy", scores)

    summary = dict(
        n_grasps=int(len(grasps)),
        score_min=float(scores.min()) if len(scores) else None,
        score_max=float(scores.max()) if len(scores) else None,
        infer_time_s=round(dt, 3),
        sample=os.path.basename(SAMPLE_PC),
        out_dir=str(out_dir),
    )
    print("[graspgen]", summary)
    append_md(
        "## 1. GraspGen sample-PC inference\n\n"
        f"- sample: `{summary['sample']}`\n"
        f"- grasps: **{summary['n_grasps']}**, score range "
        f"[{summary['score_min']:.3f}, {summary['score_max']:.3f}]\n"
        f"- inference time: **{summary['infer_time_s']}s** "
        f"(threshold=0.8, num_grasps=200, topk=100)\n"
        f"- saved to `{out_dir.relative_to(REPO_ROOT)}`\n"
    )
    return summary


# ─── Step 2 ─ D435 capture + SAM2 + PC ──────────────────────────────────────
def run_d435(point_xy: tuple[int, int] | None) -> dict | None:
    try:
        from pipeline.capture import D435Capturer
    except Exception as e:
        append_md(f"## 2. D435 capture\n\nSKIPPED: {e}\n")
        print("[d435] skipped:", e)
        return None

    try:
        cap = D435Capturer()
    except Exception as e:
        append_md(f"## 2. D435 capture\n\nSKIPPED — device error: {e}\n")
        print("[d435] device error:", e)
        return None

    try:
        rgb, depth, K = cap.get_frame()
    finally:
        cap.close()

    if point_xy is None:
        H, W = rgb.shape[:2]
        point_xy = (W // 2, H // 2)

    out_dir = CAPTURES / "d435"
    out_dir.mkdir(parents=True, exist_ok=True)

    # save rgb / depth / K
    try:
        from PIL import Image  # pillow available via opencv chain
        Image.fromarray(rgb).save(out_dir / "rgb.png")
    except Exception:
        np.save(out_dir / "rgb.npy", rgb)
    np.save(out_dir / "depth_m.npy", depth)
    np.save(out_dir / "K.npy", K)

    # SAM2
    from pipeline.segmenter import SAM2Segmenter
    seg = SAM2Segmenter()
    mask = seg.segment_by_point(rgb, point_xy)
    np.save(out_dir / "mask.npy", mask)

    # PC extraction (identity cam→base; real run needs hand-eye calibration)
    from pipeline.pc_extractor import PointCloudExtractor
    extractor = PointCloudExtractor(num_points=2048)
    T_cam_to_base = np.eye(4)  # placeholder — see warning below
    pc = extractor.extract(mask, depth, K, T_cam_to_base)
    np.save(out_dir / "pc_obj.npy", pc)

    # GraspGen
    from pipeline.grasp_inference import GraspGenInference
    gi = GraspGenInference(num_grasps=200, return_topk=100, score_threshold=0.8)
    t0 = time.time()
    pc_centered = pc - pc.mean(axis=0, keepdims=True)
    grasps_r, scores = gi.predict(pc_centered)
    # restore PC to extractor frame (= cam frame here since T_cam_to_base=I)
    grasps_r[:, :3, 3] += pc.mean(axis=0)
    dt = time.time() - t0
    np.save(out_dir / "grasps_robotiq.npy", grasps_r)
    np.save(out_dir / "scores.npy", scores)

    # FrameAdapter
    from pipeline.frame_adapter import FrameAdapter
    fa = FrameAdapter.from_yaml(str(OFFSET_YAML))
    grasps_f = fa.transform(grasps_r)
    np.save(out_dir / "grasps_flange.npy", grasps_f)

    # mask coverage / pc stats
    mask_cov = float(mask.sum()) / mask.size
    valid_depth = (depth > 0.10) & (depth < 2.0)
    masked_valid = int((mask & valid_depth).sum())

    summary = dict(
        rgb_shape=list(rgb.shape),
        point_xy=list(point_xy),
        depth_min=float(depth[depth > 0].min()) if (depth > 0).any() else None,
        depth_max=float(depth.max()),
        K=K.tolist(),
        mask_coverage=round(mask_cov, 4),
        masked_valid_depth_px=masked_valid,
        n_pc_points=int(pc.shape[0]),
        pc_centroid_cam=pc.mean(axis=0).round(4).tolist(),
        n_grasps=int(len(grasps_r)),
        score_min=float(scores.min()) if len(scores) else None,
        score_max=float(scores.max()) if len(scores) else None,
        infer_time_s=round(dt, 3),
        out_dir=str(out_dir),
    )
    print("[d435]", summary)

    md = [
        "## 2. D435 capture + SAM2 + GraspGen + FrameAdapter",
        "",
        f"- RGB: {summary['rgb_shape']}, prompt point: {summary['point_xy']}",
        f"- depth range: [{summary['depth_min']}, {summary['depth_max']}] m",
        f"- intrinsics K: fx={K[0,0]:.1f}, fy={K[1,1]:.1f}, cx={K[0,2]:.1f}, cy={K[1,2]:.1f}",
        f"- SAM2 mask coverage: {summary['mask_coverage']*100:.2f}% "
        f"(valid-depth pixels in mask: {summary['masked_valid_depth_px']})",
        f"- object PC: {summary['n_pc_points']} pts, centroid (cam frame) "
        f"{summary['pc_centroid_cam']}",
        f"- GraspGen: **{summary['n_grasps']}** grasps in {summary['infer_time_s']}s, "
        f"score [{summary['score_min']:.3f}, {summary['score_max']:.3f}]"
        if summary['n_grasps'] else
        f"- GraspGen: 0 grasps above threshold ({summary['infer_time_s']}s)",
        f"- saved to `{out_dir.relative_to(REPO_ROOT)}`",
        "",
        "> NOTE: T_cam_to_base = identity (no hand-eye calibration loaded).",
        "> Grasps are therefore in the **camera frame**, not base_link.",
        "> Replace with calibrated extrinsics in `config/cam_to_base.yaml`",
        "> before deploying to FR3.",
        "",
    ]
    append_md("\n".join(md))
    return summary


# ─── Step 3 ─ FrameAdapter sanity check ─────────────────────────────────────
def run_adapter_sanity(grasps_flange_npy: Path) -> dict | None:
    if not grasps_flange_npy.exists():
        msg = f"## 3. FrameAdapter sanity check\n\nSKIPPED: {grasps_flange_npy} not found\n"
        append_md(msg)
        print("[adapter] skipped:", grasps_flange_npy)
        return None

    g = np.load(grasps_flange_npy)
    if g.ndim != 3 or g.shape[1:] != (4, 4):
        append_md(
            f"## 3. FrameAdapter sanity check\n\nFAIL: bad shape {g.shape}\n"
        )
        return None

    # bottom row check
    bottom = g[:, 3, :]
    bottom_ok = bool(
        np.allclose(bottom, np.array([0, 0, 0, 1.0])[None].repeat(len(g), 0), atol=1e-4)
    )
    # rotation det check
    R = g[:, :3, :3]
    dets = np.linalg.det(R)
    det_ok = bool(np.allclose(dets, 1.0, atol=1e-3))
    # translation magnitudes (note: only meaningful if T_cam_to_base was real)
    mags = np.linalg.norm(g[:, :3, 3], axis=1)
    in_workspace = ((mags >= FR3_REACH_MIN) & (mags <= FR3_REACH_MAX))
    in_pct = float(in_workspace.mean()) * 100

    summary = dict(
        n=int(len(g)),
        bottom_row_homogeneous=bottom_ok,
        rotation_det_unit=det_ok,
        det_min=float(dets.min()),
        det_max=float(dets.max()),
        translation_mag_min=float(mags.min()),
        translation_mag_max=float(mags.max()),
        translation_mag_mean=float(mags.mean()),
        in_fr3_reach_pct=round(in_pct, 2),
    )
    print("[adapter]", summary)
    append_md(
        "## 3. FrameAdapter sanity check\n\n"
        f"- input: `{grasps_flange_npy.relative_to(REPO_ROOT)}` "
        f"({summary['n']} flange poses)\n"
        f"- valid homogeneous bottom row: **{summary['bottom_row_homogeneous']}**\n"
        f"- rotation det≈1: **{summary['rotation_det_unit']}** "
        f"(min={summary['det_min']:.4f}, max={summary['det_max']:.4f})\n"
        f"- |translation|: [{summary['translation_mag_min']:.3f}, "
        f"{summary['translation_mag_max']:.3f}] m, "
        f"mean {summary['translation_mag_mean']:.3f} m\n"
        f"- within FR3 reach window [{FR3_REACH_MIN}, {FR3_REACH_MAX}] m: "
        f"**{summary['in_fr3_reach_pct']}%**\n\n"
        f"> NOTE: workspace check meaningful only when grasps are in base_link "
        f"frame. Without hand-eye calibration the magnitudes reflect the "
        f"camera-frame distance to the object, not robot reach.\n"
    )
    return summary


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--mode", choices=["all", "graspgen", "d435", "adapter"], default="all")
    p.add_argument("--point", type=int, nargs=2, default=None,
                   help="(x y) image-pixel SAM2 prompt; default = image centre")
    args = p.parse_args()

    reset_md()

    if args.mode in ("all", "graspgen"):
        run_graspgen()

    if args.mode in ("all", "d435"):
        pt = tuple(args.point) if args.point else None
        run_d435(pt)

    if args.mode in ("all", "adapter"):
        target = CAPTURES / "d435" / "grasps_flange.npy"
        if not target.exists():
            target = CAPTURES / "graspgen_sample" / "grasps.npy"
        run_adapter_sanity(target)

    print(f"\nresults written to {RESULTS_MD}")


if __name__ == "__main__":
    main()
