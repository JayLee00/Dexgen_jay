"""Render Phase 3 outputs as PNG figures (headless matplotlib).

Generates:
  docs/captures/d435/viz_d435.png             — RGB+mask, depth, PC+grasps, score hist
  docs/captures/graspgen_sample/viz_sample.png — PC+grasps, score hist
"""

from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle  # noqa: F401  (kept for future use)
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

REPO = Path(__file__).resolve().parent.parent
CAPTURES = REPO / "docs" / "captures"


def _grasp_axes(grasps: np.ndarray, length: float = 0.04):
    """Yield (origin, +Z) lines for a grasp's approach axis (GraspGen +Z = approach)."""
    o = grasps[:, :3, 3]
    z = grasps[:, :3, 2]
    return o, o + z * length


def _scatter_pc_with_grasps(ax, pc, grasps, scores, max_grasps=20, title=""):
    if pc.shape[0] > 4000:
        idx = np.random.default_rng(0).choice(pc.shape[0], 4000, replace=False)
        pc_show = pc[idx]
    else:
        pc_show = pc
    ax.scatter(pc_show[:, 0], pc_show[:, 1], pc_show[:, 2],
               s=1, c="0.5", alpha=0.5, depthshade=False)

    if len(grasps):
        order = np.argsort(-scores)[:max_grasps]
        gs = grasps[order]
        sc = scores[order]
        norm = (sc - sc.min()) / (sc.ptp() + 1e-9) if len(sc) > 1 else np.ones_like(sc)
        cmap = plt.cm.viridis
        o, tip = _grasp_axes(gs, length=0.05)
        for i in range(len(gs)):
            c = cmap(float(norm[i]))
            ax.plot([o[i, 0], tip[i, 0]],
                    [o[i, 1], tip[i, 1]],
                    [o[i, 2], tip[i, 2]],
                    color=c, linewidth=1.5)
            ax.scatter(*o[i], s=18, color=c, edgecolor="k", linewidth=0.4)

    # equal aspect
    all_pts = np.vstack([pc_show] + ([grasps[:, :3, 3]] if len(grasps) else []))
    mn, mx = all_pts.min(0), all_pts.max(0)
    ctr = (mn + mx) / 2
    span = (mx - mn).max() / 2 + 1e-3
    ax.set_xlim(ctr[0] - span, ctr[0] + span)
    ax.set_ylim(ctr[1] - span, ctr[1] + span)
    ax.set_zlim(ctr[2] - span, ctr[2] + span)
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")
    ax.set_title(title)


def viz_d435():
    d = CAPTURES / "d435"
    if not d.exists():
        print("[viz_d435] no d435 captures found, skipping")
        return

    import imageio.v2 as iio
    rgb = iio.imread(d / "rgb.png")
    depth = np.load(d / "depth_m.npy")
    mask = np.load(d / "mask.npy")
    pc = np.load(d / "pc_obj.npy")
    grasps_r = np.load(d / "grasps_robotiq.npy")
    grasps_f = np.load(d / "grasps_flange.npy")
    scores = np.load(d / "scores.npy")

    H, W = rgb.shape[:2]
    fig = plt.figure(figsize=(16, 10))

    # 1) RGB + mask overlay + prompt point
    ax = fig.add_subplot(2, 3, 1)
    overlay = rgb.copy()
    overlay[mask] = (overlay[mask] * 0.5 + np.array([255, 0, 0]) * 0.5).astype(np.uint8)
    ax.imshow(overlay)
    ax.scatter([W // 2], [H // 2], s=60, c="yellow", edgecolor="k", marker="*")
    ax.set_title(f"RGB + SAM2 mask (cov {mask.mean()*100:.2f}%)")
    ax.axis("off")

    # 2) depth heatmap
    ax = fig.add_subplot(2, 3, 2)
    depth_show = depth.copy()
    depth_show[depth_show <= 0] = np.nan
    im = ax.imshow(depth_show, cmap="turbo", vmin=0.3, vmax=2.0)
    fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04, label="m")
    ax.set_title("Depth (D435 aligned to color)")
    ax.axis("off")

    # 3) mask edge over depth (sanity: edge crisp on object)
    ax = fig.add_subplot(2, 3, 3)
    ax.imshow(rgb)
    ys, xs = np.where(mask)
    if xs.size:
        ax.scatter(xs[::20], ys[::20], s=1, c="lime", alpha=0.6)
    ax.scatter([W // 2], [H // 2], s=60, c="yellow", edgecolor="k", marker="*")
    ax.set_title("Mask point cloud sample")
    ax.axis("off")

    # 4) 3D PC + top-20 grasps (Robotiq frame = cam frame here, T=I)
    ax = fig.add_subplot(2, 3, 4, projection="3d")
    _scatter_pc_with_grasps(
        ax, pc, grasps_r, scores, max_grasps=20,
        title=f"PC + top-20 grasps (Robotiq TCP, cam frame)\n{len(grasps_r)} total",
    )

    # 5) 3D flange poses
    ax = fig.add_subplot(2, 3, 5, projection="3d")
    _scatter_pc_with_grasps(
        ax, pc, grasps_f, scores, max_grasps=20,
        title=f"PC + top-20 grasps (FR3 flange)\nhand offset z={-0.10}m placeholder",
    )

    # 6) score histogram
    ax = fig.add_subplot(2, 3, 6)
    ax.hist(scores, bins=20, range=(0.5, 1.0), color="steelblue", edgecolor="k")
    ax.axvline(0.8, color="r", linestyle="--", label="threshold=0.8")
    ax.set_xlabel("discriminator score")
    ax.set_ylabel("count")
    ax.set_title(f"Score distribution (n={len(scores)})")
    ax.legend()

    fig.tight_layout()
    out = d / "viz_d435.png"
    fig.savefig(out, dpi=120)
    plt.close(fig)
    print(f"[viz_d435] → {out}")


def viz_sample():
    d = CAPTURES / "graspgen_sample"
    if not d.exists():
        print("[viz_sample] no graspgen_sample captures, skipping")
        return

    pc = np.load(d / "pc.npy")
    grasps = np.load(d / "grasps.npy")
    scores = np.load(d / "scores.npy")

    fig = plt.figure(figsize=(14, 6))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    _scatter_pc_with_grasps(
        ax, pc, grasps, scores, max_grasps=30,
        title=f"GraspGen sample PC + top-30 grasps (n={len(grasps)})",
    )

    ax = fig.add_subplot(1, 2, 2)
    ax.hist(scores, bins=20, range=(0.5, 1.0), color="darkorange", edgecolor="k")
    ax.axvline(0.8, color="r", linestyle="--", label="threshold=0.8")
    ax.set_xlabel("discriminator score"); ax.set_ylabel("count")
    ax.set_title("Score distribution")
    ax.legend()

    fig.tight_layout()
    out = d / "viz_sample.png"
    fig.savefig(out, dpi=120)
    plt.close(fig)
    print(f"[viz_sample] → {out}")


if __name__ == "__main__":
    viz_d435()
    viz_sample()
