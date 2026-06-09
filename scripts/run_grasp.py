"""원샷 실행 파일 — D435 캡처 + SAM2 마스킹 + GraspGen 추론 + 결과 PNG 저장.

Usage:
  # 이미지 픽셀 (x, y) 에 SAM2 prompt
  python scripts/run_grasp.py --point 340 290

  # 박스 prompt (x1 y1 x2 y2)
  python scripts/run_grasp.py --box 300 260 380 330

  # top-K 개수 변경 (기본 3)
  python scripts/run_grasp.py --point 340 290 -k 5

출력:
  콘솔  : top-K FR3 flange pose (base_link frame, xyz + quat + RPY + 4×4)
  파일  : docs/captures/run_grasp.png   ← 6분할 시각화 (RGB+mask, depth, PC+grasps, score, reach)
         docs/captures/run_grasp.npz   ← 모든 raw data (재시각화용)
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))


# ── pose conversions ────────────────────────────────────────────────────────
def R_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    m = R
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w, x = 0.25 * s, (m[2, 1] - m[1, 2]) / s
        y, z = (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif (m[0, 0] > m[1, 1]) and (m[0, 0] > m[2, 2]):
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return np.array([x, y, z, w], dtype=np.float64)


def R_to_rpy(R: np.ndarray) -> np.ndarray:
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy > 1e-6:
        roll = np.arctan2(R[2, 1], R[2, 2])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:
        roll = np.arctan2(-R[1, 2], R[1, 1])
        pitch = np.arctan2(-R[2, 0], sy)
        yaw = 0.0
    return np.array([roll, pitch, yaw], dtype=np.float64)


def render_png(rgb, depth, mask, pc, grasps_f, scores, prompt, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # noqa

    H, W = rgb.shape[:2]
    fig = plt.figure(figsize=(18, 10))

    # 1) RGB + mask overlay + prompt marker
    ax = fig.add_subplot(2, 3, 1)
    overlay = rgb.copy()
    overlay[mask] = (overlay[mask].astype(int) * 0.4
                     + np.array([255, 0, 0]) * 0.6).clip(0, 255).astype(np.uint8)
    ax.imshow(overlay)
    if len(prompt) == 2:
        ax.scatter([prompt[0]], [prompt[1]], s=120, c="yellow",
                   marker="*", edgecolor="k", linewidth=1.5)
    else:
        from matplotlib.patches import Rectangle
        x1, y1, x2, y2 = prompt
        ax.add_patch(Rectangle((x1, y1), x2 - x1, y2 - y1,
                               edgecolor="yellow", fill=False, linewidth=2))
    ax.set_title(f"RGB + SAM2 mask  cov={mask.mean()*100:.2f}%")
    ax.axis("off")

    # 2) depth heatmap
    ax = fig.add_subplot(2, 3, 2)
    d_show = depth.copy()
    d_show[d_show <= 0] = np.nan
    im = ax.imshow(d_show, cmap="turbo", vmin=0.3, vmax=1.5)
    fig.colorbar(im, ax=ax, fraction=0.046, label="m")
    ax.set_title("Depth (D435 aligned)")
    ax.axis("off")

    # 3) mask sample on RGB
    ax = fig.add_subplot(2, 3, 3)
    ax.imshow(rgb)
    ys, xs = np.where(mask)
    if len(xs):
        step = max(1, len(xs) // 800)
        ax.scatter(xs[::step], ys[::step], s=2, c="lime", alpha=0.7)
    if len(prompt) == 2:
        ax.scatter([prompt[0]], [prompt[1]], s=120, c="yellow",
                   marker="*", edgecolor="k", linewidth=1.5)
    ax.set_title("mask points sampled")
    ax.axis("off")

    # 4) 3D PC + top-20 grasps in base_link
    ax = fig.add_subplot(2, 3, 4, projection="3d")
    rng = np.random.default_rng(0)
    sub = pc[rng.choice(len(pc), min(2000, len(pc)), replace=False)]
    ax.scatter(sub[:, 0], sub[:, 1], sub[:, 2], s=2, c="0.5", alpha=0.5)
    if len(grasps_f):
        order = np.argsort(-scores)[:20]
        norm = (scores[order] - scores[order].min()) / (scores[order].ptp() + 1e-9)
        cmap = plt.cm.viridis
        for i, idx in enumerate(order):
            o = grasps_f[idx, :3, 3]
            z = grasps_f[idx, :3, 2]
            tip = o + z * 0.05
            c = cmap(float(norm[i]))
            ax.plot([o[0], tip[0]], [o[1], tip[1]], [o[2], tip[2]],
                    color=c, lw=1.5)
            ax.scatter(*o, s=18, color=c, edgecolor="k", lw=0.4)
        all_pts = np.vstack([sub, grasps_f[order, :3, 3]])
    else:
        all_pts = sub
    mn, mx = all_pts.min(0), all_pts.max(0)
    ctr = (mn + mx) / 2
    span = (mx - mn).max() / 2 + 1e-3
    ax.set_xlim(ctr[0] - span, ctr[0] + span)
    ax.set_ylim(ctr[1] - span, ctr[1] + span)
    ax.set_zlim(ctr[2] - span, ctr[2] + span)
    ax.set_xlabel("x_base (m)")
    ax.set_ylabel("y_base (m)")
    ax.set_zlabel("z_base (m)")
    ax.set_title(f"PC + top-20 grasps (FR3 base_link)\nn={len(grasps_f)}")

    # 5) score histogram
    ax = fig.add_subplot(2, 3, 5)
    if len(scores):
        ax.hist(scores, bins=20, range=(0.5, 1.0),
                color="steelblue", edgecolor="k")
        ax.axvline(0.8, color="r", ls="--", label="threshold=0.8")
        ax.set_xlabel("discriminator score")
        ax.set_ylabel("count")
        ax.set_title(f"Score (n={len(scores)})")
        ax.legend()
    else:
        ax.text(0.5, 0.5, "no grasps", ha="center", va="center")
        ax.set_axis_off()

    # 6) reach distribution
    ax = fig.add_subplot(2, 3, 6)
    if len(grasps_f):
        mags = np.linalg.norm(grasps_f[:, :3, 3], axis=1)
        ax.hist(mags, bins=25, color="coral", edgecolor="k")
        ax.axvline(0.855, color="r", ls="--", label="FR3 reach max=0.855m")
        ax.axvline(0.10, color="r", ls=":", label="FR3 reach min=0.10m")
        in_reach = ((mags >= 0.10) & (mags <= 0.855)).sum()
        ax.set_xlabel("|translation| from base (m)")
        ax.set_ylabel("count")
        ax.set_title(f"Reach: in-window {in_reach}/{len(mags)}, "
                     f"|t|=[{mags.min():.2f},{mags.max():.2f}] m")
        ax.legend()
    else:
        ax.text(0.5, 0.5, "no grasps", ha="center", va="center")
        ax.set_axis_off()

    fig.suptitle(f"prompt={prompt} → {len(grasps_f)} grasps", y=1.0, fontsize=14)
    fig.tight_layout()
    fig.savefig(out_png, dpi=120, bbox_inches="tight")
    import matplotlib.pyplot as _plt
    _plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--point", type=int, nargs=2, default=None,
                    help="(x y) pixel SAM2 prompt")
    ap.add_argument("--box", type=int, nargs=4, default=None,
                    help="(x1 y1 x2 y2) box SAM2 prompt")
    ap.add_argument("-k", "--topk", type=int, default=3,
                    help="N flange poses to print to stdout")
    ap.add_argument("--threshold", type=float, default=0.8,
                    help="grasp score threshold")
    ap.add_argument("--num-grasps", type=int, default=200)
    ap.add_argument("--return-topk", type=int, default=100,
                    help="how many grasps to keep after thresholding")
    args = ap.parse_args()

    if args.point is None and args.box is None:
        print("ERROR: provide --point x y  OR  --box x1 y1 x2 y2")
        sys.exit(2)

    from pipeline.capture import D435Capturer
    from pipeline.segmenter import SAM2Segmenter
    from pipeline.pc_extractor import PointCloudExtractor
    from pipeline.grasp_inference import GraspGenInference
    from pipeline.frame_adapter import FrameAdapter
    from pipeline.main import load_extrinsics

    print("─── load components ──────────────────────────────────────")
    t0 = time.time()
    cap = D435Capturer()
    seg = SAM2Segmenter()
    extractor = PointCloudExtractor(num_points=2048)
    gi = GraspGenInference(num_grasps=args.num_grasps,
                           return_topk=args.return_topk,
                           score_threshold=args.threshold)
    fa = FrameAdapter.from_yaml(str(REPO / "config" / "fr3_4f_hand_offset.yaml"))
    T_cam_to_base = load_extrinsics()
    print(f"  loaded in {time.time()-t0:.2f}s")
    print(f"  T_cam_to_base translation = {T_cam_to_base[:3, 3].round(4).tolist()} m")

    print("\n─── capture D435 ─────────────────────────────────────────")
    rgb, depth, K = cap.get_frame()
    cap.close()
    print(f"  rgb={rgb.shape}, depth=[{depth[depth>0].min():.3f}, {depth.max():.3f}] m")

    print("\n─── SAM2 segment ──────────────────────────────────────────")
    if args.point is not None:
        prompt = tuple(args.point)
        mask = seg.segment_by_point(rgb, prompt)
    else:
        prompt = tuple(args.box)
        mask = seg.segment_by_box(rgb, prompt)
    print(f"  prompt={prompt}, mask cov={mask.mean()*100:.2f}% ({int(mask.sum())} px)")

    print("\n─── PC extract → GraspGen → FrameAdapter ──────────────────")
    pc = extractor.extract(mask, depth, K, T_cam_to_base)
    pc_centered = pc - pc.mean(axis=0, keepdims=True)
    grasps_r, scores = gi.predict(pc_centered)
    if len(grasps_r):
        grasps_r[:, :3, 3] += pc.mean(axis=0)
        grasps_f = fa.transform(grasps_r)
    else:
        grasps_f = np.zeros((0, 4, 4), dtype=np.float32)
    print(f"  PC: {pc.shape[0]} pts, centroid (base) = {pc.mean(0).round(3).tolist()} m")
    print(f"  grasps: {len(grasps_f)}"
          + (f", score=[{scores.min():.3f},{scores.max():.3f}]" if len(scores) else ""))

    if len(grasps_f):
        K_print = min(args.topk, len(grasps_f))
        print(f"\n═══ TOP-{K_print} FR3 FLANGE POSES (base_link frame) ═════════")
        for i in range(K_print):
            T = grasps_f[i].astype(np.float64)
            pos = T[:3, 3]
            R = T[:3, :3]
            q = R_to_quat_xyzw(R)
            rpy = R_to_rpy(R)
            print(f"\n#{i+1}  score = {scores[i]:.4f}")
            print(f"  position xyz [m]   = [{pos[0]: .4f}, {pos[1]: .4f}, {pos[2]: .4f}]")
            print(f"  quaternion xyzw    = [{q[0]: .4f}, {q[1]: .4f}, {q[2]: .4f}, {q[3]: .4f}]")
            print(f"  euler RPY [deg]    = [{np.degrees(rpy[0]): .2f}, "
                  f"{np.degrees(rpy[1]): .2f}, {np.degrees(rpy[2]): .2f}]")

    out_png = REPO / "docs" / "captures" / "run_grasp.png"
    out_npz = REPO / "docs" / "captures" / "run_grasp.npz"
    out_png.parent.mkdir(parents=True, exist_ok=True)
    render_png(rgb, depth, mask, pc, grasps_f, scores, prompt, out_png)
    np.savez(out_npz, rgb=rgb, depth=depth, K=K, mask=mask,
             pc=pc, grasps_robotiq=grasps_r, grasps_flange=grasps_f,
             scores=scores, T_cam_to_base=T_cam_to_base, prompt=np.asarray(prompt))
    print(f"\n  PNG → {out_png}")
    print(f"  NPZ → {out_npz}")


if __name__ == "__main__":
    main()
