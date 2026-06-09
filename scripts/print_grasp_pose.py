"""Capture D435, mask one object, and print top-K FR3 flange poses (base_link frame).

Cartesian pose (xyz + orientation) is what FR3 motion commands accept.
Joint angles (q1..q7) require IK — see footer note.

Usage:
  python scripts/print_grasp_pose.py                       # SAM2 prompt = image centre
  python scripts/print_grasp_pose.py --point 380 220 -k 3   # custom pixel + top-3
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))


def R_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    m = R
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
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
    """ZYX intrinsic / XYZ extrinsic Euler (roll, pitch, yaw) — common ROS convention."""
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--point", type=int, nargs=2, default=None,
                    help="(x y) pixel for SAM2 prompt; default = image centre")
    ap.add_argument("-k", "--topk", type=int, default=3,
                    help="number of top grasps to print")
    args = ap.parse_args()

    # imports here so error messages from missing config show up fast
    from pipeline.main import build_pipeline, load_extrinsics
    from pipeline.capture import D435Capturer
    from pipeline.segmenter import SAM2Segmenter
    from pipeline.pc_extractor import PointCloudExtractor
    from pipeline.grasp_inference import GraspGenInference
    from pipeline.frame_adapter import FrameAdapter

    print("─── load components ──────────────────────────────────────")
    t0 = time.time()
    cap = D435Capturer()
    seg = SAM2Segmenter()
    extractor = PointCloudExtractor(num_points=2048)
    gi = GraspGenInference(num_grasps=200, return_topk=100, score_threshold=0.8)
    fa = FrameAdapter.from_yaml(str(REPO / "config" / "fr3_4f_hand_offset.yaml"))
    T_cam_to_base = load_extrinsics()
    print(f"loaded in {time.time()-t0:.2f}s")
    print(f"T_cam_to_base =\n{np.array_str(T_cam_to_base, precision=4, suppress_small=True)}")

    print("\n─── capture D435 frame ────────────────────────────────────")
    rgb, depth, K = cap.get_frame()
    cap.close()
    H, W = rgb.shape[:2]
    pt = tuple(args.point) if args.point else (W // 2, H // 2)
    print(f"rgb={rgb.shape}, depth range=[{depth[depth>0].min():.3f}, {depth.max():.3f}] m, prompt point={pt}")

    print("\n─── SAM2 segment ──────────────────────────────────────────")
    mask = seg.segment_by_point(rgb, pt)
    n_mask = int(mask.sum())
    print(f"mask coverage = {mask.mean()*100:.2f}% ({n_mask} px)")
    if n_mask < 100:
        print("WARN: mask too small, segmentation may have failed")

    print("\n─── extract object PC (base_link frame) ───────────────────")
    pc = extractor.extract(mask, depth, K, T_cam_to_base)
    print(f"object PC: {pc.shape[0]} pts")
    print(f"  centroid (base_link): {pc.mean(axis=0).round(4).tolist()} m")
    print(f"  bbox z range:          [{pc[:,2].min():.3f}, {pc[:,2].max():.3f}] m  "
          f"(table surface should be ≈ 0)")

    print("\n─── GraspGen inference ────────────────────────────────────")
    pc_centered = pc - pc.mean(axis=0, keepdims=True)
    grasps_r, scores = gi.predict(pc_centered)
    if len(grasps_r) == 0:
        print("FAIL: 0 grasps above threshold 0.8")
        return
    grasps_r[:, :3, 3] += pc.mean(axis=0)   # restore base_link translation
    print(f"{len(grasps_r)} grasps in [{scores.min():.3f}, {scores.max():.3f}]")

    print("\n─── apply FrameAdapter (Robotiq TCP → FR3 flange) ─────────")
    grasps_f = fa.transform(grasps_r)

    K_print = min(args.topk, len(grasps_f))
    print(f"\n═══ TOP-{K_print} FR3 FLANGE POSES (base_link frame) ═════════")
    for i in range(K_print):
        T = grasps_f[i].astype(np.float64)
        pos = T[:3, 3]
        R = T[:3, :3]
        q = R_to_quat_xyzw(R)
        rpy = R_to_rpy(R)

        print(f"\n#{i+1}  score = {scores[i]:.4f}")
        print(f"  position xyz   [m]   = [{pos[0]: .4f}, {pos[1]: .4f}, {pos[2]: .4f}]")
        print(f"  quaternion xyzw     = [{q[0]: .4f}, {q[1]: .4f}, {q[2]: .4f}, {q[3]: .4f}]")
        print(f"  euler RPY      [rad] = [{rpy[0]: .4f}, {rpy[1]: .4f}, {rpy[2]: .4f}]")
        print(f"  euler RPY      [deg] = [{np.degrees(rpy[0]): .2f}, {np.degrees(rpy[1]): .2f}, {np.degrees(rpy[2]): .2f}]")
        print(f"  approach axis (+Z)  = [{R[0,2]: .4f}, {R[1,2]: .4f}, {R[2,2]: .4f}]")
        print(f"  4×4 matrix:")
        for row in T:
            print("    [" + ", ".join(f"{v: .4f}" for v in row) + "]")

    # save for later use by motion stack
    out = REPO / "docs" / "captures" / "last_grasp.npz"
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(out,
             grasps_flange=grasps_f,
             scores=scores,
             T_cam_to_base=T_cam_to_base,
             pc=pc,
             rgb=rgb)
    print(f"\nsaved top-{len(grasps_f)} grasps + capture to {out}")

    print("\n─── note on '7축 좌표' (joint angles q1..q7) ──────────────")
    print("Cartesian flange pose 위 출력 = FR3 motion commander가 받는 입력.")
    print("실제 q1..q7 (joint space) 은 IK 가 풀어줘야 함:")
    print("  - franka_ros2 + MoveIt2: PoseStamped 보내면 자동으로 IK + plan")
    print("  - libfranka 직접: pinocchio / KDL 로 IK 후 control loop")
    print("이 파이프라인은 IK 미포함 — Cartesian pose 까지만 책임.")


if __name__ == "__main__":
    main()
