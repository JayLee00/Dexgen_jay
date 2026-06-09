# Phase 3 verification results

Run at: 2026-04-28 21:35:28

## 1. GraspGen sample-PC inference

- sample: `1740787710_319213.json`
- grasps: **100**, score range [0.847, 0.943]
- inference time: **0.344s** (threshold=0.8, num_grasps=200, topk=100)
- saved to `docs/captures/graspgen_sample`

## 2. D435 capture + SAM2 + GraspGen + FrameAdapter

- RGB: [480, 640, 3], prompt point: [320, 240]
- depth range: [0.6240000128746033, 3.508000135421753] m
- intrinsics K: fx=614.7, fy=614.9, cx=318.9, cy=240.1
- SAM2 mask coverage: 1.54% (valid-depth pixels in mask: 4634)
- object PC: 2048 pts, centroid (cam frame) [0.005499999970197678, -0.05009999871253967, 0.7980999946594238]
- GraspGen: **40** grasps in 0.034s, score [0.803, 0.886]
- saved to `docs/captures/d435`

> NOTE: T_cam_to_base = identity (no hand-eye calibration loaded).
> Grasps are therefore in the **camera frame**, not base_link.
> Replace with calibrated extrinsics in `config/cam_to_base.yaml`
> before deploying to FR3.

## 3. FrameAdapter sanity check

- input: `docs/captures/d435/grasps_flange.npy` (40 flange poses)
- valid homogeneous bottom row: **True**
- rotation det≈1: **True** (min=1.0000, max=1.0000)
- |translation|: [0.539, 1.097] m, mean 0.834 m
- within FR3 reach window [0.1, 0.855] m: **40.0%**

> NOTE: workspace check meaningful only when grasps are in base_link frame. Without hand-eye calibration the magnitudes reflect the camera-frame distance to the object, not robot reach.

