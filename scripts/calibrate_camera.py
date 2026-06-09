"""D435 + ArUco로 T_cam_to_base 계산 후 터미널에만 출력.

전제: 카메라가 정적 마운트 (eye-to-hand). 마커는 base frame 의 알려진 위치에
놓여있고, 마커 frame 의 축이 base frame 축과 정렬되어 있음.

기본 설정:
  - 마커: DICT_5X5_100, ID=0, 변 200mm (generate_aruco_marker.py 와 동일)
  - 마커 위치: base frame 에서 (x=0.5, y=0, z=0) 가정 (CLI 로 변경 가능)
  - 마커 축: 마커 정면을 카메라 향해 두고, 마커 +X 가 base +X, +Y 가 base +Y,
            +Z 는 마커 면에서 카메라 쪽 (이 경우 base 의 +Z 와 일치하지 않을
            수 있음 — base 가 +Z 위로 향하면 마커는 평평하게 놓이고 +Z=base +Z)

수학:
  solvePnP 결과 = T_marker_to_cam (marker frame 의 점 → cam frame 의 점)
  T_marker_to_base 는 사용자 지정 (마커가 base 에서 어디 있는지)
  → T_cam_to_base = T_marker_to_base @ inv(T_marker_to_cam)

사용 흐름:
  1. ArUco 마커 인쇄 (generate_aruco_marker.py)
  2. 카메라 + 로봇 launch 종료 (D435 점유 충돌 방지)
       pkill -f realsense2_camera_node
  3. 마커를 (x=0.5, y=0, z=0) 같은 알려진 위치에 평평히 부착
       → base frame 축 (X=정면, Y=좌측, Z=위) 과 정렬되도록 회전
  4. python scripts/calibrate_camera.py
  5. 출력된 4×4 / yaml 블록을 config/cam_to_base.yaml 에 수동 반영

옵션:
  --marker-size  변 길이 [m] (default 0.20)
  --marker-x/y/z 마커 중심의 base frame 좌표 [m] (default 0.5, 0, 0)
  --marker-roll/pitch/yaw  마커 → base 축 회전 [rad] (default 0,0,0)
  --marker-id    ID (default 0)
  --samples      평균 낼 샘플 수 (default 30)
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parent.parent


def euler_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """RPY (XYZ intrinsic) → 3x3 R."""
    cr, sr = np.cos(roll),  np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw),   np.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def average_quaternions(quats: np.ndarray) -> np.ndarray:
    """N×4 quaternion (xyzw) 평균. Markley et al. method (eigen of M)."""
    # ensure same hemisphere
    q0 = quats[0]
    aligned = np.where(np.einsum("ij,j->i", quats, q0)[:, None] < 0,
                       -quats, quats)
    M = aligned.T @ aligned / len(aligned)
    eigval, eigvec = np.linalg.eigh(M)
    return eigvec[:, -1]


def quat_xyzw_to_R(q):
    x, y, z, w = q
    n = x*x + y*y + z*z + w*w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s*(y*y + z*z), s*(x*y - z*w),     s*(x*z + y*w)],
        [s*(x*y + z*w),     1 - s*(x*x + z*z), s*(y*z - x*w)],
        [s*(x*z - y*w),     s*(y*z + x*w),     1 - s*(x*x + y*y)],
    ])


def R_to_quat_xyzw(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        return np.array([
            (R[2, 1] - R[1, 2]) / s,
            (R[0, 2] - R[2, 0]) / s,
            (R[1, 0] - R[0, 1]) / s,
            0.25 * s,
        ])
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return np.array([0.25 * s, (R[0, 1] + R[1, 0]) / s,
                         (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s])
    if R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return np.array([(R[0, 1] + R[1, 0]) / s, 0.25 * s,
                         (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s])
    s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return np.array([(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s,
                     0.25 * s, (R[1, 0] - R[0, 1]) / s])


def detect_marker_pose(rgb: np.ndarray, K: np.ndarray, dist: np.ndarray,
                       marker_size: float, marker_id: int,
                       aruco_dict) -> tuple[np.ndarray, np.ndarray] | None:
    """검출된 마커 ID 의 (rvec, tvec) 반환 — solvePnP 결과 = T_marker_to_cam."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    try:
        # OpenCV 4.7+
        params = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        corners, ids, _ = detector.detectMarkers(gray)
    except AttributeError:
        # OpenCV 4.5/4.6
        params = cv2.aruco.DetectorParameters_create()
        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict,
                                                  parameters=params)
    if ids is None or len(ids) == 0:
        return None

    target_corner = None
    for i, mid in enumerate(ids.flatten()):
        if int(mid) == marker_id:
            target_corner = corners[i][0]  # (4,2) image coords
            break
    if target_corner is None:
        return None

    # marker frame: corners at z=0, ordered TL→TR→BR→BL
    h = marker_size / 2.0
    obj_pts = np.array([
        [-h,  h, 0.0],
        [ h,  h, 0.0],
        [ h, -h, 0.0],
        [-h, -h, 0.0],
    ], dtype=np.float32)
    img_pts = target_corner.astype(np.float32)

    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    return rvec.reshape(3), tvec.reshape(3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--marker-size", type=float, default=0.20,
                    help="marker 변 길이 [m] (인쇄한 실제 크기)")
    ap.add_argument("--marker-id", type=int, default=0)
    ap.add_argument("--marker-dict", type=str, default="DICT_4X4_50",
                    help="ArUco dictionary name (default DICT_4X4_50)")
    ap.add_argument("--marker-x", type=float, default=0.5,
                    help="마커 중심의 base frame x [m]")
    ap.add_argument("--marker-y", type=float, default=0.0)
    ap.add_argument("--marker-z", type=float, default=0.0)
    ap.add_argument("--marker-roll", type=float, default=0.0,
                    help="마커→base 회전 roll [rad] (default 0 = axis aligned)")
    ap.add_argument("--marker-pitch", type=float, default=0.0)
    ap.add_argument("--marker-yaw", type=float, default=0.0)
    ap.add_argument("--samples", type=int, default=30,
                    help="평균 낼 detection 샘플 수")
    ap.add_argument("--show", action="store_true",
                    help="검출된 마커 시각화 윈도우 (확인용)")
    args = ap.parse_args()

    # ── D435 캡처 ────────────────────────────────────────────────────
    print("[calib] D435 시작...")
    sys.path.insert(0, str(REPO))
    from pipeline.capture import D435Capturer
    try:
        cap = D435Capturer()
    except RuntimeError as e:
        print(f"[calib] FAIL D435 open: {e}")
        print(f"        realsense2_camera_node 가 D435 잡고 있을 수 있음.")
        print(f"        먼저 'pkill -f realsense2_camera_node' 실행 후 재시도.")
        return 1

    # ── ArUco 검출 + 평균 ────────────────────────────────────────────
    dict_id = getattr(cv2.aruco, args.marker_dict, None)
    if dict_id is None:
        print(f"[calib] FAIL: 알 수 없는 dict '{args.marker_dict}'")
        return 1
    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
    print(f"[calib] dict={args.marker_dict}, id={args.marker_id}")
    dist = np.zeros(5, dtype=np.float64)  # D435 에서 distortion 무시 OK

    print(f"[calib] {args.samples}개 sample 검출 중 (마커 ID={args.marker_id}, "
          f"변={args.marker_size}m)...")

    Rs: list[np.ndarray] = []
    ts: list[np.ndarray] = []
    seen = 0
    miss = 0
    t_start = time.time()
    while seen < args.samples:
        rgb, _, K = cap.get_frame()
        result = detect_marker_pose(rgb, K, dist,
                                    args.marker_size, args.marker_id,
                                    aruco_dict)
        if result is None:
            miss += 1
            if args.show:
                cv2.imshow("calib", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                cv2.waitKey(30)
            if miss > args.samples * 5:
                print(f"[calib] 검출 실패 너무 많음 (miss={miss}). 중단.")
                cap.close()
                cv2.destroyAllWindows()
                return 1
            continue
        rvec, tvec = result
        R, _ = cv2.Rodrigues(rvec)
        Rs.append(R)
        ts.append(tvec)
        seen += 1

        if args.show:
            disp = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).copy()
            try:
                cv2.drawFrameAxes(disp, K, dist, rvec, tvec,
                                  args.marker_size * 0.5)
            except AttributeError:
                cv2.aruco.drawAxis(disp, K, dist, rvec, tvec,
                                   args.marker_size * 0.5)
            cv2.putText(disp, f"sample {seen}/{args.samples}",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 0), 2)
            cv2.imshow("calib", disp)
            cv2.waitKey(30)

        if seen % 5 == 0:
            print(f"  {seen}/{args.samples}  (miss={miss})")

    cap.close()
    if args.show:
        cv2.destroyAllWindows()

    elapsed = time.time() - t_start
    print(f"[calib] 검출 완료: {seen}개 / 실패 {miss}개 / {elapsed:.1f}s")

    # ── rotation/translation 평균 ────────────────────────────────────
    Rs_np = np.array(Rs)
    ts_np = np.array(ts)
    quats = np.array([R_to_quat_xyzw(R) for R in Rs])
    q_mean = average_quaternions(quats)
    R_marker_to_cam = quat_xyzw_to_R(q_mean)
    t_marker_to_cam = ts_np.mean(axis=0)

    T_marker_to_cam = np.eye(4)
    T_marker_to_cam[:3, :3] = R_marker_to_cam
    T_marker_to_cam[:3, 3] = t_marker_to_cam

    # std 로 노이즈 측정
    t_std = ts_np.std(axis=0)
    print(f"[calib] translation std (m): "
          f"x={t_std[0]:.4f}, y={t_std[1]:.4f}, z={t_std[2]:.4f}")
    if t_std.max() > 0.005:
        print(f"  ⚠ 표준편차 5mm 초과 — 마커 흔들림 또는 카메라 진동 의심")

    # ── T_marker_to_base 구성 ────────────────────────────────────────
    T_marker_to_base = np.eye(4)
    T_marker_to_base[:3, :3] = euler_to_R(
        args.marker_roll, args.marker_pitch, args.marker_yaw)
    T_marker_to_base[:3, 3] = [args.marker_x, args.marker_y, args.marker_z]

    # ── 최종: T_cam_to_base = T_marker_to_base @ inv(T_marker_to_cam) ──
    T_cam_to_base = T_marker_to_base @ np.linalg.inv(T_marker_to_cam)

    print()
    print("=" * 60)
    print("  T_cam_to_base (4×4):")
    for row in T_cam_to_base:
        print("    " + "  ".join(f"{v:+10.6f}" for v in row))
    cam_in_base = T_cam_to_base[:3, 3]
    print(f"\n  카메라 원점 in base = ({cam_in_base[0]:+.3f}, "
          f"{cam_in_base[1]:+.3f}, {cam_in_base[2]:+.3f})  [m]")
    cam_z_in_base = T_cam_to_base[:3, 2]
    print(f"  카메라 +Z (광축) → base 방향 = ({cam_z_in_base[0]:+.3f}, "
          f"{cam_z_in_base[1]:+.3f}, {cam_z_in_base[2]:+.3f})")
    print("=" * 60)

    print("\n[측정 가정 / 입력 파라미터]")
    print(f"  dict={args.marker_dict}  marker_id={args.marker_id}  "
          f"변장={args.marker_size} m  samples={args.samples}")
    print(f"  마커 중심 in base (m): "
          f"x={args.marker_x}, y={args.marker_y}, z={args.marker_z}")
    print(f"  마커→base rpy (rad): "
          f"roll={args.marker_roll}, pitch={args.marker_pitch}, "
          f"yaw={args.marker_yaw}")
    print(f"  translation std (m): "
          f"x={t_std[0]:.4f}, y={t_std[1]:.4f}, z={t_std[2]:.4f}")

    rows = T_cam_to_base.tolist()
    yaml_text = (
        "# ArUco calibration (터미널 출력 복사 — "
        "scripts/calibrate_camera.py)\n"
        f"# marker_id={args.marker_id}, size={args.marker_size}m, "
        f"samples={args.samples}\n"
        f"# marker pose in base = "
        f"({args.marker_x}, {args.marker_y}, {args.marker_z})  rpy="
        f"({args.marker_roll}, {args.marker_pitch}, {args.marker_yaw})\n"
        f"# detection std (m): x={t_std[0]:.4f}, y={t_std[1]:.4f}, "
        f"z={t_std[2]:.4f}\n"
        "T_cam_to_base:\n"
    )
    for row in rows:
        yaml_text += "  - [" + ", ".join(f"{v:.10f}" for v in row) + "]\n"

    print("\n[config/cam_to_base.yaml 에 붙여넣기용]")
    print(yaml_text.rstrip())

    print(
        "\n[calib] yaml 파일은 수정하지 않음. "
        "원하면 위 블록을 config/cam_to_base.yaml 에 반영한 뒤 "
        "python scripts/grasp_gui.py --ros-camera 등으로 확인하세요."
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
