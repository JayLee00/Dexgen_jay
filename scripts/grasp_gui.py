"""Simple D435 GUI: 마스킹 → SAM2 → GraspGen → EE pose 1개 출력 → /grasp_targets 전송.

Flow:
  마우스 클릭(점) 또는 드래그(박스) → r 키 누름
  → SAM2 mask + GraspGen 추론
  → top-1 EE pose 검증 (reach 안 / 테이블 위 / top-down 접근)
  → 유효: 좌표 출력 + 전송 + "전송 완료"
  → 무효: "생성 불가" 출력, 전송 안 함

키:
  마우스 클릭   = 점 prompt
  마우스 드래그 = 박스 prompt
  p / b         = 모드 토글
  d             = 클릭 픽셀의 depth + cam/base/world 좌표 즉시 출력 (진단용)
  r             = grasp 추론 + 전송
  c             = clear
  q / ESC       = 종료

Debug flags:
  --no-validate    : reach/z/approach 필터 무시, 모든 grasp 전송 (디버깅용)
  --debug-render   : r 누를 때마다 open3d 3D viewer 띄움 (PC + grasp poses,
                     validity 별 색상). 창 닫으면 publish 진행.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))

# 검증 기준 — FR3 base 가 world 대비 45° tilt 마운트라 게이트는 world 좌표계 기준.
# (FR3 의 reach / joint limit 는 MoveIt 의 IK 가 알아서 거름 — 여기선 perception-level 만.)
MAX_REACH = 0.855          # FR3 base origin 거리 [m] — frame 무관 (norm)
MIN_WORLD_Z = 0.0          # 테이블 평면 (world z=0) 위 강제. 그 이하 = 테이블 박힘
MAX_APPROACH_WORLD_Z = -0.766  # = -cos(40°). 수직(-z)에서 40° 이내 = top-down 허용

# FR3 물리적 mount: 45° 기울어 있음 (cam_to_base.yaml 주석 참고)
# T_world_base: t=(0.066, -0.122, 0.099), R = R_x(+45°)
# 이 값으로 base 좌표계에서 실제 테이블 평면 (world z=0) 위치 계산.
WORLD_BASE_T = np.array([0.066, -0.122, 0.099], dtype=np.float64)
WORLD_BASE_RX_DEG = 45.0


def _T_world_base() -> np.ndarray:
    """world → base_link 변환 (4×4)."""
    th = np.deg2rad(WORLD_BASE_RX_DEG)
    c, s = np.cos(th), np.sin(th)
    R = np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=np.float64)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = WORLD_BASE_T
    return T


def R_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    m = R
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        return np.array([(m[2,1]-m[1,2])/s, (m[0,2]-m[2,0])/s, (m[1,0]-m[0,1])/s, 0.25*s])
    if (m[0,0] > m[1,1]) and (m[0,0] > m[2,2]):
        s = np.sqrt(1.0 + m[0,0] - m[1,1] - m[2,2]) * 2
        return np.array([0.25*s, (m[0,1]+m[1,0])/s, (m[0,2]+m[2,0])/s, (m[2,1]-m[1,2])/s])
    if m[1,1] > m[2,2]:
        s = np.sqrt(1.0 + m[1,1] - m[0,0] - m[2,2]) * 2
        return np.array([(m[0,1]+m[1,0])/s, 0.25*s, (m[1,2]+m[2,1])/s, (m[0,2]-m[2,0])/s])
    s = np.sqrt(1.0 + m[2,2] - m[0,0] - m[1,1]) * 2
    return np.array([(m[0,2]+m[2,0])/s, (m[1,2]+m[2,1])/s, 0.25*s, (m[1,0]-m[0,1])/s])


def _pose_in_world(T_base: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """grasp pose (base frame) → (position_world, z_axis_world)."""
    T_w_b = _T_world_base()
    pos_b = T_base[:3, 3].astype(np.float64)
    pos_w = T_w_b[:3, :3] @ pos_b + T_w_b[:3, 3]
    z_axis_w = T_w_b[:3, :3] @ T_base[:3, 2].astype(np.float64)
    return pos_w, z_axis_w


def validate_pose(T: np.ndarray) -> tuple[bool, str]:
    """단일 grasp pose 가 실행 가능한지 검증 (world 좌표계 기준)."""
    x, y, z = float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
    r = (x*x + y*y + z*z) ** 0.5
    if r > MAX_REACH:
        return False, f"reach 초과 (r={r:.3f} > {MAX_REACH})"
    pos_w, z_axis_w = _pose_in_world(T)
    if pos_w[2] < MIN_WORLD_Z:
        return False, (f"world z 너무 낮음 (z_world={pos_w[2]:.3f} "
                       f"< {MIN_WORLD_Z}, 테이블 박힘)")
    if z_axis_w[2] > MAX_APPROACH_WORLD_Z:
        return False, (f"top-down 아님 (gripper +Z 의 world z={z_axis_w[2]:.2f}, "
                       f"수직이려면 < {MAX_APPROACH_WORLD_Z})")
    return True, "OK"


def diagnose_pixel(u: int, v: int,
                   depth: np.ndarray,
                   K: np.ndarray,
                   T_cam_to_base: np.ndarray) -> None:
    """클릭 픽셀의 depth + cam/base/world 좌표 즉시 출력. mask/inference 없음."""
    H, W = depth.shape
    if not (0 <= u < W and 0 <= v < H):
        print(f"[diag] pixel ({u},{v}) out of range (image={W}x{H})")
        return
    z = float(depth[v, u])
    if z <= 0 or not np.isfinite(z):
        # 주변 5x5 평균으로 fallback
        u0, u1 = max(0, u-2), min(W, u+3)
        v0, v1 = max(0, v-2), min(H, v+3)
        patch = depth[v0:v1, u0:u1]
        valid = patch[(patch > 0) & np.isfinite(patch)]
        if valid.size == 0:
            print(f"[diag] pixel ({u},{v}) 및 주변 5x5 모두 invalid depth")
            return
        z = float(valid.mean())
        print(f"[diag] pixel ({u},{v}) raw=invalid → 5x5 평균={z:.3f} m 사용")
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    x_cam = (u - cx) * z / fx
    y_cam = (v - cy) * z / fy
    p_cam_h = np.array([x_cam, y_cam, z, 1.0], dtype=np.float64)
    p_base = (T_cam_to_base.astype(np.float64) @ p_cam_h)[:3]
    T_w_b = _T_world_base()
    p_world = (T_w_b @ np.array([p_base[0], p_base[1], p_base[2], 1.0]))[:3]
    print(f"[diag] pixel ({u},{v}) | depth={z:.3f} m | "
          f"K={{fx={fx:.1f},fy={fy:.1f},cx={cx:.1f},cy={cy:.1f}}}")
    print(f"       cam   xyz=({x_cam:+.3f}, {y_cam:+.3f}, {z:+.3f})")
    print(f"       base  xyz=({p_base[0]:+.3f}, {p_base[1]:+.3f}, {p_base[2]:+.3f})")
    print(f"       world xyz=({p_world[0]:+.3f}, {p_world[1]:+.3f}, {p_world[2]:+.3f})")


def classify_pose(T: np.ndarray) -> list[str]:
    """validate_pose 와 동일한 게이트, 통과/실패 사유 모두 반환 (debug viz 용)."""
    x, y, z = float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
    fails: list[str] = []
    if (x*x + y*y + z*z) ** 0.5 > MAX_REACH:
        fails.append("reach")
    pos_w, z_axis_w = _pose_in_world(T)
    if pos_w[2] < MIN_WORLD_Z:
        fails.append("table")
    if z_axis_w[2] > MAX_APPROACH_WORLD_Z:
        fails.append("approach")
    return fails


def render_debug_view(pc_base: np.ndarray,
                      grasps_f: np.ndarray,
                      scores: np.ndarray,
                      click_xy: tuple[int, int] | None = None,
                      T_cam_to_base: np.ndarray | None = None) -> None:
    """open3d viewer: object PC + grasp poses (validity 별 색상) + 기준 좌표계.

    색상 (world 좌표계 기준 게이트):
      green  = valid (모든 게이트 통과)
      orange = world z 박힘 (z_world < MIN_WORLD_Z, 테이블 아래)
      yellow = approach world z 위반 (top-down 아님)
      red    = reach 초과 (base origin 거리)
      복합 fail 은 red > orange > yellow 우선순위.
    """
    import open3d as o3d  # local import — D435 GUI 만 돌릴 때 부담 없게

    geos: list = []

    # object PC (gray)
    if len(pc_base) > 0:
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(pc_base.astype(np.float64))
        pcd.paint_uniform_color([0.5, 0.5, 0.5])
        geos.append(pcd)

    # base origin frame (큰 RGB 좌표계, FR3 base_link)
    geos.append(o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.15))

    # world frame (중력 정렬, R_x(-45°) 적용된 채로 base 안에 표시)
    T_w_b = _T_world_base()
    T_b_from_w = np.linalg.inv(T_w_b)
    world_axes = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.10)
    world_axes.transform(T_b_from_w)
    geos.append(world_axes)

    # 카메라 위치 (base 좌표계, T_cam_to_base 직접 사용)
    if T_cam_to_base is not None:
        cam_axes = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.08)
        cam_axes.transform(T_cam_to_base.astype(np.float64))
        geos.append(cam_axes)
        cam_sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.018, resolution=10)
        cam_sphere.paint_uniform_color([0.0, 0.7, 0.9])  # cyan
        cam_sphere.translate(T_cam_to_base[:3, 3].astype(np.float64))
        geos.append(cam_sphere)

    # 실제 테이블 평면 (world z=0) 을 base 좌표계로 변환해서 그림
    # FR3 가 world x 축 기준 +45° mount 라 base 안에선 기울어진 평면으로 보임
    # workspace 영역: world (0, ±0.5) ~ (1, ±0.5) m 사각형
    table_world = np.array([[0.0, -0.5, 0.0], [1.0, -0.5, 0.0],
                            [1.0,  0.5, 0.0], [0.0,  0.5, 0.0]], dtype=np.float64)
    table_base = (T_b_from_w[:3, :3] @ table_world.T).T + T_b_from_w[:3, 3]
    table_lines = [[0, 1], [1, 2], [2, 3], [3, 0], [0, 2], [1, 3]]
    table = o3d.geometry.LineSet()
    table.points = o3d.utility.Vector3dVector(table_base)
    table.lines = o3d.utility.Vector2iVector(table_lines)
    table.colors = o3d.utility.Vector3dVector([[0.3, 0.3, 0.3]] * len(table_lines))
    geos.append(table)

    # base 의 z=0 평면 (참고용 — FR3 base 위치/45° tilt 시각화. 게이트 기준은 흰 평면)
    base_z0 = np.array([[-0.5, -0.5, 0], [0.5, -0.5, 0],
                        [0.5, 0.5, 0], [-0.5, 0.5, 0]], dtype=np.float64)
    base_lines = [[0, 1], [1, 2], [2, 3], [3, 0]]
    base_z0_set = o3d.geometry.LineSet()
    base_z0_set.points = o3d.utility.Vector3dVector(base_z0)
    base_z0_set.lines = o3d.utility.Vector2iVector(base_lines)
    base_z0_set.colors = o3d.utility.Vector3dVector([[0.7, 0.5, 0.5]] * len(base_lines))
    geos.append(base_z0_set)

    # FR3 reach sphere (wireframe at MAX_REACH)
    reach_mesh = o3d.geometry.TriangleMesh.create_sphere(radius=MAX_REACH, resolution=16)
    reach_wire = o3d.geometry.LineSet.create_from_triangle_mesh(reach_mesh)
    reach_wire.paint_uniform_color([0.7, 0.7, 0.9])
    geos.append(reach_wire)

    color_map = {
        "valid":    [0.0, 0.8, 0.0],
        "approach": [0.95, 0.85, 0.0],
        "table":    [0.95, 0.5, 0.0],
        "reach":    [0.9, 0.0, 0.0],
    }

    counts = {"valid": 0, "approach": 0, "table": 0, "reach": 0}
    for T in grasps_f:
        fails = classify_pose(T)
        if not fails:
            tag = "valid"
        elif "reach" in fails:
            tag = "reach"
        elif "table" in fails:
            tag = "table"
        else:
            tag = "approach"
        counts[tag] += 1
        col = color_map[tag]

        cf = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.04)
        cf.transform(T.astype(np.float64))
        geos.append(cf)

        sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.012, resolution=8)
        sphere.paint_uniform_color(col)
        sphere.translate(T[:3, 3].astype(np.float64))
        geos.append(sphere)

    title = (f"debug viewer — total={len(grasps_f)} | "
             f"valid={counts['valid']} approach={counts['approach']} "
             f"table={counts['table']} reach={counts['reach']}")
    if click_xy is not None:
        title += f" | click=({click_xy[0]},{click_xy[1]})"
    print(f"[debug] {title}")
    print("[debug] viewer 창 닫으면 publish 계속 진행 (창 안에서 마우스 드래그=회전, 휠=zoom)")
    o3d.visualization.draw_geometries(geos, window_name=title)


def save_world_snapshot(pc_base: np.ndarray,
                        grasps_f: np.ndarray,
                        scores: np.ndarray,
                        click_xy: tuple[int, int] | None,
                        save_dir: Path,
                        T_cam_to_base: np.ndarray | None = None) -> None:
    """world 좌표계로 변환해서 PNG + JSON 저장 (매 r 키마다 호출).

    PNG: o3d offscreen render — 객체 PC, grasp poses, world 축, base 축 (기울어진 채),
         테이블 평면 (world z=0), 객체 centroid (마젠타 sphere) 표시.
    JSON: timestamp / click 좌표 / 객체 centroid (world & base) / top-1 grasp world pose / score.
    """
    import open3d as o3d  # local import

    save_dir.mkdir(parents=True, exist_ok=True)
    T_w_b = _T_world_base()

    # PC: base → world
    if len(pc_base) > 0:
        pc_world = (T_w_b[:3, :3] @ pc_base.astype(np.float64).T).T + T_w_b[:3, 3]
    else:
        pc_world = np.zeros((0, 3), dtype=np.float64)

    geos: list = []

    if len(pc_world) > 0:
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(pc_world)
        pcd.paint_uniform_color([0.5, 0.5, 0.5])
        geos.append(pcd)

    # world origin (큰 RGB 축, 중력 정렬)
    geos.append(o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.15))

    # FR3 base origin (45° 기울어진 채로 world 안에 표시)
    base_axes = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.10)
    base_axes.transform(T_w_b)
    geos.append(base_axes)

    # 카메라 위치 (world 좌표계, T_world_cam = T_world_base @ T_cam_to_base)
    if T_cam_to_base is not None:
        T_w_cam = T_w_b @ T_cam_to_base.astype(np.float64)
        cam_axes = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.10)
        cam_axes.transform(T_w_cam)
        geos.append(cam_axes)
        cam_sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.022, resolution=12)
        cam_sphere.paint_uniform_color([0.0, 0.7, 0.9])  # cyan
        cam_sphere.translate(T_w_cam[:3, 3])
        geos.append(cam_sphere)
        # 카메라 → 객체 centroid 직선 (광축 일치 여부 시각 확인)
        if len(pc_world) > 0:
            ray = o3d.geometry.LineSet()
            ray.points = o3d.utility.Vector3dVector(np.array([
                T_w_cam[:3, 3], pc_world.mean(axis=0)], dtype=np.float64))
            ray.lines = o3d.utility.Vector2iVector([[0, 1]])
            ray.colors = o3d.utility.Vector3dVector([[0.0, 0.7, 0.9]])
            geos.append(ray)

    # 테이블 평면 (world z=0, x: 0~1m, y: ±0.5m)
    table_pts = np.array([[0.0, -0.5, 0.0], [1.0, -0.5, 0.0],
                          [1.0,  0.5, 0.0], [0.0,  0.5, 0.0]], dtype=np.float64)
    lines = [[0, 1], [1, 2], [2, 3], [3, 0], [0, 2], [1, 3]]
    table = o3d.geometry.LineSet()
    table.points = o3d.utility.Vector3dVector(table_pts)
    table.lines = o3d.utility.Vector2iVector(lines)
    table.colors = o3d.utility.Vector3dVector([[0.3, 0.3, 0.3]] * len(lines))
    geos.append(table)

    # grasp poses (world 변환, 모두 초록 — validity 게이트는 base 기준이라 world 에선 의미 약함)
    for T in grasps_f:
        T_w = T_w_b @ T.astype(np.float64)
        cf = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.04)
        cf.transform(T_w)
        geos.append(cf)
        sp = o3d.geometry.TriangleMesh.create_sphere(radius=0.012, resolution=8)
        sp.paint_uniform_color([0.0, 0.8, 0.0])
        sp.translate(T_w[:3, 3])
        geos.append(sp)

    # 객체 centroid (마젠타, 강조)
    if len(pc_world) > 0:
        centroid_w = pc_world.mean(axis=0)
        sp_c = o3d.geometry.TriangleMesh.create_sphere(radius=0.022, resolution=12)
        sp_c.paint_uniform_color([1.0, 0.0, 1.0])
        sp_c.translate(centroid_w)
        geos.append(sp_c)
    else:
        centroid_w = np.zeros(3)

    # offscreen 렌더 → PNG
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    click_str = f"_click{click_xy[0]}x{click_xy[1]}" if click_xy else ""
    png_path = save_dir / f"grasp_{ts}{click_str}.png"
    json_path = save_dir / f"grasp_{ts}{click_str}.json"

    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="snapshot", visible=False, width=1280, height=720)
    for g in geos:
        vis.add_geometry(g)
    opt = vis.get_render_option()
    opt.background_color = np.array([1.0, 1.0, 1.0])
    # 카메라 시점: world 기준, 살짝 위쪽에서 비스듬히
    ctr = vis.get_view_control()
    ctr.set_front([-0.5, -0.5, -0.5])
    ctr.set_up([0.0, 0.0, 1.0])
    ctr.set_lookat([0.5, 0.0, 0.0])
    ctr.set_zoom(0.7)
    vis.poll_events()
    vis.update_renderer()
    vis.capture_screen_image(str(png_path))
    vis.destroy_window()

    # JSON metadata
    payload: dict = {
        "timestamp": ts,
        "click_xy": list(click_xy) if click_xy else None,
        "n_grasps": int(len(grasps_f)),
        "object_centroid_world": centroid_w.tolist(),
        "object_centroid_base": pc_base.mean(axis=0).tolist() if len(pc_base) > 0 else None,
        "T_world_base": _T_world_base().tolist(),
    }
    if T_cam_to_base is not None:
        T_w_cam_full = _T_world_base() @ T_cam_to_base.astype(np.float64)
        payload["camera_position_world"] = T_w_cam_full[:3, 3].tolist()
        payload["camera_z_axis_world"] = T_w_cam_full[:3, 2].tolist()
        payload["T_cam_to_base"] = T_cam_to_base.tolist()
    if len(scores) > 0:
        top = int(np.argmax(scores))
        T_top_w = T_w_b @ grasps_f[top].astype(np.float64)
        payload["top_grasp_world_position"] = T_top_w[:3, 3].tolist()
        payload["top_grasp_world_z_axis"] = T_top_w[:3, 2].tolist()
        payload["top_grasp_score"] = float(scores[top])
    with open(json_path, "w") as f:
        json.dump(payload, f, indent=2)

    print(f"[snap] PNG  → {png_path}")
    print(f"[snap] JSON → {json_path}")
    print(f"[snap] 객체 centroid (world): "
          f"x={centroid_w[0]:+.3f} y={centroid_w[1]:+.3f} z={centroid_w[2]:+.3f} m")
    if T_cam_to_base is not None:
        T_w_cam_full = _T_world_base() @ T_cam_to_base.astype(np.float64)
        cp = T_w_cam_full[:3, 3]
        print(f"[snap] 카메라 위치 (world):   "
              f"x={cp[0]:+.3f} y={cp[1]:+.3f} z={cp[2]:+.3f} m")


class GuiState:
    def __init__(self):
        self.mode = "p"
        self.click_xy: Optional[tuple[int, int]] = None
        self.box_drag_start: Optional[tuple[int, int]] = None
        self.box_drag_end:   Optional[tuple[int, int]] = None
        self.box_xyxy: Optional[tuple[int, int, int, int]] = None
        self.is_dragging = False
        self.last_mask: Optional[np.ndarray] = None
        self.show_mask = False
        self.status = "ready"

    def clear(self):
        self.click_xy = None
        self.box_drag_start = None
        self.box_drag_end = None
        self.box_xyxy = None
        self.is_dragging = False
        self.last_mask = None
        self.show_mask = False


def make_mouse_cb(state: GuiState):
    def cb(event, x, y, flags, param):
        if state.mode == "p":
            if event == cv2.EVENT_LBUTTONDOWN:
                state.click_xy = (x, y)
                state.last_mask = None
                state.show_mask = False
        else:  # box
            if event == cv2.EVENT_LBUTTONDOWN:
                state.box_drag_start = (x, y)
                state.box_drag_end = (x, y)
                state.is_dragging = True
                state.last_mask = None
                state.show_mask = False
            elif event == cv2.EVENT_MOUSEMOVE and state.is_dragging:
                state.box_drag_end = (x, y)
            elif event == cv2.EVENT_LBUTTONUP and state.is_dragging:
                state.box_drag_end = (x, y)
                state.is_dragging = False
                if state.box_drag_start is not None:
                    x0, y0 = state.box_drag_start
                    x1, y1 = state.box_drag_end
                    state.box_xyxy = (min(x0, x1), min(y0, y1),
                                      max(x0, x1), max(y0, y1))
    return cb


def draw_overlay(frame: np.ndarray, state: GuiState) -> np.ndarray:
    out = frame.copy()
    H, W = out.shape[:2]
    if state.show_mask and state.last_mask is not None:
        red = np.zeros_like(out); red[..., 2] = 255
        m = state.last_mask
        out[m] = (out[m].astype(int) * 0.5 + red[m] * 0.5).clip(0, 255).astype(np.uint8)
    if state.mode == "p" and state.click_xy is not None:
        x, y = state.click_xy
        cv2.drawMarker(out, (x, y), (0, 255, 255), cv2.MARKER_STAR, 24, 2)
    if state.mode == "b":
        if state.is_dragging and state.box_drag_start and state.box_drag_end:
            cv2.rectangle(out, state.box_drag_start, state.box_drag_end, (0, 255, 255), 2)
        elif state.box_xyxy is not None:
            x0, y0, x1, y1 = state.box_xyxy
            cv2.rectangle(out, (x0, y0), (x1, y1), (0, 255, 255), 2)
    bar = np.zeros((30, W, 3), dtype=np.uint8)
    cv2.putText(bar, f"[{state.mode}] {state.status}",
                (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(bar, "p/b mode | r grasp | c clear | q quit",
                (W - 320, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1, cv2.LINE_AA)
    return np.vstack([out, bar])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--threshold", type=float, default=0.8)
    ap.add_argument("--num-grasps", type=int, default=200)
    ap.add_argument("--ros-camera", action="store_true",
                    help="realsense2_camera 토픽 구독 (RViz 와 D435 공유)")
    ap.add_argument("--ros-camera-ns", type=str, default="/front_cam/front")
    ap.add_argument("--no-validate", action="store_true",
                    help="reach/z/approach 필터 무시, 모든 grasp 전송 (디버깅용)")
    ap.add_argument("--debug-render", action="store_true",
                    help="r 누를 때마다 open3d viewer 띄움 (PC + grasp poses)")
    ap.add_argument("--save-snapshots", action="store_true",
                    help="r 누를 때마다 world 좌표계 PNG + JSON 저장")
    ap.add_argument("--save-dir", type=str,
                    default="docs/captures/grasp_check",
                    help="--save-snapshots 저장 디렉토리 (기본: docs/captures/grasp_check)")
    ap.add_argument("--world-x-offset", type=float, default=0.0,
                    help="publish 직전 grasp pose 의 world x 좌표에 더하는 보정 (m). "
                         "예: 0.10 = +x 방향 10cm, -0.10 = -x 방향 10cm. 기본 0.0")
    args = ap.parse_args()

    print("[gui] loading SAM2 + GraspGen...")
    t0 = time.time()
    from pipeline.segmenter import SAM2Segmenter
    from pipeline.pc_extractor import PointCloudExtractor
    from pipeline.grasp_inference import GraspGenInference
    from pipeline.frame_adapter import FrameAdapter
    from pipeline.main import load_extrinsics

    seg = SAM2Segmenter()
    extractor = PointCloudExtractor(num_points=2048)
    gi = GraspGenInference(num_grasps=args.num_grasps,
                           return_topk=100,
                           score_threshold=args.threshold)
    fa = FrameAdapter.from_yaml(str(REPO / "config" / "fr3_4f_hand_offset.yaml"))
    T_cam_to_base = load_extrinsics()
    print(f"[gui] loaded in {time.time()-t0:.2f}s")

    # ROS init
    import rclpy
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
    from rclpy.node import Node as RclpyNode
    from geometry_msgs.msg import Pose, PoseArray
    rclpy.init()

    class _Node(RclpyNode):
        def __init__(self):
            super().__init__("grasp_gui")
            qos = QoSProfile(depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
            self.pub = self.create_publisher(PoseArray, "/grasp_targets", qos)
    pub_node = _Node()
    print("[gui] /grasp_targets publisher ready (frame=fr3_link0)")

    # Camera
    if args.ros_camera:
        from pipeline.capture_ros import RosCameraCapturer
        print(f"[gui] camera = ROS topics under {args.ros_camera_ns}")
        try:
            cap = RosCameraCapturer(pub_node, ns=args.ros_camera_ns)
        except TimeoutError as e:
            print(f"[gui] FAIL: {e}"); return
    else:
        from pipeline.capture import D435Capturer
        print("[gui] camera = D435 direct")
        cap = D435Capturer()

    state = GuiState()
    win = "GraspGen + SAM2"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, make_mouse_cb(state))

    try:
        while True:
            rgb, depth, K = cap.get_frame()
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            cv2.imshow(win, draw_overlay(bgr, state))
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break
            elif key == ord("p"):
                state.mode = "p"; state.status = "point mode"
            elif key == ord("b"):
                state.mode = "b"; state.status = "box mode"
            elif key == ord("c"):
                state.clear(); state.status = "cleared"
            elif key == ord("d"):
                if state.click_xy is None:
                    state.status = "먼저 점 클릭"; continue
                diagnose_pixel(state.click_xy[0], state.click_xy[1],
                               depth, K, T_cam_to_base)
                state.status = "depth diagnosed (콘솔 확인)"
            elif key == ord("r"):
                if state.mode == "p" and state.click_xy is None:
                    state.status = "먼저 점을 클릭"; continue
                if state.mode == "b" and state.box_xyxy is None:
                    state.status = "먼저 박스를 드래그"; continue

                state.status = "마스킹 + grasp 추론 중..."
                cv2.imshow(win, draw_overlay(bgr, state)); cv2.waitKey(1)

                t1 = time.time()
                if state.mode == "p":
                    mask = seg.segment_by_point(rgb, state.click_xy)
                else:
                    mask = seg.segment_by_box(rgb, state.box_xyxy)
                state.last_mask = mask
                state.show_mask = True

                pc = extractor.extract(mask, depth, K, T_cam_to_base)
                pc_centered = pc - pc.mean(axis=0, keepdims=True)
                grasps_r, scores = gi.predict(pc_centered)
                if len(grasps_r) == 0:
                    print(f"\n[gui] ❌ 생성 불가: GraspGen 결과 0개 (threshold {args.threshold})")
                    state.status = "생성 불가 (0 grasps)"
                    continue
                grasps_r[:, :3, 3] += pc.mean(axis=0)
                grasps_f = fa.transform(grasps_r)

                # world 좌표계 snapshot 저장 (PNG + JSON)
                if args.save_snapshots:
                    save_world_snapshot(pc, grasps_f, scores,
                                        state.click_xy, Path(args.save_dir),
                                        T_cam_to_base=T_cam_to_base)

                # debug viewer (modal — 창 닫아야 다음 진행)
                if args.debug_render:
                    render_debug_view(pc, grasps_f, scores, state.click_xy,
                                      T_cam_to_base=T_cam_to_base)

                # 점수 내림차순으로 검증 → 유효한 모든 grasp 수집 (goal-set)
                order = np.argsort(-scores)
                valid_indices: list[int] = []
                last_reason = ""
                if args.no_validate:
                    valid_indices = [int(i) for i in order]
                    print(f"[gui] ⚠ --no-validate: 게이트 우회, "
                          f"{len(valid_indices)}개 모두 전송 대상")
                else:
                    for idx in order:
                        ok, reason = validate_pose(grasps_f[idx])
                        if ok:
                            valid_indices.append(int(idx))
                        else:
                            last_reason = reason

                if not valid_indices:
                    print(f"\n[gui] ❌ 생성 불가: 모든 grasp 검증 실패")
                    print(f"      마지막 사유: {last_reason}")
                    print(f"      (총 {len(grasps_f)}개 후보 중 reach/z/approach 통과 0개)")
                    state.status = "생성 불가 (검증 실패)"
                    continue

                # world x offset 을 base 좌표계 vector 로 변환 (publish 직전 적용용)
                # world frame 의 (dx, 0, 0) 변위를 base frame 으로: offset_base = R_wb^T @ offset_world
                T_w_b_pub = _T_world_base()
                offset_base = (T_w_b_pub[:3, :3].T @
                               np.array([args.world_x_offset, 0.0, 0.0],
                                        dtype=np.float64))

                # 최고 점수 1개 출력 (executor 가 이걸 우선 시도)
                best = valid_indices[0]
                T = grasps_f[best]
                q = R_to_quat_xyzw(T[:3, :3])
                x_orig, y_orig, z_orig = float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
                x = x_orig + float(offset_base[0])
                y = y_orig + float(offset_base[1])
                z = z_orig + float(offset_base[2])
                s = float(scores[best])
                print(f"\n[gui] ✓ EE pose 생성: 유효 {len(valid_indices)}개 "
                      f"(전체 {len(grasps_f)}개 중)")
                print(f"      best score = {s:.3f}")
                if args.world_x_offset != 0.0:
                    print(f"      best pos (orig)    = ({x_orig:+.3f}, {y_orig:+.3f}, {z_orig:+.3f}) [m]")
                    print(f"      world_x_offset     = {args.world_x_offset:+.3f} m")
                    print(f"      best pos (publish) = ({x:+.3f}, {y:+.3f}, {z:+.3f}) [m]")
                else:
                    print(f"      best pos   = ({x:+.3f}, {y:+.3f}, {z:+.3f})  [m]")
                print(f"      best quat  = ({q[0]:+.3f}, {q[1]:+.3f}, "
                      f"{q[2]:+.3f}, {q[3]:+.3f})  [xyzw]")
                print(f"      추론 시간 = {time.time()-t1:.2f}s")

                # 전송 — goal-set: 유효 grasp 다 담아서 보냄, executor 가 순차 시도
                # world_x_offset 모든 valid grasp 에 동일 적용
                msg = PoseArray()
                msg.header.stamp = pub_node.get_clock().now().to_msg()
                msg.header.frame_id = "fr3_link0"
                for idx in valid_indices:
                    Ti = grasps_f[idx]
                    qi = R_to_quat_xyzw(Ti[:3, :3])
                    p = Pose()
                    p.position.x = float(Ti[0, 3] + offset_base[0])
                    p.position.y = float(Ti[1, 3] + offset_base[1])
                    p.position.z = float(Ti[2, 3] + offset_base[2])
                    p.orientation.x = float(qi[0])
                    p.orientation.y = float(qi[1])
                    p.orientation.z = float(qi[2])
                    p.orientation.w = float(qi[3])
                    msg.poses.append(p)
                pub_node.pub.publish(msg)
                print(f"[gui] → /grasp_targets 전송 완료 ({len(valid_indices)}개 goal-set"
                      f"{', world_x_offset=' + f'{args.world_x_offset:+.3f}m' if args.world_x_offset != 0.0 else ''})\n")
                state.status = f"전송 완료: {len(valid_indices)}개 (best={s:.3f})"
    finally:
        cap.close()
        cv2.destroyAllWindows()
        pub_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
