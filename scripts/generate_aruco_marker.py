"""ArUco 마커 PNG 생성 — A4 인쇄용.

사용:
  python scripts/generate_aruco_marker.py
  → docs/captures/aruco_marker.png 생성 (DICT_5X5_100, ID=0, 변 200mm)

옵션:
  --id N           마커 ID (default 0, 같은 dict 안에서 N=0~99)
  --size-mm N      실제 인쇄 변 길이 (default 200 = 20cm)
  --margin-mm N    흰 여백 (default 30 = 3cm — 인쇄/검출 안정성)
  --out PATH       출력 PNG 경로

권장:
  - 200mm 정사각형으로 인쇄해서 평평한 종이/판자에 부착
  - calibrate_camera.py 의 --marker-size 0.20 (m) 와 일치시킬 것
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parent.parent
DEFAULT_OUT = REPO / "docs" / "captures" / "aruco_marker.png"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", type=int, default=0)
    ap.add_argument("--size-mm", type=int, default=200,
                    help="실제 인쇄 변 길이 (mm)")
    ap.add_argument("--margin-mm", type=int, default=30)
    ap.add_argument("--dpi", type=int, default=300, help="인쇄 해상도")
    ap.add_argument("--out", type=str, default=str(DEFAULT_OUT))
    args = ap.parse_args()

    # px = mm * dpi / 25.4
    side_px = int(round(args.size_mm * args.dpi / 25.4))
    margin_px = int(round(args.margin_mm * args.dpi / 25.4))

    # ArUco dict (5x5 — 검출 robust + 충분한 ID 수)
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)

    # OpenCV 4.7+ uses generateImageMarker; older uses drawMarker
    try:
        marker = cv2.aruco.generateImageMarker(aruco_dict, args.id, side_px)
    except AttributeError:
        marker = np.zeros((side_px, side_px), dtype=np.uint8)
        cv2.aruco.drawMarker(aruco_dict, args.id, side_px, marker, 1)

    canvas = np.full(
        (side_px + 2 * margin_px, side_px + 2 * margin_px),
        255, dtype=np.uint8)
    canvas[margin_px:margin_px + side_px,
           margin_px:margin_px + side_px] = marker

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), canvas)

    print(f"=== ArUco marker 생성 완료 ===")
    print(f"  파일:    {out_path}")
    print(f"  사전:    DICT_5X5_100")
    print(f"  ID:      {args.id}")
    print(f"  변 길이: {args.size_mm} mm  (실제 인쇄)")
    print(f"  여백:    {args.margin_mm} mm")
    print(f"  해상도:  {args.dpi} DPI")
    print()
    print(f"인쇄 시 주의:")
    print(f"  - 'Actual size' / '실제 크기' 옵션으로 인쇄 (스케일 변경 금지)")
    print(f"  - 평평한 종이/판자에 부착 (휘어지면 검출 정확도 ↓)")
    print(f"  - 인쇄 후 자로 변 길이 재확인 → calibrate_camera.py 의 ")
    print(f"    --marker-size 인자에 미터 단위로 전달 (예: --marker-size 0.20)")


if __name__ == "__main__":
    main()
