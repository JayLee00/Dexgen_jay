#!/usr/bin/env bash
# T3 — GraspGen 좌표 검증 GUI
# - ROS 카메라 구독 모드 (D435 직접 점유 X — 운영 표준)
# - 게이트 우회 (--no-validate) — 모든 grasp 표시
# - debug viewer (open3d 모달, 매 r 마다 팝업)
# - snapshot 저장 (PNG + JSON, world 좌표계)
#
# 사용:
#   bash scripts/dev_check.sh                       # 기본
#   bash scripts/dev_check.sh --threshold 0.5       # 추가 인자 grasp_gui.py 로 그대로 전달
#   GG_DOMAIN=42 bash scripts/dev_check.sh          # 격리 domain

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# 디폴트 9 (옆 PC 와 통신, 운영). 격리 테스트 시 GG_DOMAIN=42 명시.
GG_DOMAIN="${GG_DOMAIN:-9}"
export GG_DOMAIN

# shellcheck disable=SC1091
source "$REPO/setup_env.sh"

exec python "$REPO/scripts/grasp_gui.py" \
    --ros-camera \
    --no-validate \
    --debug-render \
    --save-snapshots \
    "$@"
