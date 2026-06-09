#!/usr/bin/env bash
# T4 — GraspGen GUI (운영 모드).
# - ROS 카메라 구독
# - 게이트 활성 (--no-validate 안 함 → world 기준 top-down + 테이블 위 강제)
# - debug viewer + snapshot 유지
#
# 디버깅 (게이트 우회) 모드는 dev_check.sh 사용.

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GG_DOMAIN="${GG_DOMAIN:-9}"
export GG_DOMAIN

# shellcheck disable=SC1091
source "$REPO/setup_env.sh"

exec python "$REPO/scripts/grasp_gui.py" \
    --ros-camera \
    --debug-render \
    --save-snapshots \
    --num-grasps 500 \
    "$@"
