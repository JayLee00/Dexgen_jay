#!/usr/bin/env bash
# T5 — Trajectory forwarder. executor 의 trajectory 받아서 Enter 입력 시 white PC 로 전달.
#
# 사용:
#   bash dev_forwarder.sh                          # 기본 토픽
#   bash dev_forwarder.sh --out-topic /custom      # 다른 출력 토픽
#   GG_DOMAIN=9 bash dev_forwarder.sh              # 옆 PC 와 통신 도메인

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GG_DOMAIN="${GG_DOMAIN:-9}"
export GG_DOMAIN

# shellcheck disable=SC1091
source "$REPO/setup_env.sh"

# 디폴트 action 은 /whitepc/follow_joint_trajectory (도메인 9 에서 우리 ros2_control 과 분리).
# 명시 안 하면 trajectory_to_whitepc.py 의 default = /fr3_arm_controller/... 와 충돌.
exec python "$REPO/scripts/trajectory_to_whitepc.py" \
    --action /whitepc/follow_joint_trajectory \
    "$@"
