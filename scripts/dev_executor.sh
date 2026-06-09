#!/usr/bin/env bash
# T3 — grasp_executor: /grasp_targets 수신 → IK 검증 → MoveGroup plan + execute.
# 디폴트 GG_DOMAIN=42 (Phase C). T2 의 fake FR3 가 RViz 에서 motion.

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GG_DOMAIN="${GG_DOMAIN:-9}"
export GG_DOMAIN

# shellcheck disable=SC1091
source "$REPO/setup_env.sh"

exec python "$REPO/scripts/grasp_executor.py" "$@"
