#!/usr/bin/env bash
# T2 — MoveIt + RViz + fake FR3 (use_fake_hardware:=true).
# fr3_kistar_moveit_real.launch.py 사용 — ros2_control_node + 컨트롤러 spawner 포함.
#
# 사용:
#   bash dev_moveit.sh                      # 일반 (white PC 와 같은 도메인 9 통신)
#   bash dev_moveit.sh --isolated           # white PC 의 /joint_states 등 외부 트래픽 차단
#                                              IK 테스트 시 collision 회피용. 같은 PC 의 다른 터미널 영향 X
#
# --isolated 작동 원리:
#   ROS_LOCALHOST_ONLY=1 → DDS 가 loopback 만 사용 → 같은 planning PC 의 노드만 보임.
#   T1/T3/T4 (모두 같은 PC) 는 통신 OK, T5 forwarder 는 별도 셸이라 영향 없음.

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GG_DOMAIN="${GG_DOMAIN:-9}"
export GG_DOMAIN

# --isolated 플래그 분리
ISOLATED=0
PASS_ARGS=()
for arg in "$@"; do
    if [[ "$arg" == "--isolated" ]]; then
        ISOLATED=1
    else
        PASS_ARGS+=("$arg")
    fi
done

if [[ $ISOLATED -eq 1 ]]; then
    export ROS_LOCALHOST_ONLY=1
    echo "[moveit] ISOLATED mode — ROS_LOCALHOST_ONLY=1 (외부 PC 트래픽 차단, real state 무시)"
else
    unset ROS_LOCALHOST_ONLY 2>/dev/null
    echo "[moveit] NORMAL mode — 도메인 $GG_DOMAIN 의 모든 트래픽 수신 (white PC 포함)"
fi

# shellcheck disable=SC1091
source "$REPO/setup_env.sh"

exec ros2 launch franka_kistar_bringup fr3_kistar_moveit_real.launch.py \
    use_fake_hardware:=true \
    use_rviz:=true \
    use_realsense:=false \
    "${PASS_ARGS[@]}"
