#!/usr/bin/env bash
# 선택적 ROS 프로세스 정리 — 인자로 어떤 그룹 죽일지 지정.
# 인자 없으면 인터랙티브 메뉴.
#
# 그룹별 패턴:
#   pub      = realsense2_camera / rs_launch / realsense_multi  (T1)
#   moveit   = ros2_control_node / move_group / rviz2 / fr3_kistar  (T2)
#   executor = grasp_executor                                       (T3)
#   gui      = grasp_gui / grasp_publisher_node                     (T4)
#   bridge   = trajectory_to_kistar                                 (T5, real 모드 전용)
#   all      = 위 전부
#
# 사용:
#   bash dev_clean.sh                  # 메뉴
#   bash dev_clean.sh all              # 다 죽이기
#   bash dev_clean.sh moveit executor  # 특정 그룹만
#   bash dev_clean.sh gui              # GUI 만 (자주 재시작용)

set +e

declare -A KGRP=(
    [pub]="rs_launch realsense_multi realsense2_camera"
    [moveit]="ros2_control_node move_group rviz2 fr3_kistar"
    [executor]="grasp_executor"
    [gui]="grasp_gui grasp_publisher_node"
    [bridge]="trajectory_to_kistar"
)

ALL_KEYS=(pub moveit executor gui bridge)

show_status() {
    echo
    echo "[clean] 현재 살아있는 프로세스 (도메인 무관):"
    for k in "${ALL_KEYS[@]}"; do
        local found=""
        for p in ${KGRP[$k]}; do
            local pids
            pids=$(pgrep -f "$p" 2>/dev/null)
            if [[ -n "$pids" ]]; then
                found+=" $p(pid=$(echo $pids | tr ' ' ','))"
            fi
        done
        if [[ -n "$found" ]]; then
            printf "  [%-8s] %s\n" "$k" "$found"
        else
            printf "  [%-8s] (없음)\n" "$k"
        fi
    done
    echo
}

kill_group() {
    local key=$1
    if [[ -z "${KGRP[$key]}" ]]; then
        echo "[clean] unknown group: $key"
        return 1
    fi
    echo "[clean] killing group: $key (${KGRP[$key]})"
    for p in ${KGRP[$key]}; do
        pkill -INT -f "$p" 2>/dev/null
    done
    sleep 1
    for p in ${KGRP[$key]}; do
        pkill -KILL -f "$p" 2>/dev/null
    done
}

# ── 인자 처리 ────────────────────────────────────────────────────
TARGETS=()
if [[ $# -eq 0 ]]; then
    show_status
    echo "어떤 그룹 죽일까? (공백 구분, 'all' 또는 'q' 종료)"
    echo "  옵션: ${ALL_KEYS[*]}  all  q"
    read -r -p "> " ans
    [[ "$ans" == "q" || -z "$ans" ]] && { echo "[clean] aborted."; exit 0; }
    if [[ "$ans" == "all" ]]; then
        TARGETS=("${ALL_KEYS[@]}")
    else
        TARGETS=($ans)
    fi
else
    for arg in "$@"; do
        if [[ "$arg" == "all" ]]; then
            TARGETS=("${ALL_KEYS[@]}")
            break
        fi
        TARGETS+=("$arg")
    done
fi

# ── 실행 ─────────────────────────────────────────────────────────
for t in "${TARGETS[@]}"; do
    kill_group "$t"
done

show_status
echo "[clean] done."
