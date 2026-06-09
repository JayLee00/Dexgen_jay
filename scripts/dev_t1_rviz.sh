#!/usr/bin/env bash
# T1 — RealSense publisher (백그라운드) + MoveIt + RViz (포그라운드).
# 모든 ROS2 환경 자동 source. 도메인 42 (Phase C).
# Ctrl-C 또는 RViz 종료 시 publisher 도 함께 정리.

set +e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(dirname "$SCRIPT_DIR")"
GG_DOMAIN="${GG_DOMAIN:-9}"
export GG_DOMAIN

# shellcheck disable=SC1091
source "$REPO/setup_env.sh"

LOG_DIR=/tmp/graspgen_logs
mkdir -p "$LOG_DIR"
PUB_LOG="$LOG_DIR/publisher.log"

cleanup() {
    echo
    echo "[t1] cleaning up publisher..."
    pkill -INT -f "rs_launch" 2>/dev/null
    pkill -INT -f "realsense2_camera_node" 2>/dev/null
    sleep 1
    pkill -KILL -f "rs_launch" 2>/dev/null
    pkill -KILL -f "realsense2_camera_node" 2>/dev/null
    exit 0
}
trap cleanup EXIT INT TERM

# 1. RealSense publisher (백그라운드, base_frame_id 매치 fix 적용된 dev_publisher.sh)
echo "[t1/1] RealSense publisher 시작 (BG, log=$PUB_LOG)..."
bash "$REPO/scripts/dev_publisher.sh" > "$PUB_LOG" 2>&1 &
PUB_PID=$!
echo "       pid=$PUB_PID"

# publisher 가 토픽 발행하기 시작할 때까지 대기 (~10초)
echo "[t1/2] /front_cam 토픽 대기 (최대 30초)..."
for i in $(seq 1 30); do
    if ros2 topic list 2>/dev/null | grep -q "/front_cam/front/depth/color/points"; then
        echo "       ✓ publisher 준비 완료 (${i}초)"
        break
    fi
    sleep 1
done

if ! ros2 topic list 2>/dev/null | grep -q "/front_cam/front/color/image_raw"; then
    echo "[t1] ✗ publisher 응답 없음. 로그 확인:"
    tail -10 "$PUB_LOG" | sed 's/^/         /'
    cleanup
fi

# 2. MoveIt + RViz (포그라운드, use_realsense:=false 라 publisher 와 충돌 없음)
echo "[t1/3] MoveIt + RViz launch (포그라운드)..."
exec ros2 launch franka_kistar_bringup fr3_kistar_moveit_real.launch.py \
    use_fake_hardware:=true \
    use_rviz:=true \
    use_realsense:=false
