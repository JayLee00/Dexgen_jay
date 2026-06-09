#!/bin/bash
# graspgen_fr3 통합 실행 — 한 터미널에서 RViz + bridge + executor + GUI 모두 시작/정리.
#
# 모드:
#   fake (기본)  : 격리 domain 42, dry-run bridge, fake hw     → 옆 PC 영향 0
#   real         : domain 9, 실 publish, max-vel 0.1, **실로봇 motion 발생**
#
# 사용:
#   ./scripts/start_all.sh                  # fake 모드 + auto-confirm + GUI
#   ./scripts/start_all.sh --gui-only       # GUI 단독 (no ROS, no RViz)
#   ./scripts/start_all.sh --no-auto        # executor y/N 인터랙티브 (실용 비추)
#   ./scripts/start_all.sh real             # 실로봇 (e-stop 손에 들고)
#
# 종료: Ctrl-C 또는 GUI 창 닫기 → 모든 background 프로세스 자동 정리.
# 로그: /tmp/graspgen_logs/{moveit,bridge,executor}.log → tail -f 로 모니터링.

# NOTE: don't use `set -u` — ROS2 humble's setup.bash references unset vars
#       (AMENT_TRACE_SETUP_FILES etc.) and would fail under `set -u`.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(dirname "$SCRIPT_DIR")"

# ── arg parsing ─────────────────────────────────────────────────────────────
MODE=full
ROBOT=fake
EXEC_AUTO=1
for arg in "$@"; do
  case "$arg" in
    --gui-only)  MODE=gui-only ;;
    --no-auto)   EXEC_AUTO=0 ;;
    real)        ROBOT=real ;;
    fake)        ROBOT=fake ;;
    -h|--help)
      sed -n '2,18p' "$0"
      exit 0 ;;
    *)
      echo "unknown arg: $arg (use -h)" >&2
      exit 2 ;;
  esac
done

# ── env ─────────────────────────────────────────────────────────────────────
if [[ "$ROBOT" == "real" ]]; then
  export GG_DOMAIN=9
  BRIDGE_ARGS="--side right --max-vel 0.1"
  echo "⚠️  REAL ROBOT MODE — domain 9, max-vel 0.1"
  echo "    e-stop 손에 들고 시작. 옆 PC ROS2 (/shm_ros2_bridge) 살아있어야 함."
  read -r -p "Continue? (y/N): " ans
  [[ "$ans" != "y" ]] && { echo "aborted."; exit 1; }
  if [[ $EXEC_AUTO -eq 1 ]]; then
    echo "    real mode → executor 자동 진행 비활성화 (안전)"
    EXEC_AUTO=0
  fi
else
  export GG_DOMAIN=42
  BRIDGE_ARGS="--side right --dry-run"
fi

# shellcheck disable=SC1090
source "$REPO/setup_env.sh"

LOG_DIR=/tmp/graspgen_logs
mkdir -p "$LOG_DIR"
: > "$LOG_DIR/start_all.log"

# ── cleanup ─────────────────────────────────────────────────────────────────
PIDS=()
cleanup() {
  echo
  echo "[start_all] cleaning up..."
  for pid in "${PIDS[@]}"; do
    kill -INT "$pid" 2>/dev/null || true
  done
  sleep 1
  for pid in "${PIDS[@]}"; do
    kill -KILL "$pid" 2>/dev/null || true
  done
  pkill -f "ros2 launch franka_kistar" 2>/dev/null || true
  pkill -f "rviz2" 2>/dev/null || true
  pkill -f "move_group" 2>/dev/null || true
  pkill -f "robot_state_publisher" 2>/dev/null || true
  pkill -f "trajectory_to_kistar_bridge" 2>/dev/null || true
  pkill -f "grasp_executor" 2>/dev/null || true
  exit 0
}
trap cleanup EXIT INT TERM

# ── gui-only fast path ─────────────────────────────────────────────────────
if [[ "$MODE" == "gui-only" ]]; then
  echo "[start_all] gui-only (no ROS, no RViz) — domain=$ROS_DOMAIN_ID"
  trap - EXIT
  exec python "$REPO/scripts/grasp_gui.py" --no-ros
fi

# ── full mode ──────────────────────────────────────────────────────────────
echo "[start_all] mode=full robot=$ROBOT domain=$ROS_DOMAIN_ID logs=$LOG_DIR"
echo

if [[ "$ROBOT" == "real" ]]; then
  # real: ros2_control fr3_arm_controller 비활성화 (use_fake_hardware:=false 로 driver 시도하지만,
  #       옆 PC 가 실 H/W 담당이므로 controller 가 실패해도 OK. 그러면 우리 bridge 가 default controller).
  #       사실 dex_ros launch 가 use_fake_hardware:=false + 실 robot_ip 없으면 controller_manager 가 fail.
  #       옆 PC 와 통신할 때는 use_fake_hardware:=true 두고, bridge 의 action 이름을 변경하는 게 정공법 — TODO.
  LAUNCH_FAKE=true
else
  LAUNCH_FAKE=true
fi
echo "[1/4] MoveIt + RViz launch (use_fake_hardware:=$LAUNCH_FAKE, use_rviz:=true)..."
ros2 launch franka_kistar_bringup fr3_kistar_moveit_real.launch.py \
    use_fake_hardware:=$LAUNCH_FAKE use_rviz:=true use_realsense:=true \
    > "$LOG_DIR/moveit.log" 2>&1 &
PIDS+=($!)
echo "       pid=${PIDS[-1]}  log=$LOG_DIR/moveit.log"

echo "[start_all] waiting /move_action server (up to 60s)..."
ready=0
for i in $(seq 1 60); do
  if ros2 action list 2>/dev/null | grep -q "/move_action"; then
    echo "       ✓ MoveIt action server ready (${i}s)"
    ready=1
    break
  fi
  sleep 1
done
if [[ $ready -eq 0 ]]; then
  echo "       ✗ /move_action timeout — check $LOG_DIR/moveit.log"
  echo "       last 20 lines:"
  tail -20 "$LOG_DIR/moveit.log" | sed 's/^/         /'
  cleanup
fi

if [[ "$ROBOT" == "real" ]]; then
  echo "[2/4] trajectory_to_kistar_bridge $BRIDGE_ARGS ..."
  python "$REPO/scripts/trajectory_to_kistar_bridge.py" $BRIDGE_ARGS \
      > "$LOG_DIR/bridge.log" 2>&1 &
  PIDS+=($!)
  echo "       pid=${PIDS[-1]}  log=$LOG_DIR/bridge.log"
  sleep 2
else
  # fake 모드: ros2_control 의 fr3_arm_controller 가 /fr3_arm_controller/follow_joint_trajectory 로 trajectory 받음.
  # 우리 bridge 는 같은 action 이름이라 충돌 → fake 모드에서는 skip. RViz 안 fake FR3 가 motion 함.
  # real 모드에서는 use_fake_hardware:=false 로 ros2_control 컨트롤러 비활성, 우리 bridge 가 trajectory 받아 KISTAR 로 forward.
  echo "[2/4] (fake mode) trajectory_to_kistar_bridge skip — ros2_control fr3_arm_controller 가 직접 처리"
fi

EXEC_FLAGS=""
if [[ $EXEC_AUTO -eq 1 ]]; then
  EXEC_FLAGS="--auto-confirm"
fi
echo "[3/4] grasp_executor $EXEC_FLAGS ..."
python "$REPO/scripts/grasp_executor.py" $EXEC_FLAGS \
    > "$LOG_DIR/executor.log" 2>&1 &
PIDS+=($!)
echo "       pid=${PIDS[-1]}  log=$LOG_DIR/executor.log"

# wait until executor subscribed
sleep 3

echo
echo "[4/4] GUI 실행 — 마우스 클릭 + r 키 = grasp 추론 + RViz motion"
echo "       모니터링:   tail -f $LOG_DIR/*.log"
echo "       executor:   tail -f $LOG_DIR/executor.log    # plan/execute 진행"
echo "       종료:       Ctrl-C 또는 GUI 창 닫기"
if [[ $EXEC_AUTO -eq 0 ]]; then
  echo
  echo "       ⚠️  --no-auto 모드: executor 가 y/N 물음. background 라 응답 어려움."
  echo "          별도 셸에서 'echo y > /proc/${PIDS[-1]}/fd/0' 또는 --auto 권장."
fi
echo

# Foreground GUI — exits on window close or Ctrl-C, then cleanup runs
# --ros-camera : realsense2_camera 노드의 토픽을 subscribe (RViz 와 D435 공유)
python "$REPO/scripts/grasp_gui.py" --ros-camera
