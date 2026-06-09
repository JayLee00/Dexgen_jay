# Franka PC — ROS2 ↔ libfranka 컨트롤 스펙 (옆 PC 측 가이드)

본 문서는 **planning PC (192.168.1.119, GPU)** 에서 GraspGen + MoveIt 으로 생성한 모션을, **Franka 제어 PC (192.168.1.200, KISTAR/libfranka)** 가 실로봇에 적용하는 인터페이스 명세서입니다. 옆 PC 측 개발자가 본 PC 의 ROS2 출력을 받아 어떻게 libfranka 호출로 변환하면 되는지 정리.

---

## 1. 토폴로지 한눈에

```
┌────────────────────────────────────────────────────┐    LAN (192.168.1.0/24)
│ Planning PC (this side)                            │  ROS_DOMAIN_ID=9
│                                                    │  RMW=rmw_fastrtps_cpp
│  D435 → SAM2 → GraspGen → MoveIt2 (FR3 IK + plan)  │
│                          │                         │
│                          ▼ FollowJointTrajectory   │
│  trajectory_to_kistar_bridge.py (작성됨)           │
│   - JointTrajectory 의 시간축 풀어서 100Hz 보간    │
│                          │                         │
│                          ▼                         │
└──────────────── /franka/arm_target/right ──────────┘
                          │  kistar_hand_ros2/msg/FrankaArmTarget
                          │  rate: 100 Hz (planning PC 측 설정 가능)
                          ▼
┌────────────────────────────────────────────────────┐
│ Franka 제어 PC (옆 PC)                              │
│                                                    │
│  /shm_ros2_bridge (이미 구현됨)                    │
│     subscribe /franka/arm_target/right             │
│     → shared memory write (joint_targets[7])       │
│                          │                         │
│                          ▼                         │
│  KISTAR / libfranka 측 컨트롤 코드                  │
│     shared memory read                             │
│     → libfranka joint position OR velocity mode    │
│     → FR3 실로봇                                    │
│                                                    │
│  (양방향)                                           │
│  shared memory ← FR3 state                         │
│     → /shm_ros2_bridge → publish                   │
│                          │                         │
└──────────────── /franka/arm_state/right ───────────┘
                          │  kistar_hand_ros2/msg/FrankaArmState
                          │  rate: 100 Hz (현재 측정값)
                          ▼
            Planning PC 가 subscribe 해서 MoveIt feedback 등에 사용
```

---

## 2. 메시지 스펙

### 옆 PC 가 받는 (planning → robot) — `kistar_hand_ros2/msg/FrankaArmTarget`

```
float64[7] joint_targets    # 7-DOF 각 joint 목표 자세 [rad]
uint8      arm_id           # 0 = right, 1 = left
```

| 필드 | 단위 | 설명 |
|---|---|---|
| `joint_targets[0..6]` | radian | `fr3_joint1, fr3_joint2, ..., fr3_joint7` 순서. 절대 자세 (delta 아님). |
| `arm_id` | enum | `0=right`, `1=left`. 양팔 셋업이라 매 메시지마다 같이 도착. |

**중요**: 한 메시지 = "이 joint 자세로 즉시 가라" 단일 명령.
- 시간 필드 없음 (`time_from_start` 없음).
- 속도/가속도 필드 없음.
- **연속 메시지 흐름** 으로 trajectory 표현. planning PC 가 100 Hz 로 보간한 absolute target 을 stream.

### 옆 PC 가 보내는 (robot → planning) — `kistar_hand_ros2/msg/FrankaArmState`

(이미 옆 PC bridge 가 publish 하는 것으로 검증됨, ~100 Hz)

planning PC 가 RViz 시각화 + MoveIt joint_states feedback 에 사용. 별도 변환 불필요.

---

## 3. 메시지 도착 패턴 (예상)

### Planning PC 측 trajectory_to_kistar_bridge.py 동작

1. MoveIt 이 `/fr3_arm_controller/follow_joint_trajectory` Action 으로 trajectory 보냄.
2. trajectory 는 보통 `points[]` 50~200 개 waypoint, 각 waypoint = (positions[7], time_from_start).
3. 우리 bridge:
   ```
   t_start = now()
   while elapsed < total_duration:
       elapsed = now() - t_start
       elapsed_traj = elapsed * max_vel_scale   # 안전상 0.1~0.3 사용
       positions = linear_interpolate(points, elapsed_traj)   # 7-DOF
       publish FrankaArmTarget(joint_targets=positions, arm_id=0)
       sleep(1/rate_hz)   # 기본 100Hz → 10ms 간격
   ```
4. 마지막 waypoint 도달 시 같은 자세 50ms hold 후 종료.

### 옆 PC 측에서 보이는 패턴

- 정상 동작 시: 매 10 ms (`max_vel=1.0`) ~ 100 ms (`max_vel=0.1`) 마다 새 FrankaArmTarget 메시지.
- 첫 메시지 이전 idle: 명령 없는 동안 publish 0.
- 일시 중단 / cancel: planning PC 측이 마지막 자세를 hold 후 publish 끊음.
- 다음 trajectory 시작: 새로운 stream 이 첫 메시지부터 시작.

---

## 4. libfranka 측 처리 권장 패턴

### 4.1 joint position mode (가장 직관적)

```cpp
#include <franka/robot.h>
#include <array>
#include <chrono>

franka::Robot robot("172.16.0.3");   // KISTAR 측 FR3 IP
robot.setCollisionBehavior(...);     // 안전 limit 설정

// /shm_ros2_bridge 가 shared mem 에 가장 최근 target 을 write
std::atomic<std::array<double, 7>> latest_target;
std::atomic<bool> have_target{false};

// 별도 thread 또는 콜백에서 ROS subscribe → latest_target 갱신
// (이미 옆 PC 의 /shm_ros2_bridge 가 처리)

robot.control([&](const franka::RobotState& state, franka::Duration period)
              -> franka::JointPositions {
    auto target = latest_target.load();   // 가장 최근 ROS 명령
    franka::JointPositions out({{
        target[0], target[1], target[2], target[3],
        target[4], target[5], target[6]
    }});

    // 종료 조건 (예: planning PC 가 명령 끊긴지 200 ms 경과)
    if (no_new_target_for(200_ms)) {
        return franka::MotionFinished(out);
    }
    return out;
});
```

**libfranka 가 내부적으로**:
- 이전 target 과 새 target 사이 1ms 단위 보간.
- `<franka/control_types.h>` 의 default rate-limiter 가 가속도/저크 limit 강제.
- joint limit / collision detection 자동.

→ 우리 100 Hz publish 가 libfranka 의 1 kHz 내부 루프에서 매끄럽게 보간됨. 추가 smoothing 불필요.

### 4.2 joint velocity mode (옆 PC 가 이미 쓰는 모드라면)

position mode 가 받는 absolute target 을 velocity 로 변환:

```cpp
robot.control([&](const franka::RobotState& state, franka::Duration period)
              -> franka::JointVelocities {
    auto target = latest_target.load();
    std::array<double, 7> velocities;
    for (int i = 0; i < 7; ++i) {
        // 단순 P-control: (target - current) / Δt, 또는 Kp 게인 적용
        double err = target[i] - state.q[i];
        velocities[i] = std::clamp(err / period.toSec(), -2.0, 2.0);  // rad/s cap
    }
    franka::JointVelocities out(velocities);
    if (no_new_target_for(200_ms)) {
        for (auto& v : velocities) v = 0;   // 정지
        return franka::MotionFinished(franka::JointVelocities(velocities));
    }
    return out;
});
```

P-gain 또는 PD-gain 튜닝 필요. 너무 작으면 trajectory 추종 늦음, 크면 진동.

권장: **planning PC 가 이미 trajectory 보간된 dense target stream 을 보내므로 position mode 가 더 깔끔**. velocity 가 필요한 특수 시나리오 (impedance / 외력 반응) 가 아니면 position 추천.

### 4.3 hybrid (position + velocity) — 선택 사항

libfranka `JointPositions` 에 velocity 도 같이 넘기는 옵션 있음 (newer API). 더 매끄러운 motion 가능. 다만 우리 bridge 가 velocity field 채우려면 finite-difference 로 추정 필요 → 노이즈 가능. 일단 position 만 권장.

---

## 5. 안전 / 운영 권장사항

### 5.1 첫 메시지 검증 (옆 PC 측에서)

shared memory 에 첫 target 들어왔을 때 다음 check:
1. **arm_id 일치**: 의도한 arm 인지 (0=right).
2. **joint limit 안**: FR3 spec (`fr3_joint1`: ±2.7437 rad, ..., `fr3_joint7`: ±3.0159 rad).
3. **현재 자세 차이 큰 경우 거부**: `||target - current|| > 0.5 rad` 같은 조건 → 갑작스런 점프 방지.
4. **timestamp staleness**: 마지막 publish 시각 200ms 초과 시 motion 정지.

### 5.2 publish 끊김 detection

planning PC 가 갑자기 죽거나 LAN 연결 끊기면:
- `latest_target` 갱신이 멈춤.
- libfranka control loop 안에서 `no_new_target_for(timeout)` 체크 → `MotionFinished` 반환 → 안전 정지.

권장 timeout: **200 ms** (= 우리 publish 주기 100 Hz 의 20 배). 너무 짧으면 LAN 일시 hiccup 으로 자주 끊김.

### 5.3 max_vel scaling

Planning PC 의 bridge 가 `--max-vel` 인자 (0.0~1.0) 로 trajectory 시간을 늘림 (=속도 감소). 첫 실로봇 시도는 `--max-vel 0.1` (10%) 권장.

옆 PC 측에서도 추가 안전 cap 가능 — libfranka rate-limiter 의 `kMaxJointVelocity` 등을 절반으로 줄여놓으면 우리 bridge 와 무관하게 hard cap.

### 5.4 e-stop / collision 처리

- 옆 PC 측 libfranka 가 collision detection 으로 stop 시: state report 가 cleanly 끝나야 우리 planning PC 가 다음 trajectory 보낼 수 있음. `franka::Exception` catch 해서 `/franka/arm_state/right` 의 error code field 로 노출 권장.
- e-stop 풀린 후 자동 복귀 X — 사용자가 수동 confirm 후 다음 trajectory.

---

## 6. timing 분석 (예상 latency)

| 구간 | 예상 시간 | 비고 |
|---|---|---|
| GraspGen 추론 (planning PC) | 100~300 ms | grasp 후보 100 개 생성 |
| MoveIt OMPL plan | 200~1000 ms | 충돌 회피, 첫 호출 더 김 |
| trajectory 길이 (max_vel=0.3) | 1~5 s | retreat 0.5s, grasp 1~2s |
| 우리 bridge 보간 + ROS publish | 1~3 ms / msg | 100 Hz |
| LAN ROS DDS local hop | 0.5~2 ms | FastRTPS, same subnet |
| 옆 PC bridge → shared mem | <1 ms | |
| libfranka internal loop | 1 ms (1 kHz) | |
| FR3 motor command latency | ~5 ms | spec |

**end-to-end (publish → 실제 모터 반응)**: ~10 ms 수준. GraspGen + plan 추론 시간이 압도적으로 큼.

---

## 7. 옆 PC 개발자 체크리스트

### 7.1 통신 검증 (read-only, 안전)

```bash
# 옆 PC 에서
ros2 topic list | grep -E "franka|hand"
ros2 topic echo /franka/arm_target/right --once
# planning PC 가 publish 시작하면 위 echo 가 메시지 1 개 받고 종료
```

또는 우리가 만든 5-항목 자동 체크 스크립트:
```bash
# planning PC: /mnt/grasp_data/graspgen/graspgen_fr3/scripts/whitepc_check.py
scp js@192.168.1.119:/mnt/grasp_data/graspgen/graspgen_fr3/scripts/whitepc_check.py ~/
python3 whitepc_check.py --side right
```

### 7.2 dry-run motion 검증

planning PC 측에서 `trajectory_to_kistar_bridge.py --dry-run` 으로 ROS publish 만 하고 옆 PC 측은 받기만 (libfranka 호출 안 함):
```bash
# 옆 PC, libfranka control loop 비활성 상태에서
ros2 topic hz /franka/arm_target/right
# planning PC 가 grasp 트리거하면 위에서 ~100 Hz 출력
```

### 7.3 libfranka 첫 시도

1. e-stop 손에 들고 시작.
2. FR3 robot mode `User Stopped` 해제.
3. libfranka control loop 시작 — 처음에는 단순 holding (`return state.q` 로 현재 자세 유지).
4. planning PC 측에서 trajectory 시작.
5. 옆 PC 측 control loop 가 우리 stream 받아 motion.
6. 도달 후 우리 bridge 가 publish 끊으면 옆 PC 가 `MotionFinished` 로 종료.

### 7.4 진단 토픽 (옆 PC 측에서 추가하면 좋을 것)

선택 사항:
- `/franka/arm_target/right_received_hz` (std_msgs/Float64): 받는 rate 모니터링.
- `/franka/arm_target/right_age_ms` (std_msgs/Float64): 마지막 메시지 age.
- `/franka/arm_state/right` 의 confirm 필드에 `motion_active` flag.

---

## 8. 문제 발생 시 디버깅

| 증상 | 옆 PC 측 확인 사항 | planning PC 측 확인 사항 |
|---|---|---|
| 메시지 안 옴 | `ros2 topic echo /franka/arm_target/right` | trajectory_to_kistar_bridge.py 살아있나, `--dry-run` 인가 |
| 메시지 오긴 오는데 motion 안 함 | shared memory write 되나, libfranka loop 살아있나 | — |
| 갑자기 점프 / 진동 | 첫 target 자세 차이 검증 누락? | max_vel 너무 큰가? OMPL plan 의 첫 waypoint 가 현재 자세와 다른가? |
| 100 Hz 보다 느리게 들어옴 | 네트워크 latency, RMW 미스매치 (`rmw_fastrtps_cpp` 통일?) | trajectory_to_kistar_bridge.py 의 `--rate` |
| 가끔 멈춤 / hold | publish 끊김 (LAN, planning PC 죽음) | — |
| 좌/우 arm 혼동 | `arm_id` 필드 확인 | bridge `--side` 확인 |

---

## 9. 확장 — 양팔, 핸드, 동기화

현재 단일 right arm 기준. 양팔로 확장 시:
- planning PC 측: bridge 두 개 띄우기 (`--side left`, `--side right`).
- 또는 한 bridge 가 양쪽 publish (코드 수정 필요).
- 옆 PC 측: 두 arm_id 동시 처리 + 동기화 (deadlock / 충돌 회피).

**핸드 (KISTAR 4지)**:
- 별도 토픽 `/hand/target/{left,right}` (kistar_hand_ros2/HandTarget = int16[16] joint_targets, float64 movement_duration, uint8 hand_id).
- arm motion 과 비동기. arm 도달 후 별도 호출 (`scripts/kistar_hand_control.py grasp`).

---

## 10. 연락 / 문의

planning PC 측 코드: `/mnt/grasp_data/graspgen/graspgen_fr3/`
- bridge: `scripts/trajectory_to_kistar_bridge.py`
- executor: `scripts/grasp_executor.py`
- 통합 launch: `scripts/start_all.sh`
- 매뉴얼: `HOW_TO_RUN.md`

문의 시 같이 보내면 좋은 자료:
- `ros2 topic info /franka/arm_target/right` 출력 (양 PC 모두)
- 실패 시점 `/tmp/graspgen_logs/*.log` (planning PC 측)
- 옆 PC 측 libfranka exception trace
