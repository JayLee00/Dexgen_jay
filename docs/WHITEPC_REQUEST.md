# White PC 운영자에게 요청 — FR3 trajectory ActionServer 세팅

작성: 2026-05-05 / 발신: planning PC (graspgen_fr3) / 수신: white PC 운영자

---

## 요약

planning PC 가 grasp 검증 후 FR3 의 **전체 trajectory** 를 ROS2 Action 으로 보냅니다.
white PC 는 **ActionServer 1 개** 띄워서 받고, KISTAR 또는 실 FR3 로 forward 해주세요.

## 약속한 사항 (양쪽 일치 필수)

| 항목 | 값 |
|---|---|
| **Action 이름** | `/whitepc/follow_joint_trajectory` |
| **Action 타입** | `control_msgs/action/FollowJointTrajectory` (ROS2 표준) |
| **ROS_DOMAIN_ID** | `9` |
| **ROS2 distro** | humble |
| **Joint 순서** | `fr3_joint1`, `fr3_joint2`, `fr3_joint3`, `fr3_joint4`, `fr3_joint5`, `fr3_joint6`, `fr3_joint7` |
| **단위** | rad, rad/s, rad/s² |

## 받는 메시지 — `FollowJointTrajectory.Goal.trajectory`

```yaml
# trajectory_msgs/JointTrajectory
header:
  stamp: { sec: 0, nanosec: 0 }      # 무시 OK
  frame_id: "fr3_link0"

joint_names:
  - fr3_joint1
  - fr3_joint2
  - fr3_joint3
  - fr3_joint4
  - fr3_joint5
  - fr3_joint6
  - fr3_joint7

points:                              # N 개 (보통 30~80, MoveIt 출력 그대로)
  - positions:     [q1, q2, q3, q4, q5, q6, q7]   # rad
    velocities:    [...]                          # rad/s
    accelerations: [...]                          # rad/s²
    effort:        []                             # 비어있음
    time_from_start: { sec: 0, nanosec: 0 }       # trajectory 시작 기준 절대 시각

  - positions:     [...]
    velocities:    [...]
    accelerations: [...]
    effort:        []
    time_from_start: { sec: 0, nanosec: 50_000_000 }   # 50 ms

  # ... 중간 ...

  - positions:     [...]
    velocities:    [0, 0, 0, 0, 0, 0, 0]                # 마지막은 정지
    accelerations: [0, 0, 0, 0, 0, 0, 0]
    effort:        []
    time_from_start: { sec: 3, nanosec: 500_000_000 }    # 마지막 시각 = 총 duration
```

**해석**:
- `points` 는 `time_from_start` 시각에 해당 자세에 있어야 한다는 의미
- 각 point 의 시각은 **trajectory 시작 (t=0) 기준 절대 시각**
- 보통 50~100 ms 간격 (MoveIt 의 TOTG parameterization 결과)
- 첫 point ≈ 현재 robot 자세, 마지막 point = 최종 grasp 자세

## White PC 가 해야 할 일 — 4 단계

### 1. 의존성 설치 (한 번)

```bash
sudo apt update
sudo apt install -y \
    ros-humble-control-msgs \
    ros-humble-trajectory-msgs \
    ros-humble-sensor-msgs \
    python3-rclpy
```

검증:
```bash
source /opt/ros/humble/setup.bash
python3 -c "from control_msgs.action import FollowJointTrajectory; print('OK')"
```

> **`kistar_hand_ros2` 별도 패키지 필요 X** — 우리는 표준 ROS2 메시지만 사용.
> 단 KISTAR shared memory 로 forward 하려면 그 패키지 필요할 수 있음 (기존 `/shm_ros2_bridge` 띄워본 PC 면 이미 있을 듯).

### 2. ROS_DOMAIN_ID 영구 설정

```bash
echo 'export ROS_DOMAIN_ID=9' >> ~/.bashrc
source ~/.bashrc
```

### 3. ActionServer 실행

#### 옵션 A — 우리가 만든 스크립트 사용 (KISTAR shm 으로 forward)

```bash
# planning PC (192.168.1.119) 에서 스크립트 받기 — IP 환경에 맞게
scp js@192.168.1.119:/mnt/grasp_data/graspgen/graspgen_fr3/scripts/trajectory_to_kistar_bridge.py \
    ~/fr3_action_server.py

# dry-run 모드 (검증, 안전)
source /opt/ros/humble/setup.bash
python3 ~/fr3_action_server.py --side right --action-name /whitepc/follow_joint_trajectory --dry-run

# 또는 실 운영 (10% 속도, e-stop 손에)
python3 ~/fr3_action_server.py --side right --action-name /whitepc/follow_joint_trajectory --max-vel 0.1
```

기대 출력 (성공 시):
```
bridge ready: action=/whitepc/follow_joint_trajectory → /franka/arm_target/right @ 100Hz, max_vel=0.30, DRY-RUN
```

#### 옵션 B — 자체 replay 스크립트 작성 (KISTAR 거치지 않고 직접 motor 명령)

최소 30 줄 Python 예시 (action 받아서 시간 따라 재생만):

```python
import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
import time

class ReplayServer(Node):
    def __init__(self):
        super().__init__('fr3_replay_server')
        self._server = ActionServer(
            self, FollowJointTrajectory,
            '/whitepc/follow_joint_trajectory',
            execute_callback=self.execute_cb)

    def execute_cb(self, goal_handle):
        traj = goal_handle.request.trajectory
        joint_names = list(traj.joint_names)
        points = list(traj.points)
        self.get_logger().info(
            f"받음: {len(points)} points, joints={joint_names}, "
            f"총시간={points[-1].time_from_start.sec}."
            f"{points[-1].time_from_start.nanosec//10**6:03d}s")

        t_start = time.time()
        for p in points:
            target_t = (t_start + p.time_from_start.sec
                        + p.time_from_start.nanosec * 1e-9)
            while time.time() < target_t:
                time.sleep(0.001)
            # === 여기에 KISTAR shm 또는 모터 명령 호출 ===
            print(f"  t={time.time()-t_start:.3f}s  q={[f'{x:+.3f}' for x in p.positions]}")
            # write_to_kistar_shm(p.positions)

        result = FollowJointTrajectory.Result()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        goal_handle.succeed()
        return result

def main():
    rclpy.init()
    rclpy.spin(ReplayServer())

if __name__ == '__main__':
    main()
```

### 4. 등록 검증 (양쪽 PC 어디서나)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=9
ros2 daemon stop && ros2 daemon start && sleep 2
ros2 action list | grep /whitepc/follow_joint_trajectory
ros2 action info /whitepc/follow_joint_trajectory
```

기대:
```
Action: /whitepc/follow_joint_trajectory
Action clients: 1            ← planning PC 의 forwarder
Action servers: 1            ← white PC 의 (위에서 띄운) 서버
   /fr3_replay_server (또는 /fr3_arm_controller — 이름은 자유)
```

`Action servers: 0` 이면 white PC 측 노드가 안 떠있음.

---

## 통신 흐름 (참고)

```
[Planning PC]                              [White PC]
GUI → executor (HOME → pre → grasp)
   ↓ trajectory cache
forwarder ── Enter 입력 시 ──▶  /whitepc/follow_joint_trajectory  (Action goal)
                                     ↓
                                ActionServer (위에서 띄움)
                                     ↓
                                받은 trajectory 의 points 시간축 따라 재생
                                     ↓
                                KISTAR shm  또는  직접 모터 명령
                                     ↓
                                실 FR3 motion
                                     ↓
[Planning PC]
forwarder ◀── Result (success/fail) ──── 재생 완료 시
```

---

## 안전 단계

| 단계 | 모드 | white PC 명령 | 위험도 |
|---|---|---|---|
| 1 | dry-run | `--dry-run` | 0 (로그만) |
| 2 | KISTAR forward, 10% 속도 | `--max-vel 0.1` | 낮음 |
| 3 | 정상 속도 | `--max-vel 0.3` 또는 default | 운영 |

**무조건 dry-run 부터** 검증. e-stop 손에. FR3 가 뻗었을 때 닿을 만한 물건 다 치움.

---

## 트러블슈팅

| 증상 | 원인 / 해결 |
|---|---|
| `Action servers: 0` | ActionServer 노드 안 떠있음. 위 #3 다시 |
| `Goal rejected` | joint_names 순서 불일치. 우리는 fr3_joint1..7 순서 발행, 다르면 매핑 |
| ros2 action list 비어있음 | 도메인 불일치. `echo $ROS_DOMAIN_ID` 양쪽 9 인지 |
| Goal accepted 후 timeout | dry-run 인데 KISTAR shm 못 찾음. 또는 max_vel 너무 작아서 trajectory 시간 길어짐 |
| RTPS_TRANSPORT_SHM Error 자주 | DDS shared memory transport 경고. 무시 가능 |

---

## 결론

표준 ROS2 메시지 + 약속한 action 경로만 일치하면 끝. white PC 측 추가 코드는 위 예시 30 줄짜리로도 충분. 실 운영 단계에선 KISTAR forward + max_vel 안전 옵션 사용.

질문 / 메시지 형식 문제 / joint 순서 매핑 등 이슈 있으면 planning PC 운영자에게 알려주세요.
