# White PC — FollowJointTrajectory ActionServer 셋업 가이드

> 목표: white PC 가 `/fr3_arm_controller/follow_joint_trajectory` 액션을
> 받아서 KISTAR shared memory (또는 실 FR3) 로 forwarding.
> Planning PC 의 `trajectory_to_whitepc.py` 가 이 액션 서버에 trajectory 전송.

작성: 2026-05-05 / 작업자: white PC 운영자

---

## 1. 사전 점검

White PC 에서:

```bash
# (1) ROS2 Humble 인지
source /opt/ros/humble/setup.bash
ros2 --help    # 결과 안 보이면 ROS2 설치 부터

# (2) Python rclpy + 메시지 패키지
python3 -c "import rclpy; print('rclpy OK')"
python3 -c "from control_msgs.action import FollowJointTrajectory; print('control_msgs OK')"
python3 -c "from trajectory_msgs.msg import JointTrajectory; print('trajectory_msgs OK')"
python3 -c "from sensor_msgs.msg import JointState; print('sensor_msgs OK')"
```

없으면:
```bash
sudo apt update
sudo apt install -y \
    ros-humble-control-msgs \
    ros-humble-trajectory-msgs \
    ros-humble-sensor-msgs \
    python3-rclpy
```

**또한 `kistar_hand_ros2` 메시지 패키지 필요** (`FrankaArmTarget` 등 사용).
이미 `/shm_ros2_bridge` 가 떠있으면 빌드된 상태. 확인:

```bash
python3 -c "from kistar_hand_ros2.msg import FrankaArmTarget; print('kistar_hand_ros2 OK')"
```

없으면 KISTAR workspace 에서 colcon build 후 source:
```bash
cd ~/kistar_ws && colcon build --packages-select kistar_hand_ros2
source ~/kistar_ws/install/setup.bash
```

---

## 2. ROS_DOMAIN_ID 통일

Planning PC 와 같은 도메인이어야 통신됨. 매 셸:

```bash
export ROS_DOMAIN_ID=42    # 테스트 (격리)
# 또는
export ROS_DOMAIN_ID=9     # 실 운영 (planning PC 의 GG_DOMAIN=9 와 매치)
```

bashrc 에 영구화:
```bash
echo 'export ROS_DOMAIN_ID=9' >> ~/.bashrc
```

---

## 3. ActionServer 스크립트 가져오기

Planning PC 의 `trajectory_to_kistar_bridge.py` 가 이미 ActionServer 구현. 그대로 복사:

```bash
# white PC 에서, planning PC 로부터 scp
scp js@192.168.1.119:/mnt/grasp_data/graspgen/graspgen_fr3/scripts/trajectory_to_kistar_bridge.py \
    ~/fr3_action_server.py
chmod +x ~/fr3_action_server.py
```

(IP 192.168.1.119 는 planning PC. 환경에 맞게 변경.)

---

## 4. 실행

### 4-A. 검증 모드 (KISTAR 안 건드리고 dry-run)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42        # planning PC 와 같은 도메인
python3 ~/fr3_action_server.py --side right --dry-run
```

기대 출력:
```
bridge ready: action=/fr3_arm_controller/follow_joint_trajectory
              → /franka/arm_target/right @ 100Hz, max_vel=0.30, DRY-RUN
```

이 모드에서 planning PC 의 forwarder 가 Enter 누르면:
- Goal 받음 → trajectory 보간 + 로그만 출력 (KISTAR 명령 X)
- Result 정상 반환

### 4-B. 실 운영 (KISTAR 로 명령 전송)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=9
python3 ~/fr3_action_server.py --side right --max-vel 0.1
```

`--max-vel 0.1` = 10% 속도. 첫 시도엔 무조건 이 값. 검증 후 단계적 상향.

`--dry-run` 빠지면 `/franka/arm_target/right` 토픽으로 실 publish.
KISTAR 의 `/shm_ros2_bridge` 가 그 토픽 구독해서 shared memory 로 forward.
거기서 실 FR3 가 motion.

---

## 5. 검증

### 5-1. ActionServer 등록 확인

White PC 에서 또는 planning PC 에서 (같은 도메인):

```bash
ros2 action list | grep follow_joint_trajectory
```
기대:
```
/fr3_arm_controller/follow_joint_trajectory
```

### 5-2. Action 인터페이스 확인

```bash
ros2 action info /fr3_arm_controller/follow_joint_trajectory
```
기대:
```
Action: /fr3_arm_controller/follow_joint_trajectory
Action clients: 0
Action servers: 1
   /fr3_arm_controller     # (white PC 의 노드)
```

### 5-3. End-to-end 테스트

Planning PC 에서 forwarder 띄우고 (T5):
```bash
bash /mnt/grasp_data/graspgen/graspgen_fr3/scripts/dev_forwarder.sh
```

GUI 로 grasp 추론 → executor 실행 → forwarder 콘솔에 `◀◀ trajectory 수신` 로그 → Enter → `▶▶ goal send` → white PC 콘솔에 trajectory 보간 로그 → forwarder 콘솔에 `✓ 실행 완료`.

---

## 6. 트러블슈팅

| 증상 | 원인 / 해결 |
|---|---|
| forwarder 가 `ActionServer 응답 없음` 출력 | white PC 에서 `fr3_action_server.py` 안 떠있거나 도메인 불일치. `ros2 action list` 로 확인 |
| Goal 보내자 마자 reject | 트라젝토리의 joint_names 가 white PC 가 기대하는 순서와 다름. `KISTAR_JOINT_ORDER` (script 안 상수) 확인 |
| KISTAR 가 명령 못 받음 | `--dry-run` 떠있는지 확인. 또는 `/franka/arm_target/right` 발행 후 `/shm_ros2_bridge` 가 살아있는지 (`ros2 node list`) |
| 양쪽 ROS_DOMAIN_ID 다름 | `echo $ROS_DOMAIN_ID` 양쪽에서 확인. 달라도 토픽 list 안 보임 |
| RTPS_TRANSPORT_SHM Error 로그 자주 뜸 | DDS shared memory transport 문제. 무시 가능. 심하면 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` 추가 |
| Goal accepted 그러나 실행 안 됨 (dry-run 아닌데) | KISTAR shared memory 측 디바이스 연결 / 권한 문제. KISTAR 운영자에게 |

---

## 7. 대안 — `franka_ros2` + `ros2_control` 정식 셋업

위 방법은 빠른 셋업용 (Python ActionServer 단독). 실 운영 grade 로 가려면:

1. `franka_ros2` 설치 (`sudo apt install ros-humble-franka-ros2`)
2. `franka_arm_controller` (joint_trajectory_controller) 설정한 controllers.yaml 작성
3. `ros2_control_node` + spawner 띄움 → `/fr3_arm_controller/follow_joint_trajectory` 자동 생성
4. Hardware interface 가 직접 FR3 에 명령 전달 (KISTAR 우회)

이 방식의 장점:
- Tolerance 자동 검사 (path_tolerance / goal_tolerance)
- 실시간 piping (controller 가 ros2_control 의 update loop 안에서 동작)
- Joint state feedback 정확

단점:
- 셋업 복잡 (URDF + controller config + hardware plugin)
- 기존 KISTAR 인프라 사용 안 함

→ 처음엔 Python ActionServer 로 검증, 나중에 `franka_ros2` 로 이관 권장.

---

## 8. 안전 체크리스트 (실로봇 모드)

- [ ] e-stop 손에
- [ ] `--max-vel 0.1` (10%) 로 시작
- [ ] `--dry-run` 으로 trajectory 흐름 검증부터
- [ ] forwarder 의 콘솔 출력 확인 (Goal accepted → 실행 완료)
- [ ] FR3 가 뻗었을 때 닿을 만한 물건 다 치움
- [ ] KISTAR 의 shared memory 측 e-stop 도 활성

---

## 9. 빠른 참조

White PC 한 줄 시작:

```bash
# 검증 모드 (안전, 권장 첫 시작)
source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=42 && python3 ~/fr3_action_server.py --side right --dry-run
```

```bash
# 실 운영 (e-stop 손에)
source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=9 && python3 ~/fr3_action_server.py --side right --max-vel 0.1
```
