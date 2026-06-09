# HOW TO RUN — graspgen_fr3 (5 터미널 운영)

GraspGen + SAM2 + D435 + FR3 + white PC (KISTAR) 통합. 도메인 9.

상세 변경 이력: `docs/CHANGES_2026-05-03.md`, `docs/CHANGES_2026-05-05.md`
white PC 운영자용: `docs/WHITEPC_REQUEST.md`

---

## 한 줄 요약

```
[T1] RealSense  →  [T2] MoveIt+RViz  →  [T3] executor  →  [T4] GUI  →  [T5] forwarder  →  [White PC]
```

GUI 클릭 + `r` → fake FR3 가 RViz 에서 motion → forwarder Enter → white PC 가 받아 실 motion.

---

## 전제

- 도메인 9 (white PC 와 통신)
- White PC 측 ActionServer 가 `/whitepc/follow_joint_trajectory` 에서 대기 중 (`docs/WHITEPC_REQUEST.md`)
- conda env / .venv 자동 source — `setup_env.sh` 가 처리

---

## 시작 순서

| # | 명령 (각자 별도 터미널) | 대기 |
|---|---|---|
| **정리** | `bash scripts/dev_clean.sh all` | 즉시 |
| **T1** | `bash scripts/dev_publisher.sh` | 5초 (카메라 초기화) |
| **T2** | `bash scripts/dev_moveit.sh` | 30초 (RViz + /move_action 준비) |
| **T3** | `bash scripts/dev_executor.sh` | "subscribed /grasp_targets" 떠야 |
| **T4** | `bash scripts/dev_run.sh` | cv2 GUI 창 뜸 |
| **T5** | `bash scripts/dev_forwarder.sh` | "subscribed ..." 떠야 |

각 wrapper:
- 자동 `source setup_env.sh` (ROS2 + venv + 도메인 9)
- 인자 추가 가능 (예: `bash scripts/dev_run.sh --num-grasps 1000`)

---

## 동작 흐름

GUI 창에서:
1. **마우스 클릭** (점) — `p` 키로 점 모드, `b` 로 박스 모드
2. **`r` 키** → SAM2 mask + GraspGen 추론
3. **open3d viewer 자동 팝업** (debug):
   - 객체 PC, grasp poses (게이트 색상), 카메라/world/base 좌표계
   - 게이트 통과 grasp = 초록 / 게이트 fail = 주황/노랑/빨강
4. **viewer 닫기** → snapshot 저장 (`docs/captures/grasp_check/`) + grasp publish
5. **T3 executor** 가 받아서 HOME → pre-grasp → grasp (cartesian 직선)
6. **T2 RViz** 에서 fake FR3 가 motion (visualize)
7. **T5 forwarder** 콘솔에 `◀◀ trajectory 수신 (N points, T초)`
8. **사용자 RViz 보고 OK 판단 → T5 콘솔 Enter**
9. **white PC** 가 받아서 실 FR3 motion + result 반환
10. T5 콘솔 `✓ 실행 완료`

---

## 파일 인덱스

### Wrapper 스크립트 (`scripts/dev_*.sh`)

| 스크립트 | 역할 |
|---|---|
| `dev_publisher.sh` | T1 — RealSense publisher (front cam) |
| `dev_moveit.sh` | T2 — MoveIt + RViz + fake FR3 |
| `dev_executor.sh` | T3 — grasp_executor (HOME → pre → grasp cartesian) |
| `dev_run.sh` | T4 — GUI 운영 모드 (게이트 활성, 500 후보, viewer + snapshot) |
| `dev_check.sh` | T4 대체 — GUI 디버깅 모드 (`--no-validate`, 모든 grasp) |
| `dev_forwarder.sh` | T5 — trajectory ActionClient (white PC 송출) |
| `dev_clean.sh` | 정리 (인자: pub/moveit/executor/gui/bridge/all 또는 메뉴) |

### 직접 실행되는 파일 (`scripts/*.py`)

| 파일 | 호출 위치 |
|---|---|
| `grasp_gui.py` | dev_run / dev_check |
| `grasp_executor.py` | dev_executor |
| `trajectory_to_whitepc.py` | dev_forwarder (ActionClient) |
| `trajectory_to_kistar_bridge.py` | white PC (ActionServer 측) |

### 설정 (`config/`)

| 파일 | 용도 |
|---|---|
| `cam_to_base.yaml` | Camera → FR3 base_link 4×4 변환 (수동 측정 + R_z(-90)→R_y(+140)) |
| `fr3_4f_hand_offset.yaml` | 4 지 핸드 TCP → FR3 flange offset |

---

## 주요 옵션 / 임계값

### T4 GUI (`dev_run.sh` / `grasp_gui.py`) — 게이트 + 보정

#### 게이트 (world 좌표계 기준, hardcoded)
| 변수 | 값 | 의미 |
|---|---|---|
| `MAX_REACH` | 0.855 m | base origin 거리 (FR3 reach) |
| `MIN_WORLD_Z` | 0.0 | 테이블 평면 (world z=0) 위 강제 |
| `MAX_APPROACH_WORLD_Z` | -0.766 | cos(40°) — top-down 강제 (수직 ±40°) |

`--no-validate` 로 모두 우회 (디버깅용, `dev_check.sh` 가 자동 적용).

#### CLI 옵션 (publish 직전 보정 / 후보 수)
| CLI | 기본 | 의미 |
|---|---|---|
| `--world-x-offset` | 0.0 m | publish 직전 grasp pose 의 world x 좌표에 더하는 보정. 예: `0.08` = world +x 8cm |
| `--num-grasps` | 200 (`dev_check`) / 500 (`dev_run`) | GraspGen 후보 샘플 수 |
| `--threshold` | 0.8 | discriminator score 통과 임계 |

예시:
```bash
bash scripts/dev_run.sh --world-x-offset 0.08          # world +x 8cm 보정
bash scripts/dev_run.sh --world-x-offset -0.08         # world -x 8cm 보정
bash scripts/dev_run.sh --num-grasps 1000              # 후보 수 늘리기 (top-down 비율 ↑)
bash scripts/dev_run.sh --threshold 0.9                # 더 엄격한 quality gate
```

### T3 executor (`dev_executor.sh` / `grasp_executor.py`) — 모션 / 안전

| CLI | 기본 | 의미 |
|---|---|---|
| `--approach-offset` | 0.10 m | pre-grasp 거리 (grasp 자세에서 EE -z 방향 뒤) |
| `--time-scale` | 1.0 | 송출 trajectory 시간축 스케일. >1 = 천천히 (white PC 진동 완화) |
| `--vel-scale` | 0.3 | MoveIt plan 속도 스케일 (HOME, pre-grasp). 시뮬은 1.0 가능 |
| `--planning-time` | 10.0 s | MoveIt OMPL plan 시간 한도 |
| `--jump-threshold` | 5.0 | cartesian path 의 IK wrap-around 검출 (0=비활성, 5=평균변화×5초과 reject) |
| `--joint1-tol` | 0.0 rad | cartesian path 동안 fr3_joint1 (base rotation) 움직임 제한. 0=제한없음, 0.3=±17° |

예시:
```bash
bash scripts/dev_executor.sh --approach-offset 0.15       # pre-grasp 15cm 뒤
bash scripts/dev_executor.sh --time-scale 3.0             # 3배 천천히 송출 (진동 완화)
bash scripts/dev_executor.sh --joint1-tol 0.3             # base 회전 ±17° 제한 (한바퀴 돌기 방지)
bash scripts/dev_executor.sh --time-scale 3.0 --joint1-tol 0.3  # 둘 다
```

### T2 MoveIt (`dev_moveit.sh`)

| 옵션 | 의미 |
|---|---|
| `--isolated` | `ROS_LOCALHOST_ONLY=1` 으로 white PC state 차단. IK 테스트 시 collision 회피용. T1/T3/T4 (같은 PC) 통신 영향 없음 |

```bash
bash scripts/dev_moveit.sh --isolated     # white PC state 무시
bash scripts/dev_moveit.sh                # 일반 (white PC 동기화)
```

### T1 publisher (`dev_publisher.sh`)

| env | 기본 | 의미 |
|---|---|---|
| `RS_SERIAL` | (빈값, 자동 감지) | RealSense 시리얼 명시. 다중 D435 환경에서만. 카메라 자주 교체되면 그대로 두기 |

```bash
bash scripts/dev_publisher.sh                       # 자동 감지 (권장)
RS_SERIAL=_846112071515 bash scripts/dev_publisher.sh   # 특정 카메라 강제
```

### 그리퍼 길이 — `config/fr3_4f_hand_offset.yaml`

CLI 아닌 **YAML 수정 + GUI 재시작** 으로 적용:

```yaml
T_4f_hand_tcp_to_fr3_flange:
  translation: [0.0, 0.0, 0.05]    # ← z 값이 핸드 길이 (m)
  quaternion_xyzw: [0.0, 0.0, 0.0, 1.0]
```

| 증상 | 조정 |
|---|---|
| finger 가 물체 못 닿음 | translation.z **줄임** (0.05 → 0.03 → 0) |
| finger 가 물체 박힘 | translation.z **늘림** (0.05 → 0.08 → 0.10) |

수정 후 `bash scripts/dev_clean.sh gui && bash scripts/dev_run.sh` 로 재시작.

---

## 진단 / 트러블슈팅

| 증상 | 확인 |
|---|---|
| executor `home 실패 code=-4` | `ros2 action info /fr3_arm_controller/follow_joint_trajectory` — server 가 1 개여야 함 (white PC 가 다른 action 이름 쓰는지 확인) |
| RViz 에 RealSense PC 안 뜸 | T2 가 QoS fix 후에 띄워졌는지. fix 전이면 T2 재시작 |
| forwarder `ActionServer 응답 없음` | white PC 측 server 미동작. `ros2 action list \| grep whitepc` 확인 |
| GUI CUDA OOM | 다른 프로세스가 GPU 점유 (예: graspsam 학습). `nvidia-smi` 로 확인. 같은 GPU 안 쓰면 정상 |
| 도메인 다름 | 모든 셸 `echo $ROS_DOMAIN_ID` 가 9 |

빠른 정리 + 재시작:
```bash
bash scripts/dev_clean.sh executor && bash scripts/dev_executor.sh
```

---

## 한 화면 명령

### 기본 5 터미널
```bash
# 처음부터
bash scripts/dev_clean.sh all
bash scripts/dev_publisher.sh   # T1
bash scripts/dev_moveit.sh      # T2
bash scripts/dev_executor.sh    # T3
bash scripts/dev_run.sh         # T4
bash scripts/dev_forwarder.sh   # T5

# 특정 그룹만 재시작
bash scripts/dev_clean.sh gui && bash scripts/dev_run.sh
```

### 자주 쓰는 옵션 조합 (페이스트용)

```bash
# T4 — world x 보정 (캘리브레이션 어긋날 때, 부호 +/- 환경에 맞게)
bash scripts/dev_clean.sh gui && bash scripts/dev_run.sh --world-x-offset 0.08
```

```bash
# T3 — 진동 완화 + base 회전 제한 (한바퀴 돌기 방지)
bash scripts/dev_clean.sh executor && bash scripts/dev_executor.sh --time-scale 3.0 --joint1-tol 0.3
```

```bash
# T2 — IK 테스트 격리 모드 (white PC state 차단)
bash scripts/dev_clean.sh moveit && bash scripts/dev_moveit.sh --isolated
```

```bash
# T3 + T4 동시 — pre-grasp 15cm + world x 8cm 보정
bash scripts/dev_clean.sh executor gui && bash scripts/dev_executor.sh --approach-offset 0.15 --time-scale 3.0 --joint1-tol 0.3 &
bash scripts/dev_run.sh --world-x-offset 0.08
```

### White PC

```bash
python3 ~/fr3_action_server.py --side right --action-name /whitepc/follow_joint_trajectory --dry-run
```

검증:
```bash
ros2 action info /whitepc/follow_joint_trajectory       # white PC server 등록?
ros2 topic echo /grasp_executor/last_trajectory --once  # trajectory 송출 내용
```

---

## 안전 단계

| 단계 | 모드 | 위험도 |
|---|---|---|
| 1 | 우리 PC + white PC dry-run | 0 (RViz 만 motion) |
| 2 | 우리 PC + white PC `--max-vel 0.1` | 낮음 (10% 속도 실로봇) |
| 3 | 우리 PC + white PC default | 운영 (e-stop 손에) |

무조건 1 → 2 → 3 단계적. 도메인 격리 테스트 시 `GG_DOMAIN=42 bash scripts/dev_xxx.sh`.
