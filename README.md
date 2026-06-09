# GraspGen + SAM2-Large + FR3 + D435 통합

NVIDIA GraspGen 기반 6-DOF grasp 예측을, FR3 7DOF 로봇 + 4지 로봇핸드 +
RealSense D435 (wrist-mounted egocentric) 환경에 맞춰 통합한 파이프라인.

논문(NVIDIA GraspGen §4.5) 의 실로봇 셋업(UR10 + D435 + SAM2 + cuRobo + NVBlox)
에서 로봇/그리퍼만 FR3 + 4지 핸드로 교체. **GraspGen 은 grasp pose 만 출력**
하고, 핸드 closing 명령은 외부에서 처리.

## 입력/출력
- 입력: 사용자 prompt (`(x, y)` 클릭 한 점 또는 `(x1, y1, x2, y2)` 박스)
- 처리: D435 RGB-D → SAM2-Large 마스크 → object PC → GraspGen → FR3 flange pose
- 출력: `(N, 4, 4)` SE(3) 변환 (FR3 base_link → flange), score 내림차순

## 디렉토리 구조

```
/mnt/grasp_data/graspgen/
├── GraspGen/                   # NVlabs/GraspGen + uv venv (.venv)
├── GraspGenModels/             # HF adithyamurali/GraspGenModels
│   └── checkpoints/
│       ├── graspgen_robotiq_2f_140.{yml,_gen.pth,_dis.pth}   ← 메인
│       ├── graspgen_franka_panda.*
│       └── graspgen_single_suction_cup_30mm.*
├── sam2/                       # facebookresearch/sam2 + sam2_hiera_large.pt
└── graspgen_fr3/               ← 본 저장소
    ├── pipeline/
    │   ├── capture.py          # D435Capturer (RGB-D + intrinsics)
    │   ├── segmenter.py        # SAM2Segmenter (point/box prompt)
    │   ├── pc_extractor.py     # mask+depth → 2048-pt object PC (base frame)
    │   ├── grasp_inference.py  # GraspGenInference (Robotiq 2F-140 default)
    │   ├── frame_adapter.py    # Robotiq TCP → FR3 flange
    │   └── main.py             # build_pipeline + get_grasp_poses
    ├── config/
    │   ├── fr3_4f_hand_offset.yaml     # 4지 핸드 TCP offset (사용자 측정)
    │   └── cam_to_base.yaml            # hand-eye calibration 결과 (사용자 생성)
    ├── scripts/
    │   ├── verify_pipeline.py  # Phase 3 검증
    │   └── visualize_results.py # 결과 PNG 렌더
    └── docs/
        ├── test_results.md     # verify_pipeline 자동 보고서
        └── captures/           # 검증 시 저장된 RGB / depth / PC / grasps
```

## 설치 상태 (Phase 0~1 완료)

설치는 이미 끝나 있음 (Phase 1 완료). 새로 셋업할 경우:

```bash
# Python 환경
cd /mnt/grasp_data/graspgen/GraspGen
source .venv/bin/activate
export PATH="$HOME/.local/bin:/usr/local/cuda-12.1/bin:$PATH"
export CUDA_HOME=/usr/local/cuda-12.1
export TORCH_CUDA_ARCH_LIST="8.9"   # RTX 4080 (sm_89)

# 검증
python -m pytest tests/test_inference_installation.py -v   # 4/4 pass
python scripts/test_smoke.py                                # GraspGen + SAM2 OK
```

상세 환경 (확인된 stack):
- Python 3.10.20 (uv venv), torch 2.1.0+cu121
- CUDA 12.1.105 minimal toolkit (apt, /usr/local/cuda-12.1)
- pointnet2_ops compiled for sm_89
- SAM2 setup.py 패치 적용됨 (`with_options(no_python_abi_suffix=True)` 제거)
- 메인 체크포인트: `graspgen_robotiq_2f_140` (PointNet backbone)

## 1. Hand-eye calibration (D435 → FR3 base_link)

D435가 FR3 wrist 에 마운트되어 있으면 calibration 결과는 정적이지 않음
(`T_cam_to_flange` 만 정적). 매 프레임 FR3 FK 로 `T_cam_to_base` 를 계산해서
`get_grasp_poses(..., T_cam_to_base=...)` 에 전달하는 게 정석.

D435 가 외부에 정적 마운트되면 한 번만 calibration:

### 절차 (eye-on-hand 기준)
1. ArUco / Charuco 보드를 워크스페이스 정중앙에 고정.
2. FR3 를 보드가 잘 보이는 자세 30~50개에서 정지 → 각 자세마다:
   - `T_base_to_flange[i]` (FK 결과, robot 컨트롤러에서 직접)
   - D435 RGB 1장 + ArUco corner detection → `T_cam_to_target[i]`
3. AX = XB 형태로 풀어서 `T_flange_to_cam` 계산.
   - OpenCV `cv2.calibrateHandEye()` (5가지 알고리즘 중 `CALIB_HAND_EYE_TSAI` 또는
     `CALIB_HAND_EYE_PARK` 권장).
   - 또는 `easy_handeye` (ROS) 사용.
4. 결과를 `config/cam_to_base.yaml` 에 저장:

```yaml
# wrist-mounted: 매 프레임 갱신해야 하므로 이 파일은 정적 case 전용.
# 이름과 달리 "T_cam_to_base" 가 아닌 "T_cam_to_flange" 가 본질.
T_cam_to_base:   # 4×4 row-major
  - [..., ..., ..., ...]
  - [..., ..., ..., ...]
  - [..., ..., ..., ...]
  - [0.0, 0.0, 0.0, 1.0]
```

5. 검증: 알려진 위치(테이블 코너 등)에 작은 마커를 두고 D435 PC 가
   base_link frame 에서 그 좌표에 떨어지는지 확인.

### Wrist-mounted 사용법

매 프레임:
```python
T_base_to_flange = fr3_fk(joint_positions)        # 7-DOF FK
T_flange_to_cam  = load_static_handeye()           # 위에서 calibrate
T_cam_to_base    = np.linalg.inv(T_base_to_flange @ T_flange_to_cam)
# 주의: 좌표계 방향에 따라 inverse 위치 달라짐. 반드시 sanity-check.
grasps_flange, scores = get_grasp_poses(components, prompt, T_cam_to_base)
```

## 2. 4-finger hand TCP offset 측정

`config/fr3_4f_hand_offset.yaml` 의 두 transform 을 채워야 함.

### `T_4f_hand_tcp_to_fr3_flange` (그리퍼 종류별 **필수 변경**)

- 의미: FR3 flange 면 → 닫힌 그립 중심 (4지 finger tip 컨버전스 지점)
- 측정 방법:
  1. 4지 핸드를 flange (panda_link8) 에 마운트.
  2. 핸드를 닫힌 자세로 두고, flange 면 중심에서 손가락 끝 컨버전스 지점까지
     z 축 거리 측정 (CAD 또는 자).
  3. 통상 z 음방향 평행이동 (gripper 가 +z 방향으로 뻗어나감).
- 예시값:
  - Franka Hand: z = -0.1034 m
  - Robotiq 2F-140: z ≈ -0.18 m
  - 우리 4지 핸드: **측정 후 교체** (현재 placeholder -0.10 m)

### `T_robotiq_tcp_to_4f_hand_tcp` (대부분 identity)

- 의미: GraspGen 학습 가정 (Robotiq 2F-140 TCP: 닫힌 finger pad 중심,
  +Z=approach, +X=closing) 과 우리 4지 핸드 TCP 정의 간 차이.
- identity 로 두는 조건: 4지 핸드 TCP 도 같은 정의 (닫힌 그립 중심,
  +Z=approach, finger 닫힘이 +X) 면 OK.
- 조정 필요한 경우:
  - finger pad 가 Robotiq 기준점보다 앞/뒤로 어긋남 → 작은 z translation
  - finger 닫힘 축이 +X 가 아닌 다른 축 → quaternion 회전

작성한 yaml 은 `FrameAdapter.from_yaml()` 가 읽어서 우-곱:
```
grasps_flange = grasps_robotiq @ (T_robotiq_tcp_to_4f_hand_tcp @ T_4f_hand_tcp_to_fr3_flange)
```

## 3. 사용 예시

### 단일 호출 (책상 위 단일 물체, 점 prompt)
```python
import numpy as np
from pipeline.main import build_pipeline, get_grasp_poses

components = build_pipeline()  # D435 open + SAM2/GraspGen 로드 (~3초)

# wrist-mounted: 매 프레임 FK 로 갱신
T_cam_to_base = compute_cam_to_base_from_fk(joint_positions)

# 사용자가 RGB 한 장 보고 클릭한 픽셀 좌표
grasps_flange, scores = get_grasp_poses(
    components, prompt=(320, 240), T_cam_to_base=T_cam_to_base,
)

# 가장 confident 한 grasp
best = grasps_flange[0]    # 4×4 (base_link → flange)
best_score = scores[0]
print(f"target flange pose:\n{best}\nscore={best_score:.3f}")

# 이 pose 로 IK 풀어서 FR3 motion plan → 도달 → 4지 핸드 closing 명령 (외부)
```

### 박스 prompt (사용자가 GUI 에서 박스 그림)
```python
grasps_flange, scores = get_grasp_poses(
    components, prompt=(280, 200, 360, 300),  # x1, y1, x2, y2
    T_cam_to_base=T_cam_to_base,
)
```

### 파이프라인 컴포넌트 직접 사용 (디버깅용)
```python
rgb, depth, K = components.capturer.get_frame()
mask = components.segmenter.segment_by_point(rgb, (320, 240))
pc   = components.extractor.extract(mask, depth, K, T_cam_to_base)
grasps_robotiq, scores = components.grasp_model.predict(pc - pc.mean(0))
grasps_robotiq[:, :3, 3] += pc.mean(0)   # restore frame
grasps_flange = components.adapter.transform(grasps_robotiq)
```

### 검증 / 시각화
```bash
# 통합 검증 (sample + D435 + adapter sanity)
python scripts/verify_pipeline.py --mode all

# 결과 PNG 렌더 (RGB+mask, depth, PC+grasps, score 분포)
python scripts/visualize_results.py
xdg-open docs/captures/d435/viz_d435.png
```

## 4. 알려진 한계

- **Text prompt 미지원**: SAM2-Large 는 점/박스 prompt 만 받음. 추후
  Grounded-SAM2 또는 OWL-ViT + SAM2 로 확장 예정 (`segmenter.py` 의
  `segment_by_text` 메서드는 NotImplementedError 로 placeholder 만 둠).
- **4-finger hand 학습 미스매치**: GraspGen 은 Robotiq 2F-140 으로 학습됨.
  핸드 작동폭/finger 길이가 크게 다르면 추론은 동작해도 success rate 저하.
  fine-tuning 필요할 수 있음 (논문 §4.4 + Isaac Sim grasp validation).
- **Continuous segmentation 비현실적**: SAM2-Large 는 ~224M params, D435
  30 fps 못 따라감. trigger-based 호출 (사용자 클릭 시점에만 segment) 권장.
- **Mask boundary 노이즈**: SAM2 mask 가장자리에 depth 튀는 픽셀이 들어옴
  → `pc_extractor.py` 가 Open3D `remove_statistical_outlier` 적용 (논문 §6.9).
  필요시 `outlier_std_ratio` 더 작게 (예: 1.5) 조정.
- **Hand-eye calibration 미반영 시**: `cam_to_base.yaml` 없으면 grasps 가
  cam frame 기준이라 FR3 motion plan 에 직접 사용 불가.
- **CUDA 12.1 토오 고정**: pointnet2_ops 컴파일이 cu121 toolkit 에 묶임.
  CUDA 업그레이드 시 재컴파일 필요.
- **4지 핸드 collision check 외부 처리**: GraspGen score 는 grasp 자세의
  학습 분포 신뢰도일 뿐, 4지 핸드 finger 와 환경 충돌은 별도 검사 필요
  (cuRobo / NVBlox / FCL 등으로 후처리 권장 — 논문 §4.5 동일).

## 5. Phase 진행 현황

- [x] **Phase 0**: Docker 28.3.3 OK, NVIDIA driver 575.64.03, RTX 4080 SUPER.
       nvidia-container-toolkit 미설치 (Phase 1 호스트 venv 진행이라 보류).
- [x] **Phase 1**: uv venv + GraspGen + SAM2-Large + 의존성 설치, smoke test 통과.
- [x] **Phase 2**: pipeline/ 6 파일 + config yaml 작성, import & FrameAdapter unit OK.
- [x] **Phase 3**: verify_pipeline.py 작성 + D435 실캡처로 풀파이프라인 검증, 시각화 PNG 생성.
- [x] **Phase 4**: 본 README + 사용 가이드.
- [x] **RX-1**: dex_ros `kistar_ws` 빌드 (5 패키지) + RViz launch 검증 (TF 정합).
- [x] **RX-2**: `grasp_publisher_node.py` (PoseArray → /grasp_targets, latched QoS) — e2e publish 검증 완료.
- [x] **RX-3**: `grasp_gui.py` 실시간 D435 + 마우스 점/박스 prompt + 'r' 키 grasp.
- [x] **RX-4**: `grasp_executor.py` (/grasp_targets → reach 필터 → pre-grasp retreat → MoveGroup plan/execute, 단계별 confirm). `ee_link=fr3_link8`.
- [x] **RX-5**: 옆 PC ROS2 통신 100% 검증 (192.168.1.200, domain 9, /shm_ros2_bridge + 8 토픽). KISTAR 인터페이스 발견.
- [x] **RX-6**: `pipeline/segmenter.py:segment_by_text` GroundingDINO wiring (placeholder, 설치 시 자동 활성).
- [x] **RX-7B**: `trajectory_to_kistar_bridge.py` (MoveIt FollowJointTrajectory → /franka/arm_target/{side} stream). 옵션 B (옆 PC 무수정) 구현.
- [x] **RX-8**: `whitepc_check.py` 옆 PC 측 5-항목 read-only 검증 스크립트.
- [x] **RX-9**: `start_all.sh` 한 터미널 통합 실행 (RViz + bridge + executor + GUI).
- [x] **RX-10**: `setup_env.sh` 단일 source 환경 + `HOW_TO_RUN.md` Phase A→D 매뉴얼.
- [ ] **RX-11**: `kistar_hand_control.py` 토픽 이름 (`/hand_target` → `/hand/target/{side}`) + OPEN/CLOSE_CONFIG 16-DOF 실측치 반영.
- [ ] **RX-12**: 실로봇 motion (Phase D) 첫 시도 + max-vel 0.1 단계별 검증.

## 6. ROS2 통합 (RX phase)

dex_ros (`/mnt/grasp_data/dex_ros`) 의 `kistar_ws` 워크스페이스 + 본 프로젝트의 ROS2 노드들로 e2e 파이프라인 구성.

### 6.0 최근 변경 요약 (2026-04-30 ~ 05-01)

**작업**:
- dex_ros `kistar_ws` 빌드 (issue 5종 fix: empy 4→3 다운그레이드 / git merge conflict resolve / 끊긴 symlink 재연결 / 빈 launch 디렉토리 / 미지원 xacro 파라미터 + `gazebo` arg).
- 본 프로젝트에 ROS2 노드 5종 신규: `grasp_publisher_node`, `grasp_gui`, `grasp_executor`, `trajectory_to_kistar_bridge`, `whitepc_check`, `kistar_hand_control` (placeholder).
- 옆 PC (192.168.1.200) ROS2 통신 검증: `/shm_ros2_bridge` 1 노드 + 8 토픽 (`/franka/arm_{state,target}/{left,right}`, `/hand/{state,target}/{left,right}`). arm_state 100Hz 수신 + arm_target/hand_target subscriber 1개 (옆 PC bridge).
- `cam_to_base.yaml` 회전 부호 수정 — 사용자 지정 `R_y(+50°)` → 실제 `R_y(+140°)` (천장 보던 cam → 140° tilt) 반영. 이전 reach 0/100 → 100/100 으로 정상화.
- 통합 실행: `start_all.sh` 한 줄로 RViz + bridge + executor + GUI 전부, GUI 종료 시 자동 cleanup.

**중요 발견 (옆 PC 인터페이스)**:
- 옆 PC `/shm_ros2_bridge` 가 받는 건 **trajectory 가 아닌 joint-level absolute target** (`FrankaArmTarget = float64[7] joint_targets, uint8 arm_id`). 시간/속도 필드 없음.
- 따라서 우리 측에서 MoveIt JointTrajectory 의 시간축을 풀어 매 timestep `/franka/arm_target/{side}` 로 publish 해야 함 → `trajectory_to_kistar_bridge.py` 가 그 역할.
- 토픽이 left/right 분리 (kistar_hand_control 의 `/hand_target` 도 `/hand/target/right` 로 수정 필요 — RX-11).
- `/hand/state` 0Hz (핸드 H/W 미연결, arm 만으로 진행 가능).

**검증 환경**:
- 이 PC: RTX 4080 SUPER, CUDA 12.1, ROS2 humble, Python 3.10.20 (uv venv) — graspgen + sam2 + torch + rclpy 한 venv 동시 import OK.
- LAN: 이 PC 192.168.1.119 ↔ 옆 PC 192.168.1.200, ping 1ms, ROS_DOMAIN_ID=9 통신 검증.

### 6.0b 변경 / 트러블슈팅 (2026-05-01)

**아키텍처 단순화**:
- `grasp_executor.py` 전면 재작성 → **워커 스레드 + 큐 패턴**.
  - 콜백은 큐에 enqueue 만 (즉시 return), 워커가 plan/execute 처리.
  - `rclpy.spin_until_future_complete` 재귀 spin 으로 두 번째 메시지 못 받던 문제 해결.
  - 매 cycle: HOME 이동 → IK 검증 → goal-set 순차 plan/execute → "위치 수신 대기".
  - IK/plan 실패 시 명확히 사유 출력 + HOME 복귀 + 대기.
- `grasp_gui.py` 전면 재작성 → **단순화 + goal-set 전송**.
  - r 키 → top-1 좌표 콘솔 출력 + 유효한 모든 grasp 를 PoseArray 에 담아 publish.
  - 검증 (reach < 0.855m / z >= 0.02m / approach z_axis < -0.5).
  - 실패 시 "❌ 생성 불가" + 사유 출력, 전송 안 함.
  - 성공 시 "→ /grasp_targets 전송 완료 (N개 goal-set)".
- 백업 보존: `grasp_executor.py.bak.complex`, `grasp_gui.py.bak.complex`.

**fake hardware motion 동작 fix** (RViz 가 안 움직이던 문제):
- `fr3_kistar_moveit_bringup.launch.py` 가 FollowJointTrajectory controller 안 띄움 → **`fr3_kistar_moveit_real.launch.py use_fake_hardware:=true`** 사용해야 RViz 모션 보임. (CONTROL_FAILED, error_code=-4 해결)
- `fr3_ros_controllers.yaml` (`install/franka_kistar_moveit_config/share/.../config/`) 에서 `command_interfaces: effort` → **`position`** 변경 필수. fake hw 는 dynamics 시뮬 없어서 effort 가 state 로 안 변환됨. `.bak` 으로 원본 백업 (실로봇 가면 다시 effort 로). 빌드된 install 만 패치, source 는 이미 position.
- `/joint_states` publisher 중복 (8개) → 중복 launch 누적이 원인. `pkill -9 -f planning_scene_static` + `pkill -9 -f joint_state_publisher` + 단일 launch 만.
- `/joint_states` 의 standalone `joint_state_publisher` (default 자세 publish) 가 `fake_hw_joint_state_publisher` (broadcaster) 와 경쟁 → RViz 점프. 둘 다 같은 executable 이라 `pkill` 시 두 노드 다 죽지 않게 `__node:=joint_state_publisher` 만 PID 매칭해서 kill.

**파이프라인 motion 성공률 향상**:
- OMPL 의 "Unable to sample any valid states for goal tree" → goal pose 가 collision 안 또는 IK 해 부재. avoid_collisions=False IK 는 통과해도 OMPL 의 collision-aware sampling 다 reject → 4지핸드 finger 가 테이블에 박히는 것.
- **`scripts/disable_hand_collision.py` 추가**: AllowedCollisionMatrix 에 hand link 들 default_entry=true → 충돌 무시. ROS_DOMAIN_ID 진단 + 30초 timeout. **launch 재시작 시마다 1회 호출 필요** (런타임만, 영구 저장 X).
- HOME pose 변경: 기본 `joint2=-π/4` (수직) → **`(π/4, 0.2, 0, -π/2, 0, π/2+0.2, π/4)`** (테이블 위 reach-ready, joint1 +y bias). 테이블 면 위 grasp plan 성공률 ↑.
- `velocity_scaling` 0.3, `orientation tolerance` 0.4 rad, `planning_time` 10s, `num_attempts` 10.
- Goal-set planning (논문 §4.5): GUI 가 유효한 모든 grasp 전송, executor 가 IK + plan 통과 첫 번째 실행. 실패 누적 시 "장애물/IK" 사유 출력 + HOME 복귀.

**카메라 / D435 통합**:
- `--ros-camera` 플래그 활성화 권장: GUI 가 `pyrealsense2` 직접 점유 대신 ROS 토픽 (`/front_cam/front/color/image_raw`, `/aligned_depth_to_color/...`) 구독. **RViz depth + GUI 동시 동작**.
- 직접 점유 시 `realsense2_camera_node` 와 충돌 (`Device or resource busy` 또는 `xioctl VIDIOC_S_FMT`).
- `pipeline/capture_ros.py:RosCameraCapturer` 사용. ns 기본 `/front_cam/front`.

**ArUco calibration 도입 (시도, 미해결)**:
- `scripts/generate_aruco_marker.py`: PNG 인쇄용 마커 생성 (DICT_4X4_50 default).
- `scripts/calibrate_camera.py`: D435 → solvePnP → 터미널에 4×4 + `cam_to_base.yaml` 붙여넣기 블록 출력 (파일 자동 덮어쓰기 없음).
- 실측 1회: 50mm 마커, world (0.535, 0, 0.200), 30 sample → std 0.5/4.5mm (안정 검출), cam in base = (0.426, 0.291, 0.768).
- **결과 grasp 성능이 줄자 측정값보다 떨어짐** → yaml 을 줄자 측정값으로 복원, ArUco 결과는 주석으로 보존.
- 의심 원인 (해결 보류): (1) base 의 Rx(+45°) 가정이 부정확, (2) 테이블이 base 와 같이 45° 기울어져 마커 face 방향이 world +Z 가정과 어긋남, (3) marker 검출 std z=4.5mm 가 angle 오차로 증폭.
- ArUco dict 미스매치도 한 번 발생: 우리 generator 는 DICT_5X5_100 default 였는데 인쇄된 마커는 DICT_4X4. `--marker-dict DICT_4X4_50` 로 일치시킴.

**GraspGen TCP / 4-finger hand 매핑**:
- `pipeline/frame_adapter.py`: GraspGen Robotiq 2F-140 TCP → flange 변환. yaml `T_4f_hand_tcp_to_fr3_flange.translation` 의 부호/크기에 민감.
- `config/fr3_4f_hand_offset.yaml` 의 z translation 이 핸드 finger tip 위치 결정 — 음수면 flange 가 TCP 뒤쪽, 양수면 앞쪽 (approach 방향). 사용자 setup 따라 측정 필요.
- 잘못된 값으로 grasp pose flange 가 테이블 밑 (z<0) 으로 떨어지는 케이스 발견 → "z 너무 낮음" 검증 실패.
- `pc_extractor.py` 의 변환 부호 시험 중 (사용자 직접 `T_inv @ p_cam` 으로 수정 / 다시 `T @ p_cam` 복원). yaml 의 활성 행렬이 정방향인지 역행렬인지에 따라 호환되는 코드 경로 다름.

**검증 결과 요약 (2026-05-01 종료 시점)**:
- ✓ home → grasp pose motion RViz 안에서 동작
- ✓ 매 r 키 → 새 pose 큐잉 + 자동 처리 (메시지 유실 없음)
- ✓ Goal-set iteration 동작 (failed pose 자동 skip)
- ✓ ROS 카메라 공유 모드 (RViz + GUI 동시)
- ⚠ Grasp 정확도 — finger tip 이 물체 약간 빗나감 (calibration / hand offset 어디 문제인지 불확실)
- ❌ ArUco calibration — 도입했으나 grasp 성능 더 안 좋아져 비활성

### 6.0c 다음 단계 (2026-05-02 시작 시 진행)

**우선순위 순서**:

1. **Base orientation 실측 확인** (가장 중요)
   - FR3 베이스가 정말 Rx(+45°) 기울어져 있나? 줄자/각도기로 정면 측정.
   - 만약 사실은 수평 (Rx=0°) 이면 메모리/yaml 의 모든 +45° 가정이 잘못 → cam_to_base, ArUco roll 모두 영향.
   - 실험: ArUco 재시도 with `--marker-roll 0 --marker-x 0.535 --marker-y 0 --marker-z 0.200` (base 가 수평이라 가정).
     - 결과가 줄자값과 가까우면 base = 수평 확정.
     - 다르면 다른 회전 (Ry? Rz?) 가능성 검토.

2. **Hand offset (`fr3_4f_hand_offset.yaml`) 실측**
   - 핸드 닫은 자세에서 flange 면 → finger tip 컨버전스 점까지 직접 측정 (자/캘리퍼).
   - 부호 결정: flange 가 TCP 뒤 (로봇 쪽) 면 음수, 앞 (물체 쪽) 이면 양수.
   - 예상값: 5~10cm 범위. 측정값으로 yaml 갱신.

3. **물체 grasp 정확도 시각 검증** (RViz 만으로)
   - 알려진 위치 (예: x=0.5, y=0, z=0.05) 에 작은 물체 (5cm cube) 두기.
   - GUI 클릭 + r → 출력 EE pose 가 그 위치와 일치하는지 비교.
   - 차이 > 2cm 면 calibration 또는 hand offset 문제 → 1, 2 다시.

4. **ArUco 재시도 (조건 개선)**
   - 더 큰 마커: 100mm 이상 → solvePnP 정확도 ↑ (`generate_aruco_marker.py --size-mm 150`).
   - 마커 위치 다양화: 1번 위치 외에 (0.4, 0.1, ?) 같은 여러 위치 평균화.
   - base orientation 확정 후 정확한 `--marker-roll/pitch/yaw` 입력.

5. **RX-11: KISTAR hand control 토픽/config**
   - `kistar_hand_control.py` 토픽 `/hand_target` → `/hand/target/{side}` 변경.
   - OPEN_CONFIG/CLOSE_CONFIG 16-DOF 실측치 (현재 placeholder).

6. **RX-12: 실로봇 첫 motion (max-vel 0.1)**
   - e-stop 손에 들고, 옆 PC 에 `trajectory_to_kistar_bridge.py --max-vel 0.1 --dry-run` → 검증 후 dry-run 떼기.
   - `fr3_ros_controllers.yaml` 의 `command_interfaces: position` → **`effort` 로 복원** 필수 (실로봇 토크 제어).
   - 단계: home → retreat (안전 거리) → grasp pose → (외부 hand close) → lift → home.

7. **(장기) goal-set 자동 fine-tuning**
   - 논문 §4.4 의 IsaacSim 학습 환경에서 KISTAR 4-finger 핸드 fine-tune 검토.
   - 현재 Robotiq 2F-140 pretrained 라 4지 핸드와 grip kinematics mismatch → success rate 한계.

**즉시 검증 가능한 빠른 체크 (5분)**:
```bash
# A. Base 실제 회전 시각 확인
ros2 launch franka_kistar_bringup fr3_kistar_moveit_real.launch.py use_fake_hardware:=true
# RViz 에서 fr3_link0 frame axes 가 world frame axes 와 평행한지 보기
# → 평행이면 base = 수평 (Rx=0°), 기울어 있으면 그 각도가 실제 base 회전

# B. 핸드 길이 실측
# 4지 핸드를 닫은 자세로 두고
# flange 면 → finger tip 거리를 자/캘리퍼로 측정 (보통 5~10cm)
# → fr3_4f_hand_offset.yaml 의 translation z 에 음수로 입력
```

### 6.1 환경 sourcing — 한 줄

```bash
source /mnt/grasp_data/graspgen/graspgen_fr3/setup_env.sh
```

`setup_env.sh` 가 자동으로:
1. miniconda PATH 제거 (rosidl 빌드/실행 충돌 방지)
2. `/opt/ros/humble`, `franka_ros2_ws`, `dex_ros/kistar_ws` source
3. uv venv `GraspGen/.venv` 활성 (rclpy + graspgen + sam2 + torch 모두 import 가능)
4. CUDA 12.1 toolkit PATH 설정
5. ROS_DOMAIN_ID 설정 (기본 42, 옆 PC 통신 시 `GG_DOMAIN=9 source ...`)
6. 작업 디렉토리 이동

옆 PC 와 통신 모드:
```bash
GG_DOMAIN=9 source /mnt/grasp_data/graspgen/graspgen_fr3/setup_env.sh
```

### 6.2 ROS2 토픽 / 데이터 흐름

```
[D435]
  │ rgb,depth,K
  ▼
[grasp_gui.py 또는 grasp_publisher_node.py]   ← 본 프로젝트 (planning PC)
  │ SAM2 mask + GraspGen + FrameAdapter
  ▼ /grasp_targets  geometry_msgs/PoseArray  (frame=fr3_link0, latched QoS)
[grasp_executor.py]                           ← 본 프로젝트 (planning PC)
  │ pre-grasp retreat + MoveGroup action
  ▼ /move_action  moveit_msgs/MoveGroup
[move_group + planning_scene]                 ← dex_ros + franka_ros2 (planning PC)
  │ trajectory
  ▼ /fr3_arm_controller/follow_joint_trajectory  control_msgs/FollowJointTrajectory
[trajectory_forwarder.py]                     ← dex_ros (planning PC)
  │ JointTrajectory
  ▼ /trajectory_commands  trajectory_msgs/JointTrajectory   ← 네트워크 경계
[trajectory_subscriber.py]                    ← dex_ros (robot PC)
  │ libfranka / shared mem
  ▼
[FR3 실로봇]

병렬:
[kistar_hand_control.py]                      ← 본 프로젝트 (planning PC)
  ▼ /hand_target  kistar_hand_ros2/HandTarget
[KISTAR controller PC]                        ← 사용자 측 (robot PC)
```

### 6.3 본 프로젝트 ROS2 스크립트 / 통합 실행

| 파일 | 어디서 | 역할 |
|---|---|---|
| **`scripts/start_all.sh`** ⭐ | 이 PC (1셸) | RViz + MoveIt + bridge + executor + GUI 모두 한 번에. fake/real 모드. GUI 종료 시 자동 cleanup. |
| `scripts/grasp_publisher_node.py` | 이 PC | D435 캡처 → 점/박스 prompt → grasp 추론 → `/grasp_targets` PoseArray publish (latched, frame=fr3_link0). 1회 실행. |
| `scripts/grasp_gui.py` | 이 PC | 실시간 D435 RGB 윈도우 + 마우스 점/박스 prompt + `r`=grasp + 자동 publish. `p/b/m/s/c/q` 키 토글. |
| `scripts/grasp_executor.py` | 이 PC | `/grasp_targets` subscribe → reach 필터 → pre-grasp retreat (-10cm) → MoveGroup plan + execute. `--auto-confirm` 없으면 y/N. ee_link=fr3_link8. |
| `scripts/trajectory_to_kistar_bridge.py` | 이 PC | MoveIt FollowJointTrajectory action server → 매 timestep `/franka/arm_target/{side}` (FrankaArmTarget) publish. `--dry-run` 옵션. `--max-vel 0.1` 안전 모드. |
| `scripts/whitepc_check.py` | **옆 PC** (또는 이 PC) | 옆 PC 측 5-항목 read-only 검증 (bridge alive, arm/hand state Hz, target subscriber count). 실로봇 명령 안 보냄. |
| `scripts/kistar_hand_control.py` | 이 PC | `/hand_target` publish (open / close / grasp+monitor). **TODO**: 토픽 `/hand/target/{side}` 로 수정 + OPEN/CLOSE_CONFIG 16-DOF 실측치. |
| `setup_env.sh` | 이 PC | 모든 환경 sourcing 한 줄에 + ROS_DOMAIN_ID 자동 (기본 42, GG_DOMAIN=9 override). |
| `HOW_TO_RUN.md` | (문서) | Phase A→D 진행 매뉴얼, 사전 체크리스트, troubleshooting 12종. |

### 6.4 통합 실행 — 한 줄 (`start_all.sh`)

```bash
cd /mnt/grasp_data/graspgen/graspgen_fr3
./scripts/start_all.sh                # fake 모드 (격리 domain 42, dry-run, 옆 PC 영향 0)
```

자동으로 (background): MoveIt+RViz launch → /move_action ready 대기 → trajectory bridge --dry-run → grasp_executor --auto-confirm. 마지막에 GUI 가 foreground 로 뜸. GUI 창 닫거나 `Ctrl-C` → 모든 background 자동 cleanup.

옵션:
```bash
./scripts/start_all.sh --gui-only     # GUI 단독 (no ROS, no RViz, 가장 가벼움)
./scripts/start_all.sh --no-auto      # executor y/N 인터랙티브 (background 라 비추)
./scripts/start_all.sh real           # 실로봇 (domain 9, max-vel 0.1, e-stop)
```

로그: `/tmp/graspgen_logs/{moveit,bridge,executor}.log`. 다른 셸에서 `tail -f /tmp/graspgen_logs/*.log` 로 모니터링.

### 6.5 단일 PC 검증 (fake hardware 모드, 분리 셸)

`start_all.sh` 안 쓰고 디버깅/세부 제어할 때. 총 4 셸 필요. 각 셸에서 6.1 sourcing 부터 실행.

**셸 1** — RViz + MoveIt2 (fake hw):
```bash
ros2 launch franka_kistar_bringup fr3_kistar_moveit_bringup.launch.py use_fake_hardware:=true
```
RViz 가 떠야 함. world / fr3_link0 / table / KISTAR hand 모델 확인.

**셸 2** — grasp executor (대기):
```bash
cd /mnt/grasp_data/graspgen/graspgen_fr3
python scripts/grasp_executor.py --auto-confirm
# "MoveGroup action server not available" 안 나야 OK
```

**셸 3** — grasp publisher (1회) 또는 GUI:
```bash
cd /mnt/grasp_data/graspgen/graspgen_fr3
python scripts/grasp_publisher_node.py --point 340 290 --top-k 5 --hold 30
# 또는
python scripts/grasp_gui.py
```

기대: RViz 안에서 fake FR3 가 retreat → grasp pose 로 motion. KISTAR hand 도 인식되어 시각화 (단, joint state 는 default 자세 고정).

**셸 4** — (선택) hand control 테스트:
```bash
python scripts/kistar_hand_control.py open
python scripts/kistar_hand_control.py close
```
fake 모드에서는 publish 만 됨 (로봇 PC subscriber 없으면 효과 없음).

### 6.6 멀티 PC 배포 (planning PC ↔ robot PC)

**네트워크 prerequisites**:
- 두 PC 같은 LAN, ping 가능
- ROS2 Humble 양쪽 다 설치
- `ROS_DOMAIN_ID` 양쪽 동일 (dex_ros 기본 9 — `~/.bashrc` 의 `dex` 함수 참조)
- `RMW_IMPLEMENTATION` 동일 (기본 `rmw_fastrtps_cpp`)
- 방화벽: UDP 7400-7500 양방향 허용

**Planning PC (이 머신)**:
```bash
# RViz + MoveIt + planning 만 (실 hw 안 띄움)
ros2 launch franka_kistar_bringup fr3_kistar_moveit_planning_pc.launch.py
# 본 프로젝트 노드 위 6.4 와 동일하게 실행
```

**Robot PC** (KISTAR 측 컨트롤 컴퓨터):
```bash
# 실로봇 driver + trajectory subscriber + libfranka 연결
ros2 launch franka_kistar_bringup robot_execution_pc.launch.py robot_ip:=<실IP>
```

**검증**: planning PC 에서 `ros2 topic list` 했을 때 robot PC 의 `/joint_states`, `/franka_state` 등 보여야 함.

### 6.7 실로봇 (천천히, 단계별 확인)

1. e-stop 손에 들고 시작
2. velocity_scaling 0.1 ~ 0.3 으로 시작 (`grasp_executor` 의 `req.max_velocity_scaling_factor` 수정)
3. 첫 시도는 retreat pose 만 plan/execute → 도달 시 사용자 y 입력 확인
4. retreat 가 정상이면 grasp pose 까지
5. 손 closing 은 grasp pose 도달 + sensor 검증 후 별도 명령
6. 들어올리는 lift motion (z+10cm) 후 안전 위치로 retract

## 7. 알려진 한계 / TODO

- **Text prompt 미지원**: SAM2 점/박스만. RX-6 으로 GroundingDINO + SAM2 통합 예정.
  `pipeline/segmenter.py:segment_by_text` 가 NotImplementedError placeholder.
- **KISTAR hand close config 미측정**: `kistar_hand_control.py` 의 `OPEN_CONFIG/CLOSE_CONFIG` 가 placeholder 16개 값. 핸드 캘리브레이션 후 교체 필수.
- **4지 핸드 TCP offset placeholder**: `config/fr3_4f_hand_offset.yaml` 의 `T_4f_hand_tcp_to_fr3_flange.translation` 가 현재 `[0,0,0]` (테스트용). 실측치로 교체.
- **Grasp success rate fine-tuning 미구현**: GraspGen Robotiq 2F-140 체크포인트가 KISTAR 4지 핸드와 다른 grip kinematics 라 성공률 저하 가능.
- **Multi-arm**: 본 통합은 단일 right hand (`hand_id=0`) 기준. dual arm 은 KISTAR 측 인터페이스 분기 필요.
- **Obstacle avoidance**: MoveIt OMPL planner 가 `planning_scene` 의 `table` URDF 인식하므로 자동. 추가 obstacle 은 dex_ros 의 `planning_scene_static_boxes.py` 활용.
- **Real-time D435 stream**: 30 fps RGB 처리 가능, SAM2 추론은 약 100~200ms 라 trigger 기반 권장 (지금처럼 'r' key).
