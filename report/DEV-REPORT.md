# OMX 양팔 수건 개기 프로젝트 — 종합 개발 보고서

- **과제**: ROBOTIS OMX 두 세트(리더 2대, 팔로워 2대)를 단일 양팔 로봇(`omx_dual`)으로 통합 구동하고, 모방학습 정책이 펼쳐진 수건을 스스로 개도록 구축
- **개발 기간**: 2026-11-30 – 2026-12-08 (보고서 정리 기준: 2026-12-10)
- **기준 커밋**: `main` `321b045` (`konor123/omx-dual-arm`)
- **저장소 기여자**: `main` 브랜치 공개 저자 기준 `konor123`(39커밋), `dhlee`(5커밋, `bb6df7e`로 `dhlee` 일부 병합), `datbang933`(1커밋) (미병합 원격 브랜치: `origin/dhlee` `3f79f0f` `dhlee`, `origin/sim/four-arm-towel` `51ad1d5` `demyank`, `origin/sim/il-rl-pr` `6f6761a` `demyank88`)
- **연계 보고서**: 실제 카메라 기반 300 × 300 mm 수건 반씩 두 번 접기 실험의 상세 수치와 경과는 [towel-half-twice-real-report.md](towel-half-twice-real-report.md)에 분리해 정리했다.

---

## 1. 요약

- **양팔 통합 구동 및 모방학습 인프라 구축 완료**: 두 OMX 세트를 단일 ROS 2 도메인에서 네임스페이스(`/left`, `/right`)로 분리 구동하고, Cyclo Intelligence에 12차원 양팔 로봇 `omx_dual`로 등록해 녹화·LeRobot v3.0 변환·학습·오프라인 평가·내보내기·추론을 수행하는 전 파이프라인을 완성했다([omx](../omx), [launch/omx_dual_ai.launch.py](../launch/omx_dual_ai.launch.py), [learning/](../learning/README.md)).
- **다층 안전·보호 체계 구현**: 시작 시 1번 관절 ±90° 및 NaN·이력 검사를 수행하는 연결 가드([scripts/connect_guard.py](../scripts/connect_guard.py)), 두 팔 사이 최단 캡슐 거리를 감시하는 충돌 방지 패키지([omx_collision_guard/](../omx_collision_guard/)), 바닥면 3 mm 위 하한을 유지하면서 수평·기울기 제어는 살리는 바닥 충돌 방지 패키지([omx_floor_guard/](../omx_floor_guard/)), 모터 온도·부하·전류·전압 감시([scripts/dxl_monitor.py](../scripts/dxl_monitor.py)), 추론 목표의 범위·스텝당 이동량·관측 단절을 통제하는 정책 명령 관문([scripts/policy_gate.py](../scripts/policy_gate.py))을 구현했다.
- **실제 하드웨어 이슈 해결**: 실기 적용 과정에서 확인된 리더 그리퍼 가동 폭 불일치는 선형 매핑(`leader_gripper_map`) 및 upstream 명령 브로드캐스터 패치([patches/open_manipulator/](../patches/open_manipulator/0001-command-broadcaster-scales.patch))로, 왼쪽 리더 그리퍼 복원력 상실은 USB 버스 저전압(3.9–4.0 V)에 따른 입력 전압 오류(`0x01`)임을 규명해 `LEADER_MIN_VOLTAGE = 32`(3.2 V) 적용으로 대응했다. 또한 Blackwell GPU(`GPU_ARCH=blackwell`), USB 포트 기반 동종 카메라 구분, Cyclo rosbridge(7090)와의 포트 충돌 해결(조작판 7070 전환)을 반영했다.
- **브라우저 통합 조작판(`./omx panel`) 구현**: 호스트 웹 서버([ui/server.py](../ui/server.py), 포트 7070)와 읽기 전용 ROS 중계([scripts/ui_bridge.py](../scripts/ui_bridge.py), 7071)·Cyclo 중계([scripts/cyclo_agent.py](../scripts/cyclo_agent.py), 7072)를 결합해 팔 구동, 실시간 카메라·관절·충돌 방지·모터 상태 감시, 시연 녹화·변환·학습·평가·모델 추론(자동 정지, 관문 통과/거부 수 실시간 표시)을 단일 브라우저 화면에서 제어할 수 있게 했다.
- **실기 수건 접기 첫 성공과 정량 검증 대기**: 2026-12-05 도식 합성 ACT 모델(`act_towel300_t2`)은 실기 영상·해상도 불일치(320 × 240 vs 640 × 480)로 제자리 맴돌기에 그쳤으나, 2026-12-07 위 카메라 3D 보정(평균 잔차 3.0 mm), 사람 리더 시연 27개(9,277프레임) 수집, 손끝 간격 보정(`fix_spread.py`) 기반 미세조정(`act_towel_half2_ft3`)을 거쳐 10차 실기 추론에서 현장 육안 관찰 기준 반씩 두 번 접기에 성공했다. 다만 실행 도중 원격 연결이 끊겨 관문 통과/거부 기록과 위 카메라 자동 판정은 받지 못했으며, 반복 성공률 측정·노이즈 리덕션·완료 인식 복귀·시뮬레이션 평가가 남아 있다([TODOs.md](../TODOs.md)).
- **검증 현황**: 저장소 내 5개 자동 시험 묶음 전체(`pytest`) 247건 중 246건 통과·1건 건너뜀(OpenCV 미설치)을 확인했고, 가상 하드웨어(mock)로 양팔 구동·녹화·관문·충돌 방지·바닥 방지·조작판을 검증했다. 다만 [SPEC-100](../specs/SPEC-100-startup.md)–[SPEC-400](../specs/SPEC-400-trials-eval.md)의 공식 실기 검증 항목과 충돌 방지 기본 꺼짐 변경 이후의 가상 하드웨어 전체 회귀는 미완료 상태다.

### 주요 용어

| 용어 | 설명 |
|---|---|
| OMX-F / OMX-L | ROBOTIS OpenManipulator-X 팔로워(5자유도 + 그리퍼, 12 V)와 리더(5자유도 + 그리퍼 트리거, USB-C 전원) |
| `omx_dual` | `left`(왼팔 6관절)와 `right`(오른팔 6관절)를 12차원 상태·행동으로 묶어 Cyclo Intelligence에 등록한 양팔 로봇 타입 |
| 관절 이름 중계 | 두 팔의 동일 관절명(`joint1`–`gripper_joint_1`) 충돌을 피하기 위해 관절명에 `left_`·`right_` 접두어를 붙여 `/omx_dual/<arm>/joint_states`와 `/omx_dual/<arm>/joint_trajectory`로 중계하는 노드(`scripts/dual_relay.py`) |
| 충돌 방지(`omx_collision_guard`) | 공식 OMX-F 메시를 감싸는 캡슐 모델로 두 팔 사이 거리를 계산해 `clearance`(기본 20 mm) 아래 명령을 거부·유지하고 `stop_clearance`(10 mm) 아래에서 정지시키는 ROS 2 패키지. 2026-12-05 이후 기본 꺼짐(`--guard`로 활성화) |
| 바닥 충돌 방지(`omx_floor_guard`) | OMX-F 2–7번 링크 극점 730개로 계산한 가장 낮은 점이 바닥 `margin`(기본 3 mm) 아래로 내려가지 않게 2–4번 관절을 해석적 IK로 수직 상향 투영하는 패키지(기본 켜짐) |
| 정책 명령 관문(`policy_gate.py`) | Cyclo 추론 노드가 발행하는 팔별 6관절 목표(`/omx_dual/<arm>/joint_trajectory`, 관절명 접두사 `left_`·`right_`)를 짝지어(`pair_window_s`), 관절 한계(`limits`)·스텝당 이동량(`max_step`)·상태·영상·모터 감시 시간 초과(`timeouts`)를 검사한 뒤 `/<arm>/leader/joint_trajectory`로 보내는 노드 |
| Cyclo Intelligence | ROBOTIS의 모방학습 녹화(MCAP)·LeRobot v3.0 변환·학습·추론 통합 컨테이너 환경(웹 포트 7080, rosbridge 7090, 관리 API 7100) |
| `./omx panel` | 호스트 포트 7070에서 동작하는 본 저장소 자체 브라우저 조작판 |
| `act_towel300_t2` / `ft` / `ft3` | 12-05 도식 합성 ACT 모델(`act_towel300_t2`), 12-07 실제 리더 시연 27개 미세조정 모델(`act_towel_half2_ft`), 손끝 간격 보정 데이터 추가 미세조정 모델(`act_towel_half2_ft3`) |

---

## 2. 과제 선정 및 선행 조사 경과

프로젝트 초기에는 목표 과제를 단계적으로 비교·전환한 뒤, 수건 개기에 필요한 선행 문헌과 시뮬레이터 가능성을 사전 검증했다.

1. **매듭짓기 검토 (2026-11-30, [archive/knot-plan-2026-11-30.md](../archive/knot-plan-2026-11-30.md))**: 지그 고정 홑매듭(기본)과 자유 끈(도전)을 검토했으나, 선행 사례(ALOHA Unleashed 5,133회 시연, ACT 벨크로 끈 끼우기 100회 20%) 대비 공중 미세 파지의 난도가 높아 보류했다.
2. **웍질 검토 (2026-11-30 – 12-02, [archive/wok-plan-2026-11-30.md](../archive/wok-plan-2026-11-30.md), [examples/wok_motion.py](../examples/wok_motion.py))**: 한 팔 웍질(국자 5회 토스) + 다른 팔 재료 투입 과제를 구상하고 궤적 예제를 작성했으나, 2026-12-02 계획을 일시 유보하고 범용 충돌 방지 패키지 선행 개발로 전환했다.
3. **수건 개기 계획 확정 (2026-12-03 – 12-05, [PLAN.md](../PLAN.md))**: 저장소를 `omx-knot`에서 `omx-dual-arm`으로 개명하고, 양팔 나란한 배치에서 펼쳐진 수건을 개는 과제를 최종 채택했다. 동시에 아래 두 편의 선행 조사를 수행해 무리한 시뮬레이션 강화학습 의존을 피하고 기본 목표를 분리했다.

### 선행 조사 및 혼합안 검토 결론

- **변형체 상태 정규화 조사 ([docs/towel-canonicalization-survey-2026-12-03.md](../docs/towel-canonicalization-survey-2026-12-03.md))**:
  - 수건 정규화를 위치·방향(Pose), 표면 UV 대응(Deformation), 실제 조작(Physical)의 3축으로 정리하고, 2D UV 정규 좌표 $(u, v) \in [0, 1]^2$ 모델과 주요 공개 자원(CeDiRNet-3DoF, Fabric Descriptors, ClothDojo, Cloth Funnels, SpeedFolding, TTCC 등)을 비교했다.
  - OMX-F의 최대 리치(400 mm)와 가반하중(100–250 g) 제약상 고속 공중 털기(FlingBot) 대신 작업대 위 준정적(quasi-static) 집기·끌기 방식이 적합하다고 판단했다.
- **모방학습·Sim-to-Real 혼합안 및 시뮬레이터 검토 ([docs/towel-il-rl-hybrid-review-2026-12-03.md](../docs/towel-il-rl-hybrid-review-2026-12-03.md))**:
  - "펼치기는 sim-to-real 강화학습, 접기는 모방학습" 혼합 제안의 인용 문헌과 미인용 반례를 원문 대조한 결과, Video2Policy·Human2Sim2Robot·Real2Sem2Real 등은 강체·휴머노이드 중심이며 소형 5자유도·저속·무털기 팔에서의 sim-to-real 펼치기 실증 근거가 부족했다. 이에 구겨진 수건 시작은 기본 목표에서 제외하고 도전 목표(7단계 C3)로 분리했다.
  - **시뮬레이터 실측 시험**:
    - **Isaac Sim**: 최소 사양(RAM 32 GB, VRAM 16 GB)이 팔이 연결된 PC(RAM 16 GB, GPU 12 GB)를 초과해 제외.
    - **Newton 1.8.0**: Isaac Sim 없이 단독 설치 가능하고 OMX-F URDF를 기구 모델 대비 0.01 mm 오차 이내로 불러오며 `cloth_franka` 마찰 파지 예제를 갖췄다. 다만 CPU 시험(6코어 12스레드)에서 `cloth_franka`가 0.593 fps(실시간의 약 1/100)에 그쳐 CPU 기반 학습·대규모 생성에는 부적합했다. Featherstone 해석기는 중력 하 25–50스텝 내 발산했으나 armature 0.01 kg·m² 적용 또는 MuJoCo 해석기로 안정화됨을 확인했다.
    - **Genesis World 1.5.0**: CPU 시험(PBD 2,805입자)에서 OMX-F+천 장면이 실시간의 0.007–0.010배였고, AMD Radeon RX 6700 XT(비공식 지원, TheRock nightly + WSL2 우회 3종)에서는 CPU 대비 6–9배 빨라졌다(실시간의 0.060배). 그러나 PBD 강체 접촉에 마찰이 없고 마찰 파지(IPC 결합기)는 1.5.0에서 NVIDIA CUDA가 필수(`Engine("cuda", ...)` 고정)였다.

---

## 3. 목표, 작업대 배치 및 기하학적 설계

### 3.1 과제 트랙과 성공 기준

저장소에는 계획 문서상의 정규 목표([PLAN.md](../PLAN.md))와 실제 300 × 300 mm 수건 확보 후 진행한 실기 검증 트랙([TODOs.md](../TODOs.md))이 공존한다.

| 구분 | 대상 수건 | 접기 순서 | 성공 기준 |
|---|---|---|---|
| **기본 목표 ([PLAN.md](../PLAN.md))** | 300 × 215 mm (초기 300 × 200 mm에서 12-05 재계산) | 두 팔 먼 변 당겨 반 접기 → 한 팔씩 옆으로 3단 접기 (최종 100 × 107.5 mm, 6겹) | 90초 이내 완료, 모서리 오차 15 mm 안, 최종 140 × 147.5 mm 안 포함 및 60 × 67.5 mm 덮음. 개발 평가 ≥14/20, 최종 평가 ≥21/30(70%) |
| **도전 목표 (7단계 C0–C3)** | 기본 목표 수건 | 물리 상태 정규화(정렬/펼치기) → 기본 목표 접기 정책 전환 | C0(약간 어긋남) → C1(매트 내 평면 이동·회전) → C2(부분 접힘·잔주름) → C3(구겨짐), 5단계 이후 관문에서 진행 여부 결정 |
| **실기 트랙 (2026-12-07)** | 300 × 300 mm 흰 테리 수건 | 반씩 두 번 접기 (최종 150 × 150 mm 안팎, 4겹) | 위 카메라 기준 폭·깊이 모두 초기의 0.62배 이하 및 윤곽 채움(fill) ≥0.75 ([real_towel.py](../learning/real_towel.py) `judge`) |

### 3.2 나란한 배치 및 기구학 계산 ([examples/towel_layout.py](../examples/towel_layout.py), [examples/towel_size_limit.py](../examples/towel_size_limit.py))

OMX-F는 손목을 좌우로 꺾는 축(yaw)이 없어 그리퍼가 항상 베이스 회전축에서 바깥으로 뻗은 방향을 본다. 이에 따라 네 팔(팔로워 2, 리더 2)을 모두 조작자 시선 기준 먼 쪽(+Y)을 보도록 나란히 클램프로 고정하고, 1번 관절 0이 작업 방향(+Y)이 되게 맞춰 엔코더 경계(raw 0/4095)를 팔 뒤쪽으로 보냈다.

- **좌표계**: 원점은 두 팔로워 1번 관절 축 사이 중점의 작업대 바닥면, +X 오른쪽, +Y 작업 방향(멀어짐), +Z 위쪽.
- **실측 배치(2026-12-05) 및 계획값**: 팔로워·리더 1번 관절 축 간격은 **270 mm**(초기 계획 300 mm에서 실측 보정)이다. 왼 팔로워 `(−135, 0, 0)` mm, 오른 팔로워 `(135, 0, 0)` mm이며, 리더의 앞뒤 거리(`Y ≈ −500 mm`)와 높이는 [TODOs.md](../TODOs.md)상 미확정 계획 출발값이다.
- **리치 및 수건 크기 상한**: 270 mm 간격·가까운 변 Y 150 mm 기준으로 매트 위(Z 5 mm) 손끝 도달 범위는 1번 관절 0°에서 그리퍼 30° 기준 **214–386 mm**, 수직 90° 기준 **110–280 mm**이며, 여러 기울기(30–90°)를 합친 전체 도달 띠가 **110–386 mm**다.
  - 한 그리퍼 각도로 반 접기와 3단 접기(1번 관절 ±45° 이내, 기다리는 팔 간격 ≥20 mm)를 모두 수행할 수 있는 상한은 가로 300 mm일 때 세로 **234.9 mm**, 가로·세로 동시 확장 시 **520 × 227 mm**다.
  - 300 × 215 mm 수건은 반 접기 먼 변 Y 350 mm(그리퍼 45–56°, 두 팔 간격 ≥129 mm), 3단 접기 내려놓기 Y 265 mm(그리퍼 ≥34°, 1번 관절 0–40°, 기다리는 팔 `(±135, 150, 120)`과 최소 간격 75 mm)에 여유 있게 들어온다.
  - 반면 12-07 현장에서 사용한 300 × 300 mm 수건은 먼 변을 한 번에 당기는 스크립트 방식(`real_towel.py`)의 경우 수건 초기 위치가 정해진 범위(`need_drag`) 밖이면 먼저 몸 쪽(`DRAG_TO = 112 mm`)으로 끌어당기는 조건부 전처리가 필요했고, 사람 시연에서는 가운데 줄을 들어 올리거나 직접 접어 범위를 맞췄다.

---

## 4. 시스템 구성 및 핵심 구현

### 4.1 하드웨어 및 소프트웨어 계층

| 구분 | 구성 및 사양 |
|---|---|
| 팔로워 / 리더 | OMX-F 2대(XL430-W250 관절 1–3, XL330-M288 관절 4–5·그리퍼, 12 V) + OMX-L 2대(XL330-M077, USB-C 전원), OpenRB-150 제어 보드 4개(1 Mbps) |
| 카메라 | 고정 USB RGB 카메라 2대(`top`: 수직 하향, `side`: 비스듬한 측면, 640 × 480 @ 30 fps; 학습 변환 15 fps). D455 깊이 카메라는 7단계용으로 기본 목표에서 미연결 |
| 제어·학습 PC | Ubuntu 24.04, RAM 16 GB, NVIDIA RTX 5070 Ti Laptop GPU 12 GB (Blackwell, `GPU_ARCH=blackwell`), Docker Engine + NVIDIA Container Toolkit 1.20 |
| 컨테이너 구성 | `open_manipulator`(로봇 제어·ROS 2 Humble/Jazzy 브링업, Zenoh RMW), `cyclo_intelligence`(1.5.1, 녹화·변환·오케스트레이션), `lerobot_server`(Cyclo LeRobot 추론 worker), `omx_learn`(학습·평가·내보내기 전용 일회성 실행) |

### 4.2 양팔 구동 CLI 및 ROS 2 명령 흐름

사용자는 저장소 루트의 [`./omx`](../omx) 단일 스크립트로 설치부터 구동·진단·조작판까지 실행한다.

| 명령 | 기능 | 주요 구현 |
|---|---|---|
| `./omx setup` | 로봇·Cyclo 저장소 클론, `0001-command-broadcaster-scales.patch` 적용, 컨테이너 빌드(`GPU_ARCH` 자동 감지) | [omx](../omx) |
| `./omx ports` | 보드 움직임 감지로 `left`/`right` 리더·팔로워 배정, `top`/`side` 카메라 지정(`data_dir`·기존 카메라 설정 보존) | [scripts/identify_boards.py](../scripts/identify_boards.py), [scripts/camera.py](../scripts/camera.py) |
| `./omx start [세트...]` | Zenoh·카메라(`readlink -f` 실제 장치, 형식·fps·노출/초점/AWB 고정)·팔·모터 기록·웹 화면 순차 기동. 옵션: `--no-leader`, `--guard`(충돌 방지 켜기), `--no-guard`(기본), `--no-floor`, `--no-ui`, `--no-monitor`, `-y` | [launch/omx_dual_ai.launch.py](../launch/omx_dual_ai.launch.py) |
| `./omx stop` | 정책 관문 → 웹 화면 → 중계 → 모터 기록 → 카메라 → 팔 → Zenoh 순으로 종료하고 `monitor/`·`gate/` 로그를 `data_dir`로 복사 | [omx](../omx) |
| `./omx pose <이름>` | `--no-leader --guard` 상태에서 `configs/poses.yaml` 자세로 한 팔씩 순차 이동(확인 질문 60초 타임아웃, 중복 실행 방지) | [scripts/pose.py](../scripts/pose.py) |
| `./omx guard` / `joints` / `monitor` / `status` / `cameras` | 비구동 좌표·간격 확인(`guard`), 읽기 전용 관절·전압 진단(`joints`), 모터 경보 감시(`monitor`), 전체 상태 요약(`status`), 카메라 단독 기동(`cameras`) | [scripts/joints.py](../scripts/joints.py), [scripts/dxl_monitor.py](../scripts/dxl_monitor.py), [omx_collision_guard/node.py](../omx_collision_guard/omx_collision_guard/node.py) |
| `./omx panel` | 브라우저 통합 조작판 실행(`http://localhost:7070`) | [ui/server.py](../ui/server.py) |

ROS 2 토픽 배선은 리더 조종(녹화)과 정책 추론(`--no-leader`)에서 명령 방향이 겹쳐 루프가 생기지 않도록 분리했다.

```text
[리더 조종 / 녹화]
  리더 토픽 /<arm>/leader/joint_trajectory ──▶ scripts/dual_relay.py (record, left_/right_ 접두사) ──▶ /omx_dual/<arm>/joint_trajectory (Cyclo 행동)
                     │
                     ▼
          omx_floor_guard (기본 켜짐, 3 mm 상향 투영)
                     │
                     ▼  (충돌 방지 --guard 켜진 경우)
          omx_collision_guard (캡슐 거리 검사)
                     │
                     ▼
          /<arm>/arm_controller/joint_trajectory ──▶ 팔로워 ──▶ /<arm>/joint_states ──▶ dual_relay.py ──▶ /omx_dual/<arm>/joint_states

[정책 추론 (--no-leader)]
  Cyclo 추론 ──▶ /omx_dual/<arm>/joint_trajectory (left_/right_ 6관절 목표) ──▶ scripts/policy_gate.py (짝짓기·한계·속도·타임아웃)
                                                                                       │
                                                                                       ▼
                                                                           /<arm>/leader/joint_trajectory ──▶ floor_guard ──▶ (collision_guard) ──▶ 팔로워
```

### 4.3 안전·보호 및 하드웨어 보정 계층

1. **1번 관절 검사 및 연결 가드 ([scripts/connect_guard.py](../scripts/connect_guard.py))**:
   - 팔로워 최초 이동 전, 리더 연결 전(다섯 관절 ±0.5 rad 일치), `--no-leader` 준비 완료 전 세 시점에 각 팔의 1번 관절이 작업 방향에서 ±90°(`±1.5708 rad`) 안이고 유한한 최근 값인지 검사한다. 한 바퀴 접기(wrap-around)를 하지 않아 2π 어긋남도 차단한다.
   - 시작 자세 액션은 30초 시간 제한(`start_pose_timeout`)을 두어 upstream 실행기 정지 시 다음 세트를 켜지 않고 종료한다.
2. **두 팔 충돌 방지 ([omx_collision_guard/](../omx_collision_guard/))**:
   - 공식 OMX-F 메시 꼭짓점을 0.27–1.06 mm 여유로 감싸는 캡슐 모델(`model.py`)과 벡터화 선분 거리 계산(`distance.py`), 그리퍼 파지 물체(`capsule`/`sphere`/`bowl`)를 지원한다.
   - 명령 궤적 직선·등속 모서리 경로와 50 Hz 속도 외삽을 검사해 `clearance`(20 mm) 아래 명령을 막고(reject/hold), `stop_clearance`(10 mm) 및 느린 접근(`drift` 3 mm)에서 두 팔을 정지(`halt.py`)시키고 `/collision_guard/events` JSON 사건을 발행한다.
   - 2026-12-05 현장 운용 결정(`261292f`)에 따라 기본값은 꺼짐(`--guard`로 활성화)으로 변경되었다. 두 팔이 근접하는 2단계·3단 접기·`./omx pose`에서는 `--guard`가 필수다.
3. **바닥 충돌 방지 ([omx_floor_guard/](../omx_floor_guard/))**:
   - 그리퍼가 바닥을 누르며 이동할 때 손목(XL330)이 파손되는 위험을 막기 위해 추가되었다(`31a4954`).
   - OMX-F 2–7번 링크 메시 극점 730개(`points.npz`, 전체 메시 대비 오차 0.06 mm 미만)로 가장 낮은 점을 계산해, 바닥 `margin`(기본 3 mm) 아래로 내려가는 명령만 2–4번 관절 해석적 2링크 IK로 수직 상향 투영한다. 수직 투영이 가능한 자세에서는 1번·5번 관절, 그리퍼 열림, 수평 좌표(x, y), 그리퍼 기울기가 유지되며, 거의 끝까지 뻗어 제자리에서 올릴 수 없는 자세에서는 올릴 수 있는 만큼 올린 뒤 2–4번 관절을 최소 변경해 3 mm 여유를 맞춘다(이때 손끝이 몸 쪽으로 조금 당겨짐). 명령당 처리 시간은 약 0.2 ms(3,000·10,000 자세 회귀 검증 통과)다.
4. **모터 감시, 그리퍼 선형 매핑, 리더 저전압 대응**:
   - [`scripts/dxl_monitor.py`](../scripts/dxl_monitor.py): 제어 루프 지연을 피하기 위해 직렬 포트를 직접 열지 않고 ROS `dxl_state` 토픽과 `get_dxl_data` 서비스(시간 제한 0.001 s, 순차 1요청)를 통해 온도·부하·전류·전압·하드웨어 오류를 기록한다(60 °C 이상·오류·3초 끊김 시 경보 및 관문 정지).
   - [`scripts/gripper_map.py`](../scripts/gripper_map.py) & [`patches/open_manipulator/0001-command-broadcaster-scales.patch`](../patches/open_manipulator/0001-command-broadcaster-scales.patch): 리더와 팔로워의 그리퍼 가동 범위 차이를 `leader_gripper_map`으로 선형 변환해 보낸다.
   - **리더 USB 저전압 오류 수정 (`01d4b3b`)**: 왼쪽 리더 그리퍼의 복원력이 사라지는 현상에서 `dxl_monitor`는 해당 읽기를 `comm_error`로 기록했으나, Dynamixel SDK 직접 읽기로 USB 버스 전압 저하(3.9–4.0 V)에 따른 ID 4–6 입력 전압 오류(`Hardware Error Status 0x01`)가 원인임을 규명했다. 이에 [`launch/omx_dual_ai.launch.py`](../launch/omx_dual_ai.launch.py)에서 리더 URDF에 `LEADER_MIN_VOLTAGE = 32`(3.2 V)를 추가해 생성 URDF 반영까지 확인했다(실제 모터 EEPROM 기록과 복원력 회복은 다음 구동에서 확인 예정).

### 4.4 양팔 모방학습 파이프라인 및 조작판 (`learning/`, `ui/`)

- **한 팔 사전 체험 ([single-arm-il/README.md](../single-arm-il/README.md))**: 양팔 확장 전 한 세트(`omx_left`)로 20에피소드(3,434프레임) ACT 학습·추론을 선행해 `usb_cam` 상대 심볼릭 링크 문제(`readlink -f`), CPU 포화 시 카메라 중단, `./omx ui` 락 충돌 복구 절차를 사전에 정리했다.
- **양팔 학습 도구 ([learning/](../learning/README.md))**: Cyclo가 내장한 `lerobot-cyclo@83405ab`(LeRobot 0.6.1)와 동일한 버전에서 동작하도록 구성했다.
  - `omx_lerobot.py`: `DUAL_JOINTS` 12관절 순서 검증, ACT·Diffusion·SmolVLA 프리셋(`chunk_size=50`, `n_action_steps=50`, batch 16 기본), `observation.images.rgb.<cam>` 매핑.
  - `train.py`: 검증 에피소드 분리(`--val-episodes`), 체크포인트 미세조정(`--init-from`), SmolVLA 카메라 리매핑(`top`/`side` ↔ `camera1`/`camera2`).
  - `offline_eval.py`: 전처리→`select_action`→후처리 추론 경로 검증 및 현재 상태 유지 기준선(baseline) 비교.
  - `export_cyclo.py`: Cyclo `robot_client` 카메라 키 일치 검사 및 SmolVLA 키 복원(12-07 `rgb.top` 유지 버그 수정 포함).
  - `make_synthetic_dataset.py` / `make_towel300_dataset.py`: 파이프라인 검증용 도식 데이터 생성기.
  - 실기 대응 신규 도구(12-07): `real_towel.py`(3D 카메라 보정·검출·스크립트 접기·안전 이동 `goto`), `real_dataset.py`, `clip_actions.py`, `fix_spread.py`, `sim_package.py`.
- **브라우저 조작판 ([ui/README.md](../ui/README.md))**:
  - `ui/server.py`(포트 7070)가 `./omx` 명령 실행과 `omx_learn` 컨테이너 학습·평가·내보내기·변환을 관리하며, `X-OMX-Panel: 1` 헤더로 CSRF를 차단한다.
  - 12-07 보강(`4e22add`)으로 추론 준비 상태 체크리스트, 불러온 모델/최신 내보낸 모델 우선 선택, 서버 타이머 자동 정지(기본 60초), `policy_gate.py`가 `/policy_gate/state`에 발행하는 시도별 `accepted`/`rejected`/`reject_reasons`/`last_reject` 실시간 표시가 추가되었다.

### 4.5 명세 및 기록·계산 도구 (`specs/`, `examples/`, `docs/`)

- **요구사항 명세 ([specs/](../specs/README.md))**: [SPEC-000-system.md](../specs/SPEC-000-system.md)(v0.3), [SPEC-100-startup.md](../specs/SPEC-100-startup.md)(v0.5), [SPEC-200-monitor.md](../specs/SPEC-200-monitor.md)(v0.2), [SPEC-300-dual-arm.md](../specs/SPEC-300-dual-arm.md)(v0.5), [SPEC-400-trials-eval.md](../specs/SPEC-400-trials-eval.md)(v0.3). `scripts/test/test_tc_coverage.py`가 명세상 단위 시험(`U`) ID와 테스트 함수의 매핑을 자동 확인한다.
- **기하 계산 및 안내 자료**: `examples/towel_layout.py`, `examples/towel_size_limit.py`, `examples/towel_offset_check.py`, `examples/towel_fold_guide.py`와 기준 동작 영상·그림([docs/fold_guide/](../docs/fold_guide/)).
- **기록 양식 및 검증기**: `docs/templates/` 아래 5종 CSV 템플릿(`demo_log.csv`, `eval.csv`, `models.csv`, `towel_trials.csv`, `towel_trials_motors.csv`)과 [`scripts/eval_summary.py`](../scripts/eval_summary.py).

---

## 5. 일자별 개발 경과

| 날짜 | 주요 작업 및 성과 | 대표 커밋 |
|---|---|---|
| **2026-11-30** | 저장소 개시. 두 세트 단일 도메인 ROS 2 launch, 연결 가드(`connect_guard.py`), 베이스 고정 시작 자세. 매듭·웍질 계획 원안 작성(git 최초 반영은 12-02 `af5dc9c`) | `86f2bd2`, `ca1b304`, `dbc0c90` |
| **2026-12-01** | `./omx` 통합 CLI 추가, `--no-leader` 팔로워 전용 기동, 디스크(49 GB) 등 요구사항 점검 | `ea389b3`, `0738335`, `7893a08` |
| **2026-12-02** | 매듭·웍질 계획 `archive/`로 이관, 두 팔로워 캡슐 기반 충돌 방지 패키지 `omx_collision_guard` 작성 및 mock 검증(41 테스트), 저장소명 `omx-dual-arm` 변경 | `af5dc9c`, `ceda539`, `4f90455`, `190de44` |
| **2026-12-03** | 수건 개기 `PLAN.md` 및 `TODOs.md` 수립(나란한 배치 확정), Canonicalization 문헌 조사 및 IL·Sim-to-Real 혼합안·Newton/Genesis World 시뮬레이터 비교·실측 시험 | `f916da4`, `65591b8`, `6a9f348`, `5d99a20`, `3ffffc5` |
| **2026-12-04** | Genesis World RX 6700 XT(TheRock) 반영, `SPEC-000`–`400` 명세 수립, 1번 관절 ±90°·카메라·`dxl_monitor`·`eval_summary`·수건 크기 상한·기준 영상 추가, `omx_dual` 파이프라인(`dual_relay`, `policy_gate`, `pose`, `model_archive`, `/collision_guard/events`) 구축 및 가상 하드웨어 3단계 통합 검증 | `ae44483`, `d7d93fa`, `b444e6d`, `97bf344`, `039d96b`, `c3f7fd2` |
| **2026-12-05** | 한 팔 체험 기록 병합, 시작 자세 30초 타임아웃 및 `GPU_ARCH=blackwell`, `dhlee` 브랜치 병합(`gripper_map`, USB 포트 카메라 구분, `learning/` ACT/SmolVLA, 축 간격 270 mm 실측, `--no-guard`), 수건 300 × 215 mm 재계산·충돌 방지 기본 꺼짐, 도식 300 × 300 mm ACT 학습·실기 첫 추론(맴돌기), 브라우저 조작판(`./omx panel`) 및 Cyclo 연동(포트 7070), 바닥 충돌 방지 패키지 `omx_floor_guard` 추가 | `4286449`, `db19f51`, `bb6df7e`, `261292f`, `0295d41`, `5a0d0c1`, `31a4954` |
| **2026-12-07** | 왼쪽 리더 그리퍼 복원력 상실 원인 규명 및 최저 전압 3.2 V 패치, 조작판 추론 칸 보강(준비 목록·모델 선택·자동 정지·관문 거부 수), 실제 카메라 300 × 300 mm 수건 보정·시연 27개 수집·미세조정(`ft`/`ft3`)·실기 1–10차 추론·시뮬레이션 패키지 작성, `TODOs.md` 갱신 | `01d4b3b`, `4e22add`, `060c466`, `321b045` |
| **2026-12-08** | 팔이 연결된 PC에 `321b045` 반영 후 `./omx panel` 재기동(HTTP 200 응답 확인, 팔 미기동, 로컬 설정 유지). 이후 재연결된 PC에서 다시 원격 통신이 끊겨(원인·고정 주기 미확인) `ft3` 모델의 별도 CPU 환경 복사 및 폐루프 시뮬레이션 평가는 미실행 상태 | — |

---

## 6. 실제 카메라·실제 팔 수건 개기 실험 요약

2026-12-05 도식 학습 모델의 한계를 넘어, 2026-12-07 실제 카메라와 실제 팔로 300 × 300 mm 흰 테리 수건을 반씩 두 번 접는 실험을 수행했다. 전체 세부 기록은 [towel-half-twice-real-report.md](towel-half-twice-real-report.md)에 있다.

| 단계 | 핵심 내용 및 결과 |
|---|---|
| **출발점 (`act_towel300_t2`, 12-05)** | 기구 모델 기반 도식 60에피소드(32,607프레임, 320 × 240)로 학습. 오프라인 오차 0.98°(기준선 1.47°)였으나 실기에서는 수건을 찾지 못하고 `(−123, 176, 60)`·`(152, 165, 56)` mm 부근에서 맴돌았다. 원인은 도식 영상 학습과 Cyclo ACT `preprocessing: identity`(640 × 480) 해상도 불일치였다 |
| **위 카메라 3D 보정** | 손끝 최원점 검출(잔차 6–7 mm, 최대 >50 mm) 실패 후, 손목 빨간 커넥터 2자세 28점으로 투영 행렬 P를 맞춘 결과 평균 잔차 **3.9 px / 작업판 환산 3.0 mm**(최대 6.8 mm)를 달성했다 |
| **스크립트 접기 시험** | 먼 변 반 접기는 2회 성공했으나, 납작한 가운데 줄 잡기와 얇은 천 파지가 카펫 매트 간섭으로 반복 실패해 사람 리더 시연으로 전환했다 |
| **사람 시연 수집 및 분석** | `./omx panel`로 `omx_dual` 시연 **27개(9,277프레임, 15 fps, 640 × 480)** 녹화. 위 카메라 판정 **26/27 성공**. 단, 행동(리더 명령)과 상태(팔로워)는 쉬는 자세 2번 관절(`−121°` vs `−107°`)과 쥐기 그리퍼(`−0.19 rad` vs 천에 막힘)에서 차이를 보였다 |
| **미세조정 1차 (`ft`) 및 1–9차 추론** | 12-05 체크포인트에서 20,000스텝 미세조정(loss 0.093). 1–3차는 관문 그리퍼 하한(`−0.11`) 거부로 멈췄고, 하한 완화(`−0.20`→`−0.25`)와 왼손 시작 그리퍼 열기(`39.3°`) 적용 후 7차에서 충돌 방지 정지(19 mm)와 함께 "대충 성공"을 보였으나, 충돌 방지를 끈 9차에서는 두 손을 너무 벌려 수건을 놓쳤다 |
| **행동 보정 (`ft3`) 및 10차 추론** | 시연 중 두 손 간격 벌어짐(23/27건, 평균 19 mm·최대 51 mm)을 `fix_spread.py`로 교정(1,459프레임 간격 보정, 2,349프레임 관문 범위 자르기)하고 8,000스텝 추가 미세조정(loss 0.079). 10차 실기 추론에서 현장 육안 관찰 기준 **성공**을 확인했다(원격 연결 끊김으로 관문 통계·위 카메라 자동 판정 미확보) |
| **시뮬레이션 연계 기록** | `sim_package.py`로 `layout.json`, `omx_f.urdf`, `top.json`·`side.json`(옆 카메라 잔차 3.4 px), `episodes.csv`, `tracking.json`을 추출했다. 천 두께·무게·마찰, 매트 마찰, 파지력, 카메라 왜곡 계수는 미측정이다 |

---

## 7. 검증 현황

### 7.1 자동화 단위 시험 (2026-12-10 현재 트리 `pytest` 전체 실행 확인)

| 시험 묶음 | 실행 도구 | 결과 | 검증 범위 |
|---|---|---|---|
| `scripts/test` | `pytest` | **104 통과** (`unittest` 63 + 함수형 시험 41) | 설정 검사, 연결 가드, 카메라, 관절 진단, 모터 감시(`16`), 양팔 중계, 정책 관문, 자세 이동, 모델 보관(`7`), 평가 요약(`18`), 저장소 개인정보 규칙, TC 커버리지 |
| `ui/test` | `pytest` | **35 통과** | 조작판 서버 HTTP API, Cyclo 녹화/변환/추론 오케스트레이션, 자동 정지, 폴더 비교 버리기, 로그 축약 |
| `learning/test` | `pytest` | **28건 중 27 통과, 1 건너뜀** | 관절 순서, 합성 데이터, 300 mm 기구·간격·자기 충돌 회귀, `clip_actions`, `fix_spread`, `real_towel` 기구·판정(OpenCV 영상 검출 시험 1건은 OpenCV 미설치 환경으로 건너뜀) |
| `omx_collision_guard/test` | `pytest` | **57 통과** | URDF 기구학·캡슐 모델, 거리 계산, YAML 검증, 중재기(빠른/느린 접근, 잡음 데드밴드, 물러나기, NaN 무시), 사건 발행 |
| `omx_floor_guard/test` | `pytest` | **23 통과** | OMX-F 메시 극점 730개 바닥 높이, 3,000 자세 무작위 투영 회귀, 연속성, YAML 설정 검증 |
| **합계** | — | **247건 (246 통과, 1 건너뜀)** | — |

### 7.2 가상 하드웨어(Mock) 및 실기 검증 대조

| 영역 | 가상 하드웨어(Mock) 검증 | 실제 팔·실제 카메라 확인 | 미확인 / 한계 |
|---|---|---|---|
| 양팔 launch·1번 관절 검사·연결 가드 | 통과(1·3단계 각 31건 회귀 `12-05` `db19f51` 통과 포함) | 두 세트 동시 구동, `--no-leader`, `./omx stop` 확인 | 충돌 방지 기본 꺼짐(`--guard` 분리) 변경(`261292f`) 이후 가상 하드웨어 전체 재회귀 및 정식 실기 단계 미실행; `./omx joints` 실보드 경로 미확인 |
| 두 팔 충돌 방지 (`omx_collision_guard`) | 통과(Run 1–8, 사건 발행·정지 확인 0.33 s) | 12-07 추론 7차에서 19 mm 근접 hold 동작 관찰 | `./omx guard` 실측 오차 기반 `clearance` 조정, 시연·추론을 켠 상태의 안전 간격 재조정 미완료 |
| 바닥 충돌 방지 (`omx_floor_guard`) | 통과(A–E 5개 시나리오, 바닥 아래 30 mm 입력 → 3.000 mm 유지) | 12-07 스크립트 시험에서 0–3 mm 명령 바닥 유지 작동 관찰 | 실기 처짐·영점에 따른 실제 틈 실측(TC-STA-021-05), 추론 관문→바닥 방지 연계 단독 시험 미실행 |
| 모터 감시 (`dxl_monitor`) & 저전압 패치 | 비연결·끊김 경보 확인 | 12-07 실기에서 `dxl_monitor`는 `comm_error`로 기록, ID 4–6의 `0x01` 입력 전압 오류는 Dynamixel SDK 직접 읽기로 확인; URDF 리더 하한 `32`(3.2 V) 생성 확인 | `dxl_monitor` 60건 읽기 제어 주기 영향(TC-MON-002-01), `LEADER_MIN_VOLTAGE=32` 실제 모터 EEPROM 기록 및 복원력 회복 확인, `dxl_monitor`가 HW 오류를 `comm_error`로 합산하는 개선 |
| 정책 관문 (`policy_gate`) & 조작판 (`ui`) | 통과(`m3-final`·`prec2`, STOP 0.29 s, 가짜 서버 Chromium 캡처) | 12-07 조작판 녹화·변환·학습·추론 실행 확인 | `4e22add`의 `policy_gate` `trial_summary` ROS 노드 실기 실행, 조작판 서버 재기동 후 자동 정지·거부 수 표시 실기 확인 |
| 300 × 300 mm 수건 ACT 추론 | 오프라인 평가·합성 데이터 확인 | 10차(`ft3`) 현장 육안 "성공" | 10차 정지 명령 전달·관문 통계·위 카메라 자동 판정 미수신, 반복 성공률, 시뮬레이션 폐루프 검증 미실행 |

---

## 8. 주요 문제와 해결

| 구분 | 증상 | 원인 | 조치 및 결과 |
|---|---|---|---|
| **리더 그리퍼 복원력 상실** | 왼쪽 리더 그리퍼가 놓은 뒤 벌어지지 않고 멈춤 | USB 버스 전압 저하(3.9–4.0 V)로 끝단 모터(ID 4–6)에 Input Voltage Error(`0x01`) 발생 | `launch/omx_dual_ai.launch.py`에 리더 `Min Voltage Limit = 32`(3.2 V) 추가 (`01d4b3b`). 실제 EEPROM 기록은 다음 구동 시 확인 예정 |
| **Cyclo 포트 충돌** | Cyclo 실행 중 조작판(구 기본 7090) 기동 불가 | Cyclo rosbridge가 7090 포트를 점유 | 조작판 기본 포트를 7070(중계 7071, 7072)으로 이동 (`5a0d0c1`) |
| **그리퍼 가동 폭 불일치** | 리더를 끝까지 닫아도 팔로워가 덜 닫히거나 기계적 끝을 계속 밈 | 리더와 팔로워의 그리퍼 기구 범위 차이 | `leader_gripper_map` 선형 매핑 및 `0001-command-broadcaster-scales.patch` 적용 (`bb6df7e`) |
| **Blackwell GPU 빌드 오류** | RTX 50 계열에서 Cyclo 학습 이미지 GPU 연산 불가 | 모델 이미지 빌드 시 `GPU_ARCH=blackwell` 누락 | `./omx setup`에 compute capability ≥ 10 자동 감지 추가 (`db19f51`) |
| **시작 자세 타임아웃 멈춤** | mock 및 일부 자세에서 시작 자세가 완료되지 않고 대기 | upstream `joint_trajectory_executor`가 이미 목표 범위 내일 때 다음 단계를 보내지 않고 대기 | `start_pose_timeout` 30초 제한 추가 및 `./omx pose` 확인 60초 타임아웃·중복 실행 방지 구현 (`db19f51`, `c3f7fd2`) |
| **도식 ACT 실기 실패** | 12-05 모델이 실기에서 수건을 못 찾고 공중에서 맴돔 | 도식 그림 학습 + 320 × 240 학습 vs Cyclo `act.yaml` `identity`(640 × 480) 불일치 | 실제 카메라(640 × 480) 시연 27개로 12-05 체크포인트 미세조정 (`060c466`) |
| **추론 시 관문 대량 거부** | 1–3차 추론에서 팔이 거의 움직이지 않고 4,000–6,200건 거부 | 행동이 리더 명령(`그리퍼 −0.19`, `2번 관절 −121°`)이라 팔로워 관문 하한(`−0.11`, `−1.81 rad`) 밖 | 관문 그리퍼 하한 `−0.25` 완화(로컬 설정) 및 `fix_spread.py`에서 관문 범위 자르기 적용 |
| **수건 잡은 뒤 놓침** | 9차 추론에서 수건을 잡은 뒤 두 손을 과도하게 벌려 놓침 | 사람 시연에서도 23/27건이 쥔 동안 손끝 간격이 평균 19 mm(최대 51 mm) 벌어짐 | `fix_spread.py`로 첫 두 손 쥐기 구간의 1번 관절을 보정해 재학습(`ft3`), 10차 현장 성공 (`060c466`) |
| **추론 worker 고착** | worker 컨테이너가 꺼진 상태에서 추론 시작 시 Cyclo가 `loading`에 고착 | `docker stop`된 `lerobot_server`에 `START` 전송 시 응답 타임아웃 | 운영 원칙으로 worker 직접 정지 금지, Cyclo 재기동으로 복구; UI·자동화 방어 과제 잔존 |

---

## 9. 남은 과제 및 향후 계획

### 9.1 우선 과제: 반씩 두 번 접기 고도화 ([TODOs.md](../TODOs.md))

1. **실기 반복 성공률 측정**: 모델(`act_towel_half2_ft3`), 시작 자세, 수건 배치 범위를 고정해 반복 실행하고 시도마다 위 카메라 판정(`real_towel.judge`)과 관문 통과/거부 기록을 남긴다(10차 현장 성공의 정량 확증 포함).
2. **시뮬레이션 기반 성공률 측정**: `learning/sim_package.py`의 보정·배치 자료로 시뮬레이션 장면을 구성하되, 먼저 실제 시연 행동을 그대로 재생해 접히는지 물리 파라미터(수건 두께·마찰 등)를 맞춘 뒤 닫힌 고리 평가를 수행한다.
3. **행동 노이즈 리덕션**: 그리퍼 여닫기는 유지하면서 시연·예측 행동의 고주파 진동을 완화해 부드러운 궤적을 만들고, 전후 관절 명령 가속도 크기와 성공률을 비교한다.
4. **작업 완료 인식 및 복귀**: 위 카메라 판정이 두 번 접기 성공에 도달하면 추론을 멈추고 두 팔을 시작 자세로 안전하게 복귀시킨다(충돌 방지 꺼짐 상태의 `goto` 포함).
5. **추가 데이터 수집 및 정책 개선**: 성공률 측정에서 실패가 집중되는 구간(파지, 접근 각도 등)을 보완하는 시연(쥔 뒤 벌리지 않고 1–2초 유지, 그리퍼를 크게 연 접근 등)을 추가해 재학습한다.

### 9.2 시스템·명세 정비 및 단계별 잔여 과제

- **설정 및 관문 정합성**: 쉬는 자세 2번 관절(`−107°`)이 관문 하한(`−1.81 rad`) 아래에서 거부되는 문제를 관문 하한 조정과 시연 자세 제한 중 하나로 확정하고, 두 번째 접기 근접(20 mm 이내) 시 충돌 방지를 켠 상태로 동작하도록 시연·간격 기준을 맞춘다.
- **오프라인·가상 하드웨어 회귀**: 변경된 `./omx start`(충돌 방지 기본 꺼짐, `--guard`)와 `4e22add` 조작판·관문 변경에 대해 1·3단계 가상 하드웨어 시험을 재실행한다.
- **정규 계획 1–6단계 이행**: [PLAN.md](../PLAN.md)의 300 × 215 mm 수건 기준 현장 치수 확정, 모터 제어 주기 시험(`TC-MON-002-01`), T1(50회+) 및 T2(100회+) 본 시연 수집·평가(목표 70%), 데이터셋·모델 아카이브 및 `omx_collision_guard` 라이선스 확정을 순차 추진한다.
- **운영상 과제**: 재부팅·실행 중 반복된 팔 연결 PC 원격 단절 원인(절전·무선 네트워크 등) 확인, 추론 worker 미실행 시 조작판 `START` 방어 로직 보강, `dxl_monitor` 하드웨어 오류 분류 개선.

---

## 부록 A. 저장소 구조 및 주요 모듈

```text
OMX/
├── omx                          # 통합 CLI 진입점
├── PLAN.md                      # 수건 개기 종합 계획 (300 × 215 mm, 1–7단계)
├── TODOs.md                     # 현장 확정 값 및 단계별 작업 목록
├── README.md                    # 설치, 구동, 충돌·바닥 방지, 조작판 사용법
├── configs/                     # dual_arm / floor / guard / sets 예시 YAML
├── launch/
│   └── omx_dual_ai.launch.py    # 양팔 단일 도메인 ROS 2 launch
├── omx_collision_guard/         # 두 팔로워 캡슐 충돌 방지 ROS 2 패키지 (시험 57건)
├── omx_floor_guard/             # 바닥 3 mm 하한 IK 투영 ROS 2 패키지 (시험 23건)
├── patches/open_manipulator/    # 리더 그리퍼 선형 스케일 패치
├── scripts/                     # connect_guard, dual_relay, policy_gate, dxl_monitor, pose 등 (시험 104건)
├── learning/                    # ACT/SmolVLA 학습·평가·내보내기, real_towel, fix_spread, sim_package (시험 28건)
├── ui/                          # 브라우저 조작판 서버·프론트엔드 (시험 35건)
├── specs/                       # SPEC-000 – SPEC-400 요구사항·시험 명세
├── examples/                    # 리치·상한·배치 오차·안내 그림 생성 스크립트
├── docs/                        # 문헌 조사, 실기 수건 개기 기록, 안내 영상·그림, CSV 템플릿
├── single-arm-il/               # 한 팔 모방학습 사전 체험 기록 및 설치 스크립트
├── archive/                     # 초기 매듭·웍질 계획서
└── report/                      # 프로젝트 종합 보고서 및 실기 실험 보고서
```

## 부록 B. 주요 커밋 이력 (`main`) 및 미병합 브랜치

### B.1 `main` 주요 커밋

| 커밋 | 날짜 | 요약 |
|---|---|---|
| `86f2bd2` – `ca1b304` | 2026-11-30 | 저장소 초기화 및 두 세트 단일 ROS 도메인 구동 launch |
| `dbc0c90` – `7893a08` | 2026-11-30 – 12-01 | 연결 가드, `./omx` CLI wrapper, `--no-leader`, 디스크·요구사항 점검 |
| `ceda539` – `190de44` | 2026-12-02 | `omx_collision_guard` 패키지 추가, 웍질 계획 아카이브, `omx-dual-arm` 개명 |
| `f916da4` – `3ffffc5` | 2026-12-03 | 수건 개기 `PLAN.md`/`TODOs.md`, Canonicalization 조사, 혼합안·시뮬레이터 검토 |
| `ae44483` – `c3f7fd2` | 2026-12-04 | `SPEC-000`–`400`, 안전 검사·모터 감시·평가 요약, `omx_dual` 전체 파이프라인 연결 |
| `bb6df7e` | 2026-12-05 | `dhlee` 브랜치 병합(그리퍼 선형 맵, USB 포트 카메라 구별, 양팔 학습 도구, `--no-guard`) |
| `261292f` | 2026-12-05 | 수건 300 × 215 mm·축 간격 270 mm 재계산, 충돌 방지 기본 꺼짐 |
| `0295d41` – `5a0d0c1` | 2026-12-05 | 브라우저 조작판(`./omx panel`) 및 Cyclo 연동(포트 7070) |
| `31a4954` | 2026-12-05 | 바닥 충돌 방지 패키지(`omx_floor_guard`) 추가 |
| `01d4b3b` – `4e22add` | 2026-12-07 | 리더 최저 전압 3.2 V 패치, 조작판 추론 칸 보강·관문 거부 수 발행 |
| `060c466` – `321b045` | 2026-12-07 | 실제 카메라 300 × 300 mm 수건 반씩 두 번 접기 코드·기록, `TODOs.md` 갱신 |

### B.2 미병합 원격 브랜치 (참고)

`main`과 별도로 원격 저장소에는 `main`의 조상이 아닌 병렬 실험 브랜치가 존재한다. 이들 브랜치의 실기 48시연 반 접기 성과 및 가상 반 접기(`batch 8` 1/30 vs `batch 32` 10/30) 결과는 `main`의 `ft3` 성과와 별개다.

| 브랜치 | 최신 커밋 | 주요 내용 |
|---|---|---|
| `origin/dhlee` | `3f79f0f` (2026-12-05) | 320 × 240 영상 축소 학습(`resize_dataset.py`, 학습 2.4→16 step/s), `policy_gate` `out_of_range: clamp`, `towel_t1` 시연 48개·ACT 40,000스텝 실기 반 접기 추론 성공 기록 |
| `origin/sim/four-arm-towel` | `51ad1d5` (2026-12-06) | MuJoCo 네 팔 시뮬레이션 환경(`./omx sim`), 탑뷰 카메라 두 대(`top_left`, `top_right`) 구성 및 batch 8(1/30) vs batch 32(10/30) 재학습 비교 보고서 |
| `origin/sim/il-rl-pr` | `6f6761a` (2026-12-06) | `sim/four-arm-towel`(`51ad1d5`)과 `main`의 `31a4954`(12-05 바닥 충돌 방지, 12-07 변경 이전)를 병합한 PR 준비 브랜치 |
