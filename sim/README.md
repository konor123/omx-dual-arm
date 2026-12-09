# 팔 없이 시뮬레이션으로 해 보기 (MuJoCo)

실제 OMX가 연결되지 않은 PC(맥 포함)에서 네 팔 작업대를 물리 시뮬레이션으로 띄운다. 팔로워 두 대, 매트, 수건(300 × 200 mm)은 `PLAN.md` 3.5절과 `configs/guard.yaml`(없으면 `configs/guard.example.yaml`)의 좌표에 놓이고, 카메라는 `sim/cameras.yaml`대로 수건 정중앙 위의 탑뷰 두 대(`top_left`, `top_right`)다. 리더 두 대는 사람 입력을 보여 주는 반투명 그림자다(충돌·물리 없음).

명령의 길은 실제 작업대와 같다: 리더 관절 값 → 충돌 방지(`omx_collision_guard.arbiter.Arbiter`, ROS 노드와 같은 코드) → 팔로워 위치 서보. 관절 이름과 순서는 `scripts/dual_arm.py`의 12개(`left_joint1` … `right_gripper_joint_1`)다.

## 처음 한 번

```bash
./omx sim setup        # = sim/run.sh setup
```

`sim/.venv`(uv, Python 3.12)에 MuJoCo, LeRobot 등을 설치하고(약 1.3 GB), OMX-F 메시(ROBOTIS open_manipulator, 약 5 MB)를 `sim/assets/omx_f`로 복사한다. 메시는 `~/open_manipulator`에 있으면 거기서, 없으면 GitHub에서 받는다. 다른 곳에 있으면 `sim/fetch_assets.sh <open_manipulator 폴더>`. 메시가 없어도 돌아가고, 그때는 충돌 상자를 그린다.

**리눅스·WSL2 (NVIDIA)**: 같은 `./omx sim setup`으로 된다. PyPI의 PyTorch가 CUDA 빌드로 깔린다(2026-12-06, WSL2 Ubuntu 24.04·RTX 4090에서 `torch 2.15.0+cu132`, `torch.cuda.is_available()` 참). 창 없이 카메라 영상을 만드는 명령(`demo`, `eval`, `test`, `view --snapshot`)은 `sim/run.sh`가 `MUJOCO_GL=egl`로 돌린다. WSL2에서는 Mesa의 d3d12 드라이버(`GALLIUM_DRIVER=d3d12`)로 EGL이 NVIDIA GPU에 붙는다. 없으면 Mesa가 CPU(llvmpipe)로 그리는데 320 × 240 한 장에 약 7 ms라 그래도 돈다. EGL이 없는 PC는 `apt install libosmesa6` 뒤 `MUJOCO_GL=osmesa`를 준다. 이미 준 `MUJOCO_GL`, `GALLIUM_DRIVER`가 먼저다. `libegl1`, `libgl1-mesa-dri`(Ubuntu 기본 Mesa)가 있어야 한다.

## 손으로 조작해 보기

```bash
./omx sim view         # = sim/run.sh view (맥에서는 mjpython으로 뜬다)
```

창이 두 개 뜬다. MuJoCo 뷰어(작업대)와 **조작 창**(리더 관절 슬라이더 12개, 버튼, 키 안내)이다. 키는 조작 창을 누른 상태에서 쓴다. 먼저 `1`을 눌러 두 리더를 수건 위 준비 자세로 옮긴다. 리더 그림자가 손이 리더를 옮기는 속도(관절당 최대 1.5 rad/s)로 따라가고, 팔로워가 리더 관절 값을 따라간다.

| 동작 | 왼팔 리더 | 오른팔 리더 |
|---|---|---|
| 손끝 앞 / 뒤 (+Y / −Y), 한 번에 5 mm | W / S | I / K |
| 손끝 왼쪽 / 오른쪽 (−X / +X) | A / D | J / L |
| 손끝 위 / 아래 (+Z / −Z) | R / F | P / ; |
| 그리퍼 열기 / 닫기 (0.1 rad씩, 0 닫힘 · 1 열림) | Q / E | U / O |
| 그리퍼 더 숙이기 / 덜 숙이기 (5°씩) | Z / X | N / M |
| 손목(5번 관절) 돌리기 | C / V | , / . |
| 거울 모드 켜기·끄기: 왼팔 키로 두 팔을 좌우 대칭으로 | Tab | |
| 두 리더를 수건 위 준비 자세로 (손끝 Y 260, Z 100 mm, 숙임 55°, 그리퍼 열림) | 1 | |
| 두 리더를 시작 자세로 | 0 | |
| 수건과 팔을 처음 상태로 | Backspace 또는 「처음 상태로」 버튼 | |

- 손끝 키는 그리퍼 숙임 각을 유지한 채 손끝을 작업대 좌표로 옮긴다(`examples/towel_layout.py`의 역기구학). 닿지 않는 자리면 움직이지 않고 조작 창에 알린다.
- 슬라이더는 관절 값을 바로 바꾼다. 범위는 `configs/dual_arm.example.yaml`의 `limits`다.
- 조작 창 아래 줄에 두 팔 사이 간격(충돌 방지의 캡슐 기준)과 충돌 방지가 명령을 거부·정지한 횟수가 나온다.
- 뷰어 창: 마우스 왼쪽 끌기로 돌리기, 오른쪽 끌기로 옮기기, 휠로 확대. 뷰어 자체의 단축키(예: `C` 접촉점 표시)는 뷰어 창을 눌렀을 때만 먹는다.

반 접기를 해 보는 순서(거울 모드): `1` → `Tab` → `W` 14번(먼 변 위로) → `F` 19번(매트까지) → `E` 8번(집기) → `R` 20번(들기) → `S` 34번(앞으로) → `F` 18번(내려놓기) → `Q` 8번(놓기) → `R`(물러나기).

## 녹화 → 학습 → 평가 한 바퀴

```bash
./omx sim demo  --out sim/out/ds_t1 --episodes 40 --workers 14    # 스크립트 시연 녹화 (통과한 것만)
./omx sim train --dataset sim/out/ds_t1 --out sim/out/act_t1 --steps 4000
./omx sim eval  --policy sim/out/act_t1/checkpoints/last/pretrained_model --trials 20 --out sim/out/eval_act_t1
./omx sim eval  --expert --trials 20 --out sim/out/eval_expert   # 같은 자리에서 스크립트 시연의 성공률 (비교용)
```

- **녹화 형식**은 실제 `omx_dual` 녹화를 변환한 것과 같다: LeRobot v3.0, `robot_type: omx_dual`, 영상 주기는 `sim/cameras.yaml`의 `fps`(지금 15), `observation.state`(팔로워 관절 12개)와 `action`(리더 목표 12개)의 이름은 `left_joint1` … `right_gripper_joint_1`, 영상은 `sim/cameras.yaml`의 카메라마다 `observation.images.<이름>`(지금 `top_left`, `top_right`, 크기 320 × 240). `scripts/model_archive.py`의 `parse_dataset_info`는 영상 이름을 `top`, `side`로 검사하므로, 탑뷰 두 대 데이터셋은 그 검사를 통과하지 않는다(`--cameras sim/cameras_top_side.yaml`로 만든 데이터셋은 통과한다). 시뮬레이션에서만 있는 값(수건을 놓은 자리, 충돌 방지 사건, 판정 결과)은 데이터셋 밖 `meta_sim/`에 둔다.
- **스크립트 시연**(`omx_sim/expert.py`)은 `docs/fold_guide`의 반 접기를 리더에 준다: 먼 변을 모서리에서 30 mm, 변에서 15 mm 안쪽에서 위로 집고, 사인 곡선으로 들어 앞으로 옮겨 가까운 변에 놓은 뒤, 손가락 방향을 따라 빼고 올린다. 가까운 변은 얕은 숙임으로 닿지 않아, 옮기는 동안 그리퍼를 더 숙인다(놓는 숙임은 경로 전체가 닿는 가장 얕은 각). 경로는 시작할 때 100 Hz로 모두 풀어 보고, 닿지 않거나 관절 범위(`configs/dual_arm.example.yaml`)를 넘거나 10 ms에 0.05 rad보다 크게 튀는 점이 있으면 그 시도를 버린다. 수건 모서리의 실제 위치(사람이 눈으로 보는 것)에 맞춰 집는 자리를 잡는다. 수건은 시도마다 ±10 mm, ±4° 안에서 흩뜨려 놓는다. `PLAN.md` 4단계 1번처럼 실패한 시연과 충돌 방지가 세운 시연은 버린다(`--keep-failed`로 남길 수 있다). 모든 시도의 결과는 `meta_sim/trials.jsonl`에 남는다.
- **사람이 녹화**하려면 `./omx sim view --record sim/out/ds_hand`로 켜고 조작 창의 「녹화 시작」「녹화 끝·저장」「녹화 버리기」를 쓴다.
- **학습**은 `lerobot-train`(ACT, chunk 50, batch 8, `PLAN.md` 3단계 8번의 설정에서 step만 줄임)이다. 실제 `omx_dual` 데이터셋도 `--dataset`에 그 폴더를 주면 같은 명령으로 학습한다. 장치는 CUDA → MPS → CPU 순서로 고른다. 처음 한 번 torchvision의 ResNet18 가중치(45 MB)를 받는다.
- **평가**는 `./omx start --no-leader`의 명령 길을 따른다: 정책(`sim/cameras.yaml`의 fps) → 정책 명령 관문의 검사(`scripts/policy_gate.py`의 `validate_step`·`clamp_step`, `configs/dual_arm.yaml` 또는 예시 파일의 관절 범위와 100 Hz당 이동량 상한) → 충돌 방지 → 팔로워. 충돌 방지가 세우면 실패다. 판정은 SPEC-400 4.4절의 반 접기 기준(두 그리퍼가 열리고 수건에서 50 mm 이상 떨어진 첫 프레임에서 옮긴 두 모서리가 맞출 모서리에서 각각 15 mm 안)이고, 수건이 매트 밖으로 나가면 실패다. 수건 자리는 시연에 쓰지 않은 seed(50000부터)로 놓는다. 결과는 `trials.csv`, `summary.json`(성공 수, 95% Wilson 구간, 실패 단계별 횟수)과 앞 3회의 카메라별 영상이다. 실패 단계: `grasp`(먼 모서리가 20 mm도 안 들림), `carry`(들었으나 앞으로 120 mm도 못 옴), `release`(놓고 50 mm 떨어지지 못함), `off_mat`(매트 밖), `place`(옮겨 놓았으나 모서리가 15 mm 밖), `pass_dragged`(놓을 때 통과했으나 빼면서 모서리를 끌어 15 mm 밖으로).

## 작업대 배치 (`OMX_SIM_LAYOUT`)

기본값은 12-05·12-06 학습에 쓴 배치다. 팔로워 1번 관절 축 300 mm(`configs/guard.example.yaml`), 수건 300 × 200 mm, `sim/cameras.yaml`이다. 실제 배치(PLAN.md 3.5절)로 돌리려면 모든 `./omx sim` 명령 앞에 이것을 준다.

```bash
export OMX_SIM_LAYOUT=sim/layouts/real_270.yaml
```

| 값 | 기본 | `real_270` | 근거 |
|---|---|---|---|
| 팔로워 베이스 (1번 관절 축 간격) | x ∓150 (300 mm) | x ∓135 (**270 mm**) | PLAN.md 3.5절, 2026-12-05 실측 (`sim/layouts/guard_270.yaml`) |
| 수건 | 300 × 200 mm, Y 150–350, 24 g | 300 × **215** mm, Y 150–365, 25.8 g | PLAN.md 2절·3.3절 |
| 탑뷰 2대 | (∓50, 250, 750) | (∓50, **257.5**, 750) | 수건 중심 위 (`sim/layouts/cameras_270.yaml`). 높이·간격·화각은 가정 |
| 리더 그림자 | (∓200, −500) | (∓135, −500) | PLAN.md 3.5절 |
| 매트, 천 물성, 그리퍼 | 같음 | 같음 | |

- 실제 팔의 `configs/guard.yaml`은 읽지도 쓰지도 않는다.
- 데이터셋(`meta_sim/demo_summary.json`), 평가(`summary.json`), RL1(`state.json`), RL2(`ckpt.pt`)에 배치 이름이 남는다. 다른 배치의 데이터에 덧붙이거나, 다른 배치에서 학습한 정책을 평가하거나, 다른 배치의 탐색·학습을 이어 하려 하면 멈춘다.
- 수건 격자의 Y 간격은 깊이에 맞춘다(215 mm면 17칸 × 12.65 mm). 300 × 200 mm에서는 예전 그대로 12.5 mm라 예전 결과가 그대로 나온다.
- 두 배치의 결과와 따라 하는 순서는 `docs/il-rl-study-guide-2026-12-08.md`에 있다.

## 강화학습 (RL1·RL2)

설계는 `docs/sim-training-report-2026-12-05.md` 5절, 300 mm 결과는 `docs/sim-rl-report-2026-12-08.md`, 두 배치를 견준 정리는 `docs/il-rl-study-guide-2026-12-08.md`에 있다.
- 300 mm (같은 평가 30곳): ACT 단독 10/30, RL1 시연으로 학습한 ACT 6/30, ACT + RL2 1/30.
- 270 mm (실제 배치, 같은 30곳): ACT 8/30, RL1 시연 ACT 4/30, ACT + RL2 6/30. RL1은 스크립트 시연을 10 → 15/30으로 올렸다. RL2는 자리 묶음에 따라 결과가 갈렸다(학습에 안 쓴 60곳에서 12 → 18/60, 유의하지 않음).
- 300 mm에서 RL2는 보상 설계(큰 실패 줄이기를 15 mm 정밀도보다 크게 쳐 줌) 때문에 통과를 크게 떨어뜨렸다.
- 둘 다 "처음부터 배우는" 강화학습이 아니라 모방학습 위에 작게 붙이는 것이다. 시뮬레이션 한 시행이 이 PC(CPU 8개)에서 약 60–100초라, 시행 수가 수백~수천 회에 그치는 방법만 골랐다.

```bash
# RL1: 스크립트 시연의 놓기 숫자 7개를 CEM으로 찾고, 그 숫자로 시연을 다시 모아 ACT를 학습
./omx sim rl1   --out sim/out/rl1 --iters 8 --pop 12 --seeds 6 --val-seeds 30 --workers 7
./omx sim eval  --expert --expert-params sim/out/rl1/best.json --trials 30 --workers 8 --out sim/out/eval_expert_rl1
./omx sim demo  --out sim/out/ds_rl1 --episodes 200 --seed 1000 --workers 7 --expert-params sim/out/rl1/best.json
./omx sim train --dataset sim/out/ds_rl1 --out sim/out/act_rl1 --steps 30000 --batch 32 --save-freq 5000

# RL2: ACT 위에 놓기 보정 잔차 정책을 학습하고, 정답 위치 / 영상 추정 위치로 평가
./omx sim rl2 train  --policy sim/out/act_tv2_b32/checkpoints/030000/pretrained_model --out sim/out/rl2 --workers 8
./omx sim rl2 vision --data sim/out/rl2/vision --out sim/out/rl2/vision.pt
./omx sim eval --policy <ACT> --residual sim/out/rl2/policy.pt --trials 30 --workers 8 --out sim/out/eval_rl2_truth
./omx sim eval --policy <ACT> --residual sim/out/rl2/policy.pt --residual-obs image --vision sim/out/rl2/vision.pt \
               --trials 30 --workers 8 --out sim/out/eval_rl2_image

# 같은 자리에서 한 표로 (95 % Wilson 구간, 첫 줄과의 짝 비교)
./omx sim compare --seeds 50000 50029 act=sim/out/eval_act rl1=sim/out/eval_act_rl1 rl2=sim/out/eval_rl2_truth
```

- **보상**(둘이 같음, `omx_sim/cem.py`의 `reward`): 평가 판정(`fold_check`)의 나쁜 쪽 모서리 오차를 100 mm에서 자른 값 ÷ 10을 빼고, 반 접기 통과면 +5, 매트 밖이면 −3, 충돌 방지 정지면 −5, 스크립트 경로가 없으면 −12.
- **수건 자리 seed**: 시연 1000부터, RL1 탐색 20000부터, RL1 검증 40000부터, RL2 학습 30000부터, 평가 50000부터. 평가 자리는 어느 학습에도 쓰지 않는다.
- **RL1** (`omx_sim/cem.py`): 숫자 7개는 `omx_sim/expert.py`의 `PARAM_SPACE`(팔별 놓는 자리 앞쪽 넘김·안쪽 이동, 놓는 높이, 빼는 길이, 놓는 숙임 각 더하기)이고, 기본값은 손으로 맞춘 지금 값이다. 한 회에 후보 `pop`개(지금 평균 포함)를 같은 수건 자리 `seeds`곳에서 돌리고(자리가 같아 후보 차이만 비교된다), 점수 상위 `elite`개로 평균과 퍼짐을 옮긴다. 시연 녹화와 같은 무작위(속도 ±10 %, 집는 숙임 52–58°, 2 mm 흔들림)를 그대로 둔다. 끝에 기본값과 찾은 값을 새 자리 `val-seeds`곳에서 다시 돌려 나은 쪽을 `best.json`에 쓴다. 회마다 `state.json`을 저장하므로 같은 명령을 다시 실행하면 이어서 한다.
- **RL2** (`omx_sim/residual.py`): ACT는 그대로 두고, 두 손이 집은 뒤(그리퍼가 열렸다 닫힘) 손끝이 둘 다 y 0.22 m 안으로 오면 한 번 보고 팔마다 손끝 x·y 보정(각 ±30 mm 안)을 정한다. 그 뒤 ACT의 목표 관절값마다 손끝을 그만큼 옮겨(같은 숙임·손목·그리퍼로 역기구학, 닿지 않으면 15°까지 더 숙임, 그래도 안 되면 ACT 값 그대로) 0.6초에 걸쳐 들인다. 옮긴 목표는 정책 명령 관문 → 충돌 방지 → 팔로워를 그대로 거친다. 관측은 먼 모서리 − 가까운 모서리(팔마다 x·y·z)와 손끝 − 가까운 모서리(팔마다 x·y) 10개다.
  - 결정이 시행마다 한 번이라 한 단계 문제(문맥 밴딧)다. 결정 전까지의 경로는 보정과 상관없으므로, 학습 자리마다 ACT를 결정 순간까지 한 번 돌려 시뮬레이션 상태를 저장(`TowelSim.snapshot`)하고, 거기서 보정만 바꾼 결말을 여러 번 돌린다(뽑은 보정 `k`개 + 보정 0 + 정책 평균). 정책은 가우스 MLP(10→64→64→4)이고, 같은 자리 결말들의 평균을 기준선으로 뺀 이점으로 PPO-clip 갱신을 한다(GRPO와 같은 묶음 기준선, 비평가 없음). 회마다 `ckpt.pt`, `policy.pt`를 남기므로 이어서 할 수 있다.
  - `rl2 train`은 결정 순간과 그 앞 7프레임의 카메라 영상과 정답 관측을 `vision/seed_*.npz`로 남긴다. `rl2 vision`은 이것으로 두 탑뷰 영상 → 관측 10개를 내는 ResNet18을 학습해(자리 15 %는 검증용으로 뗌) `--residual-obs image`에 쓴다. 실제 팔에서는 시뮬레이션 정답 위치가 없으므로 이 경로가 옮겨 갈 수 있는 쪽이다.
- **평가 병렬**: `eval --workers N`은 시행을 N개 프로세스에 나눠 돌린다. 시행마다 시뮬레이션을 처음 상태로 돌려 시작하므로 결과는 한 프로세스로 돌릴 때와 같다(2026-12-08, ACT B 30곳을 `--workers 8`로 다시 돌려 12-06 직렬 평가와 판정·오차·단계가 모두 같음을 확인).
- **끊겨도 이어 하기**: RL1 `state.json`, RL2 `ckpt.pt`는 회마다 임시 파일에 쓴 뒤 바꿔 넣는다. ACT 학습은 `--save-freq`의 체크포인트에서 lerobot `--resume=true --config_path=<출력>/checkpoints/last/pretrained_model/train_config.json`으로 잇는다(2026-12-08 확인). 첫 체크포인트 전에 끊기면 출력 폴더가 생기지 않으므로 처음부터 다시 한다.
- 강화학습으로 얻은 숫자와 보정 정책은 천 물리를 실제 수건에 맞추기 전에는 실제 팔에 쓰지 않는다(5.4절).

## 카메라 설정 (`sim/cameras.yaml`)

카메라의 이름·개수, 위치, 각도, 화각, 영상 크기와 영상 주기(fps)는 이 파일 한 곳에만 있다. 손 조작 녹화, 스크립트 시연 녹화, 학습 데이터의 영상 크기, 정책 평가가 모두 이 파일을 읽는다. 다른 파일을 쓰려면 `--cameras <파일>`을 준다(`view`, `demo`, `eval`, `ros-leader`).

- **지금 값 (2026-12-06)**: 실제 배치에 맞춰 탑뷰 두 대다. 사용자 확인으로 정해진 것은 "두 대 모두 탑뷰, 수건 정중앙 위"까지이고, 나머지는 가정이다.

  | | `top_left` | `top_right` | 근거 |
  |---|---|---|---|
  | 렌즈 위치 (mm) | (−50, 250, 750) | (50, 250, 750) | 수건 중심 (0, 250) 위. 높이 750은 `PLAN.md` 3.5절 700~800의 가운데(**가정**). 한 거치대에 X로 100 mm 간격으로 나란히 달았다고 봄(**가정**) |
  | 방향 | 바로 아래, 화면 위쪽 +Y | 같음 | 평행하게 아래를 봄, 안쪽으로 모으지 않음(**가정**) |
  | 세로 화각 | 55° (가로 약 70°) | 같음 | 매트 전체와 두 팔로워 베이스·그리퍼가 늘 들어오는 값(**가정**, 50°에서는 들 때 뒤로 젖힌 링크가 화면 끝에 걸림) |
  | 영상 | 320 × 240, 15 fps | 같음 | 지난 학습(2026-12-05)과 비교하려고 그대로 |

  매트 위에서 카메라마다 약 Y −140~640, X ±520 mm가 보인다. 팔꿈치처럼 카메라에 가까이 솟은 링크는 원근 때문에 놓는 동안 화면 아래 끝에 잠깐 걸린다. 리더 두 대(Y −500)는 `PLAN.md` 3.5절대로 화면 밖이고, 영상에도 리더 그림자를 그리지 않는다. 실제 높이·간격·화각을 재면 이 파일만 고치고 다시 녹화·학습한다.
- 이전 구성(위 `top` + 옆 `side`, 2026-12-05 학습에 쓴 것)은 `sim/cameras_top_side.yaml`에 남겼다. 그 결과와 견줄 때 `--cameras sim/cameras_top_side.yaml`을 준다.
- **눈으로 확인**: `./omx sim view --snapshot sim/out/cam_check`는 창 없이 스크립트 반 접기를 한 번 돌려 카메라마다 시작·들기·놓기 프레임과 리더 그림자를 켠 시작 프레임을 PNG로 저장하고, 한 장에 모은 `sheet.png`를 만든다.
- 카메라 이름과 개수도 이 파일에서 바꾼다. 적은 순서가 영상 순서이고, 영상 키는 `observation.images.<이름>`이다. 다만 실제 `omx_dual` 녹화는 지금 `top`, `side`만 받는다(`scripts/dual_arm.py`의 `CAMERAS`). 시뮬레이션 데이터를 실제 데이터와 섞으려면 실제 쪽 카메라 이름(`CAMERAS`와 `parse_dataset_info`의 검사)도 함께 바꿔야 한다.
- 실제 카메라를 재면 렌즈 위치(`pos_mm`)와 화면 한가운데에 오는 매트 위의 점(`look_at_mm`)을 넣으면 된다. 각도(`yaw_deg`, `pitch_deg`, `roll_deg`)로 넣어도 된다. 세로 화각(`fovy_deg`)은 카메라 사양에서 넣는다. 넣는 법은 파일 머리말에 있다.
- 데이터셋을 만들 때 쓴 카메라 파일을 `meta_sim/cameras.yaml`로 복사해 둔다. 영상 크기나 fps가 다른 설정으로 같은 데이터셋에 덧붙이려 하면 거부한다. 평가도 정책이 배운 영상 크기·fps와 설정이 다르면 알리고 멈춘다. 위치·각도만 바꾸면 돌지만, 학습 때와 다른 화면이 들어가므로 다시 녹화·학습해야 한다.

## 팔이 연결된 PC(Ubuntu, ROS 2)에서

- 같은 코드가 돈다. `OMX_SIM_SYSTEM_SITE=1 ./omx sim setup`으로 만들면 가상환경이 ROS의 `rclpy`를 본다. NVIDIA가 있으면 학습이 CUDA로 돈다.
- 실제 리더 2대로 시뮬레이션 팔로워를 움직이려면 리더를 켠 상태에서 `./omx sim ros-leader`를 실행한다. 기본은 `/<세트>/leader/joint_trajectory`(실제 팔로워가 받는 명령), `--topic states`면 `/<세트>/leader/joint_states`를 받는다. 관절은 `scripts/dual_relay.py`의 `select_joints`로 이름을 보고 고른다. `--record <폴더>`로 같은 형식의 데이터셋에 녹화한다. 이 맥에는 ROS가 없어 실시간 경로는 돌려 보지 못했다. 기록 파일 재생(`--replay`, JSON 줄 형식)으로만 시험했다.

## 확인한 것 / 안 되는 것 / 확인 못 한 것

자세한 근거와 측정값은 `docs/sim-four-arm-towel-2026-12-05.md`에 있다. 요약:

- **시뮬레이터**: MuJoCo 4.1.0 flex 천. NVIDIA 없는 맥 CPU에서 팔이 멈춰 있을 때 실시간의 1.25배, 집어 나를 때 0.3배로 돈다. Genesis World는 천을 마찰로 집는 경로가 NVIDIA GPU를 요구하고, Newton은 CPU에서 실시간의 약 1/100이라 뺐다.
- **확인한 것**: 그리퍼가 수건을 마찰로 집어 들고 놓는다. 충돌 방지가 부딪히는 명령을 거부한다. 녹화가 `omx_dual` 규약과 같다. 설치 → 손 조작 → 시연 녹화 → ACT 학습 → 평가가 이 맥에서 돈다. 결과(같은 수건 자리 20회, SPEC-400 반 접기): 스크립트 시연 13/20, ACT 시연 40개·4,000 step 2/20, 시연 200개·30,000 step 1/20. 정책은 접기 동작을 따라 하지만 모서리를 15 mm 안에 놓지 못하고, 데이터와 학습을 늘려도 나아지지 않았다(이상 위 + 옆 카메라).
- **탑뷰 두 대 (2026-12-06, WSL2·RTX 4090)**: 같은 코드가 리눅스·CUDA에서 돈다(30k step 학습 25분). 같은 설정(batch 8, 30k)은 1/20 그대로이고, batch 32·30k는 5/20(30곳에서 10/30, 스크립트 시연 20/30)으로 처음 올랐다. 자세한 것은 `docs/sim-training-report-topview2-2026-12-06.md`.
- **안 되는 것**: 천의 두께·강성·마찰은 실제 수건으로 맞춘 값이 아니다. 손가락 충돌 모양은 실제 메시 대신 캡슐이다. 같은 동작에도 좌우 모서리가 다르게 끌려와(천 삼각형 방향 때문으로 보임) 스크립트 시연이 좌우를 따로 보정한다. 스크립트 시연도 늘 성공하지는 않는다(평가 65 %). 리더 그림자는 OMX-L이 아니라 OMX-F 모양이다.
- **확인 못 한 것**: 네이티브 Ubuntu(WSL2가 아닌)·NVIDIA PC에서의 실행, ROS 2 실시간 리더 경로, 시뮬레이션 정책의 실제 팔 성능.
