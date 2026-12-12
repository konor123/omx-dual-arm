# 양팔 수건 개기 학습: 모방학습(ACT)과 VLA(SmolVLA)

`omx_dual`(왼팔 6 + 오른팔 6 관절, 카메라 `top`·`side`)로 녹화한 시연을 학습해, Cyclo Intelligence에서 추론할 수 있는 모델을 만든다.
녹화와 추론은 저장소의 기존 경로를 그대로 쓴다(`PLAN.md` 3.4절 A 경로).

```
리더 시연 ─ Cyclo 녹화(omx_dual) ─ LeRobot v3.0 변환 ─┐
                                                      ├─ train.py (ACT / SmolVLA) ─ offline_eval.py ─ export_cyclo.py
시험용 시연 ─ make_synthetic_dataset.py ──────────────┘                                                    │
                                                                                                           ▼
            팔로워 ◀─ 충돌 방지 ◀─ 정책 명령 관문(policy_gate.py) ◀─ Cyclo 추론(lerobot:act / lerobot:smolvla)
```

| 정책 | 종류 | 언어 지시 | RTX 5070 Ti Laptop 12 GB, LeRobot 0.6.1(Cyclo 커밋)에서 잰 값 (시험용 데이터, 영상 320×240 두 대) |
|---|---|---|---|
| `act` | 모방학습. 처음부터 학습(52M) | 쓰지 않음 | 배치 16: 약 2.0 GB, 9.3 step/s(20,000스텝 약 36분) |
| `smolvla` | VLA. `lerobot/smolvla_base`(450M)에서 미세조정, 학습하는 파라미터 100M | 씀(`TASKS`) | 배치 16: 약 4.5 GB, 2.2 step/s(6,000스텝 약 46분) |
| `diffusion` | 모방학습 대안(`PLAN.md` 4단계 대안) | 쓰지 않음 | 재지 않음 |

Cyclo는 `pi0`, `pi05`, `xvla` 등도 추론하지만, 12 GB로는 Pi0 계열 전체 미세조정이 어렵다. SmolVLA로 ACT와 비교한 뒤 정한다.

## 설치 (학습 PC 한 번)

Cyclo의 LeRobot 실행부와 **같은 LeRobot 커밋**으로 학습해야 체크포인트를 그대로 읽는다. 지금 Cyclo `main`은 ROBOTIS fork `lerobot-cyclo`의 `83405ab`(0.6.1)을 쓴다. Cyclo를 올리면 `cyclo_intelligence/cyclo_brain/policy/lerobot/lerobot`의 커밋을 확인하고 같게 맞춘다.

```bash
cd learning
uv venv .venv --python 3.12
VIRTUAL_ENV=.venv uv pip install \
  "lerobot[smolvla,pi,dataset,training] @ git+https://github.com/ROBOTIS-GIT/lerobot-cyclo@83405ab5059297d34faff105bd95690c75953a1a"
```

RTX 50 계열(sm_120)은 torch 2.11 + CUDA 12.8 휠에서 동작을 확인했다. Cyclo의 LeRobot 컨테이너(`docker exec lerobot_server lerobot-train ...`) 안에서 학습해도 된다. 그때는 `train.py --dry-run`이 보이는 인자를 그대로 쓴다.

## 1. 데이터

실제 시연: Cyclo 웹 화면에서 `omx_dual`로 녹화하고 Data Tools > Convert Dataset으로 v3.0으로 바꾼다. Task Instruction은 `omx_lerobot.py`의 `TASKS` 문장을 그대로 쓴다(T1: `fold the towel in half with both arms`). VLA는 이 문장을 입력으로 받으므로 녹화와 추론의 문장이 같아야 한다. 충돌 방지가 세운 시연은 학습 전에 뺀다(`PLAN.md` 3.4절).

시험용 시연(팔 없이 파이프라인 확인용):

```bash
learning/.venv/bin/python learning/make_synthetic_dataset.py --root <저장소 밖 폴더>/omx_dual_synth_t1 --episodes 40 --task T1
```

`PLAN.md` 3.5절 배치에서 두 팔이 먼 변을 당겨 반 접고(T1), T2면 한 팔씩 3단으로 접는 궤적과 위·옆 카메라 그림을 만든다. 수건 자리를 에피소드마다 ±20 mm, ±15 mm 흩뜨려 정책이 영상을 보게 한다. 관절 값은 근사 역기구학 값이라 **실제 팔로 보내지 않는다**. 관절 범위가 관문의 `limits` 안인지는 단위 시험이 본다.

실제 시연을 Cyclo로 변환하면 카메라 키가 `observation.images.rgb.top`, `rgb.side`가 된다. `train.py`와 `offline_eval.py`는 이 키도 받고, 모델의 카메라 키는 `observation.images.top`, `side`로 둔다.

리더 시연의 행동은 리더가 보낸 목표라서, 팔로워가 갈 수 없는 값(쉬는 자세의 2번 관절, 수건을 쥔 그리퍼)이 들어 있다. 이 값을 그대로 배운 정책의 목표는 정책 명령 관문에서 거부된다. 학습 전에 행동을 고친 데이터셋을 만든다.

```bash
learning/.venv/bin/python learning/clip_actions.py   --dataset <데이터셋> --out <새 폴더> --limits configs/dual_arm.yaml
learning/.venv/bin/python learning/fix_spread.py     --dataset <데이터셋> --out <새 폴더> --limits configs/dual_arm.yaml
learning/.venv/bin/python learning/smooth_actions.py --dataset <데이터셋> --out <새 폴더> --limits configs/dual_arm.yaml
```

`clip_actions.py`는 행동을 관문 `limits` 안쪽으로 자른다. `fix_spread.py`는 여기에 더해, 처음으로 두 손이 함께 쥔 구간에서 손끝 간격이 벌어지지 않게 두 팔의 1번 관절을 고친다. 과정과 결과는 `docs/towel-half-twice-real-2026-12-07.md`에 있다. `smooth_actions.py`는 zero-phase 2차 Butterworth(`--method butter`, 기본 2.5 Hz) 또는 Savitzky-Golay(`--method savgol`)로 팔 관절(1–5번) 행동의 가속도·저크 노이즈만 줄이고, 그리퍼 행동과 관측(`observation.state`)은 그대로 둔다.

## 2. 학습

```bash
learning/.venv/bin/python learning/train.py act     --dataset <데이터셋> --output <모델 폴더>/act_t1     --val-episodes 4
learning/.venv/bin/python learning/train.py smolvla --dataset <데이터셋> --output <모델 폴더>/smolvla_t1 --val-episodes 4
```

- 학습 전에 데이터셋의 state/action 성분 이름이 `left_joint1` … `right_gripper_joint_1` 순서인지 검사한다. 다르면 학습하지 않는다.
- `--val-episodes N`: 마지막 N개 에피소드를 학습에서 빼 둔다. `offline_eval.py`가 이것으로 평가한다.
- 기본 스텝: ACT 60,000, SmolVLA 30,000. `--steps`, `--batch-size`로 바꾸고, 그 밖의 `lerobot-train` 인자는 `--` 뒤에 붙인다.
- SmolVLA는 사전학습 모델의 카메라 이름(`camera1`, `camera2`)에 `top`, `side`를 맞춰 학습한다(`rename_map`). 빈 카메라는 넣지 않는다.
- `--init-from <pretrained_model 폴더>`: 같은 정책의 체크포인트에서 시작해 미세조정한다. 정규화 통계는 새 데이터셋 값으로 바뀐다.
- 중단된 학습 이어 하기: `learning/.venv/bin/lerobot-train --config_path=<모델 폴더>/checkpoints/last/pretrained_model/train_config.json --resume=true`

## 3. 오프라인 평가

```bash
learning/.venv/bin/python learning/offline_eval.py --model <모델 폴더>/checkpoints/last/pretrained_model --dataset <데이터셋> --seed 0
```

학습에 쓰지 않은 에피소드를 Cyclo와 같은 경로(저장된 전처리 → `select_action` → 후처리)로 돌려, 관절별 평균 오차(°), 그리퍼 오차, 행동 묶음 계산 시간과 함께 예측 대 시연의 팔 관절 가속도(`|acc|`)·저크(`|jerk|`) 평활화 지표를 보인다. 관절 순서·정규화·카메라 이름이 틀리면 여기서 드러난다. 열린 고리 오차라 성공률을 대신하지 않는다.

현재 관절 상태를 그대로 행동으로 내는 기준선을 함께 보인다. 시험용 데이터(행동이 상태보다 3프레임 앞섬)에서는 ACT 2.52°, SmolVLA 2.42°, 기준선 2.25°였다. 즉 이 평가는 코드 경로가 맞는지를 보일 뿐 정책이 잘 배웠는지를 보이지 않는다. 정책의 품질은 실제 시연과 실제 팔 평가(`PLAN.md` 3단계 9번)로 판단한다.

## 4. Cyclo로 내보내기

```bash
learning/.venv/bin/python learning/export_cyclo.py \
  --model <모델 폴더>/checkpoints/last/pretrained_model \
  --output <cyclo_intelligence>/docker/workspace/model/lerobot/smolvla_t1
```

Cyclo는 모델의 카메라 키가 모두 로봇 카메라(`top`, `side`)와 맞아야 추론을 시작한다. SmolVLA 체크포인트의 `camera1`, `camera2`를 `top`, `side`로 되돌리고 쓰지 않는 `camera3`을 뺀다(가중치는 그대로). ACT는 검사만 하고 복사한다. 내보낸 뒤 같은 `--seed`로 `offline_eval.py --save-pred`를 원본과 내보낸 모델에 돌려 예측이 같은지 본다.

## 5. 실제 팔 추론

`single-arm-il/README.md`의 추론 절차를 양팔로 한다. 정책 명령은 관문을 거치고, `--guard`로 켜면 충돌 방지도 거친다.

1. `./omx start --no-leader --guard` (두 세트, 팔로워만, 충돌 방지 켬), `./omx pose start`로 시작 자세(`./omx pose`는 충돌 방지를 켰을 때만 된다)
2. 웹 화면에서 `omx_dual`, Set Robot Type, Inference
3. Model `ACT` 또는 `SmolVLA`, Policy Path `/workspace/model/lerobot/<내보낸 폴더>`. SmolVLA는 Task Instruction에 녹화 때와 같은 문장
4. 3D Sim Deploy로 먼저 보고, Real Robot Deploy는 관문의 이동량 제한을 켠 채 Slow Start로

## 남은 확인

- 학습 해상도(Cyclo 녹화 영상 크기)에서 SmolVLA 배치와 속도, ACT와 SmolVLA의 실제 팔 성공률 비교(4단계)
- Cyclo 안에서 내보낸 SmolVLA를 LOAD하고 `top`·`side` 매칭이 되는지(이 PC에는 Cyclo가 아직 없다)

## 파일

| 파일 | 내용 |
|---|---|
| `omx_lerobot.py` | 특징 이름, 관절 순서 검사, 행동 나누기, 지시문, 정책별 학습 출발값 |
| `make_synthetic_dataset.py` | 시험용 양팔 수건 개기 데이터셋 |
| `make_towel300_dataset.py` | 300 × 300 mm 수건 시험용 데이터셋(당기기, 반 접기, 3단 접기). 관절 풀이는 `real_towel.py`도 쓴다 |
| `real_towel.py` | 실제 팔: 위 카메라 보정, 수건 찾기, 스크립트 접기와 녹화, 잡기 시험, 충돌 방지 없이 자세 이동 |
| `real_dataset.py` | `real_towel.py --record` 에피소드를 LeRobot v3.0으로(카메라 원본 크기) |
| `clip_actions.py`, `fix_spread.py`, `smooth_actions.py` | 리더 시연의 행동을 관문 범위로 자르기, 쥔 동안 손끝 간격 고치기, 팔 관절 행동 평활화 |
| `sim_package.py` | 시뮬레이션용 기록: 배치, 팔 모델, 카메라 보정, 에피소드별 수건 자리, 명령 추종 |
| `train.py` | 데이터셋 검사 + `lerobot-train` |
| `offline_eval.py` | 학습에 쓰지 않은 에피소드로 열린 고리 평가 |
| `export_cyclo.py` | Cyclo 추론용 체크포인트 내보내기 |
| `test/test_learning.py`, `test/test_real_towel.py`, `test/test_smooth_actions.py` | 단위 시험 (`python3 -m unittest discover -s learning/test`) |
