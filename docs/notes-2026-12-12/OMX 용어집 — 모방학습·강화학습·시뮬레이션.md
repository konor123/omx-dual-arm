---
title: OMX 용어집 — 모방학습·강화학습·시뮬레이션
aliases:
  - OMX 용어집
  - omx glossary
project: 커널아카데미 로보틱스
type: 개념
status: 초안
date: 2026-12-12
tags:
  - project/kernel-robotics
  - type/concept
  - status/초안
  - topic/robotics
source: "팀 저장소 omx-dual-arm의 PLAN.md·learning/·docs/·configs/와 시뮬레이션 커밋 4d77b00 · 실데이터와 모델 https://huggingface.co/datasets/dustin1533/omx_dual_towel_t1 · https://huggingface.co/dustin1533/act_towel_t1 · 외부 정의 https://docs.robotis.com/docs/systems/omx/support/faq/ · https://huggingface.co/docs/lerobot/main/en/omx · https://huggingface.co/docs/lerobot/main/en/lerobot-dataset-v3 · https://parquet.apache.org/docs/overview/ · https://arxiv.org/abs/2304.13705 · https://huggingface.co/docs/lerobot/main/en/act · https://arxiv.org/abs/1011.0686 · https://arxiv.org/abs/2506.01844 · https://arxiv.org/abs/1707.06347 · https://people.smp.uq.edu.au/DirkKroese/ps/aortut.pdf · https://proceedings.mlr.press/v202/ball23a.html · https://arxiv.org/abs/2005.01643 · https://arxiv.org/abs/1703.06907 · https://mujoco.readthedocs.io/en/stable/programming/index.html · https://www.khronos.org/egl · https://www.itl.nist.gov/div898/handbook/prc/section2/prc241.htm · https://huggingface.co/docs/hub/index · https://learn.microsoft.com/en-us/windows/wsl/about · https://docs.nvidia.com/cuda/archive/12.8.0/cuda-toolkit-release-notes/index.html · https://pytorch.org/get-started/previous-versions/"
sources:
  - "10 OMX 로봇팔과 모방학습"
  - omx-시뮬레이션-보고서-2026-12-12.html
  - omx-실데이터-모방강화학습-계획-2026-12-12.html
  - https://huggingface.co/datasets/dustin1533/omx_dual_towel_t1/blob/58aa8ab12c097bbd3d6aee83d81f7622b00e652c/meta/info.json
  - https://huggingface.co/dustin1533/act_towel_t1/blob/55b066fa1f1d17414ac709fad76ed51fc56ed26b/config.json
  - https://github.com/konor123/omx-dual-arm/blob/4d77b00c5b9f1d9ba78f518869410e5cddcbfcb6/sim/results/2026-12-08-layout270/eval_act/summary.json
related:
  - "모방학습 — 행동 복제·공변량 변화·ACT"
  - "PPO — 근접 정책 최적화와 rsl_rl"
  - "Sim-to-Real — 도메인 무작위화·Sim2Sim·실물 배포"
  - "이기종 로봇 원격조작과 모방학습 — Leader–Follower·동작 리타게팅"
  - "딥러닝과 강화학습 기초"
  - "목표 조건부 정책 — 관찰에 목표를 넣어 한 정책으로 여러 목표"
---

> 양팔 OMX가 수건을 접는 프로젝트의 용어집. 팀 저장소·보고서·허브 설정을 대조해 정리했으며, 학습 원리는 모방학습 노트에 이어진다.

## omx에서 ACT란

ACT(Action Chunking with Transformers)는 시연을 보고 로봇의 다음 움직임을 배우는 모방학습 정책이다. OMX에서는 카메라 2대의 영상과 양팔의 현재 관절값 12개(팔마다 관절 5개와 그리퍼 1개)를 입력으로 받아, 다음 50시점의 관절 목표값을 묶어서 예측한다. 한 시점의 목표는 12차원이다. 허브의 실데이터 모델은 옆·위 카메라(`side`·`top`)를 쓴다. 규칙 시연으로 따로 학습한 시뮬레이션 ACT는 탑뷰 두 대(`top_left`·`top_right`)를 사용했고, 팔로워 1번 축 간격 270 mm에서 반 접기 공통 평가 **30곳 중 8곳(26.7%)**을 통과했다. [실데이터 ACT 설정](https://huggingface.co/dustin1533/act_towel_t1/blob/55b066fa1f1d17414ac709fad76ed51fc56ed26b/config.json) · [12월 12일 시뮬레이션 보고서](./omx-시뮬레이션-보고서-2026-12-12.html) · [270 mm 시뮬레이션 평가 원본](https://github.com/konor123/omx-dual-arm/blob/4d77b00c5b9f1d9ba78f518869410e5cddcbfcb6/sim/results/2026-12-08-layout270/eval_act/summary.json)

## 로봇·하드웨어

| 용어 (영문 원어) | 한 줄 뜻 | omx에서 어디에 쓰이나 | 관련 노트 |
|---|---|---|---|
| OMX (OpenManipulator-X) | ROBOTIS의 로봇팔이다. OMX-L은 사람이 조작하고 OMX-F는 물체를 다룬다. | `PLAN.md` §3.3·§3.5에서 두 세트로 수건 접기 작업대를 구성한다. | 10 OMX 로봇팔과 모방학습 |
| 양팔 조작 (Bimanual manipulation) | 두 작업 팔이 같은 물체를 함께 움직이는 방식이다. | `PLAN.md` §3.5에서 좌우 팔로워가 수건의 먼 변 양끝을 함께 잡는다. `scripts/dual_arm.py`의 `DUAL_JOINTS`는 왼팔 6개와 오른팔 6개를 순서대로 묶는다. | 이기종 로봇 원격조작과 모방학습 — Leader–Follower·동작 리타게팅 |
| 리더–팔로워 (Leader–Follower) | 사람이 움직인 리더 팔의 관절 목표를 작업하는 팔로워가 따라간다. | `PLAN.md` §3.5와 `configs/sets.example.yaml`에서 왼쪽·오른쪽 짝을 관리한다. | 이기종 로봇 원격조작과 모방학습 — Leader–Follower·동작 리타게팅 |
| 원격조작 (Teleoperation) | 사람이 조작 장치를 움직여 작업 로봇을 실시간으로 제어한다. | `PLAN.md`의 시연 수집 절차에서 리더를 조작하면서 팔로워 관절값과 카메라 영상을 녹화한다. `sim/omx_sim/teleop.py`는 시뮬레이션 조작을 맡는다. | 이기종 로봇 원격조작과 모방학습 — Leader–Follower·동작 리타게팅 |
| 그리퍼 (Gripper) | 팔 끝에서 열리고 닫히며 수건을 집는 집게다. | 양팔 데이터는 각 그리퍼의 `gripper_joint_1`을 별도 성분으로 기록한다. `configs/dual_arm.example.yaml`의 `limits`에 명령 범위가 있다. | ros2_control과 컨트롤러 액션 — FollowJointTrajectory·GripperCommand |
| 관절 공간 (Joint space) | 손끝의 위치 대신 각 관절의 값으로 팔의 자세나 명령을 나타낸다. | `learning/omx_lerobot.py`는 `scripts/dual_arm.py`의 `DUAL_JOINTS`를 가져와 관측과 목표의 순서를 맞춘다. | 순기구학과 역기구학 — FK·position IK |
| 정책 명령 관문 (Policy gate) | 정책이 낸 명령을 팔에 보내기 전에 관절 범위와 이동량을 검사한다. | `scripts/policy_gate.py`의 `validate_step`·`clamp_step`과 `configs/dual_arm.example.yaml`의 `limits`를 쓴다. | ros2_control과 컨트롤러 액션 — FollowJointTrajectory·GripperCommand |

## 데이터

| 용어 (영문 원어) | 한 줄 뜻 | omx에서 어디에 쓰이나 | 관련 노트 |
|---|---|---|---|
| LeRobot 데이터셋 (LeRobotDataset v3.0) | 로봇 시연을 수치 표·영상·메타데이터로 함께 저장하는 형식이다. | 허브의 `dustin1533/omx_dual_towel_t1`과 `sim/omx_sim/record.py`의 시뮬레이션 녹화가 v3.0을 쓴다. | 10 OMX 로봇팔과 모방학습 |
| 에피소드 (Episode) | 한 번의 시연이나 시도를 처음부터 끝까지 모은 기록이다. | 실데이터의 `meta/info.json`에는 50개가 있다. `learning/train.py --val-episodes`로 학습에서 뺄 에피소드를 지정할 수 있다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| 프레임 (Frame) | 영상 한 장, 또는 데이터셋에서 그 시점의 관측과 행동을 묶은 한 행이다. | 실데이터 `meta/info.json`의 `total_frames`는 14,790이고 `frame_index`와 `episode_index`로 위치를 표시한다. | 10 OMX 로봇팔과 모방학습 |
| fps (Frames per second) | 1초에 기록하는 프레임 수다. | 실데이터 `meta/info.json`과 270 mm의 `sim/layouts/cameras_270.yaml`은 15 fps다. | 10 OMX 로봇팔과 모방학습 |
| 관절 상태 (`observation.state`) | 지금 팔로워가 어떤 자세인지 보여 주는 관절값이다. | 실데이터 `meta/info.json`과 `learning/omx_lerobot.py`의 `STATE_KEY`에서 확인한다. 왼팔과 오른팔 각각 관절 5개와 그리퍼 1개를 담는다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| 행동 (`action`) | 팔로워에게 보낼 관절 목표값이다. | 실데이터 `meta/info.json`의 12차원 `action`은 녹화한 리더 관절 위치다. 모델의 `config.json`에서는 같은 순서의 팔로워 목표 출력이다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| Parquet (Apache Parquet) | 수치 표를 열 단위로 묶어 저장하는 파일 형식이다. | 실데이터 `data/chunk-000/file-000.parquet`에 상태·행동이 들어 있다. 카메라 영상은 키별 MP4에 있다. | 10 OMX 로봇팔과 모방학습 |
| 카메라 키 (Camera key) | 각 카메라 영상에 붙는 이름으로 데이터와 모델 입력을 연결한다. | 실데이터 `meta/info.json`은 `observation.images.rgb.side`·`observation.images.rgb.top`이다. 270 mm의 `sim/layouts/cameras_270.yaml`은 `observation.images.top_left`·`observation.images.top_right`로 기록한다. `learning/omx_lerobot.py`에서 Cyclo 키를 변환한다. | 카메라–로봇 보정 (Hand-eye calibration) |
| T1 (Towel half-fold) | 펴 놓은 수건의 먼 변을 가까운 변에 맞추는 반 접기 과제다. | `learning/omx_lerobot.py`의 `TASKS['T1']`은 `fold the towel in half with both arms`다. `sim/omx_sim/fold_check.py`가 반 접기 결과를 판정한다. | 10 OMX 로봇팔과 모방학습 |

## 모방학습

| 용어 (영문 원어) | 한 줄 뜻 | omx에서 어디에 쓰이나 | 관련 노트 |
|---|---|---|---|
| 모방학습 (Imitation learning) | 잘하는 사람이 보여 준 동작이나 규칙으로 만든 시연을 따라 하도록 배운다. | 실데이터는 사람의 Cyclo 녹화, 270 mm 실험 데이터는 `sim/omx_sim/expert.py`의 규칙 시연이다. `learning/train.py`와 `sim/omx_sim/train.py`가 각 학습 경로를 제공한다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| 행동 복제 (Behavior Cloning, BC) | 시연자가 그 상황에서 한 행동을 정답으로 놓고 따라 하게 학습한다. | `learning/train.py act`는 시연의 `action`을 목표로 삼으며 ACT는 여러 시점의 목표를 함께 배운다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| ACT (Action Chunking with Transformers) | 카메라 영상과 관절 상태를 보고 이어질 관절 목표값을 묶어서 예측하는 모방학습 정책이다. | `learning/train.py act`, `sim/omx_sim/train.py`, 허브 `dustin1533/act_towel_t1`의 `config.json`에서 입력과 묶음 설정을 확인한다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| 행동 묶음 (Action chunk) | 앞으로 여러 시점에 실행할 행동을 시간 순서대로 묶은 것이다. | 허브 모델 `config.json`의 `chunk_size: 50`은 한 번에 예측할 길이, `n_action_steps: 50`은 다시 예측하기 전 순서대로 꺼낼 길이다. 한 시점의 행동은 12차원이다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| CVAE (Conditional Variational Autoencoder) | 같은 상황에서도 시연마다 다른 움직임을 잠재값으로 표현하도록 배우는 모델이다. | 허브 모델 `config.json`의 `use_vae: true`, `latent_dim: 32`에 해당한다. 원 논문의 추론에서는 잠재값으로 사전분포 평균인 0을 쓴다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| 시간 앙상블 (Temporal ensembling) | 같은 시점에 대해 여러 묶음이 낸 예측을 가중 평균해 움직임을 부드럽게 한다. | 허브 모델 `config.json`의 `temporal_ensemble_coeff: null`과 270 mm ACT의 `pretrained_model/config.json`을 확인했다. 두 실행의 시간 앙상블은 꺼져 있다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| 공변량 변화 (Covariate shift) | 실행 중 작은 실수가 쌓여 학습 때 보던 입력과 다른 상황에 들어가는 현상이다. | `learning/offline_eval.py`는 녹화 관측을 계속 넣고, `sim/omx_sim/rollout.py`는 정책 행동 뒤 바뀐 관측을 다시 읽는다. 이 차이의 직접 측정은 **확인 안 됨**. | 모방학습 — 행동 복제·공변량 변화·ACT |
| VLA (Vision–Language–Action) | 카메라 영상과 언어 지시문을 받아 로봇 행동을 내는 모델 계열이다. | `learning/omx_lerobot.py`의 `TASKS`가 수건 접기 지시문을 제공한다. 같은 파일의 설정에서 ACT와 `smolvla`의 입력이 구분된다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| SmolVLA | 적은 계산으로 학습과 추론을 할 수 있게 만든 VLA 모델이다. | `learning/train.py smolvla`는 `lerobot/smolvla_base`를 미세조정하고 `SMOLVLA_RENAME`으로 `top`·`side`를 사전학습 카메라 이름에 맞춘다. | 모방학습 — 행동 복제·공변량 변화·ACT |

## 강화학습

| 용어 (영문 원어) | 한 줄 뜻 | omx에서 어디에 쓰이나 | 관련 노트 |
|---|---|---|---|
| 강화학습 (Reinforcement learning, RL) | 환경에서 해 본 행동의 점수를 바탕으로 다음 행동을 고르는 법을 배운다. | `sim/README.md`는 RL1의 시연 설정 탐색과 RL2의 놓기 보정 학습을 기록한다. | 딥러닝과 강화학습 기초 |
| 정책 (Policy) | 현재 관측을 보고 어떤 행동을 할지 정하는 규칙이나 모델이다. | `sim/omx_sim/evaluate.py`에서 ACT 정책을 불러온다. `sim/omx_sim/residual.py`의 RL2 정책은 추가 보정량을 낸다. | 딥러닝과 강화학습 기초 |
| 보상 (Reward) | 행동 결과가 얼마나 좋았는지 학습에 알려 주는 숫자다. | `sim/omx_sim/cem.py`의 `reward`는 모서리 오차, 반 접기 통과, 매트 이탈, 충돌 방지 정지 등을 점수에 반영한다. 실데이터 `meta/info.json`의 `features`에는 `reward`가 없다. | 보상 설계와 커리큘럼 학습 — 보상 항을 단계별로 켜기 |
| PPO (Proximal Policy Optimization) | 정책이 한 번에 지나치게 바뀌지 않도록 갱신 폭을 제한하는 강화학습 방법이다. | `sim/omx_sim/residual.py`는 같은 시작 자리에서 보정만 바꾼 결말들의 보상을 비교해 한 번의 보정 결정을 PPO-clip으로 학습한다. | PPO — 근접 정책 최적화와 rsl_rl |
| RL1 (OMX 실험 이름) | 규칙 시연이 수건을 더 잘 놓도록 설정값을 찾는 실험이다. | `sim/omx_sim/cem.py`가 `sim/omx_sim/expert.py`의 `PARAM_SPACE`에 있는 놓기 매개변수 7개를 탐색한다. 찾은 값으로 시연을 다시 모아 ACT를 학습한다. | 딥러닝과 강화학습 기초 |
| CEM (Cross-Entropy Method) | 후보 여러 개를 시험하고 점수가 높은 쪽에서 다음 후보를 더 많이 뽑는 탐색법이다. | RL1의 `sim/omx_sim/cem.py`가 같은 시작 자리에서 후보를 비교하고 상위 후보로 다음 샘플링 분포를 갱신한다. | 딥러닝과 강화학습 기초 |
| RL2 (OMX 실험 이름) | ACT가 수건을 놓기 직전에 한 번 정하는 작은 손끝 보정량을 배운다. | `sim/omx_sim/residual.py`가 고정된 ACT 위에서 양쪽 손끝의 x·y 잔차를 PPO-clip으로 학습한다. `--residual-obs image`는 영상으로 추정한 위치를 쓴다. | PPO — 근접 정책 최적화와 rsl_rl |
| RLPD (Reinforcement Learning with Prior Data) | 미리 모은 경험과 지금 환경에서 얻는 경험을 함께 써서 배우는 온라인 강화학습이다. | [실데이터 모방·강화학습 계획](./omx-실데이터-모방강화학습-계획-2026-12-12.html)의 조건부 후속 실험 후보다. 저장소의 구현·실행은 **확인 안 됨**. | 딥러닝과 강화학습 기초 |
| 오프라인 강화학습 (Offline reinforcement learning) | 새로 환경을 실행하며 경험을 얻지 않고, 이미 기록된 관측·행동·보상 등으로 정책을 배운다. | 실데이터 `meta/info.json`에 `reward`가 없고 `learning/offline_eval.py`는 이미 학습한 모델의 행동을 비교한다. 오프라인 RL 구현·실행은 **확인 안 됨**. | 딥러닝과 강화학습 기초 |

## 시뮬레이션

| 용어 (영문 원어) | 한 줄 뜻 | omx에서 어디에 쓰이나 | 관련 노트 |
|---|---|---|---|
| MuJoCo (Multi-Joint dynamics with Contact) | 물체의 움직임과 맞닿을 때의 힘을 계산하는 물리 시뮬레이터다. | `sim/omx_sim/scene.py`와 `sim/omx_sim/env.py`가 팔, 매트, 변형되는 수건을 구성하고 움직인다. | 로봇 시뮬레이터 — Gazebo와 Isaac Sim |
| EGL (Khronos EGL) | 창을 띄우지 않고도 카메라 영상 등을 그릴 수 있게 그래픽 실행 환경을 연결한다. | Linux·WSL2의 `sim/run.sh`는 시연 수집과 평가 등의 렌더링에 `MUJOCO_GL=egl`을 쓴다. | 로봇 시뮬레이터 — Gazebo와 Isaac Sim |
| 레이아웃 270·300 mm (Layout) | 두 팔로워의 1번 관절 축 사이 거리로 구분한 작업대 배치다. | `OMX_SIM_LAYOUT=sim/layouts/real_270.yaml`은 실측 축 간격 270 mm와 수건 300 × 215 mm를 쓴다. `sim/README.md`의 기본 배치는 축 간격 300 mm와 수건 300 × 200 mm다. | Sim-to-Real — 도메인 무작위화·Sim2Sim·실물 배포 |
| 도메인 무작위화 (Domain randomization) | 학습 환경의 조명이나 마찰 같은 조건을 여러 값으로 바꿔 변화에 덜 흔들리게 학습하는 방법이다. | `sim/omx_sim/demo.py`는 수건 시작 위치·각도 등을 바꾼다. `docs/success-criteria-and-extensions-2026-12-05.md`의 B3는 색·조명·카메라 위치·마찰까지 제안하며 해당 학습 결과는 **확인 안 됨**. | Sim-to-Real — 도메인 무작위화·Sim2Sim·실물 배포 |
| Sim-to-Real (Simulation-to-real transfer) | 시뮬레이션에서 학습한 정책을 실물 로봇에 옮기는 일이다. | `sim/README.md`와 `docs/towel-il-rl-hybrid-review-2026-12-03.md`에서 물성과 배치 차이를 다룬다. 270 mm MuJoCo 정책의 실제 팔 성공률은 **확인 안 됨**. | Sim-to-Real — 도메인 무작위화·Sim2Sim·실물 배포 |

## 평가

| 용어 (영문 원어) | 한 줄 뜻 | omx에서 어디에 쓰이나 | 관련 노트 |
|---|---|---|---|
| 성공 판정 (Success criterion) | 놓은 뒤 정해진 순간에 수건이 목표만큼 정확히 접혔는지 확인하는 규칙이다. | `specs/SPEC-400-trials-eval.md` §4.4와 `sim/omx_sim/fold_check.py`의 기준은 두 그리퍼가 열리고 손끝이 수건에서 50 mm 이상 떨어진 첫 프레임에서 모서리 두 쌍의 평면 오차가 각각 15 mm 이하다. 매트 이탈이나 충돌 방지 정지는 실패다. | 10 OMX 로봇팔과 모방학습 |
| 30곳 평가 (30 trials on common start placements) | 수건의 시작 위치·각도 조합 30개를 고정하고 조합마다 각 정책을 한 번씩 실행해 비교한다. | `sim/omx_sim/evaluate.py`와 `sim/omx_sim/compare.py`에서 공통 seed `50000–50029`를 쓴다. 시행별 판정은 `trials.csv`, 집계는 `summary.json`에 있다. | 10 OMX 로봇팔과 모방학습 |
| 95% 신뢰구간 (95% confidence interval) | 같은 방식으로 표본을 여러 번 뽑아 구간을 만들면 그중 약 95%가 실제 성공률을 포함하도록 계산한 범위다. | `sim/omx_sim/evaluate.py`의 `wilson`이 계산한다. [270 mm ACT 결과](https://github.com/konor123/omx-dual-arm/blob/4d77b00c5b9f1d9ba78f518869410e5cddcbfcb6/sim/results/2026-12-08-layout270/eval_act/summary.json)의 `wilson95`는 14.2–44.4%다. | 10 OMX 로봇팔과 모방학습 |
| 오프라인 행동 오차 (Offline action error) | 녹화된 관측을 넣고 예측한 행동이 같은 시점의 시연 목표와 얼마나 다른지 잰다. | `learning/offline_eval.py`의 `arm_joint_mae_deg`는 팔 관절 평균 절대 오차를 도 단위로 표시한다. 현재 상태 유지 기준선과 비교하며, 반 접기 성공률은 로봇이나 시뮬레이터에서 실행해 따로 잰다. | 모방학습 — 행동 복제·공변량 변화·ACT |

## 실행 환경

| 용어 (영문 원어) | 한 줄 뜻 | omx에서 어디에 쓰이나 | 관련 노트 |
|---|---|---|---|
| Hugging Face Hub | 데이터셋과 모델을 저장하고 공유하는 서비스다. | [실데이터](https://huggingface.co/datasets/dustin1533/omx_dual_towel_t1)와 [실데이터 ACT 모델](https://huggingface.co/dustin1533/act_towel_t1)에 카드·메타데이터·모델 파일이 있다. | 10 OMX 로봇팔과 모방학습 |
| 체크포인트 (Checkpoint) | 학습 중 특정 시점의 모델을 저장한 파일 묶음이다. | `learning/README.md`의 `checkpoints/last/pretrained_model`에서 모델을 읽고, 학습을 이을 때는 `train_config.json`을 지정한다. 270 mm ACT 평가는 `030000/pretrained_model`을 썼다. | 모방학습 — 행동 복제·공변량 변화·ACT |
| WSL (Windows Subsystem for Linux) | Windows에서 리눅스 개발 환경을 실행하는 기능이다. | `sim/README.md`와 `docs/sim-training-report-topview2-2026-12-06.md`의 시뮬레이션 학습 환경은 WSL2 Ubuntu 24.04다. | 01 리눅스와 개발 환경 |
| CUDA | NVIDIA GPU로 모델을 학습하고 추론하는 데 쓰는 계산 플랫폼이다. | `learning/omx_lerobot.py`는 `--policy.device=cuda`를 지정한다. `sim/omx_sim/train.py`는 장치를 자동 선택할 때 CUDA를 먼저 확인한다. | 01 리눅스와 개발 환경 |
| `sm_120` (SM 12.0) | CUDA 컴파일러가 쓰는 NVIDIA Blackwell GPU 아키텍처 식별자다. | `learning/README.md`의 설치 절에 RTX 50 계열 `sm_120`에서 torch 2.11과 CUDA 12.8 휠로 동작을 확인한 기록이 있다. | 01 리눅스와 개발 환경 |
| `cu128` (CUDA 12.8 build) | PyTorch 배포에서 CUDA 12.8용 빌드를 가리키는 표기다. | `learning/README.md`의 RTX 50 학습 환경에 기록된 CUDA 12.8 휠에 해당한다. `sim/README.md`의 WSL2 RTX 4090 실행 기록은 `torch 2.15.0+cu132`다. | 01 리눅스와 개발 환경 |

## 근거와 관련 노트

- 팀 저장소의 기본 학습·하드웨어는 `de4586a`, 시뮬레이션 코드와 보관 결과는 `4d77b00`에서 읽었다. 평가에 쓴 설정과 실데이터를 합칠 때 확인할 항목은 두 보고서에 있다. [시뮬레이션 보고서](./omx-시뮬레이션-보고서-2026-12-12.html) · [실데이터 모방·강화학습 계획](./omx-실데이터-모방강화학습-계획-2026-12-12.html)
- 허브의 데이터 카드는 실제 녹화의 카메라와 관절 순서를, 모델 카드는 학습과 오프라인 평가 조건을 기록한다. [실데이터 카드](https://huggingface.co/datasets/dustin1533/omx_dual_towel_t1/blob/58aa8ab12c097bbd3d6aee83d81f7622b00e652c/README.md) · [모델 카드](https://huggingface.co/dustin1533/act_towel_t1/blob/55b066fa1f1d17414ac709fad76ed51fc56ed26b/README.md)
- 입문은 10 OMX 로봇팔과 모방학습, 시연 수집은 이기종 로봇 원격조작과 모방학습에서 이어진다.
- 강의 쪽 Isaac Lab 강화학습 실습(12_7 서랍 열기, 12_8 E0509 큐브 밀기)에서 보상 항을 단계별로 켜고 앞 단계 체크포인트를 이어받는 방식은 보상 설계와 커리큘럼 학습과 목표 조건부 정책에 있다.
- 학습과 실물 전이 배경은 모방학습, 딥러닝과 강화학습 기초, PPO, Sim-to-Real에 있다.
