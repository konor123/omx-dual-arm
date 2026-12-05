# OMX 조작판

팔을 켜고 끄고, 카메라와 관절을 실시간으로 보고, 모델을 학습하는 브라우저 화면이다. 팔이 연결된 PC에서 연다.

```bash
./omx panel
```

`http://localhost:7095`이 열린다. 데스크톱이 없으면 주소를 직접 연다. 터미널에서 Ctrl + C로 조작판을 꺼도 켜 둔 팔과 학습 작업은 그대로다.

녹화와 모델 실행(추론)은 지금처럼 Cyclo 웹 화면에서 한다. 조작판 위쪽의 **녹화·추론 (Cyclo)** 링크로 연다.

## 조종

| 영역 | 내용 |
|---|---|
| 위쪽 표시 | 로봇 컨테이너, Zenoh, 팔 제어 프로그램 수, 카메라 수, 충돌 방지, 모터 상태 기록, 정책 명령 관문, 보드 수 |
| 카메라 | `configs/sets.yaml`의 카메라(`top`, `side`) 영상. 1초 넘게 새 그림이 없으면 `멈춤`으로 바뀐다 |
| 팔 | 세트마다 팔로워·리더 관절 값(도, 그리퍼는 rad)과 차이. 0.5 rad보다 먼 관절은 노란색이다(리더를 연결하는 기준). 리더 그리퍼는 값의 범위가 달라 차이를 보이지 않는다. 관절 상태가 0.5초 넘게 끊기면 `끊김` |
| 충돌 방지 | 두 팔 사이 간격(mm)과 팔로워마다 `따라감` 또는 `세움` |
| 모터 상태 | 최고 온도, 최저 전압, 경보. 기록이 3초 넘게 끊기면 `기록 끊김 · 구동을 멈추세요` |
| 사건 | 충돌 방지 판정, 모터 경보, 정책 명령 관문 상태 |

버튼은 `./omx`를 그대로 실행하고 출력을 **출력** 칸에 보인다. 터미널의 확인 질문은 브라우저 확인 창으로 대신하고 `-y`로 넘긴다.

| 버튼 | 실행하는 명령 |
|---|---|
| 켜기 | `./omx start <세트> -y` + 고른 옵션. 리더로 조종 / 팔로워만(`--no-leader`), 충돌 방지(두 세트일 때 `--guard`, 끄면 `--no-guard`), Cyclo 웹 화면(끄면 `--no-ui`), 모터 상태 기록(끄면 `--no-monitor`) |
| 카메라만 켜기 | `./omx cameras`. 팔 없이 카메라 위치를 맞출 때. 그 뒤 켜기를 누르면 카메라를 다시 켠다 |
| 관절 값 읽기 | `./omx joints --once`. 팔이 꺼져 있을 때만 |
| 자세 | `./omx pose <이름> -y`. 두 세트를 팔로워만·충돌 방지로 켠 뒤 |
| 모두 끄기 | `./omx stop -y`. 실행 중인 명령이 있으면 먼저 Ctrl + C를 보내고 끝나기를 기다린다 |
| 중단 (Ctrl + C) | 실행 중인 명령에 터미널의 Ctrl + C와 같은 신호를 보낸다 |

켜는 도중 "리더를 팔로워와 같은 모양으로 접어 주세요"가 나오면 카메라 아래에 크게 보인다. 실패했을 때 조작판이 스스로 `./omx stop`을 하지는 않는다. 팔로워가 들려 있으면 손으로 받치고 **모두 끄기**를 누른다.

한 번에 명령 하나만 실행한다. `./omx ports`, `./omx guard`, `./omx monitor`처럼 터미널 입력이 필요한 명령은 터미널에서 한다.

## 학습

`learning/`의 도구를 Cyclo LeRobot worker 이미지(`robotis/lerobot-zenoh`) 컨테이너 `omx_learn`에서 실행한다. 데이터셋과 모델은 Cyclo 작업 폴더(`~/cyclo_intelligence/docker/workspace`, 컨테이너 안 `/workspace`)에 둔다. 이미지가 없으면 `./omx setup`의 안내대로 `GPU_ARCH`를 주고 빌드한다.

| 작업 | 실행하는 명령 | 결과 |
|---|---|---|
| 학습 | `learning/train.py <정책> --dataset … --output /workspace/model/lerobot/<이름>` | 진행률, 남은 시간, 손실 곡선 |
| 평가 | `learning/offline_eval.py --model <체크포인트> --dataset … --seed 0` | 관절별 오차와 기준선 |
| 내보내기 | `learning/export_cyclo.py --model <체크포인트> --output /workspace/model/lerobot/<이름>` | Cyclo 추론용 모델 |
| 시험용 데이터 | `learning/make_synthetic_dataset.py --root /workspace/lerobot/<이름>` | 팔 없이 경로를 확인하는 데이터셋 |

- 데이터셋 목록은 `lerobot/`, `dataset/` 아래의 LeRobot v3.0 데이터셋이다. 관절 이름 순서가 `omx_dual`과 다르면 고를 수 없다.
- 모델 목록의 Policy Path를 Cyclo Inference에 넣는다. SmolVLA는 먼저 내보낸다.
- 학습 작업은 한 번에 하나다. 조작판을 껐다 켜도 작업 기록에서 이어 본다. 기록은 `workspace/omx_ui/jobs/`에 있다.
- **학습 작업 중단**은 Ctrl + C를 보낸다. 40초 안에 끝나지 않으면 컨테이너를 멈춘다.
- Cyclo의 LeRobot worker가 켜져 있거나 팔로워만 켠 상태면, 시작 전에 GPU를 함께 쓴다고 묻는다.

## 설정

| 환경 변수 | 기본 | 뜻 |
|---|---|---|
| `OMX_PANEL_PORT` | 7095 | 조작판 포트. 7090은 Cyclo 웹 화면의 rosbridge가 쓰므로 피한다(Cyclo는 7080, 7082, 7085, 7090, 7100을 쓴다) |
| `OMX_PANEL_HOST` | 127.0.0.1 | 다른 PC에서 열려면 `0.0.0.0`. 그 주소에 닿는 누구나 팔을 켜고 끌 수 있다 |
| `OMX_PANEL_BRIDGE_PORT` | 7091 | 로봇 컨테이너 안 화면 중계 포트 |
| `OMX_LEARN_IMAGE` | `robotis/lerobot-zenoh:1.4.2-amd64` | 학습 이미지 |

다른 PC에서 볼 때는 `OMX_PANEL_HOST`를 바꾸기보다 SSH 터널을 쓴다: `ssh -L 7095:localhost:7095 <팔이 연결된 PC>`.

## 구조

```
브라우저 ── ui/server.py (호스트, 표준 라이브러리 + PyYAML)
              ├─ ./omx start / stop / pose / joints / cameras
              ├─ docker run omx_learn … learning/*.py
              └─ 127.0.0.1:7091 ── scripts/ui_bridge.py (로봇 컨테이너, rclpy)
                                     구독만 한다: /<세트>/joint_states, /<세트>/leader/joint_states,
                                     /<카메라>/image_raw/compressed, /collision_guard/state·events,
                                     /dxl_monitor/status·alarm, /policy_gate/state, /omx_pose/active
```

화면 중계는 Zenoh가 켜져 있는 동안 조작판이 켜고, Zenoh가 바뀌거나 꺼지면 다시 켜거나 끈다. 아무것도 발행하지 않고 서비스도 부르지 않는다. 카메라 장치를 직접 열지 않고 `usb_cam`이 내는 JPEG를 그대로 넘기므로 녹화와 겹치지 않는다. `./omx stop`과 조작판 종료 때 함께 꺼진다.

시험: `python3 -m unittest discover -s ui/test`
