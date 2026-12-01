# omx-knot

ROBOTIS OMX 두 세트(리더 2대, 팔로워 2대)를 한 PC에서 함께 구동하고, 모방학습 웹 화면(Cyclo Intelligence)까지 명령 하나로 켠다.

## 필요한 것

- Ubuntu 22.04 또는 24.04를 직접 설치한 PC와 조립한 OMX. 팔과 카메라는 [Hardware Setup](https://docs.robotis.com/docs/systems/omx/quick_start_guide/setup_hardware)대로 연결한다.
- [Docker Engine](https://docs.docker.com/engine/install/ubuntu/) 24 이상과 Git. Docker는 [sudo 없이](https://docs.docker.com/engine/install/linux-postinstall/#manage-docker-as-a-non-root-user) 쓸 수 있어야 한다.
- 디스크 여유 50 GB 이상. 내려받는 두 이미지가 약 49 GB를 차지한다.
- 학습과 추론에는 NVIDIA 그래픽 카드(메모리 6 GB 이상)와 RAM 16 GB 이상이 필요하다. 녹화까지는 그래픽 카드가 없어도 된다.

## 처음 한 번

```bash
git clone https://github.com/konor123/omx-knot
cd omx-knot
./omx setup
./omx ports
```

`./omx setup`은 로봇 소프트웨어(`open_manipulator`)와 Cyclo Intelligence를 받고 두 컨테이너를 시작한다. 도중에 비밀번호를 물으면 입력한다. 내려받는 양이 많아 시간이 걸린다.

`./omx ports`는 어느 보드가 어느 팔인지 찾는다. 화면의 안내대로 한 세트씩 리더와 팔로워를 손으로 조금 움직이면 된다. 이어서 웹 화면에 쓸 카메라를 고른다. 결과는 `configs/sets.yaml`에 적힌다. 정한 세트 이름은 팔에 라벨로 붙여 둔다. 케이블을 다른 PC에 옮겨 꽂거나 팔을 바꾸면 다시 실행한다.

## 켜기

```bash
./omx start
```

팔로워가 스스로 움직인다. 팔로워 주변을 비우고, 팔로워의 12 V 플러그를 손이 닿는 곳에 둔 뒤 실행한다. 급할 때는 플러그를 뽑는다.

1. Zenoh와 카메라가 켜진다.
2. 팔로워가 켜지고 시작 자세로 움직인다(약 10초). 베이스 관절은 있던 자리에 둔다.
3. 리더가 켜진다. 이때는 아직 팔로워와 연결되지 않는다.
4. 리더를 팔로워와 같은 모양으로 접는다. 다섯 관절이 모두 0.5 rad 안으로 가까워지면 연결되고, 그때부터 팔로워가 리더를 따라간다. 아직 먼 관절과 차이가 화면에 나온다.
5. 웹 화면이 열린다. 로봇 종류에서 `omx_left`처럼 쓸 세트를 고르고 **Set Robot Type**을 누른 뒤, 왼쪽 메뉴에서 **Record**를 누른다. 카메라 화면이 보이고 Topic Monitor의 점이 모두 초록색이면 준비된 것이다.

한 세트만 켜려면 이름을 붙인다.

```bash
./omx start left
```

리더를 움직였는데 다른 세트의 팔로워가 따라오면 `./omx stop` 뒤에 `./omx ports`를 다시 실행한다.

## 끄기

```bash
./omx stop
```

프로그램을 끄면 팔로워에 힘이 풀린다. 먼저 팔로워 그리퍼를 테이블에 내려놓는다.

## 녹화, 학습, 추론

공식 [Imitation Learning](https://docs.robotis.com/docs/systems/omx/imitation_learning/setup) 문서의 순서를 그대로 따르고, 아래 부분만 바꿔서 한다.

| 공식 문서 | 이 저장소 |
|---|---|
| Setup 1~3번 (Cyclo Intelligence 설치와 시작) | `./omx setup` |
| Setup 4번 (터미널 네 개: Zenoh, 팔, 카메라, Cyclo Intelligence) | `./omx start left` |
| 웹 화면에서 `omx_f` 선택 | `omx_left`처럼 켠 세트를 선택 |
| Training 2번 (팔 끄기) | `./omx stop` |
| Inference 1번 (리더 없이 전부 켜기) | `./omx start left --no-leader` |

1. **녹화**: `./omx start left`로 켜고 [Recording](https://docs.robotis.com/docs/systems/omx/imitation_learning/data_recording)을 따른다. 데이터셋 변환도 같은 문서에 있다.
2. **학습**: `./omx stop`으로 끄고 [Training](https://docs.robotis.com/docs/systems/omx/imitation_learning/model_training)의 1번(그래픽 카드 확인), 3번(AI 프로그램 시작), 4번(학습)을 따른다.
3. **추론**: `./omx start left --no-leader`로 팔로워만 켜고 [Inference](https://docs.robotis.com/docs/systems/omx/imitation_learning/model_inference)의 2번부터 따른다. 팔로워는 시작 자세로 가지 않고 있던 자세에서 힘만 들어간다. 새 모델은 실제 팔보다 먼저 3D Sim Deploy로 확인한다.

## 명령

| 명령 | 하는 일 |
|---|---|
| `./omx setup` | 소프트웨어를 받고 컨테이너를 시작한다 |
| `./omx ports` | 보드와 카메라를 찾아 `configs/sets.yaml`에 적는다 |
| `./omx start [세트...]` | Zenoh, 카메라, 팔을 켜고 웹 화면을 연다. `--no-leader`는 리더 없이 팔로워만 켜고, `--no-ui`는 웹 화면을 생략한다 |
| `./omx stop` | 전부 끈다 |
| `./omx status` | 지금 무엇이 켜져 있는지 보여 준다 |
| `./omx ui` | 웹 화면만 다시 연다 |

웹 화면 주소는 `http://localhost:7080`이다.

## 이름

세트 이름이 `left`일 때의 이름이다. 다른 세트도 같은 구조다.

| 대상 | 이름 |
|---|---|
| 팔로워 관절 상태 | `/left/joint_states` |
| 팔로워 궤적 액션 | `/left/arm_controller/follow_joint_trajectory` |
| 리더 관절 상태 | `/left/leader/joint_states` |
| 리더가 팔로워에 보내는 궤적 | `/left/leader/joint_trajectory` |
| 카메라 영상 | `/camera1/image_raw/compressed` |
| 팔로워 TF 프레임 접두어 | `left_` |
| 리더 TF 프레임 접두어 | `left_leader_` |
| 웹 화면의 로봇 종류 | `omx_left` |

## launch 인자

`./omx start`는 로봇 컨테이너 안에서 `launch/omx_dual_ai.launch.py`를 실행한다. 직접 실행할 때 쓸 수 있는 인자다.

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `sets` | 전체 | 켤 세트 이름(쉼표로 구분) |
| `leader` | `true` | `false`면 팔로워만 켜고 시작 자세도 실행하지 않는다 |
| `move_base` | `false` | `true`면 시작 자세에서 베이스 관절도 0으로 움직인다 |
| `connect_max_diff` | `0.5` | 연결을 허용하는 리더와 팔로워의 관절 차이(rad) |
| `connect_timeout` | `600` | 리더가 맞춰지기를 기다리는 시간(초). 지나면 연결하지 않는다 |
| `use_mock_hardware` | `false` | `true`면 팔 없이 가상 하드웨어로 켠다 |

`open_manipulator_bringup`의 `omx_ai.launch.py`와 동시에 실행하지 않는다. 같은 포트를 두 프로그램이 열게 된다.
