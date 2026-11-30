# omx-knot

ROBOTIS OMX 두 세트(리더 2대, 팔로워 2대)를 하나의 ROS 2 도메인에서 함께 구동한다.

ROBOTIS `open_manipulator`의 `omx_ai.launch.py`는 한 세트만 띄울 수 있다. 이 저장소의 launch는 세트마다 네임스페이스를 나눠 두 세트를 같은 ROS 그래프에 올린다.

## 준비

1. [OMX Quick Start](https://docs.robotis.com/docs/systems/omx/quick_start_guide/setup_hardware)의 Hardware Setup과 Software Setup을 마친다. `open_manipulator` 컨테이너가 실행 중이어야 한다.
2. 이 저장소를 `open_manipulator/docker/workspace/` 아래에 받는다. 컨테이너에서는 `/workspace/omx-knot`으로 보인다.

   ```bash
   cd $HOME/open_manipulator/docker/workspace
   git clone https://github.com/konor123/omx-knot
   ```

   `workspace` 폴더가 root 소유라서 받을 수 없으면 먼저 `sudo chown $USER: $HOME/open_manipulator/docker/workspace`를 실행한다.

3. 세트별 포트를 적는다.

   ```bash
   cd omx-knot
   cp configs/sets.example.yaml configs/sets.yaml
   ```

   `configs/sets.yaml`의 각 세트에 리더와 팔로워의 보드 경로를 넣는다. 보드 이름은 `ls /dev/serial/by-id/`로 확인한다. 한 팔의 USB 케이블만 꽂아 두면 그 팔의 보드만 보인다.

## 실행

팔로워가 스스로 움직인다. 두 팔로워 주변을 비우고 시작한다. 멈추려면 터미널 2에서 Ctrl + C를 누르거나 팔로워의 12 V 플러그를 뽑는다.

터미널 1:

```bash
cd $HOME/open_manipulator/docker
./container.sh enter
zenohd
```

터미널 2:

```bash
cd $HOME/open_manipulator/docker
./container.sh enter
ros2 launch /workspace/omx-knot/launch/omx_dual_ai.launch.py
```

세트마다 다음 순서로 진행한다.

1. 팔로워가 켜지고 시작 자세로 움직인다(약 10초). 베이스 관절은 있던 자리에 둔다.
2. 리더가 켜진다. 이때는 아직 팔로워와 연결되지 않는다.
3. 리더를 팔로워와 같은 자세로 옮긴다. 다섯 관절이 모두 0.5 rad 안으로 가까워지면 연결되고, 그때부터 팔로워가 리더를 따라간다. 터미널 2에 아직 먼 관절과 차이가 1~2초마다 나온다.

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `sets` | 전체 | 띄울 세트 이름(쉼표로 구분) |
| `move_base` | `false` | `true`면 시작 자세에서 베이스 관절도 0으로 움직인다 |
| `connect_max_diff` | `0.5` | 연결을 허용하는 리더와 팔로워의 관절 차이(rad) |
| `connect_timeout` | `600` | 리더가 맞춰지기를 기다리는 시간(초). 지나면 연결하지 않는다 |

한 세트만 띄우려면 이름을 지정한다.

```bash
ros2 launch /workspace/omx-knot/launch/omx_dual_ai.launch.py sets:=left
```

리더를 움직였는데 다른 세트의 팔로워가 따라오면 `configs/sets.yaml`에서 두 세트의 `follower_port`를 서로 바꾼다.

끝낼 때는 팔로워의 그리퍼를 테이블에 내려놓고 Ctrl + C를 누른다.

`open_manipulator_bringup`의 `omx_ai.launch.py`와 동시에 실행하지 않는다. 같은 포트를 두 프로그램이 열게 된다.

## 네임스페이스

세트 이름이 `left`일 때의 이름이다. `right`도 같은 구조다.

| 대상 | 이름 |
|---|---|
| 팔로워 관절 상태 | `/left/joint_states` |
| 팔로워 궤적 액션 | `/left/arm_controller/follow_joint_trajectory` |
| 리더 관절 상태 | `/left/leader/joint_states` |
| 리더가 팔로워에 보내는 궤적 | `/left/leader/joint_trajectory` |
| 팔로워 TF 프레임 접두어 | `left_` |
| 리더 TF 프레임 접두어 | `left_leader_` |

세트 이름은 `configs/sets.yaml`의 키로 정한다.
