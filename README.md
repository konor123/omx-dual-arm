# omx-dual-arm

ROBOTIS OMX 두 세트(리더 2대, 팔로워 2대)를 단일 ROS 2 도메인에서 양팔 로봇(`omx_dual`)으로 통합 구동하고, 안전·보호 계층(두 팔 충돌 방지·바닥 충돌 방지·모터 감시·정책 명령 관문)과 브라우저 조작판(`./omx panel`), Cyclo Intelligence 기반 모방학습(ACT · SmolVLA)까지 명령 하나로 운용하는 저장소다.

## 실기 시연

12월 12일, `act_towel_half2_ft4_cyclo` 모델을 사용한 두 팔이 300 × 300 mm 수건을 반씩 두 번 접었다. 영상은 실기 성공 1회의 15초 장면이다. [Hugging Face 모델](https://huggingface.co/konor234/TowelFolding)

![두 OMX 팔이 수건을 반으로 접고, 다시 잡아 한 번 더 접는 모습](report/presentation/media/04-ft4-real-fold.webp)

## 주요 문서 및 보고서

| 구분 | 문서 | 내용 |
|---|---|---|
| 보고서 | [프로젝트 종합 개발 보고서](report/DEV-REPORT.md) | 2026-11-30 – 2026-12-08 개발 경과, 기하 설계, 시스템·안전 구조, 검증 현황, 문제 해결, 남은 과제 ([report/README.md](report/README.md)) |
| 실험 기록 | [실제 카메라 수건 개기 실험 보고서](report/towel-half-twice-real-report.md) | 2026-12-05 도식 ACT(`act_towel300_t2`) 한계 분석, 위 카메라 3D 보정, 사람 시연 27개, `fix_spread.py` 보정, `act_towel_half2_ft3` 10차 실기 추론 ([원 기록](docs/towel-half-twice-real-2026-12-07.md)) |
| 발표자료 | [프레젠테이션 슬라이드 (HTML)](report/presentation/index.html) · [발표 대본](report/presentation/SCRIPT.md) | 16장. 양팔 구성·조작판, 네 차례 미세조정 비교, `ft4` 실기 영상과 시작 자세 복귀 |
| 계획·명세 | [PLAN.md](PLAN.md) · [TODOs.md](TODOs.md) · [specs/](specs/README.md) | 300 × 215 mm 기본 목표 및 7단계 상태 정규화 계획, 현장 확정 값·남은 일, 요구사항·시험 명세(`SPEC-000`–`400`) |
| 모듈 안내 | [learning/README.md](learning/README.md) · [ui/README.md](ui/README.md) · [single-arm-il/README.md](single-arm-il/README.md) | 양팔 학습·오프라인 평가·내보내기 도구, 브라우저 조작판 구조, 한 팔 사전 체험 기록 |

## 프로젝트 현황 요약

| 영역 | 현황 |
|---|---|
| **양팔 통합 구동·안전** | `./omx` CLI, 양팔 ROS 2 launch, 관절 이름 중계(`dual_relay.py`), 1번 관절 ±90° 연결 가드(`connect_guard.py`), 바닥 3 mm IK 투영(`omx_floor_guard`, 기본 켜짐), 두 팔 캡슐 충돌 방지(`omx_collision_guard`, 기본 꺼짐·`--guard`), 모터 감시(`dxl_monitor.py`), 정책 명령 관문(`policy_gate.py`), 브라우저 조작판(`./omx panel`) 구현 |
| **실기 수건 개기 (300 × 300 mm)** | 사람 리더 시연 27개(9,277프레임, 위 카메라 판정 26/27 성공) 수집. `ft3`로 10차 추론에서 두 번 접기에 성공했고, `ft4`는 선별한 시연 19개의 접근·파지 보정과 팔 관절 명령 평활화를 적용해 재학습한 뒤 실기 성공을 확인 |
| **시작 자세 복귀** | `./omx return-start`로 두 팔이 `start`에 도착하는 것을 실기 확인. 조작판은 설정을 켜면 접기 완료 인식 또는 추론 제한 시간 만료 시 추론을 정지하고 관문 대기를 확인한 뒤 복귀 |
| **자동화 단위 시험** | 저장소 전체 `pytest -q` 278건 중 277건 통과, 1건 건너뜀 (2026-12-12) |
| **남은 주요 과제** | 동일 조건 반복 성공률 측정, 완료 인식·타임아웃에서 자동 복귀까지 이어지는 실기 검증, `sim_package.py` 기반 시뮬레이션 폐루프 평가 ([TODOs.md](TODOs.md)) |

## 양팔 구동 및 학습 흐름

```text
[리더 조종 / 녹화]
  /<arm>/leader/joint_trajectory ─▶ dual_relay.py ─▶ /omx_dual/<arm>/joint_trajectory (Cyclo 녹화·변환)
           │
           ▼
    omx_floor_guard (3 mm) ─▶ [omx_collision_guard (--guard)] ─▶ 팔로워 ─▶ /omx_dual/<arm>/joint_states

[정책 추론 (--no-leader)]
  Cyclo 추론 ─▶ /omx_dual/<arm>/joint_trajectory ─▶ policy_gate.py ─▶ /<arm>/leader/joint_trajectory ─▶ 안전 계층 ─▶ 팔로워
```

## 저장소 구조

```text
omx                       통합 CLI (설치, 포트, 구동, 진단, 자세, 조작판, 종료)
launch/                   두 세트 단일 도메인 ROS 2 launch (omx_dual_ai.launch.py)
configs/                  sets, guard, floor, dual_arm 예시 설정 YAML
omx_collision_guard/      두 팔로워 캡슐 충돌 방지 ROS 2 패키지
omx_floor_guard/          바닥 3 mm 하한 해석적 IK 투영 ROS 2 패키지
patches/open_manipulator/ 리더 그리퍼 선형 스케일 패치
scripts/                  연결 가드, 관절 중계, 정책 관문, 모터 감시, 자세 이동, 평가 요약
learning/                 ACT/SmolVLA 학습·평가·내보내기, real_towel, fix_spread, sim_package
ui/                       브라우저 통합 조작판 서버·프론트엔드 (포트 7070)
specs/                    요구사항·시험 명세 (SPEC-000 – SPEC-400)
examples/                 리치·수건 크기 상한·배치 오차·안내 그림 계산 스크립트
docs/                     선행 문헌 조사, 실기 수건 접기 기록, 안내 영상·그림, CSV 양식
report/                   종합 개발 보고서, 실기 수건 접기 실험 보고서, 발표자료(presentation/)
single-arm-il/            한 팔 모방학습 체험 기록 및 설치 스크립트
archive/                  초기 매듭·웍질 계획서
```

## 필요한 것

- Ubuntu 22.04 또는 24.04를 직접 설치한 PC와 조립한 OMX. 팔과 카메라는 [Hardware Setup](https://docs.robotis.com/docs/systems/omx/quick_start_guide/setup_hardware)대로 연결한다.
- [Docker Engine](https://docs.docker.com/engine/install/ubuntu/) 24 이상과 Git. Docker는 [sudo 없이](https://docs.docker.com/engine/install/linux-postinstall/#manage-docker-as-a-non-root-user) 쓸 수 있어야 한다.
- 디스크 여유 50 GB 이상. 내려받는 두 이미지가 약 49 GB를 차지한다.
- 학습과 추론에는 NVIDIA 그래픽 카드(메모리 6 GB 이상)와 RAM 16 GB 이상이 필요하다. 녹화까지는 그래픽 카드가 없어도 된다.

## 처음 한 번

```bash
git clone https://github.com/konor123/omx-dual-arm
cd omx-dual-arm
./omx setup
./omx ports
```

`./omx setup`은 로봇 소프트웨어(`open_manipulator`)와 Cyclo Intelligence를 받고 두 컨테이너를 시작한다. 도중에 비밀번호를 물으면 입력한다. 내려받는 양이 많아 시간이 걸린다. RTX 50 시리즈처럼 Blackwell 세대 그래픽 카드가 있으면 `GPU_ARCH=blackwell`로 Cyclo 컨테이너를 만든다. 웹 화면에서 빌드하는 학습 모델 이미지가 이 값을 써야 그 카드에서 돈다. 터미널에서 모델 이미지를 빌드할 때도 `GPU_ARCH=blackwell ./docker/container.sh build-policy lerobot`처럼 같은 값을 준다.

`./omx ports`는 어느 보드가 어느 팔인지 찾는다. 화면의 안내대로 한 세트씩 리더와 팔로워를 손으로 조금 움직이면 된다. 이어서 위에서 내려다보는 카메라(`top`)와 옆에서 비스듬히 보는 카메라(`side`)의 번호를 고른다. 번호 대신 Enter를 누르면 그 카메라는 지금 설정을 그대로 둔다. 결과는 `configs/sets.yaml`에 적힌다. 다시 실행해도 그 파일에 적어 둔 카메라 설정과 `data_dir`는 지우지 않는다. 정한 세트 이름은 팔에 라벨로 붙여 둔다. 케이블을 다른 PC에 옮겨 꽂거나 팔을 바꾸면 다시 실행한다.

## 켜기

```bash
./omx start
```

팔로워가 스스로 움직인다. 팔로워 주변을 비우고, 팔로워의 12 V 플러그를 손이 닿는 곳에 둔 뒤 실행한다. 급할 때는 플러그를 뽑는다.

1. Zenoh와 카메라가 켜진다.
2. 팔로워가 켜진다. 켜는 모든 팔로워의 1번 관절(베이스)이 작업 방향에서 ±90° 안인지 먼저 본다. 하나라도 벗어나거나 값을 읽지 못하면 어느 팔도 움직이지 않고 모든 팔을 끈 뒤 끝난다. 화면에 어느 세트의 어느 팔인지와 읽은 값이 나온다.
3. 팔로워가 시작 자세로 움직인다(약 10초). 베이스 관절은 있던 자리에 둔다. 세트가 둘 이상이면 한 세트씩 차례로 움직인다. 한 세트가 30초 안에 시작 자세를 끝내지 못하면 그 세트와 뒤 세트의 리더를 켜지 않고 멈춘다. 1번 관절 밖의 관절과 그리퍼가 모두 0에서 0.15 rad 안인 자세로 켜면 생길 수 있다. 팔로워를 손으로 받치고 `./omx stop`을 실행한 뒤, 팔을 다른 자세로 내려놓고 다시 켠다.
4. 리더가 켜진다. 이때는 아직 팔로워와 연결되지 않는다.
5. 리더를 팔로워와 같은 모양으로 접는다. 다섯 관절이 모두 0.5 rad 안으로 가까워지면 리더와 팔로워의 1번 관절을 한 번 더 보고 연결한다. 그때부터 팔로워가 리더를 따라간다. 아직 먼 관절과 차이가 화면에 나온다. 이 검사에 걸리면 리더를 잇지 않는다. 팔로워는 시작 자세로 들려 있으니 손으로 받치고 `./omx stop`을 실행한다.
6. 웹 화면이 열린다. 로봇 종류에서 `omx_left`처럼 쓸 세트를 고르고 **Set Robot Type**을 누른 뒤, 왼쪽 메뉴에서 **Record**를 누른다. 카메라 화면이 보이고 Topic Monitor의 점이 모두 초록색이면 준비된 것이다.

켜는 도중에 Ctrl + C로 그만두거나 오류가 나면, 팔로워가 아직 움직이지 않았을 때는 팔을 끈다. 팔로워가 시작 자세로 움직이기 시작한 뒤에는 떨어지지 않게 힘을 둔 채 멈춘다. 그때는 팔로워를 손으로 받치고 `./omx stop`을 실행한다. 확인 질문에 답하지 못하는 환경(입력이 끊긴 경우)에서는 시작하지 않는다.

`--no-leader`로 켤 때도 같은 1번 관절 검사를 통과해야 준비됐다고 알리고 웹 화면을 연다.

팔이 켜지면 모터 상태 기록(온도, 부하·전류, 하드웨어 오류, 공급 전압)도 켜진다. 팔을 구동하는 동안에는 다른 터미널에서 `./omx monitor`를 띄워 둔다. 60 °C 이상, 하드웨어 오류, 읽기 실패, 기록 끊김이 생기면 크게 알린다. 알림이 나오면 PLAN.md 2단계의 즉시 멈추는 기준대로 사람이 멈춘다. 기록은 `./omx stop` 때 `configs/sets.yaml`의 `data_dir` 아래 `monitor/`로 복사된다. 가상 하드웨어에는 모터 상태가 없어 기록을 켜지 않는다. `./omx start --no-monitor`는 기록을 켜지 않는다. 기록이 제어 주기에 주는 영향을 잴 때만 쓴다.

리더는 USB 전원으로 돈다. 리더 모터의 최저 전압은 공장값 3.5 V 대신 3.2 V로 켤 때마다 URDF에 반영하도록 설정한다(`LEADER_MIN_VOLTAGE`; 실제 모터 EEPROM 기록과 복원력 회복은 실기 구동에서 확인한다). USB 전압이 낮은 보드에서 그리퍼가 벌어진 자리로 돌아가려 힘을 쓰는 동안 전압이 3.5 V 밑으로 내려가면, 끝쪽 모터가 입력 전압 오류로 힘을 놓아 그리퍼가 벌어진 자리로 돌아가지 않기 때문이다. 리더 모터 LED가 깜빡이면 이 오류가 걸린 것이다. 오류는 리더 USB를 뽑았다 꽂아야 풀린다. 자주 걸리면 리더 USB를 PC 본체 포트에 직접 꽂거나 케이블을 바꾼다.

한 세트만 켜려면 이름을 붙인다.

```bash
./omx start left
```

### 그리퍼 맞추기

리더 그리퍼와 팔로워 그리퍼는 움직이는 폭이 달라, 리더를 끝까지 닫아도 팔로워가 덜 닫히거나 팔로워가 기계적 끝을 계속 밀 수 있다. `configs/sets.yaml`의 세트에 `leader_gripper_map`을 적으면 리더가 보내는 그리퍼 명령을 선형으로 옮긴다(`scripts/gripper_map.py`).

```yaml
    leader_gripper_map:
      leader: [0.193, -2.313]   # 리더 joint_states 그리퍼 값 [끝까지 닫음, 끝까지 엶]
      follower: [-0.10, 1.0]    # 팔로워 그리퍼 명령 [닫힘, 열림]
```

1. 맵 없이 그 세트를 켜고, 리더 그리퍼를 끝까지 닫은 채와 끝까지 연 채로 `/<세트>/leader/joint_states`의 `gripper_joint_1` 값을 읽어 `leader`에 적는다.
2. 팔로워는 값이 클수록 열린다. `follower`의 닫힘은 손가락이 맞닿는 값(이 팔은 −0.106)보다 조금 크게, 열림은 upstream의 열림 1.0으로 둔다. 기계적 끝보다 바깥을 명령하면 그 끝에 닿은 동안 모터가 계속 밀어 뜨거워진다. 천을 집으면 두께만큼의 위치 차로 쥐는 힘이 생긴다.
3. 다시 켜고 두 끝에서 팔로워 명령이 `follower`의 두 값이 되는지 본다.

맵은 리더 보드에 딸린 값이라 `./omx ports`를 다시 해도 그 보드를 따라간다. 녹화되는 행동도 맵을 거친 명령이므로, 바꾸면 그 전 시연과 그 뒤 시연의 그리퍼 값이 달라진다. 시연을 모으기 전에 정한다. 맵에는 upstream 명령 브로드캐스터에 `scales` 파라미터를 더하는 패치(`patches/open_manipulator/`)가 필요하고, `./omx setup`이 적용·빌드한다. 패치 없이 맵이 있으면 `./omx start`가 팔을 켜지 않는다.

리더를 움직였는데 다른 세트의 팔로워가 따라오면 `./omx stop` 뒤에 `./omx ports`를 다시 실행한다.

## 끄기

```bash
./omx stop
```

프로그램을 끄면 팔로워에 힘이 풀린다. 먼저 팔로워 그리퍼를 테이블에 내려놓는다.

정책 명령 관문, 웹 화면, 모터 상태 기록, 카메라, 팔 프로그램, Zenoh 순으로 끈다. 관문의 기록은 `data_dir` 아래 `gate/`로 복사된다. 15초 안에 끝나지 않은 로봇 프로세스(팔 제어, 연결 가드, 충돌 방지, 관절 이름 중계, 정책 명령 관문, 카메라)가 있으면 그 이름을 보이고 종료 코드 1로 끝난다. 그때는 `./omx status`로 확인한다.

## 관절 값 보기

```bash
./omx joints
```

팔 프로그램이 꺼져 있을 때만 쓴다. 네 팔의 관절 값을 모터가 보낸 정수 그대로와 rad, 도로 보이고, 1번 관절이 ±90° 안인지, 보드별 공급 전압을 0.2초마다 새로 보인다. 팔로워는 `configs/guard.yaml`이 있으면 작업대에서 가리키는 방향도 보인다. 모터에 쓰지 않고 읽기만 한다. Ctrl + C로 끝낸다. 도는 동안에는 `./omx start`와 `./omx ports`가 거부한다(같은 보드를 두 프로그램이 열지 않는다). 1번 관절 값은 한 바퀴 안으로 접지 않으므로, 한 바퀴 어긋난 베이스는 360° 가까운 값으로 보인다.

## 충돌 방지

충돌 방지는 기본으로 꺼져 있다. `./omx start`로 두 세트 이상을 켜면 리더(또는 정책) 명령이 팔로워로 바로 가고, `configs/guard.yaml`도 보지 않는다. 시작할 때 `충돌 방지: 꺼짐 (기본)`을 알리고 한 번 확인을 받으며(`-y`로 생략), 두 팔이 부딪혀도 아무것도 막지 않는다. 이때는 `./omx pose`를 쓸 수 없고, 시작 자세 경로도 검사하지 않는다. 1번 관절 검사와 연결 가드는 그대로 돈다. `--no-guard`도 받는다(기본과 같다).

`./omx start --guard`로 두 세트 이상을 켜면 충돌 방지(`omx_collision_guard`)가 함께 켜지고 `./omx start`가 `충돌 방지: 켜짐`을 출력한다. 이때는 `configs/guard.yaml`이 있어야 한다. 이 파일이 없거나 켜는 세트가 빠졌거나 값이 맞지 않으면(`stop_clearance`가 `clearance`보다 큼, 수가 아니거나 유한하지 않음) `./omx start`가 보드를 찾기 전에 끝나고 어느 팔도 켜지 않는다. 아래는 충돌 방지를 켰을 때의 동작이다.

1. 팔로워로 가는 명령(리더, 웹 화면의 모델 추론, 다른 프로그램)은 모두 충돌 방지를 거친다. 팔로워가 지금 자세에서 그 명령까지 가는 동안 다른 팔로워와 `clearance`보다 가까워지면 그 명령을 보내지 않고 팔로워를 그 자리에 세운다. 다른 팔로워가 가고 있는 자세까지 함께 따진다.
2. 선 팔로워는 리더를 팔로워 자세 가까이(관절마다 0.5 rad 안) 되돌리면 다시 따라간다. 연결할 때와 같은 기준이라 팔로워가 튀지 않는다.
3. 두 팔이 이미 `clearance`보다 가까우면 간격을 줄이지 않는 명령만 따른다. 떼어 놓는 쪽으로 움직이면 따라가고, 그 밖에는 팔로워가 그 자리에 머문다.
4. 시작 자세는 한 세트씩 움직이고, 움직이기 전에 그 길을 검사한다. 다른 팔로워에 가까워지는 길이면 그 세트와 뒤 세트는 시작 자세로 움직이지 않고 `./omx start`가 멈춘다. `./omx stop` 뒤에 팔을 손으로 떼어 놓고 다시 켠다.
5. 명령을 거치지 않는 움직임(시작 자세)도 지켜본다. 두 팔이 `stop_clearance`보다 가까워지려 하면 모든 팔로워를 그 자리에 세운다. 아주 느린 움직임은 간격이 `stop_clearance`보다 `drift`만큼 더 줄었을 때 세운다.
6. 관절 상태가 끊겼거나, 수가 아닌 값이 왔거나, 1번 관절이 ±90° 밖인 팔로워에는 명령을 보내지 않는다. 다른 팔로워의 명령은 그 팔로워의 자세를 넣어 계속 검사한다.
7. `./omx start`의 1번 관절 검사는 충돌 방지가 모든 팔로워의 유효한 관절 상태를 받고 있을 때만 통과한다.
8. 켜져 있는 동안 충돌 방지 프로그램이 끝나면 팔로워는 새 명령을 받지 않는다. launch가 두 팔로워에 지금 자세를 보내고 진행 중인 궤적 액션을 취소한 뒤, 1초 동안 멈춰 있으면 `stop confirmed`, 아니면 `stop not confirmed`를 남긴다. 그때는 팔로워를 손으로 받치고 `./omx stop`을 실행한다. `./omx stop`으로 끌 때는 이 정지가 돌지 않는다.

녹화는 리더가 보낸 명령을 행동으로 저장한다. 팔로워가 선 적이 있는 시연은 버린다.

### configs/guard.yaml

`configs/guard.example.yaml`을 복사해 실제 배치에 맞게 고친다. 예시는 두 팔을 300 mm 떨어뜨려 나란히 놓고 같은 방향으로 일하게 한 배치다. 길이는 mm, 각도는 도다. 모든 세트가 작업대 위의 같은 좌표를 쓴다.

| 키 | 뜻 |
|---|---|
| `clearance` | 이보다 가까워지는 명령은 보내지 않는다. 기본 20 |
| `stop_clearance` | 두 팔이 이보다 가까워지려 하면 모두 세운다. 기본 10 |
| `lookahead` | 지금 속도로 몇 초 앞까지 내다볼지(초). 0\~1. 기본 0.15 |
| `velocity_deadband` | 0.1초 동안 이보다 덜 움직인 관절은 멈춘 것으로 본다(도). 0\~5. 기본 0.3. 팔이 서 있는데 잡음 때문에 모두 서면 올린다 |
| `drift` | 아주 느린 접근은 간격이 `stop_clearance`보다 이만큼 더 줄었을 때 세운다. `stop_clearance`보다 작아야 한다. 기본 3 |
| `sets.<세트>.base` | 베이스 회전축(1번 관절 축)이 작업대와 만나는 점 `[x, y, z]` |
| `sets.<세트>.yaw` | 1번 관절 값이 0일 때 팔이 뻗는 방향. x축에서 시계 반대 방향으로 잰다. 베이스를 반대로 고정해 1번 관절이 약 −π일 때 작업 방향을 보면, 작업 방향에 180을 더한다 |
| `sets.<세트>.holds` | 그리퍼에 든 물체. 빠뜨린 물체는 검사하지 않는다 |

간격은 팔을 감싸는 캡슐 사이에서 잰다. 캡슐은 공식 OMX-F 3D 모델의 모든 점을 1 mm 안팎의 여유로 감싼다.

`holds`의 좌표는 손목 기준이다. 원점은 4번 관절 축, x는 그리퍼 끝 방향, z는 5번 관절이 0일 때 그리퍼의 위쪽이다. 5번 관절을 돌리면 함께 돈다.

| 모양 | 쓰는 법 |
|---|---|
| `capsule: {from: [x, y, z], to: [x, y, z], radius: r}` | 원기둥(컵 등)은 `from`과 `to`를 양 끝 면의 중심에, `radius`를 원기둥 반지름으로 둔다 |
| `sphere: {center: [x, y, z], radius: r}` | 공 |
| `bowl: {center: [x, y, z], rim_radius: r, depth: d}` | 오목한 그릇. `center`는 테두리 원의 중심이고 그릇은 손목 z 쪽으로 열린다 |

### 확인

```bash
./omx guard
```

팔이 꺼진 상태에서 실행한다. 팔로워 12 V 전원은 켜 둔다. 모터에 쓰지 않고 읽기만 한다. 팔로워마다 팔이 가리키는 방향과 그리퍼 끝의 작업대 좌표, 두 팔 사이에서 가장 가까운 곳과 간격이 나온다.

1. 팔로워 하나를 손으로 움직여 그리퍼 끝을 작업대의 알고 있는 점에 댄다. 화면의 좌표가 그 점과 10 mm 안에서 맞아야 한다.
2. 두 팔로워의 그리퍼를 맞댄다. 간격이 0 mm 가까이 나와야 한다.
3. 맞지 않으면 `base`와 `yaw`를 고친다.

켜져 있는 동안의 상태는 `./omx status`에 나온다. `/collision_guard/gap`(두 팔 사이 간격, m)과 `/collision_guard/state` 토픽으로도 볼 수 있다. `/collision_guard/state`는 0.5초마다 나오는 JSON이다.

```json
{"gap_m": 0.162, "followers": {"left": {"mode": "follow", "has_state": true, "joint1_ok": true, "last_state_time": 1796371732.05}, "right": {"mode": "held", "has_state": false, "joint1_ok": true, "last_state_time": 1796371733.61}}}
```

`mode`는 `follow`(명령을 따름)나 `held`(세움), `has_state`는 유효한 관절 상태를 받고 있는지, `joint1_ok`는 최근 1번 관절이 ±90° 안인지(상태가 없으면 `null`), `last_state_time`은 마지막 유효한 상태의 ROS 시각(초)이다.

충돌 방지는 판정이 날 때마다 `/collision_guard/events`에 JSON 한 건을 바로 낸다. 로그는 세트마다 1초에 한 줄로 묶이지만 사건은 묶이지 않는다.

```json
{"time": 1796371732.05, "arms": ["left"], "kind": "reject", "reason": "left finger would hit right forearm"}
```

`kind`는 `reject`(명령을 넘기지 않음), `hold`(그 자리에 세움), `stop`(두 팔 모두 멈춤. `arms`에 두 세트)이다. 거부하면서 세웠으면 두 건이 나온다.

한 세트만 켜면 충돌 방지는 꺼진다. 꺼진 팔의 위치를 알 수 없어서다.

## 바닥 충돌 방지

바닥 충돌 방지(`omx_floor_guard`)는 기본으로 켜져 있다. 한 세트든 두 세트든 팔로워로 가는 명령(리더, 웹 화면의 모델 추론, 정책 명령 관문, `./omx pose`)은 모두 이것을 거친다. 충돌 방지를 켰으면 바닥 충돌 방지를 거친 명령이 충돌 방지로 간다. `./omx start`가 `바닥 충돌 방지: 켜짐`과 세트별 제한을 출력한다.

1. 명령한 자세에서 팔로워의 가장 낮은 점이 바닥에서 3 mm보다 낮으면, 그 자세를 3 mm 높이까지 곧장 위로 올려 보낸다. 2\~4번 관절만 바꿔 손목을 수직으로 올리므로 그리퍼의 앞뒤·좌우 위치와 기울기, 1번 관절, 5번 관절(손목 돌림), 그리퍼 열림은 명령 그대로다. 리더를 바닥 아래로 누른 채 옆으로 움직이면 팔로워는 바닥 위 3 mm에서 옆으로 따라간다. 막는 것은 아래로 가는 움직임뿐이고, 팔을 세우거나 명령을 버리지 않는다.
2. 명령이 다시 3 mm 위로 올라오면 그대로 보낸다. 경계에서 팔로워가 튀지 않는다.
3. 팔을 거의 끝까지 뻗어 손목을 제자리에서 더 올릴 수 없으면, 올릴 수 있는 만큼 올린 뒤 2\~4번 관절을 가장 적게 바꿔 3 mm에 맞춘다. 이때는 그리퍼가 조금 몸 쪽으로 당겨진다.
4. 여러 점으로 된 궤적(`./omx pose`)은 점 사이 경로가 3 mm 아래로 처지는 곳에 올린 점을 끼워 넣는다.
5. 가장 낮은 점은 공식 OMX-F 3D 모델의 실제 모양(2\~7번 링크)으로 구한다. 손가락 끝까지 들어간다. 그리퍼에 든 물체는 따지지 않는다.
6. 켜져 있는 동안 바닥 충돌 방지 프로그램이 끝나면 팔로워는 새 명령을 받지 않는다. launch가 팔로워에 지금 자세를 보내고 진행 중인 궤적 액션을 취소한 뒤 `stop confirmed`나 `stop not confirmed`를 남기고, `./omx start`도 끝난다. 그때는 팔로워를 손으로 받치고 `./omx stop`을 실행한다.

제한은 명령에 걸린다. 팔이 무게로 처지거나 관절 영점이 어긋나면 실제 높이는 몇 mm 다를 수 있다. 처음 쓸 때와 바닥(매트)을 바꿨을 때 아래 「바닥 확인」을 한다.

녹화되는 행동은 바닥 충돌 방지를 거치기 전의 리더 명령이고, 상태는 팔로워의 실제 값이다. 추론 때는 모델의 목표도 같은 방식으로 올려 보낸다.

`configs/poses.yaml`의 자세가 바닥에서 3 mm보다 낮으면 팔로워가 그 자세에 이르지 못해 `./omx pose`가 도착하지 않았다며 멈춘다. 자세는 바닥 위로 적는다.

시작 자세는 궤적 액션으로 가므로 바닥 충돌 방지를 거치지 않는다. 시작 자세는 팔을 세우는 자세라 바닥에 닿지 않는다.

`./omx start --no-floor`로 끈다. 시작할 때 경고하고 한 번 확인을 받는다(`-y`로 생략).

### configs/floor.yaml

없어도 된다. 없으면 모든 세트가 베이스 바닥면을 바닥으로 보고 3 mm를 띄운다. 그리퍼 아래에만 매트를 깔았거나 팔을 받침 위에 세웠으면 `configs/floor.example.yaml`을 `configs/floor.yaml`로 복사해 고친다. 길이는 mm다.

| 키 | 뜻 |
|---|---|
| `margin` | 가장 낮은 점이 바닥에서 떨어져 있을 거리. 0\~50. 기본 3 |
| `sets.<세트>.floor` | 그 세트 베이스 바닥면에서 잰 바닥 높이. 위가 +. 베이스는 테이블에 두고 두께 5 mm 매트를 그리퍼 아래에만 깔았으면 5, 베이스를 10 mm 받침 위에 세웠으면 −10. −200\~200. 기본 0 |

### 바닥 확인

1. `./omx start left`로 켜고 리더로 그리퍼 끝을 천천히 바닥 쪽으로 내린다. 팔로워가 더 내려가지 않는 곳에서 가장 낮은 부분과 바닥 사이에 틈이 약 3 mm 있는지 본다.
2. 그 자세에서 `./omx status`를 실행한다. `바닥까지`가 3 mm 가까이 나와야 한다. 이 값은 팔로워의 관절 값으로 구한 높이다.
3. 팔로워가 바닥에 닿으면 그 세트의 `floor`를 닿은 만큼 올리고(+), 틈이 넓으면 그만큼 내린다. `./omx stop` 뒤 다시 켜면 반영된다.
4. 바닥 위에서 리더를 바닥 아래로 누른 채 앞뒤·좌우로 움직여, 팔로워가 바닥을 누르지 않고 옆으로 따라오는지 본다.

켜져 있는 동안의 상태는 `/floor_guard/state`에 0.5초마다 나오는 JSON이다.

```json
{"sets": {"left": {"floor_mm": 0.0, "margin_mm": 3.0, "measured_mm": 3.4, "lifted": 152, "last_lift_mm": 4.1, "last_lift_time": 1796371733.61}}}
```

`measured_mm`은 관절 상태로 구한 지금 가장 낮은 점의 바닥 위 높이(mm, 관절 상태가 없으면 `null`), `lifted`는 켠 뒤 올려 보낸 명령 수, `last_lift_mm`은 마지막으로 올린 높이, `last_lift_time`은 그 ROS 시각(초)이다. 올려 보내는 동안 로그는 세트마다 1초에 한 줄이다.

## 녹화, 학습, 추론

공식 [Imitation Learning](https://docs.robotis.com/docs/systems/omx/imitation_learning/setup) 문서의 순서를 그대로 따르고, 아래 부분만 바꿔서 한다.

| 공식 문서 | 이 저장소 |
|---|---|
| Setup 1\~3번 (Cyclo Intelligence 설치와 시작) | `./omx setup` |
| Setup 4번 (터미널 네 개: Zenoh, 팔, 카메라, Cyclo Intelligence) | `./omx start left` |
| 웹 화면에서 `omx_f` 선택 | `omx_left`처럼 켠 세트를 선택 |
| Training 2번 (팔 끄기) | `./omx stop` |
| Inference 1번 (리더 없이 전부 켜기) | `./omx start left --no-leader` |

1. **녹화**: `./omx start left`로 켜고 [Recording](https://docs.robotis.com/docs/systems/omx/imitation_learning/data_recording)을 따른다. 데이터셋 변환도 같은 문서에 있다.
2. **학습**: `./omx stop`으로 끄고 [Training](https://docs.robotis.com/docs/systems/omx/imitation_learning/model_training)의 1번(그래픽 카드 확인), 3번(AI 프로그램 시작), 4번(학습)을 따른다.
3. **추론**: `./omx start left --no-leader`로 팔로워만 켜고 [Inference](https://docs.robotis.com/docs/systems/omx/imitation_learning/model_inference)의 2번부터 따른다. 팔로워는 시작 자세로 가지 않고 있던 자세에서 힘만 들어간다. 새 모델은 실제 팔보다 먼저 3D Sim Deploy로 확인한다.

### 두 팔을 한 정책으로 (omx_dual)

세트 이름이 `left`, `right`이면 웹 화면에 두 팔을 한 로봇으로 묶은 `omx_dual`이 함께 등록된다. 상태와 행동은 각각 12개(왼팔 6개 다음 오른팔 6개)이고, 관절 이름은 `left_joint1` … `right_gripper_joint_1`이다. 관절 이름 중계(`scripts/dual_relay.py`)가 두 팔의 같은 이름을 팔별 이름으로 바꿔 `/omx_dual/<세트>/...`에 낸다.

1. **녹화**: `./omx start`로 두 세트를 켜고 웹 화면에서 `omx_dual`을 고른다. 행동은 리더 목표(충돌 방지를 켰으면 충돌 방지에 들어가기 전의 값), 상태는 팔로워의 실제 값이다. 충돌 방지를 켰으면 충돌 방지 사건(`/collision_guard/events`)도, 그리고 중계 전의 원본 토픽도 에피소드에 함께 기록된다.
2. **추론**: `configs/dual_arm.example.yaml`을 `configs/dual_arm.yaml`로 복사해 값을 확인하고 `./omx start --no-leader --guard`로 켠다(`./omx pose`를 쓰려면 `--guard`가 있어야 한다). 정책 명령 관문(`scripts/policy_gate.py`)이 Cyclo 컨테이너에서 켜진다. 모델의 목표는 관문(두 팔 짝짓기, 관절 범위, 스텝당 이동량)을 거쳐 팔로워로 가고, 충돌 방지를 켰으면 충돌 방지도 거친다. 충돌 방지가 팔을 세우거나 두 팔을 멈추면, 모터 경보·상태 끊김이나 관절 상태·영상이 끊기면 관문이 두 팔을 멈추고 추론에 STOP을 보낸다. 다시 하려면 웹 화면에서 추론을 다시 시작한다. 정지가 확인되지 않으면 관문은 `./omx stop` 때까지 목표를 막는다.
3. 추론을 시작하기 전에 `./omx return-start --pose start`로 두 팔을 시작 자세로 옮긴다. Cyclo의 시작 자세 맞추기(`initial_pose_sync`)는 쓰지 않는다.
4. 조작판에서 **완료 인식 · 타임아웃 시 start 복귀**를 켠다. 위 카메라가 두 번 접기를 확인하거나 자동 정지 시간이 지나면 추론을 정지하고 복귀한다. 제한 시간을 설정하면 위 카메라 보정 없이도 타임아웃 복귀를 쓸 수 있다.

`configs/dual_arm.yaml`의 값은 모두 출발값이다. 가상 하드웨어 추론과 실제 팔의 첫 실행에서 정한다(SPEC-300 3절). 처음 실제 팔에서 모델을 돌릴 때는 스텝당 이동량을 줄인 채 시작한다.

`approach.left_open_scale`을 설정하면 `start` 자세에서 접근할 때 첫 닫힘 명령이 들어오기 전까지 왼쪽 그리퍼의 열림 명령을 확대한다. 보강값은 시작 개도와 관절 상한 안으로 제한된다.

## 에피소드 자세

```bash
./omx pose start    # 또는 end, wait
```

`./omx start --no-leader --guard`로 두 세트를 켠 뒤 쓴다. 충돌 방지 없이 켰으면 거부한다. `configs/poses.yaml`의 자세(도 단위, 세트마다 6개 값)로 두 팔로워를 한 팔씩 옮긴다. 리더가 연결돼 있거나, 다른 프로그램이 팔로워 명령을 보내고 있거나, 정책이 팔을 움직이는 중이거나, 1번 관절 검사를 통과하지 못했거나, 충돌 방지가 준비되지 않았으면 어느 팔도 움직이지 않는다. 실제 팔이면 움직이기 전에 확인을 묻고, 60초 안에 Enter가 없으면 그만둔다(`-y`로 생략). 다른 `./omx pose`가 돌고 있으면 시작하지 않고, `./omx pose`를 Ctrl + C로 끊거나 `./omx stop`을 실행하면 컨테이너 안의 자세 명령도 끝난다. 첫 팔이 도착해야 둘째 팔을 옮기고, 충돌 방지가 거부하거나 시간 안에 도착하지 않으면 그 자리에서 멈추고 사유를 알린다. 속도와 도착 허용 오차는 `configs/dual_arm.yaml`의 `pose`다.

```yaml
poses:
  start:
    left: [0, -60, 60, 60, 0, 30]     # joint1 … joint5, gripper_joint_1 (도)
    right: [0, -60, 60, 60, 0, 30]
  end: ...
  wait: ...
```

## 조작판

```bash
./omx panel
```

`http://localhost:7070`에서 켜기·끄기·자세 이동을 버튼으로 하고, 카메라 영상, 팔로워·리더 관절 값, 충돌 방지 간격, 모터 상태를 실시간으로 본다. 같은 화면에서 Cyclo로 시연을 녹화하고(Space로 시작·저장, 에피소드 버리기), 학습 탭에서 녹화 원본을 LeRobot v3.0으로 변환해 `learning/`의 학습, 오프라인 평가, Cyclo 내보내기를 실행하고, 조종 탭에서 학습한 모델로 추론한다(3D 시뮬레이션, 실제 팔). 버튼은 `./omx`와 Cyclo 화면이 부르는 서비스를 그대로 쓴다. 자세한 내용은 [ui/README.md](ui/README.md).

## 명령

| 명령 | 하는 일 |
|---|---|
| `./omx setup` | 소프트웨어를 받고 컨테이너를 시작한다 |
| `./omx ports` | 보드와 카메라를 찾아 `configs/sets.yaml`에 적는다 |
| `./omx start [세트...]` | Zenoh, 카메라, 팔, 모터 상태 기록을 켜고 웹 화면을 연다. `--no-leader`는 리더 없이 팔로워만 켜고, `--guard`는 두 세트일 때 충돌 방지를 켜고(기본은 꺼짐), `--no-floor`는 바닥 충돌 방지를 끄고(기본은 켜짐), `--no-ui`는 웹 화면을 생략하고, `--no-monitor`는 모터 상태 기록을 켜지 않는다 |
| `./omx stop` | 전부 끈다 |
| `./omx status` | 지금 무엇이 켜져 있는지 보여 준다 |
| `./omx ui` | 웹 화면만 다시 연다 |
| `./omx guard` | 팔이 꺼진 상태에서 팔로워의 위치와 두 팔 사이 간격을 보여 준다 |
| `./omx monitor` | 모터 상태 기록을 지켜본다. 주기마다 한 줄을 보이고 경보와 기록 끊김을 크게 알린다 |
| `./omx joints [세트...]` | 팔이 꺼진 상태에서 네 팔의 관절 값, 1번 관절 판정, 공급 전압을 읽기만 해서 보여 준다. `--once`는 한 번만 읽는다 |
| `./omx pose <이름>` | 두 팔로워를 `configs/poses.yaml`의 자세로 한 팔씩 옮긴다. `--no-leader --guard`로 켠 뒤 쓴다 |
| `./omx return-start --pose start` | 두 팔로워를 간격이 넓은 순서로 시작 자세에 돌려보낸다. `--no-leader`로 켠 뒤 쓴다. `--dry-run`은 이동 계획만 확인한다 |
| `./omx cameras` | 팔 없이 Zenoh와 카메라만 켠다. 카메라 위치를 맞출 때 쓰고, 그 뒤 `./omx start`는 카메라를 다시 켠다 |
| `./omx panel` | 브라우저 조작판(`http://localhost:7070`)을 연다. 녹화·변환·학습·추론까지 한다 ([ui/README.md](ui/README.md)) |

웹 화면 주소는 `http://localhost:7080`이다.

## 이름

세트 이름이 `left`일 때의 이름이다. 다른 세트도 같은 구조다.

| 대상 | 이름 |
|---|---|
| 팔로워 관절 상태 | `/left/joint_states` |
| 팔로워 궤적 액션 | `/left/arm_controller/follow_joint_trajectory` |
| 리더 관절 상태 | `/left/leader/joint_states` |
| 리더가 팔로워에 보내는 궤적 (바닥 충돌 방지의 입력) | `/left/leader/joint_trajectory` |
| 바닥 충돌 방지를 거친 궤적(충돌 방지가 켜졌을 때 충돌 방지의 입력) | `/left/floor_guard/joint_trajectory` |
| 팔로워 입력 (충돌 방지가 켜졌으면 충돌 방지가, 아니면 바닥 충돌 방지가 보냄. 둘 다 끄면 팔로워가 리더 궤적을 바로 받는다) | `/left/arm_controller/joint_trajectory` |
| 바닥 충돌 방지 상태 (JSON, 모든 세트) | `/floor_guard/state` |
| 카메라 영상 | `/top/image_raw/compressed`, `/side/image_raw/compressed` |
| 팔로워 TF 프레임 접두어 | `left_` |
| 리더 TF 프레임 접두어 | `left_leader_` |
| 웹 화면의 로봇 종류 | `omx_left` |

두 세트 `left`, `right`를 함께 쓸 때의 이름이다.

| 대상 | 이름 |
|---|---|
| 웹 화면의 로봇 종류 | `omx_dual` |
| 팔별 이름의 관절 상태 (중계) | `/omx_dual/left/joint_states`, `/omx_dual/right/joint_states` |
| 행동: 녹화 때 리더 목표(중계), 추론 때 정책 목표 | `/omx_dual/left/joint_trajectory`, `/omx_dual/right/joint_trajectory` |
| 충돌 방지 사건 (JSON: `time`, `arms`, `kind` = `reject`·`hold`·`stop`, `reason`) | `/collision_guard/events` |
| 정책 명령 관문 상태 (JSON: `active`, `stopping`, `blocked`, `trial`) | `/policy_gate/state` |
| 추론 STOP 서비스 | `/policy/inference_command` |

## launch 인자

`./omx start`는 로봇 컨테이너 안에서 `launch/omx_dual_ai.launch.py`를 실행한다. 직접 실행할 때 쓸 수 있는 인자다.

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `sets` | 전체 | 켤 세트 이름(쉼표로 구분) |
| `leader` | `true` | `false`면 팔로워만 켜고 시작 자세도 실행하지 않는다 |
| `move_base` | `false` | `true`면 시작 자세에서 베이스 관절도 0으로 움직인다 |
| `connect_max_diff` | `0.5` | 연결을 허용하는 리더와 팔로워의 관절 차이(rad) |
| `connect_timeout` | `600` | 리더가 맞춰지기를 기다리는 시간(초). 지나면 연결하지 않는다 |
| `start_pose_timeout` | `30` | 팔로워 하나의 시작 자세에 주는 시간(초). 지나면 시작 자세를 끝내지 못한 것으로 보고 리더를 켜지 않는다 |
| `use_mock_hardware` | `false` | `true`면 팔 없이 가상 하드웨어로 켠다 |
| `guard` | `true` | 충돌 방지. 두 세트 이상을 켜면 돌고, `guard_file`이 없거나 맞지 않으면 장치를 찾기 전에 시작하지 않는다. `false`는 끈다. `./omx start`는 두 세트일 때 이 값을 늘 넘기며, 기본은 `false`, `--guard`면 `true`다. `auto`(파일이 있을 때만 켬)는 `use_mock_hardware:=true`일 때만 받는다 |
| `guard_file` | `configs/guard.yaml` | 충돌 방지 설정 |
| `floor_guard` | `true` | 바닥 충돌 방지. `false`는 끈다(`./omx start --no-floor`) |
| `floor_file` | `configs/floor.yaml` | 바닥 충돌 방지 설정. 없으면 기본값(바닥 0, 3 mm) |
| `mock_initial` | 없음 | 시험용. 가상 하드웨어의 관절이 시작하는 값. `left/follower/joint1=1.75,right/leader/joint1=-1.75`처럼 쓴다. `use_mock_hardware:=true`일 때만 받는다. `./omx start`는 가상 하드웨어에서 환경 변수 `OMX_MOCK_INITIAL`을 이 인자로 넘긴다. 정하지 않으면 가상 팔로워의 `gripper_joint_1`은 0.3에서 시작한다(시작 자세 목표가 모두 0이라 0에서 시작하면 시작 자세가 끝나지 않을 수 있다) |

`open_manipulator_bringup`의 `omx_ai.launch.py`와 동시에 실행하지 않는다. 같은 포트를 두 프로그램이 열게 된다.
