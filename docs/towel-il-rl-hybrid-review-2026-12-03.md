# 모방학습·Sim-to-Real 혼합안 검토 및 시뮬레이터 조사

**양팔 OMX 로봇을 이용한 수건 개기 중심**  
2026.12.03

## 1. 검토 목적

외부 논의(ChatGPT 대화 「모방학습과 Video to Sim to Real」)는 펼친 수건을 개는 스킬은 모방학습으로, 구겨진 수건은 sim-to-real 강화학습으로 다루는 혼합안을 제안했다. 이 보고서는 그 제안을 이 프로젝트의 계획(`PLAN.md`: 두 팔로워를 300 mm 간격으로 나란히 두고 300 × 200 mm 수건을 갠다)과 장비에 비추어 검토하고, 시뮬레이션을 쓸 경우의 후보로 Newton과 Genesis World를 살펴본다.

검토 범위는 다음과 같다.

- 논의가 인용한 연구, 그리고 논의가 검색했으나 인용하지 않은 연구 가운데 판정에 영향을 주는 것의 원문 확인
- OMX 장비와의 대조: 들어 올리기와 집기, 논의가 든 동작, 깊이 카메라, 소프트웨어
- 시뮬레이터 후보 검토와 Newton·Genesis World의 설치·실행 시험(CPU, Genesis World는 RX 6700 XT GPU 포함)

## 2. 논의의 질문과 제안

| 질문 | 논의의 답 |
|---|---|
| 모방학습은 결국 video-to-sim-to-real로 가는 중간 기술인가 | 그렇다. 전통 프로그래밍 → 모방학습 → video-to-sim-to-real → 세계 모델의 순서로 발전하고, 모방학습의 역할은 줄어든다 |
| 텔레옵 데이터를 쌓는 데 시간과 노력이 너무 든다 | 데이터 생산을 사람의 노동에서 컴퓨팅 자원으로 옮겨야 한다. 텔레옵 모방학습은 비교 기준으로 두고 정규화, 목표 조건 정책, 합성 데이터, sim-to-real, 폐루프 복구를 연구 주제로 삼는다 |
| 펼친 수건을 개는 스킬은 모방학습으로, 구겨진 수건은 sim-to-real 강화학습으로 섞으면 어떤가 | 합리적이다. 아래의 혼합 구조를 제안했다 |

논의가 제안한 혼합 구조는 다음과 같다.

- 강화학습은 수건을 접기 정책이 받을 수 있는 상태로 정렬(canonicalized alignment)하고, 상태 평가 모듈이 두 정책을 전환한다.
- 강화학습은 관절 단위가 아니라 동작 단위(Pick & Place, Pick & Drag, Lift & Release, Stretch, Regrasp, Align)로 하고, 궤적은 IK와 모션 플래너가 만든다.
- 보상은 $r = w_1 \Delta C - w_2 \Delta E_c - w_3 \Delta E_a - w_4$로 둔다. $C$는 수건이 펼쳐진 면적의 비율, $E_c$는 정규화된 형태와의 오차, $E_a$는 목표 위치 및 방향과의 오차, $w_4$는 동작 횟수에 대한 페널티다.
- 5단계 커리큘럼으로 학습한다.
- 개발 순서는 Phase 1(ACT 접기)부터 Phase 7(비교)까지다.

## 3. 검토 결론

- 펼치기와 접기를 나누고, 펼치기의 목표를 평평함이 아니라 "접기 정책이 받아 줄 수 있는 상태"로 잡으며, 두 정책 사이의 연결을 핵심 문제로 본 것은 맞다. 연결이 실제로 어렵다는 실물 결과도 있다(4.5절).
- 펼치기를 시뮬레이션 강화학습으로 하자는 부분은 이 장비에서는 근거가 없다. "펼치기는 강화학습, 접기는 시연"은 문헌 고찰이 지지하는 일반론이고(4.2절) 탁상 sim-to-real 펼치기의 실물 사례도 있다(4.3절). 그러나 작은 5자유도 팔, 저속, 털기 없음의 조건에서 한 사례는 없고, 같은 실물 조건의 비교에서는 모방학습이 강화학습보다 많이 성공했다(4.4절).
- `PLAN.md`의 기본 목표(표시한 자리에 펼쳐 놓은 수건을 ACT로 개기)와 구겨진 수건 시작의 보류는 그대로 둔다.
- 시뮬레이터 가운데 Isaac Sim은 팔이 연결된 PC(RAM 16 GB, GPU 12 GB)가 최소 사양(RAM 32 GB, VRAM 16 GB)에 못 미친다. Newton은 Isaac Sim 없이 설치되고 OMX-F URDF를 그대로 불러오며 로봇이 천을 마찰로 집어 개는 예제가 있어 현실적인 후보다. 다만 CPU로는 강화학습이나 데이터 생성에 쓸 수 없고, 팔이 연결된 PC의 GPU(12 GB)에서의 속도와 메모리는 아직 재지 않았다. Genesis World는 AMD 공식 지원표에 없는 RX 6700 XT에서도 TheRock nightly 빌드와 WSL로 GPU 실행이 되고, 천만 있는 장면은 CPU보다 약 8\~11배, OMX-F와 천을 함께 둔 장면은 약 6\~9배 빠르다. 다만 그리퍼가 천을 마찰로 집는 경로는 1.5.0에서 NVIDIA GPU가 있어야 한다(6절).
- 측정하지 않아 아직 모르는 것은 이 장비에서 텔레옵 시연과 시뮬레이션 구축 중 어느 쪽이 싼지, 매트 위 동작만으로 이 수건을 펼 수 있는지다.

## 4. 관련 연구

논의가 인용한 연구는 모두 실재하고, 논의가 붙인 한 줄 설명도 원문과 맞다. 문제는 그 연구들이 이 제안의 근거가 되느냐다. 논의는 답마다 웹 검색을 했고, 답 3에서 본 천 조작 자료는 인용한 다섯 편보다 많다. 그 가운데 이 제안의 판정에 영향을 주는 것도 원문으로 확인했다. 논의의 인용이나 검색 결과에 없던 연구도 일부 함께 다룬다. 연구는 주제별로 묶고, 절마다 논의가 인용한 것과 인용하지 않은 것을 밝힌다.

### 4.1. 영상 기반 정책 학습

논의는 답 1에서 아래 다섯 편을 모방학습이 video-to-sim-to-real로 옮겨 가는 방향의 근거로 인용했다. GraphMimic과 X-Sim은 논의가 검색했으나 인용하지 않았다.

#### Video2Policy (2025)

- 인터넷 영상으로 시뮬레이션 과제를 만들어 정책을 학습한다.
- 다루는 대상은 탁자 위 강체 조작이다.
- [논문](https://arxiv.org/abs/2502.09886)

#### Human2Sim2Robot (CoRL 2025)

- RGB-D 인간 영상 한 개에서 물체 자세 궤적을 얻어 시뮬레이션 강화학습으로 손 조작 정책을 학습한다.
- 다루는 대상은 강체다.
- [논문](https://arxiv.org/abs/2504.12609)

#### VideoMimic (2025)

- 일상 영상에서 사람과 환경을 복원해 휴머노이드의 계단 오르기, 앉기를 학습한다.
- 다루는 대상은 휴머노이드 전신 동작이다.
- [논문](https://arxiv.org/abs/2505.03729)

#### Video2Sim2Real (2026)

- 인간 영상 한 개에서 디지털 트윈을 거쳐 손 조작 기술을 얻는다.
- 다루는 대상은 강체다.
- [논문](https://arxiv.org/abs/2606.08828)

#### Real2Sem2Real (2026)

- 단안 RGB 시연 한 개에서 물체별 SE(3) 자세를 추적해 로봇 시연 수천 개를 생성한다.
- 다루는 대상은 강체다.
- [논문](https://arxiv.org/abs/2610.28880)

#### GraphMimic (CVPR 2025)

- 실물 천 접기를 다룬다.
- 시뮬레이션 없이 영상으로 사전학습한 뒤 모방학습하는 방식이다.
- [논문](https://openaccess.thecvf.com/content/CVPR2025/papers/Chen_GraphMimic_Graph-to-Graphs_Generative_Modeling_from_Videos_for_Policy_Learning_CVPR_2025_paper.pdf)

#### X-Sim (2025)

- 물체를 6D 자세로 추적하므로 변형체를 다루지 못한다고 스스로 밝힌다.
- [논문](https://arxiv.org/abs/2505.07096)

인용된 다섯 편 가운데 천이나 변형체를 다룬 연구가 없다. 가려진 겹과 접촉이 많은 수건을 영상 한 편에서 복원하는 방법으로 쓸 수 없다.

### 4.2. 천 조작 문헌 고찰

논의가 검색했으나 인용하지 않은 자료다.

#### Frontiers in Robotics and AI 문헌 고찰 (2026)

- 2019\~2024년 논문 41편을 분석했다.
- "보상 기반 강화학습은 변화가 크고 가려짐이 많은 펼치기에 강하지만 표본이 많이 들고 sim-to-real 차이가 있다"고 정리했다.
- "시연 기반 학습은 접기와 정형화된 하위 과제를 효율적으로 익히지만 시연의 범위와 다양성에 크게 의존한다"고 정리했다.
- 분류표에서 펼치기는 보상 기반 11편·시연 기반 7편, 접기는 6편·6편이다.
- 제안의 일반론을 지지한다. 다만 시연 기반 펼치기도 적지 않다.
- [논문](https://doi.org/10.3389/frobt.2026.1752914)

### 4.3. 시뮬레이션에서 학습한 천 조작

FlingBot, Cloth Funnels, ClothPPO, Learning to unfold cloth는 논의가 답 3에서 혼합안의 선행 연구로 인용했다. Delehelle 외, Pareyson과 Shehawy 외, Matas 외와 James 박사논문은 논의가 검색했으나 인용하지 않았다. 각 항목에서 링크 바로 앞 줄에 "모방학습 접기 + 시뮬레이션 강화학습 펼치기"의 선례인지, 또는 이 제안과 어떤 관계인지 적었다.

#### FlingBot (CoRL 2021)

- 양팔의 집기·당기기·털기 동작으로 천을 펼치는 자기지도 학습이다.
- 시뮬레이션에서 학습하고 실제 로봇에서 미세조정했다.
- 실물은 UR5 두 대를 1.35 m 떨어뜨려 마주 보게 두고, 위에서 RealSense D415로 RGB-D를 찍고, 고무 매트와 손가락 끝 스펀지를 썼다.
- 선례가 아니다. 펼치기만 하고, 빠른 털기 동작이 핵심이다.
- [논문](https://arxiv.org/abs/2105.03655)

#### Cloth Funnels (ICRA 2023)

- 털기와 집어 놓기 중 하나를 고르는 정책으로 옷을 정해진 형태·자세로 정렬한다.
- 실제 다림질·접기 시스템의 첫 단계로 썼고, 접기는 키포인트에 맞춘 정해진 규칙이다.
- 선례가 아니다. 구조는 가장 가깝지만 접기가 모방학습이 아니고 털기에 의존한다. 키포인트 검출의 한계는 4.5절(UniGarmentManip)에 있다.
- [프로젝트](https://clothfunnels.cs.columbia.edu/) · [논문](https://arxiv.org/abs/2210.09347)

#### ClothPPO (IJCAI 2024)

- 자기지도 사전학습한 가치 지도를 PPO로 개선해 천을 펼친다.
- 선례가 아니다. 시뮬레이션 실험만 있고 실제 로봇 실험이 없다.
- [논문](https://arxiv.org/abs/2405.04549)

#### Learning to unfold cloth (2026)

- 시뮬레이션에서 DreamerV2 계열 월드 모델로 학습해 실제 로봇에 바로 옮겼다.
- 한 모서리가 고정돼 매달린 천을 Franka 한 팔이 공중에서 펴고, 스테레오 카메라의 깊이에서 얻은 표면 법선을 입력으로 쓴다.
- 선례가 아니다. 공중 펼치기이고 접기가 없다.
- [논문](https://arxiv.org/abs/2602.16675)

#### Delehelle 외 (2026)

- 시연 없이 SoftGym에서 강화학습하고 영상 정책으로 증류해 실물에 추가 학습 없이 옮겼다.
- Panda 한 팔과 점에 가까운 손끝, 위 D435, 21 × 21 cm 면 천을 썼다.
- 최대 5동작, 100회의 평균 면적 개선은 0.523이다(무작위 0.349, 다른 장비로 보고된 비교 방법 0.683).
- 탁상 저속 sim-to-real 펼치기의 실례다. 작은 천에서도 개선이 제한적이다.
- [논문](https://arxiv.org/abs/2601.21713)

#### Pareyson 석사논문 (Polimi 2021)과 Shehawy 외 (RAS 2023)

- 같은 연구실의 연구다.
- 석사논문은 한 변을 고정한 수건을 한 팔과 시뮬레이션 강화학습으로 펴서 시뮬레이션 75%, 실물 52%, 덜 복잡한 배치에서 70%를 냈다.
- 학술지 논문은 PyBullet에서 강화학습한 정책으로 ABB 한 팔과 2D 카메라가 구겨진 수건 펼치기와 펼친 수건 접기를 했다.
- 한 팔 강화학습 수건 펼치기·접기의 실례다. 석사논문은 한 변 고정이라 자유롭게 놓인 수건의 근거는 아니다.
- [Pareyson 석사논문](https://www.politesi.polimi.it/handle/10589/175570) · [Shehawy 외 논문](https://doi.org/10.1016/j.robot.2023.104506)

#### Matas 외 (CoRL 2018)와 James 박사논문 (2021)

- Matas 외는 PyBullet에서 시연 20개로 시작한 강화학습으로 수건 접기·걸기를 학습해 실물 Kinova Mico 한 팔에 추가 학습 없이 옮겼다.
- 시뮬레이터가 천을 집지 못해 천 정점과 손가락을 고정점으로 이어 파지를 흉내 냈다.
- 실물 각 30회: 대각선 접기 5 cm 안 20%, 표시까지 접기 5 cm 안 43%, 걸기 46.6%다.
- 주 실패는 얇은 수건 집기(높이 허용 오차 약 1 cm)였고 실제 천이 시뮬레이션보다 뻣뻣했다.
- 같은 연구팀의 박사논문은 "주름 펴기나 펼치기는 시뮬레이션에서 제대로 재현할 수 없었다"고 적었다.
- 작은 한 팔의 sim-to-real 수건 조작이다. 얇은 천 집기는 OMX 그리퍼에도 같은 위험이다.
- [Matas 외 논문](https://arxiv.org/abs/1806.07851) · [James 박사논문](https://www.doc.ic.ac.uk/~ajd/Publications/James-S-2021-PhD-Thesis.pdf)

### 4.4. 시연 기반 학습과 혼합 사례

TTCC는 논의가 답 3에서 인용했다. Kadi 박사논문, Ma 외, SSFold는 논의가 검색했으나 인용하지 않았고, DRAPER는 Kadi 박사논문과 같은 팀의 논문으로 함께 확인했다.

#### TTCC — 장기 수건 접기 작업을 위한 모방학습에서 조정 가능한 종료 조건 분류 모델 (로봇학회 논문지 2026)

- 광운대의 연구로, 로봇학회 논문지 21권 1호에 실렸다. 장비와 작업 방식이 이 프로젝트에 가장 가깝다.
- 가볍게 흐트러진 수건은 수십 회 규모의 시연으로 학습한 모방학습 두 단계와 깊이 기반 상태 판정으로 처리됐다. 펼치기가 시뮬레이션 강화학습이어야 한다는 근거는 여기서도 나오지 않는다.
- 더 심하게 구겨진 천을 다룬 연구에서도 해법은 시뮬레이션 강화학습 하나로 모이지 않는다(4.7절).
- "모방학습 접기 + 시뮬레이션 강화학습 펼치기"의 선례는 아니다. 펼치기와 접기 모두 모방학습이다.
- [논문](https://doi.org/10.7746/jkros.2026.21.1.087)

**TTCC 실험 구성과 결과**

| 항목 | 내용 |
|---|---|
| 장비 | 6자유도 OpenManipulator-Y 한 팔과 1자유도 그리퍼, 리더-팔로워 텔레옵, LeRobot으로 수집 |
| 카메라 | 손목 RealSense D405, 로봇 앞 약 0.7 m에서 약 30° 각도로 둔 RealSense D415 |
| 수건 | 400 × 400 mm 흰색 면 수건. 팔의 작업 범위 때문에 반으로 접은 뒤 테이블에 둔다 |
| 정책 | 평탄화 ACT(시연 50회 + 실패 상황에서 사람이 고친 보정 시연 10회), 반 접기 ACT(시연 30회) |
| 전환 | D415 깊이로 RANSAC 평면 적합을 하고 평탄도·높이 편차·덮인 면적 지표로 판정한다. 높이 기준은 반듯한 수건 6\~7 mm, 결과에 영향 없는 주름 10\~12 mm 안팎, 15 mm 이상이면 문제가 많았다 |
| 결과 (각 30회) | 접기만 28회, 평탄화만 23회, 사람이 순서대로 실행 19회, 자동 전환 25회(83.3%) |
| 한계 (저자) | 반으로 접혔거나 가장자리가 접힌 수건을 펴는 단순한 시나리오다. 심하게 구겨진 수건은 펴지 못한 사례가 있었다 |

#### Kadi 박사논문 (St Andrews 2025)과 DRAPER

- 박사논문은 시뮬레이션 강화학습 펼치기와 모방학습 수건 접기를 각각 연구해 실물에서 비교했다.
- 같은 팀의 DRAPER는 실물 펼치기를 비교했다. 조건은 Panda와 UR3e, 핀셋형 손끝, 천 6종 × 5회, 20동작 안에 덮인 면적 95% 초과다.
- 결과는 모델 기반 강화학습 9/30, 모방학습 두 방법 20/30·18/30, 사람이 집을 점을 고른 경우 29/30이다. 모방학습의 시연은 시뮬레이션의 규칙 정책이 만들었다.
- 단계마다 다른 학습을 쓴 가장 가까운 연구다. 같은 실물 조건에서 펼치기는 모방학습이 앞섰다. 사람이 점을 골라 주면 거의 다 성공했으므로 병목은 로봇 동작보다 집을 점의 선택이다.
- [Kadi 박사논문](https://research-repository.st-andrews.ac.uk/handle/10023/32979) · [DRAPER 논문](https://arxiv.org/abs/2409.15159)

#### Ma 외 (Machines 2025)

- 사람이 영상에서 두 점을 고른 2,431개로 펼치기를 모방학습하고, 실물 펼치기 결과로 강화학습해 다듬었다. 시뮬레이션은 쓰지 않았다.
- Denso 6축 팔 두 대와 손목 힘/토크 센서, 평평한 패드, 위 카메라, 350 × 350 mm 천을 썼다. 두 점을 반대로 당기는 임피던스 제어로 내력 2.5 N에서 멈춘다.
- 실물 학습 표본은 약 11,800개다. 각 50회에서 최종 성공 41 → 50회, 1회 성공 37 → 47회다.
- 모방학습과 강화학습을 섞지만 펼치기 한 단계 안에서이고 강화학습을 실물에서 했다. 실물 시행이 많고 힘 제어에 기대므로 OMX에 그대로 옮기기 어렵다.
- [논문](https://doi.org/10.3390/machines13100923)

#### SSFold (2024)

- 시뮬레이션과 강화학습 없이 사람 손 추적 영상 800개(21시간)로 구겨진 상태부터 접기까지 한 정책을 학습했다.
- UR5 한 팔, Robotiq 2지 그리퍼, 위 L515 RGB-D를 썼다.
- 네 가지 접기에서 99%, 99%, 83%, 67%다.
- 구겨진 시작을 시연 기반으로 처리한 대안이다.
- [논문](https://arxiv.org/abs/2411.02608)

### 4.5. 펼치기·정렬과 접기의 연결

두 연구 모두 논의가 검색했으나 인용하지 않았다.

#### UniGarmentManip (CVPR 2024)

- "Cloth Funnels의 키포인트 검출은 완전히 펴진 옷으로 학습해, 털기 등으로 편(완전히 평평하지 않은) 옷에 일반화하기 어렵다"고 지적했다.
- 실물 접기 15회의 결과는 Cloth Funnels 8회, 이 연구 11회다.
- 펼치기와 접기 사이의 연결 문제를 보여 준다.
- [논문](https://openaccess.thecvf.com/content/CVPR2024/papers/Wu_UniGarmentManip_A_Unified_Framework_for_Category-Level_Garment_Manipulation_via_Dense_CVPR_2024_paper.pdf)

#### De Gusseme 외 (IJARS 2025)

- 국제 천 조작 대회 우승 시스템이다.
- UR5e 두 대(90 cm 간격), ZED 2i RGB-D 두 대, 한쪽 그리퍼에 적외선 촉각 센서를 썼다.
- 학습은 합성 영상으로 모서리 검출에만 쓰고 동작은 설계했다.
- 수건 12장을 무작위로 구긴 60회의 결과는 펼치기 23회, 그중 정렬 18회, 그중 접기 17회, 전체 17/60(28%)이다.
- 펼치기와 정렬이 병목이다. 구겨진 시작 보류의 근거를 강화한다.
- [논문](https://doi.org/10.1177/17298806251322582)

### 4.6. 시뮬레이션 데이터와 천 시뮬레이터의 정확도

두 연구는 논의의 인용이나 검색 결과에 없고, Newton의 출판 목록(6.2절)에서 찾은 것이다.

#### SIM1 (2026)

- 적은 시연으로 장면을 계측 단위의 디지털 트윈으로 만들고 변형체 물성을 맞춘 뒤 궤적을 생성해 늘린다.
- 합성 데이터만으로 학습한 정책이 실제 데이터 대비 1:15의 비율로 같은 성능을 냈다고 보고한다.
- 시뮬레이션을 모방학습의 데이터 증폭기로 쓰는 방향이고, 강화학습 펼치기의 선례는 아니다.
- [논문](https://arxiv.org/abs/2604.08544)

#### Same Action, Different Outcome (2026)

- 같은 궤적을 반복한 실제 천 조작 269회를 보정한 천 시뮬레이터 네 종으로 재현했다.
- 어느 것도 실제 천의 결과 편차의 크기와 순서를 재현하지 못했다.
- 빠른 동작일수록 편차가 컸다.
- [논문](https://arxiv.org/abs/2610.10801)

### 4.7. 연구 종합 비교

4.3\~4.5절에서 다룬 연구 가운데 과제, 방법, 실물 실험 유무와 조건을 원문에서 확인한 연구를 비교한다.

| 연구 | 논의 인용 | 과제 | 방법 | 실물 실험 |
|---|---|---|---|---|
| FlingBot | 인용 | 펼치기 | 시뮬레이션 자기지도 학습, 실물 미세조정 | UR5 두 대 |
| Cloth Funnels | 인용 | 정렬(접기는 정해진 규칙) | 털기·집어 놓기 중 하나를 고르는 정책 | 실제 다림질·접기 시스템의 첫 단계로 사용 |
| ClothPPO | 인용 | 펼치기 | 자기지도 사전학습 + PPO | 없음(시뮬레이션 실험만) |
| Learning to unfold cloth | 인용 | 매달린 천 공중 펼치기 | 시뮬레이션에서 DreamerV2 계열 월드 모델로 학습, 실제 로봇에 바로 전이 | Franka 한 팔 |
| Delehelle 외 | 미인용 | 펼치기 | SoftGym 강화학습, 영상 정책 증류 | Panda 한 팔 |
| Pareyson | 미인용 | 한 변 고정 수건 펼치기 | 시뮬레이션 강화학습 | 한 팔 |
| Shehawy 외 | 미인용 | 구겨진 수건 펼치기, 펼친 수건 접기 | PyBullet 강화학습 | ABB 한 팔 |
| Matas 외 | 미인용 | 접기, 걸기 | PyBullet 강화학습(시연 20개로 시작) | Kinova Mico 한 팔 |
| TTCC | 인용 | 평탄화, 반 접기 | 모방학습(ACT) 두 정책 | OpenManipulator-Y 한 팔 |
| Kadi 박사논문 | 미인용 | 펼치기, 수건 접기 | 시뮬레이션 강화학습 펼치기와 모방학습 수건 접기를 각각 연구 | 실물에서 비교 |
| DRAPER | 미인용 | 펼치기 | 모델 기반 강화학습, 모방학습 두 방법, 사람이 집을 점 선택을 비교 | Panda, UR3e |
| Ma 외 | 미인용 | 펼치기 | 모방학습 + 실물 강화학습 | Denso 6축 두 대 |
| SSFold | 미인용 | 구겨진 상태부터 접기 | 사람 손 영상 모방학습 | UR5 한 팔 |
| De Gusseme 외 | 미인용 | 펼치기, 정렬, 접기 | 모서리 검출만 학습, 동작은 설계 | UR5e 두 대 |

- "펼치기는 강화학습, 접기는 시연"은 문헌이 인정하는 일반론이고, 탁상 sim-to-real 펼치기의 실물 사례도 있다. 3절에서 "이 장비에서는 근거가 없다"고 한 것은 작은 5자유도 팔, 저속, 털기 없음의 조건에 대한 판정이다.
- 같은 실물 조건의 비교(DRAPER)에서는 펼치기도 모방학습이 강화학습보다 많이 성공했다.
- 섞는 방식은 하나가 아니다. 단계마다 다른 학습(Kadi 박사논문), 한 단계 안에서 시연으로 강화학습을 돕기(Matas 외), 모방학습 정책을 실물 강화학습으로 다듬기(Ma 외), 시뮬레이션 없이 모방학습 한 정책(SSFold)이 있다.
- 논의는 자기 제안에 불리한 내용(James 박사논문, UniGarmentManip, SSFold)과 유리한 내용(문헌 고찰, Delehelle 외, Shehawy 외, Ma 외)이 검색 결과에 있었는데도 모두 인용하지 않았다. 그 결과 제안이 실제 문헌 상태보다 확립된 방법처럼 보인다.

## 5. OMX 장비와의 대조

### 5.1. 들어 올리기와 집기

300 × 200 mm 수건을 들어 올리면 긴 변의 두 모서리를 잡을 때 200 mm, 짧은 변의 두 모서리를 잡을 때 300 mm, 한 모서리를 잡을 때 대각선 361 mm만큼 늘어진다. 충돌 방지 패키지의 기구 모델로 손끝의 최고 높이를 계산했다. 관절 범위만 지키고 그리퍼 방향과 자기 충돌은 따지지 않은 상한이다.

| 1번 관절 축에서 손끝까지의 수평 거리 | 150 mm | 200 mm | 250 mm | 300 mm |
|---|---|---|---|---|
| 손끝의 최고 높이 (베이스 바닥 기준) | 456 mm | 431 mm | 396 mm | 347 mm |

- 두 팔이 긴 변의 두 모서리를 하나씩 잡으면(각 베이스의 바로 앞) 수건이 200 mm만 늘어져, 상한 431\~456 mm와의 차이가 커서 수건 전체를 매트에서 띄울 수 있을 것으로 본다. 다만 위 값은 상한이고, 실제로 잡는 그리퍼 각도와 베이스 간섭을 지킨 자세는 계산하지 않았다.
- 한 모서리만 잡고 대각선(361 mm)으로 늘어뜨리는 것은 상한과 차이가 작아 된다고 볼 수 없다. 빠르게 터는 동작은 제외한다.
- 이 절의 거리는 `TODOs.md`의 출발값(팔로워 간격 300 mm, 수건을 베이스 앞 150 mm에 놓음)을 기준으로 했다. 현장에서 값이 정해지면 다시 계산한다.
- 그리퍼를 수직으로 세워 위에서 집을 수 있는 거리는 110\~280 mm다(`PLAN.md` 3.2절, 1번 관절 45°에서는 142 mm부터). 수건(Y 150\~350)의 가까운 쪽(Y 250 안쪽)은 거의 모두 수직으로 집을 수 있지만 Y 280보다 먼 쪽은 어느 팔도 수직으로 집을 수 없다. 펼친 수건 면적으로는 약 58%다(1번 관절 ±45° 안, 가까운 쪽 한계는 표의 두 값을 선형 보간). 먼 쪽은 그리퍼를 60° 이하로 눕혀야 닿는다.
- 그리퍼 방향은 1번 관절로만 바뀐다. 구겨진 수건의 임의 위치·방향 파지점 가운데 상당 부분은 잡을 수 없으므로, 동작 정책의 행동 공간을 팔이 닿는 영역으로 잘라야 한다.

### 5.2. 논의가 든 동작 여섯 가지

| 동작 | OMX 적용 검토 |
|---|---|
| Pick & Place | 가장 현실적인 후보. 베이스 쪽을 보는 가장자리를, `PLAN.md` 2단계에서 확인한 잡는 방법과 진입각 안에서 저속으로 다룬다 |
| Pick & Drag | 짧은 거리로 시험할 후보. 접기를 위해 수건이 끌려가지 않는 마찰이 큰 매트를 고르므로(`PLAN.md` 3.5절, 6절) 끄는 힘이 커진다. 끌린 거리, 미끄러짐, 모터 부하를 잰다 |
| Lift & Release | 두 팔이 긴 변의 두 모서리를 잡고 들어 늘어뜨린 뒤 내려놓는 것은 상한 계산으로는 될 것으로 보인다(5.1절). 실제 자세, 떨어뜨렸을 때 펼쳐지는 정도와 착지 위치는 따로 재야 한다 |
| Stretch | 두 팔이 긴 변의 두 모서리를 잡고 천천히 벌리는 정도. 베이스 간격(300 mm)이 수건 너비와 같아 벌릴 여유가 작다. 힘 센서가 없는 위치 제어라 팽팽해지면 부하가 커진다. 털기는 제외한다 |
| Regrasp | 매트에 내려놓고 다시 잡는 방식부터. 공중에서 다른 팔로 넘기는 것은 손목 좌우 축이 없어 어렵다 |
| Align | 동작이 아니라 목표 상태다. 끌기와 다시 잡기를 한 번 하고 다시 관측하는 규칙으로 구체화한다 |

### 5.3. 깊이 카메라

`PLAN.md` 3.1절의 카메라는 USB RGB 카메라 두 대다. 깊이가 필요하면 RealSense D455를 쓸 수 있다.

| 항목 | D455 공식 사양 |
|---|---|
| 방식 | 능동 적외선 스테레오, 기선 95 mm |
| 깊이 시야각 | 87° × 58° |
| 이상 작동 거리 | 0.6\~6 m |
| 깊이 정확도 | 4 m에서 2% 미만 |

- 위에서 내려다보게 쓰려면 매트에서 0.6 m 이상 떨어뜨려야 한다. `PLAN.md` 3.5절의 위 카메라 자리(수건 중심 위 700\~800 mm)는 이 조건을 만족한다.
- 750 mm 높이에서 화각의 긴 쪽(87°)을 좌우(X)로 두면 앞뒤(Y)로는 수건 중심(Y 250)에서 ±416 mm 안팎(매트 높이에서 Y −166\~666)이 보여 리더 베이스(Y −500)는 화면 밖이다. 리더 팔을 +Y로 끝까지 뻗으면 손끝(Y −165, `PLAN.md` 3.5절)이 매트 높이의 화면 가장자리에 걸친다. 긴 쪽을 앞뒤로 두면 ±712 mm(Y −462\~962)까지 보인다. 이때도 리더 베이스는 화면 밖이지만, 리더 팔이 +Y 쪽으로 뻗으면 일부가 화면에 들 수 있다.
- 0.6\~1.0 m에서의 깊이 정밀도는 공식 수치가 없다. 공식 사양만으로는 몇 mm 두께의 겹이나 잔주름을 가려낸다고 볼 수 없다. TTCC는 D415를 0.7 m에 두고 높이 편차 7 mm, 10\~12 mm, 15 mm를 기준으로 평탄도를 판정했으므로, D455로도 이 정도의 판정이 되는지 `PLAN.md` 2단계에서 실제 수건과 매트로 잰다.
- 지금의 기본 목표(펼친 수건 개기)에는 깊이가 필요하지 않다. 깊이는 펼치기 단계의 상태 판정과 파지 높이 추정에 쓰인다.

### 5.4. 소프트웨어

지금의 경로는 관절 값을 바로 내는 ACT라서 IK가 필요 없다. 동작 단위 정책으로 가려면 카메라 내부·왜곡 보정, 카메라와 각 베이스 사이의 변환, 손끝 오프셋 보정, 5자유도에서 가능한 접근 방향만 남기는 IK, 매트·자기 베이스·상대 팔과의 거리 검사가 새로 필요하다. 명령은 지금처럼 충돌 방지 패키지를 거쳐야 한다.

## 6. 시뮬레이터 후보

시뮬레이션을 쓸 경우를 대비해 팔이 연결된 PC에서 쓸 수 있는 후보를 검토했다. Newton은 GPU가 없는 PC에서, Genesis World는 WSL2와 Windows에서 CPU용 PyTorch로 설치와 실행을 시험했다. Genesis World는 AMD Radeon RX 6700 XT에서 AMD의 TheRock nightly ROCm 빌드로도 시험했다.

### 6.1. Isaac Sim

공식 최소 사양이 RAM 32 GB, VRAM 16 GB다([요구 사양](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html)). 팔이 연결된 PC(RAM 16 GB, GPU 12 GB)는 둘 다 못 미친다.

### 6.2. Newton

[Newton](https://github.com/newton-physics/newton)은 NVIDIA Warp 위에서 도는 오픈소스 물리 엔진이다. Linux Foundation 프로젝트이고 코드는 Apache-2.0이다. MuJoCo Warp를 주 강체 해석기로 품고 있다.

**주요 특성**

| 항목 | 내용 |
|---|---|
| 버전 | 1.0.0(2026-03-10) 이후 매달 마이너 버전이 올라 현재 1.8.0(2026-11-11). 1.9.0rc1이 2026-12-03에 나왔다([PyPI](https://pypi.org/project/newton/)) |
| 설치 | `pip install "newton[examples]"`만으로 단독 실행된다. Isaac Sim이나 Omniverse가 필요 없다([FAQ](https://newton-physics.github.io/newton/1.8.0/faq.html)) |
| GPU | 기본 Warp 휠은 NVIDIA compute capability 7.5 이상과 드라이버 R580 이상이 필요하다. 최소 VRAM은 적혀 있지 않다. CPU 실행도 된다. AMD GPU 가속은 없다([설치](https://newton-physics.github.io/newton/1.8.0/guide/installation.html), [Warp](https://github.com/NVIDIA/warp)) |
| Isaac Lab, Isaac Sim | Isaac Lab 연동은 실험 단계이고, Isaac Sim의 물리 백엔드로 쓰는 것은 개발 중이다([FAQ](https://newton-physics.github.io/newton/1.8.0/faq.html)) |
| 해석기 | 강체: MuJoCo(Warp), Featherstone, Steel, Kamino, XPBD, SemiImplicit. 천: VBD, Style3D. 입자: ImplicitMPM |
| 로봇 불러오기 | URDF, MJCF, USD. `add_urdf(package_dirs=…)`로 `package://` 경로를 푼다 |
| 카메라 | `SensorCamera`가 컬러, 깊이, 법선 영상을 렌더링한다([센서](https://newton-physics.github.io/newton/1.8.0/concepts/sensors.html)) |
| ROS 2 | 연결 기능이 문서와 README에 없다 |

천과 관련된 기능, 예제, 연구는 다음과 같다.

- **천 해석기**: VBD 해석기가 천의 자기 충돌과 마찰을 다룬다. VBD는 실험 단계라 API와 동작이 예고 없이 바뀔 수 있다. 로봇이 다른 해석기에 있으면 로봇 → 천의 한 방향 연결이고, 양방향은 실험 단계의 결합 해석기로 한다([VBD](https://newton-physics.github.io/newton/1.8.0/solvers/vbd.html)).
- **로봇과 천 예제 `cloth_franka`**: Franka 팔이 탁자 위 티셔츠를 갠다. 천은 VBD, 로봇은 Featherstone이고, 정해진 키프레임을 IK로 따라간다. cm 단위로 풀고, 60 fps에 프레임당 10 하위 스텝, 손가락 마찰계수 1.5로 마찰만으로 집는다(천 정점을 손가락에 붙이지 않는다). 로봇 → 천의 한 방향 연결이다.
- **천 관련 연구**: 출판 목록([PUBLICATIONS.md](https://github.com/newton-physics/newton/blob/main/PUBLICATIONS.md))에 SIM1과 Same Action, Different Outcome(4.6절)이 있다. 논의가 검색했으나 인용하지 않은 [ClothDojo](https://arxiv.org/abs/2611.01190)(2026)는 MuJoCo 로봇과 Newton의 Style3D 천 해석기로 양팔 옷 펼치기·접기 궤적을 만들고 모방학습 정책을 평가한다. 실물 로봇 평가는 없다.

**CPU 시험 결과**

GPU가 없는 PC의 CPU(6코어 12스레드 데스크톱 CPU, RAM 15 GB, Ubuntu 24.04)에서 Newton 1.8.0을 시험했다.

| 시험 | 결과 |
|---|---|
| 설치 | 가상환경에 약 2분, 3.3 GB. Warp는 CPU 장치만 잡았다 |
| `cloth_hanging` (VBD, 64 × 32 격자, 60 fps) | 1.73 프레임/초. 실시간의 약 1/35 |
| `cloth_franka` | 0.593 프레임/초. 실시간의 약 1/100. 3,850 프레임짜리 전체 시연이면 약 1시간 50분 |
| OMX-F URDF (upstream `omx_f.urdf`) | 바디 10개, 관절 10개(움직이는 관절 7개: 팔 5, 그리퍼 2)로 불러왔다. 관절 값이 모두 0일 때 각 링크의 위치가 충돌 방지 패키지의 기구 모델과 0.01 mm 안에서 같다 |

OMX-F 단독 시뮬레이션의 결과는 다음과 같다.

- MuJoCo 해석기(CPU)로 1초 분량을 0.28초에 돌렸고 값이 발산하지 않았다. 구동기를 걸지 않아 팔은 중력으로 2번 관절 한계 1.885 rad까지 내려갔다.
- Featherstone 해석기는 중력을 켜면 자기 충돌·접촉을 꺼도 25\~50 스텝 안에 발산했다. 중력을 끄면 발산하지 않았고, 관절마다 회전자 관성(armature) 0.01 kg·m²를 넣으면 중력을 켜도 1초 동안 안정했다. 이때 2번 관절은 2.215 rad까지 내려가 URDF 한계를 넘었다.
- Featherstone의 발산은 URDF에 armature가 없고 링크 질량이 12\~224 g으로 작아서 생기는 문제로 보인다.

**평가**

- **확인한 것**: Isaac Sim 없이 설치되고, OMX-F URDF를 그대로 불러오며, 로봇이 천을 마찰로 집어 개는 예제가 있다. 이 PC 사양 범위에서 GPU로 천과 로봇을 함께 돌릴 수 있는 현실적인 후보다.
- **CPU 실행**: CPU로는 강화학습이나 데이터 생성에 쓸 수 없다. 로봇과 천이 함께 있는 장면이 실시간의 1/100이다.
- **측정하지 않은 것**: 팔이 연결된 PC의 GPU(12 GB)에서의 속도와 메모리, 그 GPU와 드라이버가 요건(compute capability 7.5 이상, R580 이상)을 만족하는지, OMX-F 두 대와 300 × 200 mm 수건과 무른 매트 장면이 12 GB 안에 드는지, 얇은 수건을 손가락 끝으로 집는 동작이 실물과 얼마나 맞는지는 아직 재지 않았다.
- **한계**: Isaac Sim 전체를 대신하지 않는다(물리 엔진과 간단한 뷰어·센서). 천 해석기가 실험 단계이고, 1.0 이후 매달 마이너 버전이 나와 설정 변경을 따라가야 한다. `cloth_franka`는 정해진 키프레임을 따르는 시연이지 강화학습 환경이 아니다. ROS 2 연결 기능은 문서와 README에서 찾지 못했다.
- **쓸 자리**: 기본 목표를 달성한 뒤, `cloth_franka`를 출발점으로 Franka를 나란히 둔 OMX-F 두 대로 바꾸고(로봇 쪽 해석기는 armature를 넣은 Featherstone이나 MuJoCo) 300 × 200 mm 수건과 매트를 놓아 "끌기·집기·들어 늘어뜨리기로 펼칠 수 있는가"와 동작별 도달 범위를 먼저 확인하는 도구로 쓴다. 학습 파이프라인으로 쓸지는 그 결과와 실물 비교를 보고 정한다.

### 6.3. Genesis World

[Genesis World](https://github.com/Genesis-Embodied-AI/genesis-world)(옛 이름 Genesis)는 강체, PBD, FEM, MPM, SPH 해석기와 렌더러를 묶은 오픈소스 시뮬레이션 플랫폼이다. 코드는 Apache-2.0이다.

**주요 특성**

| 항목 | 내용 |
|---|---|
| 버전 | 1.5.0(2026-11-23)([PyPI](https://pypi.org/project/genesis-world/)) |
| 설치 | PyTorch를 먼저 설치하고 `pip install genesis-world`. Python 3.12 이상 3.15 미만 |
| 계산 장치 | CPU, NVIDIA CUDA, AMD ROCm(`gs.amdgpu`), Apple Metal. 커널 컴파일러 Quadrants는 AMD GPU에 ROCm 5.2 이상이 필요하다고 적었다 |
| 천 | PBD 천(`gs.materials.PBD.Cloth`)과 FEM 천(`gs.materials.FEM.Cloth`, IPC 결합기에서 마찰 사용). PBD 천과 강체의 접촉은 마찰을 계산하지 않는다(1.5.0 결합기 소스). PBD 천의 정점을 강체 링크에 붙이는 기능(`fix_particles_to_link`)이 있다 |
| 로봇 불러오기 | URDF, MJCF, USD 등. OMX-F의 끝단 고정 링크(`end_effector_link`)는 앞 링크에 합쳐진다 |

AMD GPU 지원, 로봇과 천 예제, IPC 결합기는 다음과 같다.

- **AMD GPU**: `gs.amdgpu`는 ROCm용 PyTorch가 있어야 한다. AMD의 ROCm 7.2.1 Radeon 지원표에는 Windows와 Linux 모두 RX 9000 계열과 RX 7000 계열(gfx1200·1201·1100·1101)만 있고 RDNA2(RX 6000 계열)는 없다([Windows](https://rocm.docs.amd.com/projects/radeon-ryzen/en/latest/docs/compatibility/compatibilityrad/windows/windows_compatibility.html), [Linux](https://rocm.docs.amd.com/projects/radeon-ryzen/en/latest/docs/compatibility/compatibilityrad/native_linux/native_linux_compatibility.html)). 공식 지원표 밖이지만 AMD의 [TheRock](https://github.com/ROCm/TheRock) nightly 빌드는 RX 6700 XT(gfx1031)용 PyTorch·ROCm 휠을 Linux와 Windows용으로 낸다. Quadrants는 Windows 빌드에서 AMDGPU 백엔드를 빼 두어, `gs.amdgpu`는 Linux(WSL 포함)에서만 쓸 수 있다.
- **로봇과 천 예제 `examples/ipc/ipc_robot_cloth_teleop.py`**: Franka를 키보드로 움직여 FEM 천을 집는다. 손가락 두 개를 IPC와 양방향으로 결합하고 천의 마찰계수는 0.5다.
- **IPC 결합기**: 천의 자기 충돌과 변형체를 쥐는 그리퍼에 쓰라고 안내한다. 필요한 `pyuipc`는 문서상 x86 Linux·Windows의 CPU 또는 NVIDIA GPU를 지원한다([IPC 문서](https://genesis-world.readthedocs.io/en/latest/user_guide/physics/coupling/ipc_coupler.html)). 그러나 1.5.0의 결합기 소스는 IPC 엔진을 `Engine("cuda", …)`로 고정해 두어, CPU 백엔드에서도 NVIDIA GPU가 없으면 장면을 만들 때 멈춘다.

**CPU 시험 결과**

CPU 두 대(6코어 12스레드 데스크톱 CPU, 하나는 WSL2 Ubuntu 24.04, 하나는 Windows 11)에서 Genesis World 1.5.0을 CPU용 PyTorch 2.15.0과 함께 시험했다. 두 번째 PC에는 AMD Radeon RX 6700 XT가 있다. 천은 Genesis 기본 자산 `cloth.obj`(정점 6,400개)를 300 × 200 mm로 줄여 PBD 입자 2,805개(입자 크기 5 mm)로 썼고, 시간 간격 2 ms, 하위 스텝 10이다. Newton 시험과 해석기·시간 간격·천 격자가 달라 속도를 비율로 견주지 않는다.

| 시험 | Linux (WSL2) | Windows |
|---|---|---|
| 설치 | PyTorch 38초, Genesis 102초, 4.2 GB | 같은 방법으로 설치됨 |
| `gs.amdgpu` | 해당 없음 | 실패(아래 참고) |
| 천만 (매트 위로 떨어뜨림) | 실시간의 0.008 | 실시간의 0.011 |
| OMX-F URDF | 자유도 7개로 불러왔다. 관절 값이 모두 0일 때 link1\~link5의 위치가 충돌 방지 패키지의 기구 모델과 같다 | 같음 |
| OMX-F 자세 유지 (PD 제어) | 실시간의 0.80, 안정 | 실시간의 0.72, 안정 |
| OMX-F + 천 | 실시간의 0.007 | 실시간의 0.010 |
| 그리퍼가 천을 마찰로 집기 (IPC) | 실패(아래 참고) | 시험하지 않음 |

- `gs.amdgpu`(Windows)는 "Torch device 'cuda' not available for backend 'gs.amdgpu'"로 실패했다. CPU용 PyTorch였기 때문이다. ROCm PyTorch로 바꾼 결과는 아래 RX 6700 XT 시험에 있다.
- OMX-F URDF는 메시 경로(`package://`)를 절대 경로로 바꾼 사본을 썼다.
- OMX-F + 천 시험은 천 모서리 정점을 link5에 붙이고 2번 관절로 들어 올렸다. 모서리가 0.137 m까지 올라가고 나머지는 매트에 남았다. Windows에서도 결과가 같았다.
- IPC 마찰 집기(Linux)는 장면을 만들 때 "CUDA driver version is insufficient for CUDA runtime version"으로 실패했다.
- WSL2에서는 OMX-F 장면을 만들 때 X 서버 연결 오류로 멈춰, 화면 연결(`DISPLAY`, `WAYLAND_DISPLAY`)을 끄고 실행했다.

**RX 6700 XT 시험 결과 (TheRock)**

RX 6700 XT(12 GB)가 있는 PC에서 AMD TheRock nightly 색인(`https://nightly.repo.amd.com/rocm/whl-next/`)의 `torch[device-gfx1031]`(torch 2.17.0a0+rocm10.3.0a20261203)과 Genesis World 1.5.0으로 다시 시험했다. 천, OMX-F, 시험 스크립트는 CPU 시험과 같다.

- Windows 네이티브: PyTorch는 RX 6700 XT에서 동작했다(4096 행렬곱 fp32 10.58 TFLOP/s). `gs.amdgpu`는 "Arch=[Arch.amdgpu] is not supported"로 실패했다. Quadrants의 Windows 빌드에 AMDGPU 백엔드가 없기 때문이다.
- WSL2(Ubuntu 24.04): `gs.amdgpu`가 "Running on [AMD Radeon RX 6700 XT] with backend gs.amdgpu"로 초기화됐다. GPU 연결은 TheRock 휠에 든 WSL용 라이브러리(`librocdxg`)가 처리해 별도 패키지가 필요 없었다.

WSL2에서 필요했던 우회는 세 가지다. 모두 사용자 폴더 안에서 했고 시스템은 바꾸지 않았다.

1. 장치 선택: HIP 장치 0번이 CPU 내장 그래픽이라 `HIP_VISIBLE_DEVICES=1`로 RX 6700 XT를 고른다.
2. HIP 라이브러리: Quadrants는 `libamdhip64.so`를 찾는데 휠에는 `libamdhip64.so.7`만 있어, 심볼릭 링크를 만들고 `LD_LIBRARY_PATH`에 넣는다.
3. 커널 생성 도구: `ld.lld`가 필요해 같은 색인의 `rocm[libraries,devel,device-gfx1031]`를 설치하고 `rocm-sdk init` 뒤 `ROCM_PATH`와 `PATH`를 지정한다.

| 시험 | RX 6700 XT (WSL2) | CPU |
|---|---|---|
| 천만 (매트 위로 떨어뜨림) | 실시간의 0.088 | 실시간의 0.008\~0.011 |
| OMX-F 자세 유지 (PD 제어) | 실시간의 0.19 | 실시간의 0.72\~0.80 |
| OMX-F + 천 (정점 고정) | 실시간의 0.060 | 실시간의 0.007\~0.010 |
| 강체 상자 128 env × 1000 step | 103,798 env-step/s | 186,637 env-step/s |

- CPU 열은 위의 CPU 시험 값이고, 강체 상자만 같은 PC의 CPU 백엔드로 쟀다.
- 결과 값은 CPU와 같다. 관절 값이 모두 0일 때 link5 위치는 (0.22095, 0, 0.21065)로 충돌 방지 패키지의 기구 모델과 같고, 천 모서리는 0.137 m까지 올라갔다.
- 첫 실행은 커널 컴파일로 장면 준비가 길고(천 18초, OMX-F 46초, 강체 128 env 62초), 두 번째부터는 캐시로 짧아진다(천 7.9초).

**평가**

- **확인한 것**: Linux와 Windows 모두 설치되고 OMX-F를 불러온다. CPU에서 로봇만 있는 장면은 실시간에 가깝고, PBD 천은 실시간의 1/100 안팎이다.
- **천 집기**: 천을 정점 고정으로 붙이는 방식은 CPU와 RX 6700 XT에서 되지만, 집기 실패를 감춘다. PBD 천과 강체의 접촉에는 마찰이 없고, 그리퍼가 천을 마찰로 집는 경로(IPC)는 1.5.0에서 NVIDIA GPU가 있어야 한다.
- **AMD GPU**: RX 6000 계열은 AMD 공식 지원표에는 없지만, RX 6700 XT(gfx1031)에서는 TheRock nightly와 WSL로 `gs.amdgpu`가 돈다. 천만 있는 장면은 CPU보다 약 8\~11배 빠르고(실시간의 약 1/11), OMX-F와 천을 함께 둔 장면은 약 6\~9배 빠르다(실시간의 약 1/17). 로봇만 있는 장면과 작은 강체 장면은 CPU보다 느리다. nightly(알파) 빌드와 우회 세 가지에 기대므로 버전이 바뀌면 다시 확인해야 한다. Windows 네이티브에서는 쓸 수 없다.

### 6.4. 기타 후보

MuJoCo는 Newton 안에 MuJoCo Warp 해석기로 들어 있어 따로 고르지 않아도 같은 장면에서 비교할 수 있다. FlingBot, Cloth Funnels, ClothPPO는 NVIDIA FleX 기반의 PyFleX/SoftGym 위에 만든 시뮬레이터를 썼다. 여기에 OMX 모델을 올리는 비용은 확인하지 않았다.

### 6.5. 시뮬레이터 비교

| 항목 | Newton 1.8.0 | Genesis World 1.5.0 |
|---|---|---|
| 설치 | `pip install "newton[examples]"`, Isaac Sim 불필요 | PyTorch를 먼저 설치하고 `pip install genesis-world` |
| GPU 가속 | 기본 Warp 휠 기준 NVIDIA compute capability 7.5 이상, 드라이버 R580 이상. AMD GPU 가속 없음 | NVIDIA CUDA, AMD ROCm(ROCm용 PyTorch 필요, Quadrants 문서 기준 ROCm 5.2 이상), Apple Metal. ROCm 7.2.1 Radeon 지원표에 RX 6000 계열 없음 |
| RX 6700 XT에서 GPU 실행 | 안 됨(AMD GPU 가속 없음) | WSL2에서 TheRock nightly와 우회 세 가지로 됨. Windows 네이티브는 안 됨 |
| 천 해석기 | VBD(실험 단계), Style3D | PBD 천(강체와의 접촉에 마찰 없음), FEM 천(IPC 결합기에서 마찰 사용) |
| 그리퍼가 천을 마찰로 집기 | `cloth_franka` 예제, CPU에서 실행함 | IPC 경로, 1.5.0에서 NVIDIA GPU 필요. CPU와 RX 6700 XT에서 확인한 것은 PBD 천 정점의 링크 고정 |
| OMX-F URDF | 그대로 불러옴. 관절 값이 모두 0일 때 각 링크 위치가 기구 모델과 0.01 mm 안에서 같음 | `package://` 경로를 바꾼 사본으로 불러옴. 관절 값이 모두 0일 때 link1\~link5 위치가 기구 모델과 같음 |
| OMX-F 단독 (CPU) | MuJoCo는 구동기 없이 1초 동안 발산 없음. Featherstone은 중력을 켜면 25\~50 스텝 안에 발산하고 끄면 발산 없음. 관절마다 armature 0.01 kg·m²를 넣으면 중력을 켜도 1초 동안 안정했으나 2번 관절이 URDF 한계를 넘음 | PD 제어 자세 유지에서 안정 |

로봇이 천을 마찰로 집는 시뮬레이션은 Newton 쪽이 바로 쓸 수 있는 예제(`cloth_franka`)가 있고 CPU에서도 돈다. RX 6700 XT에서 GPU로 돌릴 수 있는 것은 Genesis World뿐이지만 정점 고정 장면까지다. Genesis World의 마찰 집기는 NVIDIA GPU에서 IPC 경로를 시험한 뒤 다시 견준다.

## 7. 권고

### 7.1. 기본 목표 범위

- `PLAN.md`의 기본 목표와 보류 결정을 그대로 둔다. 시뮬레이터, 동작 단위 정책, 깊이 카메라를 기본 목표의 전제로 넣지 않는다.
- `PLAN.md` 4단계에서 남기기로 한 평가 영상과 접기별 결과는 나중의 상태 판정기와 연결 조건을 정할 자료가 된다.

### 7.2. 기본 목표 달성 뒤

1. 도전 목표(흩뜨린 시작)로 접기 정책이 받아 주는 위치·각도 범위를 잰다. 이것이 정렬의 목표가 된다.
2. 정렬은 싼 방법부터 비교한다: 위 카메라 마스크로 모서리를 찾아 끄는 규칙 → TTCC처럼 실제 시연으로 학습한 펼치기 정책과 깊이 기반 상태 판정(D455) → 시뮬레이션.
   - 첫 비교는 접기 ACT를 그대로 두고, 같은 시작 배치(위치·각도가 조금 어긋난 펼친 수건)에서 그대로 접기, 규칙으로 한 번 정렬한 뒤 접기, 보정 시연을 더한 ACT를 견준다.
   - 전환 직전의 모서리 오차, 집기 실패와 여러 겹 집기, 전환 뒤의 접기 성공과 처음부터의 성공, 시연·재설정 시간과 GPU 시간을 함께 기록한다.
3. 시뮬레이션은 Newton으로 OMX-F 두 대와 수건 장면을 만들어 GPU에서 속도와 메모리를 먼저 재고, 실물의 저속 끌기·집기를 재현하는지 비교한 뒤 들어간다.

### 7.3. 구겨진 시작을 다시 다룰 때 먼저 정할 것

- 깊이 카메라(D455)를 매트에서 0.6 m 이상 높이에 두고, 평탄도 판정 기준을 실제로 잰다.
- 수건의 먼 쪽은 수직으로 집을 수 없다(5.1절). 구겨진 수건이 그쪽으로 놓이면 눕혀 집기나 끌어오기가 먼저 필요하다.
- 매트 마찰을 정한다. 접기에는 수건이 끌려가지 않는 매트가 낫고 끌기에는 불리하다.
- 시뮬레이션 강화학습보다 먼저 견줄 대안은 사람 시연만으로 구겨진 상태부터 접기까지 한 정책으로 학습하는 방법(SSFold, 4.4절)이다.

## 8. 확인하지 못한 사항

| 영역 | 확인하지 못한 사항 | 관련 절 |
|---|---|---|
| 시뮬레이터 | 팔이 연결된 PC의 GPU에서 Newton 실행, 드라이버 버전, 천과 로봇 장면의 메모리 사용량 | 6.2절 |
| 시뮬레이터 | NVIDIA GPU에서 Genesis World의 IPC 결합기로 그리퍼가 천을 집는 동작과 그 속도 | 6.3절 |
| 시뮬레이터 | RX 6700 XT에서 OMX-F 두 대와 수건, 매트를 함께 둔 장면의 속도와 메모리 | 6.3절 |
| 실물 장비 | OMX 그리퍼로 300 × 200 mm 수건을 집고, 끌고, 들어 늘어뜨리는 동작의 실제 성공률, 끌릴 때의 부하와 미끄러짐 | 5.1절, 5.2절 |
| 실물 장비 | D455로 매트 위 수건의 높이 편차를 얼마나 정확히 재는지 | 5.3절 |
| 비용 | 이 장비에서 텔레옵 시연·재설정 시간과 시뮬레이션 구축·학습 시간의 비교 | 3절, 7.2절 |
| 논의가 인용하지 않은 연구 | Shehawy 외(2023)의 ABB 팔 세부 기종(초록에는 ABB 로봇으로만 나온다)과 실물 성공률 | 4.3절 |
| 논의가 인용하지 않은 연구 | Kadi 박사논문이 펼치기 정책과 접기 정책을 한 흐름으로 이었는지 | 4.4절 |

## 9. 참고 자료

- 영상 기반 정책 학습 (4.1절): [Video2Policy](https://arxiv.org/abs/2502.09886) · [Human2Sim2Robot](https://arxiv.org/abs/2504.12609) · [VideoMimic](https://arxiv.org/abs/2505.03729) · [Video2Sim2Real](https://arxiv.org/abs/2606.08828) · [Real2Sem2Real](https://arxiv.org/abs/2610.28880) · [GraphMimic](https://openaccess.thecvf.com/content/CVPR2025/papers/Chen_GraphMimic_Graph-to-Graphs_Generative_Modeling_from_Videos_for_Policy_Learning_CVPR_2025_paper.pdf) · [X-Sim](https://arxiv.org/abs/2505.07096)
- 천 조작 문헌 고찰 (4.2절): [Frontiers in Robotics and AI 2026](https://doi.org/10.3389/frobt.2026.1752914)
- 시뮬레이션에서 학습한 천 조작 (4.3절): [FlingBot](https://arxiv.org/abs/2105.03655) · [Cloth Funnels](https://arxiv.org/abs/2210.09347) · [ClothPPO](https://arxiv.org/abs/2405.04549) · [Learning to unfold cloth](https://arxiv.org/abs/2602.16675) · [Delehelle 외](https://arxiv.org/abs/2601.21713) · [Pareyson](https://www.politesi.polimi.it/handle/10589/175570) · [Shehawy 외](https://doi.org/10.1016/j.robot.2023.104506) · [Matas 외](https://arxiv.org/abs/1806.07851) · [James 박사논문](https://www.doc.ic.ac.uk/~ajd/Publications/James-S-2021-PhD-Thesis.pdf)
- 시연 기반 학습과 혼합 사례 (4.4절): [TTCC](https://doi.org/10.7746/jkros.2026.21.1.087) · [Kadi 박사논문](https://research-repository.st-andrews.ac.uk/handle/10023/32979) · [DRAPER](https://arxiv.org/abs/2409.15159) · [Ma 외](https://doi.org/10.3390/machines13100923) · [SSFold](https://arxiv.org/abs/2411.02608)
- 펼치기·정렬과 접기의 연결 (4.5절): [UniGarmentManip](https://openaccess.thecvf.com/content/CVPR2024/papers/Wu_UniGarmentManip_A_Unified_Framework_for_Category-Level_Garment_Manipulation_via_Dense_CVPR_2024_paper.pdf) · [De Gusseme 외](https://doi.org/10.1177/17298806251322582)
- 시뮬레이션 데이터와 천 시뮬레이터 (4.6절, 6.2절): [SIM1](https://arxiv.org/abs/2604.08544) · [Same Action, Different Outcome](https://arxiv.org/abs/2610.10801) · [ClothDojo](https://arxiv.org/abs/2611.01190)
- Newton: [GitHub](https://github.com/newton-physics/newton) · [문서 1.8.0](https://newton-physics.github.io/newton/1.8.0/) · [VBD 해석기](https://newton-physics.github.io/newton/1.8.0/solvers/vbd.html) · [PyPI](https://pypi.org/project/newton/)
- Genesis World: [GitHub](https://github.com/Genesis-Embodied-AI/genesis-world) · [IPC 결합기](https://genesis-world.readthedocs.io/en/latest/user_guide/physics/coupling/ipc_coupler.html) · [PyPI](https://pypi.org/project/genesis-world/) · [Quadrants](https://github.com/Genesis-Embodied-AI/quadrants) · [TheRock](https://github.com/ROCm/TheRock)
- OMX-F URDF: [ROBOTIS-GIT/open_manipulator](https://github.com/ROBOTIS-GIT/open_manipulator) `open_manipulator_description/urdf/omx_f/omx_f.urdf`
- RealSense D450 계열: [제품 페이지](https://www.realsenseai.com/product-family/450-series/)
- 수건 정규화 조사: [Deformable Object Canonicalization 연구 및 솔루션 조사](towel-canonicalization-survey-2026-12-03.md)
