# Deformable Object Canonicalization 연구 및 솔루션 조사

**양팔 OMX 로봇을 이용한 수건 개기 중심**  
2026.12.03

## 1. 연구 목적

수건 개기 작업에서 Deformable Object Canonicalization을 적용하는 목적은 **수건의 초기 위치, 방향, 구김, 접힘 상태가 달라지더라도 로봇이 일관된 조작을 수행할 수 있도록 하는 것**이다.

일반적인 모방학습에서는 이러한 초기 상태의 다양성을 시연 데이터에 포함하여 학습해야 한다. Canonicalization을 도입하면 일부 변동성을 별도의 인식·정규화 과정에서 처리하고, 모방학습 모델은 실제 조작에 집중하도록 구성할 수 있다.

수건은 일반 의류와 달리 소매나 목둘레가 없는 단순한 직사각형의 변형체이므로 범용 변형체 모델보다 단순한 방식으로 접근할 수 있다.

## 2. 수건의 Canonicalization 방법

| 구분 | 개념 | 수건 개기 적용 |
|---|---|---|
| Pose Canonicalization | 위치, 회전 방향, 크기 정규화 | 작업대 어디에 놓여 있든 수건 기준 좌표계에서 접기 동작 정의 |
| Deformation Canonicalization | 변형된 표면의 각 지점을 기준 형상의 좌표에 대응 | 구김이나 접힘과 관계없이 모서리 및 접기 선 식별 |
| Physical Canonicalization | 실제 조작으로 물체를 일정한 기준 상태로 전환 | 구겨진 수건을 펼치고 정렬하여 접기 정책의 초기 상태 표준화 |

세 가지 방법을 결합할 수 있다. 수건 개기에서는 Physical Canonicalization과 Pose Canonicalization만으로도 상당한 효과를 기대할 수 있으며, 복잡하게 접힌 상태까지 처리하려면 Deformation Canonicalization이 중요해진다.

## 3. 주요 연구 및 공개 솔루션

### 3.1. Canonicalization 및 대응점 추정

#### ClothDojo (2026, 프리프린트)

- 의류의 Canonical Mesh 좌표를 NOCS(Normalized Object Coordinate Space) Texture로 표현한다.
- 시뮬레이션에서 NOCS를 활용하는 Teacher Policy로 양팔 로봇의 펼치기·접기 데이터를 생성하고 일반 RGB 기반 정책 학습에 활용한다.
- 양팔 로봇의 천 조작 데이터 생성 및 벤치마크를 다룬다.
- [프로젝트](https://clothdojo.github.io/) · [논문](https://arxiv.org/abs/2611.01190)

#### Learning Dense Visual Correspondences in Simulation to Smooth and Fold Real Fabrics (ICRA 2021)

- 천의 변형 전후 대응점을 학습하고, 단 한 번의 시연을 다른 초기 상태의 천에 적용하는 One-shot Imitation Learning을 구현했다.
- 두 종류의 실제 로봇 시스템에서 10가지 천 조작 작업에 대해 평균 80.3%의 성공률을 기록했다.
- 수건의 표면 대응점 추정과 시연 데이터 일반화에 직접적으로 관련된다.
- [프로젝트](https://sites.google.com/view/fabric-descriptors) · [논문](https://arxiv.org/abs/2003.12698)

#### GarmentNets (ICCV 2021)

- 부분적으로 관측된 Point Cloud에서 표면의 Canonical Coordinate를 추정하고, 가려진 부분을 포함한 전체 Mesh를 복원한다.
- 수건 전용으로 개발된 것은 아니지만 NOCS 예측 네트워크 설계에 참고할 수 있다.
- [GitHub](https://github.com/real-stanford/garmentnets) · [논문](https://arxiv.org/abs/2104.05177)

#### CloSE — Cloth State Representation

- 천의 상태를 의미론적으로 표현하고 접기 선을 추정하는 연구다.
- 전체 3D Mesh를 복원하기보다는 조작에 필요한 상태를 구조적으로 표현하는 접근이다.
- [프로젝트](https://close-representation.github.io/)

### 3.2. 수건 인식 및 파지점 추정

#### CeDiRNet-3DoF (IEEE RA-L 2024)

- 수건의 모서리와 파지 방향을 추정하는 수건 특화 딥러닝 모델이다.
- RGB 및 RGB-D 입력을 지원하며, 실제 수건 이미지로 학습한 사전학습 모델이 공개되어 있다.
- ICRA 2023 Cloth Manipulation and Perception Challenge의 인식 부문에서 1위, ICRA 2024 Cloth Competition에서 2위를 기록했다. 2024년 기록의 출처는 공식 저장소다.
- [GitHub 및 모델 다운로드](https://github.com/vicoslab/CeDiRNet-3DoF) · [논문](https://arxiv.org/abs/2408.14456)

#### ViCoS Towel Dataset

- CeDiRNet 개발 과정에서 구축한 수건 전용 데이터셋이다.
- 실제 RGB-D 이미지 8,000장과 MuJoCo 기반 합성 이미지 12,000장 이상을 제공한다.
- 10종의 수건, 다양한 구김 상태, 배경 및 조명 조건을 포함한다.
- [데이터셋 다운로드](https://vicos.si/resources/vicos-towel-dataset/)

**CeDiRNet 공개 모델 성능 비교 — F1@20px**

| 모델 | 입력 | F1 |
|---|---|---:|
| CeDiRNet ConvNeXt-L | RGB-D | 81.4% |
| CeDiRNet ConvNeXt-B | RGB-D | 80.8% |
| CeDiRNet ConvNeXt-L | RGB | 78.4% |
| DINO ConvNeXt-B | RGB | 72.7% |
| Mask R-CNN | RGB | 68.3% |
| YOLOv7x | RGB | 48.3% |

출처: [CeDiRNet-3DoF 공식 저장소](https://github.com/vicoslab/CeDiRNet-3DoF). F1@20px는 전체 접기 성공률이 아닌 파지점 검출 지표다.

CeDiRNet은 엄밀히 말하면 Canonicalization 모델은 아니다. 검출된 모서리가 원래 수건의 어느 모서리인지를 지속적으로 식별하는 기능은 별도로 구현해야 한다. 하지만 수건 개기를 위한 인식 모듈로는 활용도가 높다.

### 3.3. 실제 펼치기 및 접기 정책

#### Cloth Funnels (ICRA 2023)

- 임의의 상태에 놓인 천을 지정된 형상과 위치로 정렬하는 Physical Canonicalization 연구다.
- 펼치기와 정렬을 동시에 고려하며 이후 접기 작업의 초기 상태를 표준화한다.
- [프로젝트](https://clothfunnels.cs.columbia.edu/) · [GitHub](https://github.com/columbia-ai-robotics/cloth-funnels)

#### SpeedFolding (IROS 2022)

- 양팔 로봇이 구겨진 천을 펼친 뒤 지정된 접기 선에 따라 개는 시스템이다.
- 조작을 여러 Primitive로 분리하는 방식으로 양팔 수건 개기 시스템의 구조 설계에 유용하다.
- 공개 코드는 원 연구의 하드웨어에 맞춘 참조 구현이므로 그대로 실행하기보다 구조를 참고한다.
- [프로젝트](https://pantor.github.io/speedfolding/) · [GitHub](https://github.com/pantor/speedfolding)

#### FabricFlowNet (CoRL 2021)

- 현재 천의 상태와 목표 상태 사이의 Flow를 예측하고 이를 바탕으로 양팔 로봇의 조작 위치를 결정한다.
- 미리 정해진 하나의 접기 동작이 아니라 다양한 목표 형상으로 접는 데 적합하다.
- [GitHub](https://github.com/thomasweng15/FabricFlowNet)

#### BiFold (ICRA 2025)

- 자연어로 주어진 접기 명령을 양팔 로봇의 조작 동작으로 변환한다.
- 자연어와 양팔 접기 동작이 연결된 데이터셋을 구축했다.
- 가로로 접기, 세로로 접기 등 다양한 사용자 명령으로 확장할 경우 유용하다.
- [GitHub](https://github.com/Barbany/bifold) · [연구 소개](https://www.iri.upc.edu/publications/show/3029)

#### JA-TN (CoRL 2024, 논문집 2025)

- TransporterNet을 기반으로 구겨진 수건의 펼치기 및 접기 동작을 추론한다.
- 접기 동작이 실패한 상태에서도 다시 적절한 조작을 수행하는 문제를 다룬다.
- [논문](https://proceedings.mlr.press/v270/kadi25a.html)

### 3.4. 모방학습과 상태 인식의 결합 — 국내 연구

#### 장기 수건 접기 작업을 위한 모방학습에서 조정 가능한 종료 조건 분류 모델 (Tunable Terminal Condition Classification, 광운대학교, 2026.02)

- 외부 RGB-D 카메라로 수건의 상태를 정량적으로 평가하고, 수건을 계속 펼칠 것인지 접기 단계로 넘어갈 것인지 판단한다.
- 모방학습 정책을 하나의 모델로 통합하기보다 펼치기와 접기 정책을 분리하고 시각적 상태 인식을 통해 전환하는 방식이다.
- [한국로봇학회 논문](https://jkros.org/_common/do.php?a=full&aidx=48724&bidx=4378) · [DOI](https://doi.org/10.7746/jkros.2026.21.1.087)

## 4. 솔루션 종합 비교

| 기술 | 주요 기능 | 공개 코드·자원 | OMX 적용 우선순위 |
|---|---|---|---|
| CeDiRNet-3DoF | 모서리·파지 방향 추정 | 코드·가중치·데이터 | 매우 높음 |
| Fabric Descriptors | 변형 전후 대응점 추정 | 논문·프로젝트 | 매우 높음 |
| ClothDojo | NOCS 기반 양팔 조작 학습 | 프로젝트·벤치마크 | 높음 |
| Cloth Funnels | 펼치기·정렬 | 코드 | 높음 |
| SpeedFolding | 양팔 펼치기·접기 | 코드·데이터 | 높음 |
| TTCC | 펼치기·접기 정책 전환 | 논문 | 높음 |
| FabricFlowNet | 목표 형상 기반 양팔 조작 | 코드 | 중간 |
| JA-TN | 접기 실패 복구 | 논문 | 중간 |
| BiFold | 자연어 기반 접기 | 코드 | 중간 |
| GarmentNets | 전체 변형 Mesh 복원 | 코드 | 낮음 |

우선순위는 소형 양팔 로봇을 활용한 수건 개기 프로젝트를 기준으로 평가했다. 범용 의류 조작으로 확장할 경우 GarmentNets와 ClothDojo의 우선순위가 높아진다.

## 5. 수건의 Canonical Coordinate 설계

수건은 본질적으로 2차원 표면이 3차원 공간에서 변형되는 물체다. 따라서 3차원 NOCS보다 **2차원 UV Coordinate**를 사용하는 것이 효율적이다.

### 5.1. 수학적 표현

펼쳐진 수건의 기준 좌표를 다음과 같이 정의한다.

$$
(u,v)\in[0,1]^2
$$

수건의 변형 상태는 각 UV 좌표에 대응하는 실제 공간상의 위치로 표현한다.

$$
P_t(u,v)=(x,y,z)
$$

여기서 $t$는 관측 시점이다.

| 수건의 특징점 | Canonical Coordinate |
|---|---|
| 모서리 A | (0, 0) |
| 모서리 B | (1, 0) |
| 모서리 C | (1, 1) |
| 모서리 D | (0, 1) |
| 중심점 | (0.5, 0.5) |
| 가로 접기 선 | v = 0.5 |
| 세로 접기 선 | u = 0.5 |

```text
A (0,0) ┌──────────┬──────────┐ B (1,0)
        │          │          │
        │          │          │
        ├──────────┼──────────┤ v=0.5
        │          │          │
        │          │          │
D (0,1) └──────────┴──────────┘ C (1,1)
                   u=0.5
```

첫 번째 접기는 A를 B로, D를 C로 이동시키는 동작으로 정의할 수 있다. 첫 번째 접기 후에는 두 개 층, 두 번째 접기 후에는 네 개 층이 중첩된다. 접힌 상태에서도 각 물리적 표면 지점의 고유 UV 좌표는 유지된다.

### 5.2. 대칭성과 자기 가림

무늬가 없는 직사각형 수건에서는 서로 대칭인 모서리의 고유 정체성을 영상만으로 구별하기 어렵다. 정사각형 수건은 더욱 어렵다.

- 수건의 대칭성을 인정하고 여러 정규 좌표 해를 허용한다.
- 수건의 라벨이나 봉제선으로 방향을 식별한다.
- 이전 프레임의 모서리 위치를 이용해 연속 추적한다.
- 초기 실험에서는 모서리별 색상 마커를 사용한다.

접힌 수건의 가려진 표면을 단일 RGB-D 영상으로 완전히 복원하는 것은 일반적으로 불가능하다. 이전 상태와 로봇의 조작 이력을 함께 이용해야 한다.

## 6. Canonicalization 구현 방법 비교

### 방법 A — 전통적인 영상처리

OpenCV의 Contour, PCA, minAreaRect, Perspective Transform 등을 이용하여 펼쳐진 수건의 위치·방향·모서리를 추정한다. 학습 데이터가 필요하지 않지만 심하게 구겨진 상태에는 취약하다.

### 방법 B — Sparse Canonicalization

CeDiRNet이나 Keypoint Detection 모델을 이용해 모서리, 변의 중점 등 필요한 특징점만 추정한다. 전체 표면을 복원하지 않아도 접기 작업을 수행할 수 있는 실용적인 접근이다. 모서리의 정규 좌표 식별은 별도로 처리한다.

### 방법 C — Dense Canonicalization

수건의 모든 가시 픽셀에 대응하는 UV 좌표를 딥러닝으로 추정한다. 구겨진 상태에서도 특정 지점을 찾을 수 있으며 수건 이외의 변형체로 확장하기 좋다.

### 방법 D — Full Mesh Reconstruction

가려진 부분까지 포함하여 수건의 전체 3D Mesh를 추정한다. 물리 시뮬레이션 및 미래 변형 예측과 결합할 수 있지만 구현 난이도가 가장 높다.

| 비교 항목 | A: 영상처리 | B: Sparse | C: Dense | D: Full Mesh |
|---|---|---|---|---|
| 구현 난이도 | 낮음 | 중간 | 높음 | 매우 높음 |
| 사전학습 모델 활용 | 불필요 | 가능 | 제한적 | 제한적 |
| 구김 대응 | 낮음 | 중간 | 높음 | 높음 |
| 연산 부담 | 낮음 | 낮음\~중간 | 중간 | 높음 |
| 수건 개기 적합성 | 높음 | 매우 높음 | 매우 높음 | 중간 |
| 연구 확장성 | 낮음 | 중간 | 매우 높음 | 매우 높음 |

단순히 수건 개기를 성공시키는 것이 목적이라면 방법 A와 B로 충분할 수 있다. **Canonicalization 자체를 연구 주제로 삼는다면 방법 C가 가장 적합하다.**

## 7. Dense Canonicalization 모델 직접 개발

### 7.1. 신경망 구조

수건은 표준 형상이 직사각형으로 정해져 있기 때문에 GarmentNets 수준의 복잡한 모델 대신 U-Net 등의 Encoder-Decoder 구조를 활용한 Pixel-wise Regression 모델을 적용할 수 있다.

```mermaid
flowchart TD
    A[RGB Image] --> C[Encoder: ResNet / ConvNeXt]
    B[Depth Image] --> C
    C --> D[Decoder: U-Net]
    D --> E[U Map]
    D --> F[V Map]
    D --> G[Mask]
```

출력은 각 이미지 픽셀에 대응하는 표면 UV 좌표 및 수건 영역이다. Depth 정보를 이용하면 추정된 UV 좌표에 대응하는 실제 3D 위치를 계산할 수 있다.

### 7.2. 학습 데이터 생성

실제 구겨진 수건에 대해 모든 픽셀의 UV 좌표를 직접 라벨링하기 어렵기 때문에 시뮬레이션을 활용한다. 동일한 수건 Mesh와 카메라 위치에서 일반 RGB 영상, Depth 영상, UV 좌표 영상을 생성하면 자동으로 학습 데이터셋을 구축할 수 있다.

| 시뮬레이션 도구 | 활용 목적 | 링크 |
|---|---|---|
| Blender Cloth | 천 영상과 정답(천 정점의 픽셀 좌표, 분할 마스크) 렌더링. UV 정답은 코드를 고쳐 추가한다 | [cloth-rendering](https://github.com/priyasundaresan/cloth-rendering) |
| MuJoCo | 천의 물리 시뮬레이션 | [공식 문서](https://mujoco.readthedocs.io/en/stable/modeling.html) |
| SoftGym | 천 조작 정책 학습 | [GitHub](https://github.com/Xingyu-Lin/softgym) |
| ClothDojo | NOCS 기반 양팔 조작 데이터 생성 | [프로젝트](https://clothdojo.github.io/) |

ClothDojo는 시뮬레이션에서 정확한 NOCS 정보를 사용하는 Teacher Policy로 조작 데이터를 생성하고 이를 일반 RGB 기반 정책 학습에 활용한다. 실제 카메라 영상에서 NOCS를 직접 추론하는 모델과는 구분된다.

## 8. OMX 양팔 로봇 시스템 구성

```mermaid
flowchart TD
    A[RealSense D455: RGB-D] --> B[Segmentation]
    A --> C[Canonicalization: UV Map / Keypoints]
    B --> D[State Estimation]
    C --> D
    D --> E[Task State Machine]
    E --> F[Imitation Learning Policy: ACT / Diffusion Policy]
    F --> G[OMX Left]
    F --> H[OMX Right]
    G --> A
    H --> A
```

State Estimation 모듈은 모서리의 3D 위치, 펼침 정도, 현재 접기 단계를 추정한다. Task State Machine은 `Flatten → Align → Fold 1 → Fold 2 → Verify` 순서로 정책을 전환한다. 각 조작 단계 이후 수건 상태를 재평가하는 ROS 2 기반 폐루프 구조로 구성한다.

### 8.1. OMX의 하드웨어 제약

OMX-F의 공식 제원상 최대 도달거리는 약 400mm이며, 일반 작업 범위의 가반하중은 250g, 최대 도달거리에서의 가반하중은 100g이다.

따라서 대형 수건을 빠르게 흔들어 펼치는 FlingBot 방식보다 작업대 위에서 천천히 들어 올리고 이동하는 Quasi-static Pick-and-Place 방식이 적합하다.

| 항목 | 초기 실험 권장 조건 |
|---|---|
| 수건 크기 | 200 × 300mm 내외 |
| 수건 재질 | 얇고 가벼운 면 소재 |
| 색상 | 작업대와 대비되는 단색 |
| 작업대 | 무광 단색 표면 |
| 카메라 | D455 상부 고정 |
| 접기 방식 | 반으로 접기 2회 |
| 로봇 동작 | 양팔 동시 파지 및 이동 |
| 초기 상태 | 펼쳐진 상태부터 점진적으로 구김 추가 |

## 9. 모방학습 비교 실험 설계

Canonicalization을 적용했을 때 모방학습의 일반화 성능과 데이터 효율이 실제로 개선되는지를 검증한다.

| 실험군 | 정책 입력 |
|---|---|
| Baseline | RGB + 로봇 관절 상태 |
| Experimental A | RGB-D + 로봇 관절 상태 |
| Experimental B | RGB-D + 정규화된 Keypoints + 로봇 관절 상태 |
| Experimental C | RGB-D + Dense UV Map + 로봇 관절 상태 |

동일한 ACT 정책 구조와 동일한 시연 데이터셋을 사용하되 입력 표현을 변경하여 성능을 비교한다.

### 9.1. 시연 데이터 다양성 설계

| 변수 | 변화 범위 예시 |
|---|---|
| 수건 위치 | 기준점에서 ±50mm |
| 수건 회전 | ±45° |
| 구김 정도 | 없음 / 약함 / 중간 |
| 수건 종류 | 동일 규격에서 색상·재질 변경 |
| 시연 개수 | 20 / 50 / 100 / 200회 비교 |

Canonicalization을 적용했을 때 적은 시연 횟수로도 동일한 성공률을 달성하거나 학습하지 않은 초기 상태에 더 잘 대응하는지를 평가한다.

### 9.2. 평가 지표

| 지표 | 측정 방법 |
|---|---|
| 접기 성공률 | 목표 상태 달성 횟수 / 전체 시도 |
| 펼침 정도 | 수건 투영 면적 / 완전히 펼친 면적 |
| 모서리 정렬 오차 | 접기 후 대응 모서리 간 거리 |
| 목표 형상 일치도 | 목표 Mask와 결과 Mask의 IoU |
| 데이터 효율 | 동일 성공률 달성에 필요한 시연 횟수 |
| 일반화 성능 | 미학습 위치·방향·구김에서의 성공률 |
| 실패 복구율 | 중간 실패 이후 작업 완료 비율 |

표준화된 평가 방법은 [Cloth Manipulation Benchmarks](https://ral-si.github.io/cloth-benchmark/)의 수건 접기 항목을 참고한다.

## 10. 개발 단계

| 단계 | 목표 | 주요 작업 |
|---|---|---|
| Phase 1 | 기본 모방학습 구현 | 양팔 OMX를 이용해 펼쳐진 수건을 두 번 접는 ACT 모델 구축 및 Baseline 확보 |
| Phase 2 | Pose Canonicalization | OpenCV 기반 위치·방향 정규화, 수건 기준 좌표계와 작업대 좌표계 사이의 동작 좌표 변환 |
| Phase 3 | Sparse Canonicalization | CeDiRNet-3DoF 사전학습 모델 도입, 모서리 및 3D 위치를 모방학습 입력에 추가 |
| Phase 4 | Dense Canonicalization | Blender 또는 MuJoCo 합성 데이터셋 생성, UV Coordinate 추정 모델 학습 |
| Phase 5 | Physical Canonicalization | 구겨진 수건 펼치기 정책 추가, 펼침 완료 여부에 따른 접기 정책 전환 |
| Phase 6 | 비교 검증 | Canonicalization 방식과 시연 데이터 수에 따른 성공률 및 일반화 성능 비교 |

## 11. 우선 검토할 공개 프로젝트

| 순위 | 프로젝트 | 활용 목적 |
|---:|---|---|
| 1 | [CeDiRNet-3DoF](https://github.com/vicoslab/CeDiRNet-3DoF) | 수건 인식 사전학습 모델 |
| 2 | [Fabric Descriptors](https://sites.google.com/view/fabric-descriptors) | Canonical Correspondence 이론 및 시연 일반화 |
| 3 | [cloth-rendering](https://github.com/priyasundaresan/cloth-rendering) | 학습 데이터 자동 생성의 출발점(UV 정답은 추가 구현) |
| 4 | [ClothDojo](https://clothdojo.github.io/) | NOCS 기반 양팔 조작 연구 |
| 5 | [SpeedFolding](https://github.com/pantor/speedfolding) | 양팔 접기 동작 설계 |
| 6 | [Cloth Funnels](https://github.com/columbia-ai-robotics/cloth-funnels) | 물리적 정규화 전략 |
| 7 | [FabricFlowNet](https://github.com/thomasweng15/FabricFlowNet) | 목표 형상 기반 조작 |

## 12. 연구 주제 제안

**Canonical Representation-Augmented Imitation Learning for Bimanual Towel Folding**

정규 형상 표현을 활용한 양팔 로봇의 수건 접기 모방학습

이 프로젝트의 핵심은 수건 개기 자체가 아니라, **변형체의 구조를 명시적으로 인식하는 것이 모방학습에 필요한 시연 데이터의 양을 얼마나 줄일 수 있는가**를 검증하는 것이다.

단순 영상 기반 모방학습과 비교하여 연구 결과를 정량화하고, 향후 의류 접기, 필름 조작, 연질 부품 조립 등의 산업 자동화 기술로 확장할 수 있다.
