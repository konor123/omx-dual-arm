# OMX 양팔 수건 개기 프로젝트 보고서 (`report/`)

**기준 저장소**: `konor123/omx-dual-arm` (`main` 커밋 `321b045`)  
**보고서 범위**: 2026-11-30 – 2026-12-08 작업 내역 종합 (작성일: 2026-12-10)

이 폴더는 ROBOTIS OMX 두 세트(리더 2대, 팔로워 2대)를 양팔 모방학습 시스템으로 통합 구축하고, 실제 카메라와 실제 로봇 팔로 수건 반씩 두 번 접기까지 수행한 전체 개발·실험 결과를 정리한 보고서 모음이다.

## 문서 목록

| 파일 | 성격 | 주요 내용 | 원천 문서 |
|---|---|---|---|
| [DEV-REPORT.md](DEV-REPORT.md) | 프로젝트 종합 개발 보고서 | 과제 선정 경과, 기하 설계, 양팔 구동·안전 계층(충돌 방지·바닥 방지·모터 감시), `omx_dual` 모방학습 파이프라인, 브라우저 조작판(`./omx panel`), 일자별 개발 경과, 검증 현황, 문제 해결, 남은 과제 | [PLAN.md](../PLAN.md), [README.md](../README.md), [TODOs.md](../TODOs.md), [learning/README.md](../learning/README.md), [ui/README.md](../ui/README.md), [specs/](../specs/README.md) |
| [towel-half-twice-real-report.md](towel-half-twice-real-report.md) | 실기 수건 개기 실험 보고서 | 2026-12-05 도식 ACT(`act_towel300_t2`) 실기 실패 원인 분석부터 위 카메라 3D 보정, 스크립트 접기 시험, 사람 리더 시연 27개 수집, 미세조정(`ft`), 시연 행동 보정(`fix_spread.py`) 및 재학습(`ft3`), 1–10차 실기 추론, 시뮬레이션 연계 패키지(`sim_package.py`)까지 상세 정리 | [docs/towel-half-twice-real-2026-12-07.md](../docs/towel-half-twice-real-2026-12-07.md), [learning/real_towel.py](../learning/real_towel.py), [learning/fix_spread.py](../learning/fix_spread.py), [learning/sim_package.py](../learning/sim_package.py) |
| [presentation/index.html](presentation/index.html) · [presentation/SCRIPT.md](presentation/SCRIPT.md) | 발표자료 | 14장(`1280×720`) 단일 HTML 슬라이드 덱(`presentation/media/` 조작판 캡처 포함), 약 10분 분량 발표 대본 | [DEV-REPORT.md](DEV-REPORT.md), [towel-half-twice-real-report.md](towel-half-twice-real-report.md), [ui/README.md](../ui/README.md) |

## 핵심 현황 요약 (`main` `321b045` 기준)

| 항목 | 현황 |
|---|---|
| 시스템 통합 | `./omx` CLI, 양팔 ROS 2 launch, 관절 이름 중계(`omx_dual`), 정책 명령 관문(`policy_gate.py`), 두 팔 충돌 방지(`omx_collision_guard`), 바닥 충돌 방지(`omx_floor_guard`), 모터 상태 감시(`dxl_monitor.py`), 브라우저 조작판(`./omx panel`) 구현 완료 |
| 자동화 단위 시험 | 5개 묶음 총 247건 중 246건 통과, 1건 건너뜀(OpenCV 미설치 환경) — `scripts/test` 104(unittest 63 + pytest 함수형 41), `ui/test` 35, `learning/test` 28(1 건너뜀), `omx_collision_guard/test` 57, `omx_floor_guard/test` 23 |
| 실기 수건 개기 (300 × 300 mm) | 사람 리더 시연 27개(9,277프레임, 위 카메라 판정 26/27 성공) 확보. 손끝 간격 보정(`fix_spread.py`) 데이터로 미세조정한 `act_towel_half2_ft3` 모델이 10차 실기 추론에서 현장 육안 관찰 기준 접기 성공(단, 원격 연결 끊김으로 정지 명령 전달 여부·관문 통계·위 카메라 자동 판정 기록은 미수신, 동일 조건 반복 성공률은 미측정) |
| 주요 미확인·남은 과제 | 10차 조건 반복 성공률 정량 측정, 시뮬레이션 기반 폐루프 평가, 시연 행동 노이즈 리덕션, 위 카메라 기반 완료 인식 후 자동 시작 자세 복귀, 관문 2번 관절 하한·충돌 방지 간격·추론 worker 안정화 및 `PLAN.md` 1–5단계 정식 실기 검증 |

## 관련 원천 자료

- 계획 및 작업 목록: [PLAN.md](../PLAN.md) · [TODOs.md](../TODOs.md)
- 요구사항 명세: [specs/SPEC-000-system.md](../specs/SPEC-000-system.md) – [SPEC-400-trials-eval.md](../specs/SPEC-400-trials-eval.md)
- 선행 조사 및 검토: [수건 상태 정규화 조사](../docs/towel-canonicalization-survey-2026-12-03.md) · [모방학습·Sim-to-Real 혼합안 검토](../docs/towel-il-rl-hybrid-review-2026-12-03.md)
- 한 팔 사전 체험 및 실기 기록 원문: [한 팔 모방학습 체험 기록](../single-arm-il/README.md) · [실제 카메라 수건 접기 기록 원문](../docs/towel-half-twice-real-2026-12-07.md)
