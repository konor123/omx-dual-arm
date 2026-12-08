# 300 mm 배치 결과 원본 (2026-12-06 – 12-08)

`docs/sim-rl-report-2026-12-08.md`의 숫자가 나온 파일이다. 실제 배치(270 mm)로 다시 잰 결과와 견주는 기준으로 남긴다.

- **배치**: 팔로워 베이스 (∓150, 0), 수건 300 × 200 mm(Y 150–350), 탑뷰 2대 (∓50, 250, 750).
- **체크포인트와 데이터셋**: 커밋하지 않았다. `sim/out/`(demyank-2024)에 있다.

| 폴더·파일 | 내용 |
|---|---|
| `eval_expert_default_1207/` | 스크립트 시연, 손으로 맞춘 숫자, 30곳 |
| `eval_expert_rl1/` | 스크립트 시연, RL1 숫자(`rl1_best.json`), 30곳 |
| `eval_b32_30k_par/` | ACT B (ds_tv2, batch 32, 30k, 학습 seed 1000), 30곳 |
| `eval_b32_s2_30k/` | 같은 설정, 학습 seed 2 |
| `eval_act_rl1_30k/` | ACT, RL1 숫자로 모은 시연(ds_rl1)으로 학습 |
| `eval_b32_rl2_truth/`, `eval_b32_rl2_image/` | ACT B + RL2 잔차, 정답 관측 / 영상 추정 관측 |
| `rl1_state.json`, `rl1_best.json` | RL1 CEM 8회 기록과 검증 |
| `rl2_history.json` | RL2 학습 20회 기록 |
| `demo_ds_*_summary.json` | 시연 수집 요약 |
| `compare_50000_*.md` | `./omx sim compare` 출력 |

`trials.csv`는 `./omx sim compare name=docs/sim-results/2026-12-08-layout300/<폴더>`로 다시 표로 만들 수 있다.
