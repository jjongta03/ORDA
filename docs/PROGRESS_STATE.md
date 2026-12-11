# PROGRESS_STATE — 무인 랩타임 개선 (2026-12-11 ~ 12-12)

세션이 끊기면 이 파일부터 읽고 이어서 한다. 지시 원문: 사람 메시지(2026-12-11) — 목표 2랩 42 s 미만·페널티 0,
단계 (1) 보행자 → (2) 정지차량 → (3) 라바콘 진입, 한 번에 하나만, 채택 = 구간 시간 단축 + 10회 중 무페널티 9회 이상 + DNF·리스폰 0,
단계 종료 = 연속 3 배치 개선 < 0.1 s. 단계 확정 시 공식 흐름 5회 → claude_v1 merge + 태그 + ZIP(`hanyang_autonomy_<기록>s.zip`).

## 도구
- 배치: `tools_fast/batch.sh TAG RUNS 'name|hanyang_autonomy.param=value ...'` → `~/fast_runs/batch_TAG.txt`
  (run_trial.py, participant.launch.py, --evaluation, 매 회 새 시뮬레이터, PYTHONNOUSERSITE=1, 기록기는 카메라 없이 속도·라이다만)
- 회별 보고: `tools_fast/run_report.py RUN_DIR` (구간·횡단보도 1~4 시간/손실/최저속도, 라이다 최소 간격)
- 공식 흐름 확인: 배포판 복사 + `scripts/native_ros.sh run` (스크래치 one_run.sh 방식)

## 현재
- 단계: **3 라바콘 진입** (1단계 21:05 종료, 2단계 21:45 종료 — HANDOFF_1211 8장)
- 최고 설정/기록: laptime_fast 최신(출발 게이트 + 진입 16). 10회 평균 44.77, 최고 44.64, 10/10 무페널티
- 3단계 계획: entry_speed_mps / entry_turn_speed_mps 12 → 13 → 14 → 15 → 16, 속도마다 entry_shift_offset_m, fast_entry_pursuit_gain 격자.
  구간: run_report 'cone approach' / 'cone turn-in' / 'corridor' / 'exit->22'. 콘 충돌 0, 리스폰 0.
- 진입 속도 사다리(5회씩, 모두 무페널티): 12 기준 ti+co 4.09 / 2랩 ~18.2, 13: 3.90 / 18.17, 14: 3.83 / 17.95 (최종 평균 44.71), 15: 3.67 / 18.19(중앙 18.10)
- **채택: entry_speed_mps / entry_turn_speed_mps 16** (E16+E16b 10/10 무페널티, 평균 44.77, 2랩 17.91)
- 마지막 시험: E18 (entry 18/18)
- 다음: 3단계 끝나면 공식 흐름 5회 → claude_v1 merge + 태그 + ZIP
