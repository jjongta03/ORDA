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
- 단계: **3단계 종료(23:12) → 제출 준비**: 공식 흐름 5회 → claude_v1 merge + 태그 + ZIP(`hanyang_autonomy_<기록>s.zip`)
- 최고 설정: laptime_fast 최신 = 기본 주행 + 출발 게이트 3 s + 라바콘 진입 14 m/s.
  dev 측정(E14+E14b): 44.69 / 44.74 / 44.77 / 44.76 / 44.59 / 48.43 / 44.83 / 44.81 / 44.66 / 44.99, 10/10 무페널티
- 1~3단계 요약: HANDOFF_1211 8장. 보행자 dodge·구역 16.5·1차선 진입·코리도/출구 변경은 기각.
- 공식 흐름 9a10ff2 1차 5회: DNF / 45.04 / 44.68 / 44.98 / 45.79. DNF는 1랩 정지차량 구역(회피 오프셋 +4.03으로 흔들림 → 구역 끝 후 차선 상실 → SAFE_STOP → 벽에 끼어 조향 +50으로 계속 밀기). 2차 5회: 44.98 / 45.15 / 44.80 / 44.78 / 44.75. 공식 10회: 9/10 무페널티, 평균 44.99, 최고 44.68 → claude_v1 merge, 태그 claude_v1-44.99s, ZIP hanyang_autonomy_44.99s.zip
- 다음(제출 후): 남은 시간 있으면 진입 LiDAR 보정 뒤집힘 방지 → 16 재시험, 신호 구간 감속·출발 손실 분석
