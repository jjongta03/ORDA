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
- 단계: 1 보행자. 새 방식 `xw_method: dodge`(fast/crossing.py choose_dodge): 전속 유지, 사람 예측 구간(뒤쪽 통과)에 필요한 최소 횡이동,
  안 되면 최소 감속(1 m/s 단위), 1차선 안에 사람이 있으면 복귀 보류. 측정 자기위치(`fast_ped_measured_lateral`, 차선 피팅 a) + 요 보정(ped_slope_factor 1).
  TTC 급제동은 앞범퍼 도착 시점만(`ped_ttc_front_only`) — 앞뒤 전체로 하면 CW2 건물 뒤 돌발 보행자 앞에서 정지 → +15 (D1_1).
- 기준: B0 (03065ff) 44.97 / 44.73 / 45.15, CW1 2.85 / 2.55 / 2.55 s
- D2 (dodge, 감속 대체 없음): 5/5 무페널티 45.38 / 44.94 / 44.73 / 45.11 / 46.45, CW1 평균 2.67 (개선 없음; 늦은 검출→hybrid 급감속, 이른 복귀)
- 마지막 시험: D3 = D2 + 최소 감속 대체 + 복귀 보류 (`. scratchpad/dodge.env` 의 DODGE 변수 참고: xw_method=dodge, fast_ped_measured_lateral=true,
  ped_slope_factor=1.0, ped_ttc_brake_sec=0.4, ped_ttc_front_only=true, xw_dodge_lead_m=12.0)
- 최고 설정/기록: 03065ff 기본값 (B0 평균 44.95)
- 실제 차 횡이동은 요청보다 ~0.6 s 늦음(B0_1 lane fit a): 3.6 m 이동에 ~2 s. 보행자·회피 계획 모두 이 지연을 고려할 것.
- 다음 할 일: D3 결과 → CW1 개선 없으면(연속 3배치 < 0.1 s) 보행자 단계 확정(기본값 유지 가능) → 2단계 정지차량
