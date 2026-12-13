# PROGRESS_STATE — 무인 랩타임 개선

## 상시 지시 (사람, 2026-12-12 22:10 새 방침 — 이후 모든 세션이 이 방침으로 계속)
- 기준: laptime_fast 0a0e541 설정(최고 43.86). 토큰(사용 한도)을 다 쓸 때까지 멈추지 말고 계속. 스스로 종료하거나 보고만 하고 멈추지 않는다.
  룰: 좌표·시간표·출발 후 경과시간 기반 고정 동작 금지, 외부 라이브러리 금지(numpy, cv2만).
- **최적화 순서: 1랩 먼저(LAP TIMES 1과 구간 시간으로 판단), 최상의 1랩을 만든 뒤 2랩.**
  1랩 우선순위: (1) 정지차량 구간(가장 큰 문제) (2) 첫 보행자(CW1) 차선 변경·복귀 (3) 나머지.
- 속도 방침: 상한은 최대 22.2. 구간 고정 상한(zone_speed 등)·예방성 감속(확인 대기, 미확인 장애물 standoff 정지, 보행자 보면 미리 감속)은
  없애거나 최소화하고 최대 속도로 달리며 피한다. **충돌 직전(TTC 아주 짧을 때) 마지막 제동만 남긴다.**
- CW1: 보행자 인식 시 감속 없이 최대 속도로 2차선 변경 → LiDAR로 진로에서 멀어졌다는 판단을 최대한 빨리(판단 거리·시간·횡간격·hold 줄이기) 해서
  즉시 1차선 복귀. 목표: 정지차량 구간에 반드시 1차선으로 진입. 측정: CW1 통과 시간·최저 속도, 구간 진입 횡위치, 보행자 최소 간격.
- 정지차량 구간 새 알고리즘(fast/ 새 모듈, 옵션): 먼저 감속 원인 로그 분류. (a) YOLO 차량 박스 아래끝 지면 투영으로 30~40 m 밖 차 위치 추정, 가까우면 LiDAR 보정
  (b) 보이는 차를 함께 고려한 매끄러운 S자 경로 한 번에 계획(1차선 진입 → 노란 차 오른쪽 → 빨간 차 왼쪽; 순서 정보는 인식 시점에만)
  (c) 속도는 경로 곡률로만(v = sqrt(a_lat/κ)), 회피 중에도 가속 (d) 조향 변화율 200/s 고려해 미리 조향.
  구현 후 미세 조정(a_lat, 여유, 계획 시작 거리 등 작은 폭). 한계면 다른 알고리즘 → 다시 미세 조정, 반복(맵 과적합 허용).
- 판단: 각 설정 3~5회, 최고(페널티 0 판)와 성공 시 평균. 성공률 30% 이상이면 후보. 한 번에 하나만. 개선마다 laptime_fast 커밋·push. 새 브랜치·--force 금지.
- 기록: 이 파일(현재 최고 설정·다음 시험 목록) 최신 유지, docs/LAPTIME_LOG.md에 모든 시도.
- ZIP: 2랩 최고가 43.86보다 0.3 s 이상 빠르면(≤ 43.56) 공식 흐름 3회(PYTHONNOUSERSITE=1) 확인 →
  `C:\Users\rnals\OneDrive\바탕 화면\오르다 자율주행\hanyang_autonomy_fast_<기록>s.zip`, 태그 `fast-<기록>s`. claude_v1·44.99s ZIP은 건드리지 않음.
- 작업 습관: 배치를 띄울 때 반드시 완료 감시(background wait)를 같이 띄운다. 배치 시작 전 포트 10000이 비었는지 확인(다른 세션·고아 endpoint).

이전 방침(12-12 11:40, 최고 한 판 기록 우선)은 위 방침으로 대체됨.

세션이 끊기면 이 파일부터 읽고 이어서 한다.

## 우선순위 (사람, 2026-12-12)
- 서버 최신 기록 약 45.15 s, 순위표 17위(탈락권). 15위 44.38 s. **최소 44.3 s 미만, 목표 42 s.** 마감 12/13 23:59 KST.
- 사람이 서버 영상을 보고 판단: **정지차량 구간과 라바콘 코리도·출구가 최우선. 보행자·신호는 지금 건드리지 않음.**
- **A. 정지차량 구간** (서버 영상 약 5.5 s, 차선 변경 3회: 2차선 진입 → 파란 차 왼쪽 회피(1차선) → 노란 차 오른쪽 회피(2차선) → 빨간 차 왼쪽 회피(1차선))
  - 목표: 1차선으로 진입해 파란 차 회피를 없애고 노란 차 → 빨간 차 두 번만 회피.
  - (1) 직전 횡단보도의 보행자 차선 이동이 구간 진입 전에 확실히 풀리게(pedestrians.py shift_hold/movers, 횡단보도 통과 직후 강제 복귀).
  - (2) 노란 차–빨간 차 사이 약 2.7 m 통과: avoid_margin_m 0.6 → 0.5 → 0.45 → 0.4 단계 시험. 매 회 차량과의 최소 횡간격 기록, 0.3 m 미만이면 위험 표시.
  - (3) 그다음 zone_speed_mps 15 → 16.5 → 18, avoid_lateral_per_m 0.5 → 0.6 → 0.7 조합.
  - 1랩 구간 끝 흔들림(회피 오프셋 +4 m)과 끼임 DNF도 이 작업에서 원인 확인.
- **B. 라바콘 코리도·출구** (서버 영상 약 4.5 s) — A가 안정되면.
  - 코리도: 시야 길이 제한(fast_cone_sight_*) → LiDAR로 콘을 더 멀리 보기, 감속 가정(fast_cone_sight_decel_mps2), 코리도 경로를 매끄럽게 해 곡률 기반 속도.
  - 출구: 합류 각도 줄이기(합류 시작을 일찍, 조향 미리 풀기), 출구 직후 최대 가속.
  - 콘 충돌 +3 s 허용 안 함. 각 설정 코리도 시간·출구 시간·콘 충돌 수 기록.
- 진행: A 먼저, 안정되면 B. 한 번에 하나, 각 설정 최소 5회, 채택 = 구간 시간 단축 + 10회 중 무페널티 9회 이상.
  조합이 많으면 자동 탐색(베이지안/격자) 가능: 목적 함수 = 구간 시간 + 실패 벌점, 유망 후보는 재측정.
- 44.3 s 미만이 확실한 설정 → 즉시 공식 흐름 5회 → claude_v1 갱신·태그 → ZIP. 제출은 사람.

## 도구
- 배치: `tools_fast/batch.sh TAG RUNS 'name|hanyang_autonomy.param=value ...'` → `~/fast_runs/batch_TAG.txt`
  (run_trial.py, participant.launch.py, --evaluation, 매 회 새 시뮬레이터, PYTHONNOUSERSITE=1, 기록기는 카메라 없이 속도·라이다만)
- 회별 보고: `tools_fast/run_report.py RUN_DIR` (구간·횡단보도 1~4 시간/손실/최저속도, 라이다 최소 간격)
- 공식 흐름 확인: 배포판 복사 + `scripts/native_ros.sh run` (스크래치 one_run.sh 방식)

## 현재 (공격 모드, 12-12 11:40~)
- 안정판: claude_v1-44.99s (ZIP 44.99s, 건드리지 않음). 공격판 기준 = laptime_fast 9c2ba65 설정(ped_return_when_clear on). best 44.59~44.65 급.
- 신호 관찰: 정지 후 초록까지 대기 4.3~4.4 s로 일정(도착 시각에 연동) → 신호 앞 시간 단축도 전부 기록에 반영됨. 2랩 보행자(CW3)는 도착 위상에 따라 운.
- 정지차량 사다리: 15 → 16.5(10/10) → 17.5(4/4, 1랩 ~26.0) → **18.5(4/4, 1랩 25.65~25.82, 1 s 단축)**. 그러나 2랩 CW3 보행자와 만나 2랩 +1.5~2.5 s.
  CW3 손실은 신호 출발 시각으로 결정(보행자 일정 고정). → **CW3 crossing cap 조정(zone 18.5 기준)**: standoff 5.5/4.5 (P1) → time_margin → W → accel → 그다음 구역 19.5+
- **핵심 발견**: CW3(2랩 라바콘 직전) 손실이 신호 출발 시각에 단조 의존(출발 1 s 빠르면 CW3 약 2 s 손해, 보행자 일정 고정). zone 16.5/17.5/18.5 모두 총합 이득 없음 → 구역 15 유지, B로 이동.
  나중에 다시: (a) 1랩을 훨씬 빠르게(출발 ≤ 23.5?) 해서 러너 전에 통과, (b) CW3에서 정지 대신 다른 대응(알고리즘)
- B2/B3: exit 15 이득 없음, post_cone 19/20 잡음 수준 → 18 유지
- 신호 실험 S1b: 감속 12로 늦게/부드럽게 → 정지 후 대기가 줄면(상류 트리거) 천천히 접근해 초록에 움직이며 통과하는 알고리즘 가치
- S1b(신호 감속 12): 초록은 상류 지점 통과 후 고정 시간으로 보임, 굴러서 통과 이득 최대 0.3~0.5 s → 보류. C2(코리도 sight): 코리도 시간 불변 → 파라미터 소진.
- 출구: 핸드오프 직후 조향 -80..-100 → +30..+63 흔들림이 거의 매번(MERGE 조향 -47..-53로 부족). MG1(lead latency) 무효 → MG2 merge gain 2.2/2.4
- 다음 시험 목록: MG2 → (출구 알고리즘: 핸드오프 조건에 헤딩 정렬 추가 / 핸드오프 후 조향 피드포워드) → 코리도 알고리즘(LiDAR 원거리 콘) → 코리도 sight → 구역 속도 사다리 → margin·lateral_per_m 미세 → 코리도(sight decel/end, 미세) → 출구(fast_cone_exit_speed_mps 13, 14 …, post_cone 19 …) → 진입 → 신호 접근(늦게/부드럽게 제동이 초록을 앞당기는지 확인) → 보행자
- **최고 기록: 44.28** (B1_ex14_1, 12-12 12:26, fast_cone_exit_speed_mps 14) / 공격판 ZIP: `hanyang_autonomy_fast_44.28s.zip` (태그 fast-44.28s = 6add051, 공식 흐름 3/3 완주)
- 12-12 13:50 MG2 merge gain 2.4 채택(8b0d6b2). EX2(exit 15 on gain 2.4) 이득 없음.
- **보행자 게이트(12-12 14:00 분석)**: CW3 러너가 진로 중앙(x=0)을 지나는 시각 34.4~34.5 s, CW4 러너(오른쪽에서 옴) 42.2~42.9 s — 모든 run에서 고정(첫 움직임 기준 = 레이스 시각).
  결승선은 CW4 선 뒤 ~16 m. ⇒ CW4 러너 뒤로 통과하는 한 하한 ≈ 43.9 s (44.28은 거의 하한). 1랩이 느리면 2랩이 빨라지는 이유도 이것.
  42 s대는 두 러너 모두 앞으로 통과(CW3 선 ≤ ~33.9 s, CW4 선 ≤ ~42.0 s)해야 가능 = 전 구간 1.5~2 s 단축 필요.
- 진행 중: SE1(코리도 sight_end 13/14, sight 메모리 hold 0.4 s — 새 코드 entry_tune.SightMemory, 기본 off) → PL2(콘 후 2차선: 러너가 2차선을 ~0.7 s 먼저 비움, merge offset 2.0 변형)
- 12-12 15:10 현재 공격 설정(laptime_fast 790766c): 기존 + fast_post_cone_lane2 true + fast_post_cone_speed_mps 20 (+ merge gain 2.4, exit 14).
  최근 12런: best 44.23(PL2), L2X pc20 4/4 mean 44.59. SE1(코리도)·Z6(구역 20/21.5) 이득 없음 — 총합은 CW3/CW4 보행자 게이트가 결정.
  남은 손실: 차선 2 이동 직후 차가 왼쪽으로 요(yaw) 복귀 → 보행자 vx 부호 뒤집힘(+3) → 0.2~0.3 s 감속. 시험: ped_slope_factor 0.4/0.6 (SF1).
  그다음: LiDAR unclassified hold의 사람 해제 거리(fast_person_release_min_m 6 → 4), CW4 time_margin.
- 12-12 15:35 **현재 공격 설정 = laptime_fast acf9447**: 기존 + fast_post_cone_lane2 true + post_cone 20 + ped_slope_factor 0.3.
  SF2 sf0.3: 44.23 / 44.63 / 44.41 / 44.24 (4/4, mean 44.38) — 평균 기준 최고. 최고 기록 44.23(공격판 ZIP 44.28 대비 -0.05, ZIP 조건 미달).
  다음 시험: N1(post_cone 21 / exit 14.5 / ped_time_margin 0.40) → CW4 이후 가속(post-cone 거리 15 m 단축) → 신호 출발 가속 → 정지차량(구역 16~17, 단 CW3 게이트 주의)
- 12-12 17:15 **현재 공격 설정 = laptime_fast 8488c9c** (acf9447 + entry_approach_decel 18). BASE12: 12/12 무페널티, best 44.27, mean 44.56.
  지금까지 최고 무페널티 기록 44.14(Z7 zs17.5, 잡음성) / 44.19(E1 ad18) / 44.23(PL2, SF2). ZIP 조건(≤43.98) 미달.
  판단 기준: 4회 배치는 ±0.35 s 흔들림 → 변형은 평균 ~44.3 이하일 때만 채택.
  다음 시험: PM1(post_cone 거리 15 → 10 / 5 m) → 신호 출발(traffic 관련: 초록 인식 후 가속 지연) → CW1 손실(0.4~0.7, unclassified LiDAR hold) → 콘 출구 MERGE 단축.
- 12-12 17:40 분석(BASE12): odo 540 m 통과 35.8~36.1 s(CW3 게이트), 콘 진입 회전·MERGE는 14 m/s 고정, 코리도 평균 ~15.8(시야 12~16 m에서 흔들림),
  CW4 러너는 ~42.4 s에 2차선을 비움 → 670 m(CW4 선)을 ~42.9 s에 지나면 결승 ~43.6 가능(지금 43.6~44.2 통과). 2차선 이후로는 콘 구간 단축이 총합에 반영될 여지 생김.
  → C3: 코리도 시야 메모리 hold 0.4 / sight decel 10 / 둘 다. 다음: 진입 회전 14 → 15, MERGE 속도(exit) 재시험.
- 12-12 18:05 **현재 공격 설정 = laptime_fast 4c2a517**: + 코리도 sight decel 10, sight hold 0.6 s. 최고 43.99(C4 sh06_3, 무페널티), 평균(성공) 44.18.
  ZIP 조건: fast-44.28 대비 0.3 s → 43.98 이하 필요(0.01 s 차). 반복 CONE +3(42.7~42.9 s, 콘 출구 이후 ~1/12)은 코리도 속도와 무관 — 원인 미상.
  주의: batch.sh의 final은 race json의 totalSeconds(이미 페널티 포함)에 페널티를 한 번 더 더함 → 페널티 판 표시만 과대(채택 판단엔 영향 없음).
  다음: C5(hold 0.8 / 코리도 상한 track 20 / 0.6 재확인) → 진입 회전 속도 14→15 → MERGE(exit) 15 재시험.
- 12-12 19:05 **공격판 갱신: fast-43.98s = f777ee1** (ZIP `hanyang_autonomy_fast_43.98s.zip`, 공식 흐름 3/3 완주 44.44 / 44.54 / 44.37).
  설정: lane2 after cones, post_cone 20, ped_slope_factor 0.3, entry_approach_decel 18, corridor sight decel 10 + hold 0.6, ped_crossing_standoff 5.0.
  배치 성적: best 43.98, 평균 ~44.35~44.40. 다음 ZIP 조건: 43.68 이하.
  다음 시험: standoff 5.5/4.5 미세, ped_time_margin(0.45→0.40) 재시험(standoff 5 기준), 코리도 hold 0.5, CW4 이후 가속(post_cone 21) 재시험.
- 12-12 20:25 **현재 공격 설정 = laptime_fast 0a0e541** (fast-43.98s + standoff 5.5 + post_cone 21). 8런 평균 44.20, 최고 43.86. 공격 ZIP은 fast-43.98s(f777ee1).
  정체(plateau): 이후 시도 무이득 — post_cone 22, shift_max 3.9, release_full(새 코드, 기본 off), sight margin 3.0, track 19.5/20.
  남은 구조적 한계: CW3·CW4 러너 고정 시각 게이트(평균 하한 ~44.0). 다음: 최고 기록 노리기 반복(BEST12b), 반복 CONE +3 원인 조사(frames 덤프), 2차선 진입 시점(fast_shift_rate) 조정.
- 12-12 21:55 현재 공격 설정 그대로 0a0e541 (최고 43.86, 18런 평균 ~44.31). 이후 무이득: shift_rate 0.18/0.21(0.21 DNF 2), entry 15/15.5/16(진입 실패), crossing_accel 4.5/5.
  분석: 신호 정지 위치는 일정(박스 0.25, 출발선 1.5 m 뒤), 출발 반응은 이미 0.1 s. 최고 판은 CW4 손실 0 — 남은 손실은 라바콘 구간(진입 14, 코리도 15~19, 출구 14).
  간헐적 RESPAWN: 정지차량 회피 오프셋 급변(3.6→4.1→-1.0) 후 lane_invalid. 다음: BEST12c(최고 기록 노리기), 회피 오프셋 급변 방지 검토.
  다른 Claude 세션이 같은 시뮬레이터를 쓸 때가 있음(포트 10000 사용 중) → 배치 시작 전 포트 확인.
- 12-13 00:20 (22:10 방침) 구역 라인(zone_line, ZL1-ZL10) 성공률 < 30% → 보류(코드 ae15047, 기본 off).
  CW1: XS1(xw_shift_full + ped_ttc_brake 0.5 front_only) CW1 손실 0.50 → 0.18-0.37. XS2(+ lane_node.avoid_standoff_m 3.0) 4/4 무페널티,
  best 43.96, mean 44.35, CW1 손실 0.01-0.13 (05972fb). 남은 CW1 손실 = unclassified_clearance_wait(사람이 진로에서 사라진 뒤 3 스캔 동안 묵은 제동 상한).
  다음: XS3(+ avoid_confirm_scans 1, 진행 중) → CW1 첫 프레임 crossing cap(12.4, 1틱) 제거 → 구역 손실 1.5 s(15 상한, CW3 게이트 때문에 이득이 총합에 안 옴) → 2랩 CW3/CW4 게이트.
- 12-13 00:55 **새 최고 43.66 (XS7 s1m2_1, 무페널티)**. 후보 설정(전부 --set, fast.yaml 미변경):
  hanyang_autonomy.xw_shift_full=true ped_ttc_brake_sec=0.5 ped_ttc_front_only=true ped_crossing_standoff_m=1.0 ped_time_margin_sec=0.2 ped_corridor_half_width_m=1.4,
  lane_node.avoid_standoff_m=3.0 avoid_confirm_scans=1 zone_speed_mps=17.5. w14 3런 평균 43.94(최고 평균). 1랩 25.7~26.2.
  ZIP 조건(<= 43.56) 미달. 다음: XS8(margin 0.1+standoff 0 / W 1.3, 진행 중) → 구역 18.5/20 재시험(CW3 손실 줄었으므로) → fast.yaml 반영.
- 12-13 02:55 **현재 기준 = laptime_fast d1b7739 (fast.yaml 반영)**: 8/8 무페널티, 평균 43.74, 최고 43.61. 1랩 25.85~26.5.
  기각: 구역 18.5(XS9, CW3 손실 증가+페널티 1), steer_cap 55(XS10, 1랩 -0.15지만 CW3 게이트로 총합 44.11), 사람 예측 해제(XS11, PEDESTRIAN).
  핵심 제약: 1랩 단축분은 CW3 러너 게이트에서 다시 잃음(러너는 레이스 시각 고정). 남은 2랩 손실: 콘 접근 0.6, 회전 0.33, 코리도 0.77, 출구 0.32, CW4 0.27.
  다음: XS13(W 1.3, 진행 중) → 코리도/출구(CW4 러너는 ~42.4 s에 차선 비움, 우리는 ~43.0 s 통과: 콘 구간 단축이 총합에 반영될 여지 0.5 s) → 구역 알고리즘.
- 12-13 03:20 **공격판 갱신: fast-43.54s = 533269f** (d1b7739 + fast_cone_exit_speed_mps 15). 배치 6/6 무페널티, 평균 43.70, 최고 43.54.
  공식 흐름 3/3 완주 44.02 / 44.17 / 43.64. ZIP `hanyang_autonomy_fast_43.54s.zip` (submit.sh PASS 142 files). 제출은 사람.
  기각: exit 16(XS14, 1/3 PEDESTRIAN at CW4). 다음 ZIP 조건: 43.24 이하.
  다음: 진입 회전 15(이 기준에서 재시험) → 코리도 sight cap(19→14 감속 0.4 s) → post_cone(0.26) → 구역 알고리즘.
- 12-13 03:50 기준 = laptime_fast 1d72813 (533269f 설정 + StuckGuard 로그 크래시 수정 c5a7d5c). fast-43.54s ZIP에는 이 크래시가 있음
  (느림 판정으로 stuck 발동 시 fast_main 사망 -> DNF) -> 수정판 공식 흐름 3회 후 `hanyang_autonomy_fast_43.54s_fix1.zip`, 태그 fast-43.54s-fix1.
  XS16 se14/ct20 무이득. XS17 진입 15: 43.52 / 43.59 (+ 구역 RESPAWN 2, 변경과 무관) -> 후보(최고 43.52).
  구역 RESPAWN(노란 차 우회 중 lane_invalid): 1d 군집(8런 중 4) 후 0/8. fast_fit_steer_yaw(조향 기반 yaw) 효과 불명 -> 기본 off.
  CW2 러너 그룹(30+런 중 1회 마주침) PEDESTRIAN: crossing cap(standoff 0/margin 0.1)이 감속하는 러너에 여유 없음. 위험 기대값 ~0.45 s.
  다음: et15 재확인(4런) → CW2 안전 여유(standoff/margin을 CW2에서만? 위치 구분은 인식 기반이어야 함) 검토 → 구역 알고리즘.
- 12-13 07:45 **현재 기준 = laptime_fast 1ec0a13 (zone_speed 16)**: XS23 8/8 무페널티, 평균 43.81, 최고 43.51(새 최고). 17.5는 노란 차 우회 중 RESPAWN ~20%.
  공식 흐름: 43.77 / 43.61 / DNF(출발선에서 정지: YOLO 추론 52 ms -> 800 ms, perception stale -> HOLD_STALE, 초록불인데 출발 안 함).
  원인 후보: CPU 경합(다른 headless Claude 세션 PID 187336 동시 실행) + 9h40m 살아 있던 고아 노드 3개(perception_judge, cone_observer, road_observer,
  12-12 22:00 이후 모든 주행에 같은 토픽 발행 가능) -> 고아 노드 종료(07:42). 공식 흐름 재시험 중.
  약점 기록: 인식이 계속 늦으면(>0.5 s) 출발 신호 HOLD_STALE에서 영원히 대기 -> 서버 CPU가 느리면 위험(검토 필요).
- 12-13 08:05 실험 중단: 시뮬레이터 실행 중 YOLO 추론 300-900 ms(평소 52 ms) -> 출발 실패/DNF. 유휴 CPU 정상. 원인 미상(Windows/GPU 쪽, 07:21 이전 슬립 흔적).
  PC 정상화(재부팅/전원 모드) 후: 1ec0a13 공식 흐름 3회 -> 통과 시 ZIP hanyang_autonomy_fast_43.51s.zip, 태그 fast-43.51s.
- 12-13 09:15 여전히 중단: Windows Defender(MsMpEng) CPU 96-99% (08:05-09:10 지속), 시뮬레이터 실행 중 YOLO 400-1000 ms (단독 69 ms).
  XS24/XS25/XS26 건강 점검 모두 perception_timeout 출발 실패. 사람 조치 필요: Defender 검사 종료 대기 또는 C:\orda_fast_results·시뮬레이터 폴더 예외, 재부팅.
  재개 순서: 1회 건강 점검(추론 ~50-70 ms 확인) -> 1ec0a13 공식 흐름 3회 -> ZIP fast-43.51s.
