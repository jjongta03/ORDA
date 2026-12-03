# 라바콘 가변 속도 제어와 실제 주행 결과

이 문서는 자체 가변 속도 제어 모드의 기록이다. 이후 추가한
[시뮬레이터 물리 사용 모드](CONE_SIMULATOR_DYNAMICS.md)는 자체 가속·곡률 속도 제한을 적용하지 않으며
별도 프로필로 선택한다. 아래 실주행 결과를 새 모드의 성능으로 해석하지 않는다.

2026-12-03. 사용자 요청에 따라 80km/h 상한을 적용해 실제 라바콘 통과·아스팔트 진입·인계 시험을 완료했다.
최고 측정 속도는 **5.672m/s = 20.42km/h**, 활성화 후 인계까지 **16.05초**였다.
80km/h는 설정 상한이며 실제로 그 속도에 도달한 결과가 아니다.

## 실제 주행 비교

| 설정 | 최고 측정 속도 | TRACK → TAIL | 아스팔트 진입·인계 |
| --- | ---: | ---: | ---: |
| 11월 30일 저속 기준 | 약 0.600m/s | 약 86.4초 | 약 124.0초 |
| 12월 3일 상한 2m/s | 2.000m/s | 21.75초 | 58.40초 |
| 12월 3일 상한 4m/s | 4.000m/s | 12.25초 | 47.60초 |
| 12월 3일 상한 80km/h, 끝부분 가변 감속 | 5.672m/s | 11.60초 | 16.05초 |

각 행은 새 실제 폐루프 주행 1회다. 수동 입구 정렬이 다르며 엄격한 동일 조건 반복 실험은 아니다.
2m/s 시험 전 약 1m 준비 이동은 자율 주행 성능에서 제외했다. 세 시험 모두 충돌·복구 추가가 없었다.
최종 UI 계수는 충돌 0→0, 복구 6→6이었다. 복구 누적값 6은 수동 준비 때의 값이다.

최종 TAIL 진입은 약 11.60초, MERGE 진입 12.15초, HANDOFF는 16.05초였다.
MERGE 중 최고 측정 속도는 5.080m/s(18.29km/h)였다. 인계 직전 0.35m/s까지 감속한 뒤
외부 차선 입력 없이 3초간 명령 0·실제 속도 0을 확인하고 비활성화했다.
측정 속도 적분 거리는 약 53.09m이며 지도나 정답 위치 기반 거리가 아니다.

## 구현

- cone_speed.py: 관측 경로 길이에 따른 목표점 보간과 곡률·가시거리·제동 여유·품질 기반 속도 상한.
- 목표 거리는 4 + 0.35 × 현재 속도(m/s), 최대 10m이며 관측 경로 끝을 넘지 않는다.
- 현재 조향 곡률과 앞쪽 단면 세 점의 곡률을 이용해 선제 감속한다. 횡가속도 후보 상한은 sqrt(a_lat / abs(curvature))다.
- 가시거리 상한은 v*t + (v²-u²)/(2*b) <= 관측 거리 - 여유 - 센서 지연 중 진행량을 사용한다.
  TAIL 순항 상한을 높여도 미관측 경계에서 감속하는 조건은 유지한다.
- 원본 LiDAR 점이 경로의 차량 폭·여유 안에 들어오면 추가 제동 상한을 적용한다.
  이는 장애물 분류나 미관측 영역의 안전 판정이 아니다.
- TAIL/MERGE의 고정 0.35m/s 순항 제한을 가변 모드에서 해제했다. 새 도로 거리·명령 곡률·원본 LiDAR의
  국소 진행 원호를 검사하며, 인계 지점에 접근하면 감속한다.
- 고속 모드의 메인 카메라와 도로 관측은 Reliable·depth 1로 수신한다.
- 재활성화 시 이전 HANDOFF·완료·거리 상태를 초기화한다.

메인 상태의 cone_speed_plan에 속도 상한·목표 거리·관측 경로 길이·최대 곡률·제한 이유를 기록한다.
최종 TRACK 주행에서는 upcoming_curvature, steering_curvature, observed_horizon이 실제 속도를 제한했다.

## 설정과 실행

일반 participant.yaml과 기존 cone_test.yaml의 저속 설정은 보존했다.
새 기능은 cone_adaptive_enabled=true인 별도 로컬 시험 프로필에서 사용한다.

| 항목 | cone_fast_test.yaml |
| --- | ---: |
| 통로·전체·TAIL·MERGE 요청 상한 | 약 22.22m/s(80km/h) |
| 가속 상한 | 2m/s² |
| 계획 횡가속도 / 제동 감속도 | 3 / 6m/s² |
| 반응 시간 / 관측 여유 | 0.2초 / 1.5m |
| 차량 반폭 / 경계 여유 | 0.6 / 0.4m |
| 인계 직전 목표 상한 | 0.35m/s |
| 전방 검출 ROI | cone_fast_observer.yaml의 32m |

이 수치와 휠베이스·조향 변환은 튜닝 가정이며 공식 확인 제원이나 안전 보장값이 아니다.
공식 배포본에 참가자 패키지를 통합·빌드하고 ROS 환경을 source한 뒤 기존 메인을 종료하고 실행한다.

    ros2 launch hanyang_autonomy participant.launch.py \
      params_file:="$(ros2 pkg prefix --share hanyang_autonomy)/config/cone_fast_test.yaml" \
      cone_params_file:="$(ros2 pkg prefix --share hanyang_autonomy)/config/cone_fast_observer.yaml"

수동 입구 정렬 → 정지 → MANUAL OFF 후 별도 같은 ROS 환경 셸에서 활성화하고 종료한다.

    ros2 service call /autonomy/main/enable_cone_test std_srvs/srv/SetBool '{data: true}'
    ros2 topic echo /autonomy/main/status
    ros2 service call /autonomy/main/enable_cone_test std_srvs/srv/SetBool '{data: false}'

일반 모드는 객체인식·출발·후속 차선 등 기존 필수 입력이 필요하다.
로컬 시험 프로필을 그대로 대회 전체 주행 설정으로 사용하지 않는다.

## 검사와 증거

전체 단위·ROS 통합·원본 bag 재생 94개와 공식 구조 검사를 통과했다.
이후 미관측 경계의 제동 목표를 TAIL 순항 상한과 분리한 최종 수정은 핵심 24개를 재실행해 통과했다.
24개는 앞선 검사와 중복되며 총 118개라는 의미가 아니다.
모듈 13개·launch·두 시험 설정의 해시가 실제 주행 소스와 일치했다.

작업 폴더 output/cone/speed_test_20261203에 보관했다.

- stage_2mps/, stage_4mps/: report·statuses·summary·영상·설정·빌드 해시.
- ceiling_80kmh/retry_02/: 성공한 최고 상한 실제 주행과 동일한 증거.
- ceiling_80kmh/ui_baseline.json, ui_after.json: 수동 준비와 자율 주행의 계수 구분.
- 각 recording/: 정상 종료한 원본 MCAP bag. 최고 상한 bag은 연결 확인·비이동 시도도 포함한다.
- tests.log, stage4-tests.log, build.log: 검사·빌드 기록.

처음 최고 상한 적용 시 ROS 재연결 오류로 명령이 전달되지 않는 비이동 시도가 있었다.
제어를 비활성화한 뒤 개발용 실행기의 준비 확인을 추가 TCP 접속 대신 로그 기준으로 바꾸고 ROS를 재기동했다.
동일 정렬·동일 제어 코드로 retry_02에서 실제 이동·통과·인계에 성공했다.
운영진 패키지·시뮬레이터·공식 scripts는 수정하지 않았다.

다른 정렬의 반복 검증과 실제 80km/h 도달·통과는 추가 검증 범위다.
설계 참고: [Regulated Pure Pursuit](https://arxiv.org/abs/2305.20026).
