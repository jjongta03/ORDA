# 통합 주행에서 70.92km/h 성공 라바콘 제어 사용

2026-12-05. `claude/integration`의 `28161f0b8f9ec054ff554e397484285fe13fde4f`를 기반으로 한
별도 브랜치 `codex/integration-cone-virtual-lane`이다. 기준 브랜치와 `cone-perception`은 수정하지 않는다.
라바콘 제어 기준은 `cone-perception`의 `178b9b8251cd692d1a0cf6007057ffb91fc33c6a`다.

## 적용 범위

기본 `participant.launch.py`와 `participant.yaml`로 전체 코스를 실행하면서,
메인이 `CONE`을 선택한 구간에는 다음 설정을 사용한다.

```yaml
cone_use_simulator_dynamics: true
cone_virtual_lane_enabled: true
cone_adaptive_enabled: false
cone_clear_path_enabled: false
cone_lane_k_e: 20.0
cone_lane_k_psi: 30.0
cone_lane_k_ff: 0.0
cone_lookahead_m: 4.0
cone_lookahead_gain_sec: 0.25
cone_lookahead_max_m: 12.0
```

관측기는 성공 시험과 같은 `cone_fast_observer.yaml`을 기본 사용한다. 관측 거리는 32m,
후보 개수는 최대 60개다. 검출·중앙 곡선 추정·기본 출구 전환 코드는 성공본과 같다.

정상 라바콘 진행 목표는 공식 80km/h(22.2222m/s)다. `CONE`에서 자체 가속 상승 제한,
조향 변화율 제한과 곡률·관측 길이에 따른 가변 속도 상한을 우회한다.
실제 가속·제동·조향 응답은 시뮬레이터가 처리한다. 출구의 기존 10m/s 덮어쓰기는
이 모드에 적용하지 않으며, 출구 경로의 장애물 정지 결과도 그대로 전달한다.

센서·경로 소실 정지, 원본 LiDAR 장애물 정지, 외부 인지·신호 판단의 정지·속도 지시는 계속 우선한다.
이들은 정상 순항에 추가하는 자체 속도·가속 모델과 별개의 조건이다.

## 유지한 통합 기능

- 도로 차선주행, 차량 회피, 보행자·신호등·차단기 판단과 각 설정.
- 차선 노드의 입구 탐색·접근·회전과 LiDAR 조향 검사. 입구 목표 12m/s와 접근 제동 설정도 유지한다.
  이 단계는 `LANE`가 담당하며 라바콘 모듈에 인계된 뒤 위 `CONE` 설정을 사용한다.
- 출구의 차선 검출 확인 후 인계 기능, TAIL/MERGE 결과의 시각·일시 누락 처리.
- 기존 저속·가변 속도·라바콘 단독 시험 프로필과 수동 launch 인자.

`max_acceleration_mps2: 5.0`, `max_steering_rate_per_sec: 180.0` 등 기존 일반 설정은
유지하지만 `CONE`의 시뮬레이터 물리 모드에서는 적용하지 않는다. 인계 후 `LANE`에는 기존 규칙이 적용된다.

## 실행과 확인

공식 배포본의 참가자 패키지에 이 브랜치를 적용하고 기존 통합본과 같은 방법으로 빌드한다.
이미 ROS 2 Jazzy와 공식 인터페이스 환경을 준비한 셸에서는 다음과 같이 실행한다.

```bash
cd /path/to/ORDA_Qualifier/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select hanyang_autonomy
source install/setup.bash
ros2 launch hanyang_autonomy participant.launch.py
```

기본 launch는 차선·객체인식·판단·라바콘·도로 관측과 메인을 실행한다.
공식 실행기가 이미 같은 launch를 실행했다면 추가 실행하지 않는다.
전체 코스용이므로 `cone_test_mode`를 켜거나 단독 시험의 arming 서비스를 호출하지 않는다.

`/autonomy/main/status`에서 다음을 확인한다.

- 입구 접근 중: `route_mode=LANE`, 차선 노드가 접근 조향을 담당.
- 통로 추종 중: `route_mode=CONE`, `cone_use_simulator_dynamics=true`, `cone_virtual_lane.valid=true`.
- 장애물이 없는 정상 진행: `cone_speed_plan.reason=simulator_dynamics`, 목표 약 22.2222m/s.
- 인계 후: `route_mode=LANE`, 기존 차선·인지 판단을 따름.

## 검증 범위

저장된 고속 경로 소실 관측에서 기본 통합 프로필과 성공 시험 프로필의 곡선 추종·조향·속도 결과를 비교한다.
출구의 정상 목표와 장애물 정지가 기존 fast-exit 설정으로 덮어써지지 않는지도 검사한다.
설치한 ROS 노드에서는 기본 프로필로 입구 담당 `LANE`에서 가상 중앙선 `CONE`으로 넘어가는 과정,
80km/h 목표, 외부 속도 지시·장애물·센서 소실 정지와 단일 명령 발행자를 확인한다.
검사는 실제 시뮬레이터와 분리된 domain 143에서 수행한다.

전체 227개 중 선택적 원본 bag DDS 재생 1개를 제외한 고유 검사 226개가 통과했다.
새 프로필 검사 3개도 포함한다. 첫 전체 실행에서 기존 ROS 검사 2개가 관측 준비·첫 진행 명령
확인 단계에서 실패했으며 해당 두 검사만 별도 재실행하자 통과했다. 간헐 실패의 정확한 원인은
확정하지 않았고, 제품의 유효성 기준이나 기존 검사를 느슨하게 바꾸지 않았다.
ROS 빌드와 제출 구조 검사도 통과했다. 로그는 작업공간
`output/integration_cone_virtual_20261205/{build.log,tests.log,retry_tests.log,preservation.json}`에 있다.

기존 70.92km/h 기록은 입구에 미리 정렬한 상태에서의 1회 성공이다.
이 브랜치로 도로에서 접근해 통로를 통과하는 실제 주행은 아직 검증하지 않았다.
소프트웨어 검사 통과를 실제 고속 진입·전체 코스 완주 성공으로 해석하지 않는다.

## 객체인식 실시간 처리 보완 (2026-12-05)

공식 `실행.bat`과 새 시뮬레이터를 함께 실행하자 인식 추론이 약 1.3~3.1초 걸렸고,
메인이 `perception_timeout` 등으로 정지했다. 설치된 Ultralytics는 최초 `predict()`의
장치 선택 과정에서 PyTorch 스레드 수를 6에서 8로 덮어썼다. 시뮬레이터가 없는 동일 영상
벤치마크에서는 스레드 수에 따라 약 40~100ms였으므로 동시 실행의 자원 경쟁도 고려했다.

- 기본 CPU 추론 스레드 2개를 초기화·워밍업 후와 실제 작업 스레드에서 유지한다.
- 이미지 콜백은 추론을 기다리지 않고 최신 프레임 1개만 교체한다. 추론은 전용 작업 스레드에서 처리한다.
- 처리 완료 시 수신 경과 시간 또는 새 카메라 시각과의 차이가 0.4초를 넘는 결과는 발행하지 않는다.
  원본 카메라 stamp를 유지하며, 과거 결과를 현재 시각으로 바꾸지 않는다.
- 영상 해상도 640, 동일 모델·검출 임계값, 메인과 판단의 0.5초 유효성 기준을 유지한다.

프레임 교체·만료·종료와 기존 신호·판단·속도 위임 관련 48개 검사, 실제 모델을 포함한
공식 기본 6노드 검사가 통과했다. 새 시뮬레이터 동시 실행에서 추론 로그는 평균 185ms,
최대 310ms였고, 8초 ROS 관측에서 판단 약 5.35Hz·최대 수신 간격 0.269초를 확인했다.
같은 8초 동안 `LANE` 160개 상태가 모두 정상 선택되었고 인지 지연 정지는 없었다.
실제 출발·주행 및 차량 회피 중 최고 약 55.6km/h를 관측했고 당시 UI 충돌·복구는 0이었다.
이는 출발 및 해당 구간의 확인이며 이 변경으로 전체 코스 완주를 입증한 결과는 아니다.

벤치마크·검사·실주행 상태 요약은 작업공간 `output/perception_latency_20261205`에 보관한다.
요청에 따라 영상이나 ROS bag은 녹화하지 않았다.
