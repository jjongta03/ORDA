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
