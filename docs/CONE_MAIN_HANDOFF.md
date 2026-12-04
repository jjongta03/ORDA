# 라바콘 모듈: 메인 담당자 인계

2026-12-04 기준. 담당 범위는 **라바콘 통로 통과 → 아스팔트 도로 진입 확인 → 인계**다.
자체 물리 모델로 속도를 제한하지 않는 최신 선택지는 [시뮬레이터 물리 사용 모드](CONE_SIMULATOR_DYNAMICS.md)를 참고한다.
2026-12-04 추가한 [가상 중앙선](CONE_VIRTUAL_LANE.md)은 같은 시험 프로필에서 선택하며, 메인과 새 추정기 파일을 함께 적용한다.
도로 진입 후 차선 정렬·주행은 후속 담당자의 `/autonomy/lane/result`를 사용한다.

## 통합할 코드

`ORDA_Qualifier/ros2_ws/src/hanyang_autonomy` 패키지를 공식 배포본의 같은 위치에 통합한다.
메인 변경도 포함해야 한다. 관측 노드 파일만 복사하면 끝부분 제어와 인계가 연결되지 않는다.
팀원이 수정한 메인·launch가 있다면 차이를 병합하며, 운영진 패키지는 공식 배포본을 유지한다.

| 구성 | 역할 |
| --- | --- |
| `cone_detection.py`, `cone_node.py` | LiDAR 콘 후보·좌우 쌍·통로 단면 관측 |
| `cone_control.py` | 메인 측 관측 검증·중심 경로 조향 |
| `cone_virtual_lane.py` | 선택적 연속 중앙 곡선 추정·좌우 경계 연결·횡오차 및 방향오차 조향 |
| `cone_transition.py` | TRACK → TAIL → MERGE → HANDOFF |
| `road_detection.py`, `road_node.py` | 새 카메라 영상으로 도로 진입 관측 |
| `main_node.py`, `decision.py`, `protocol.py` | 입력 선택·속도 제한·인계·단일 차량 명령 |

차량 명령 `/orda/vehicle/command`는 메인 하나만 발행한다. 차선·라바콘 노드가 직접 발행하지 않는다.

## 토픽과 인계 규격

| 토픽 | 타입 | 발행자 → 수신자 |
| --- | --- | --- |
| `/autonomy/cone/observations` | `std_msgs/msg/String` | cone_observer → 메인 |
| `/autonomy/cone/road_entry_observations` | `std_msgs/msg/String` | road_observer → 메인 |
| `/autonomy/lane/result` | `std_msgs/msg/String` | 후속 차선 담당자 → 메인 |
| `/autonomy/perception/result` | `std_msgs/msg/String` | 객체인식 담당자 → 메인 |
| `/autonomy/main/status` | `std_msgs/msg/String` | 메인 → 상태 감시 |

기본 입력은 `cone_input_mode: observations`다. 라바콘 관측의 `schema`는
`orda.cone_observations`, 도로 관측은 `orda.road_observations`, 각각 버전 1이다.
좌표는 차량 기준 x 전방·y 좌측, 거리 m이며 원본 센서 stamp를 보존한다.
필드 상세는 [관측 규격](CONE_MODULE.md)을 참고한다.

완료는 별도 `/autonomy/cone/result` 발행이 아니라 **메인 내부 DrivingResult의
`completed=true`, `active=false`**로 처리한다. 기존 결과 토픽은 `legacy` 모드에서만 사용한다.
외부 담당자는 `/autonomy/main/status`에서 다음 세 필드를 함께 확인한다.

```json
{"cone_phase":"HANDOFF","cone_completed":true,"route_mode":"LANE"}
```

이것은 전체 status의 일부 필드다. `mode`는 후속 입력에 따라 `LANE` 또는 `SAFE_STOP`일 수 있다.
완료 상태는 유지되므로 동일 인계를 중복 처리하지 않는다. 콘 소실만으로 완료하지 않으며,
마지막 콘 통과·새 영상의 근접 아스팔트 관측·추가 전진을 함께 확인한다.
조건 상세는 [아스팔트 진입 인계](CONE_EXIT_INTEGRATION.md)를 참고한다.

후속 차선 노드는 새 카메라를 처리하며 계속 결과를 발행할 수 있다. 메인이 완료 전에는 콘 결과를,
완료 후에는 유효한 차선 결과를 선택한다. 출력 JSON 예시는 다음과 같다.

```json
{"schema_version":1,"stamp":{"sec":123,"nanosec":400000000},"valid":true,"steering_command":0.0,"confidence":0.9,"speed_limit_mps":1.0,"active":false,"completed":false}
```

예시 stamp는 실제 사용한 카메라 `header.stamp`로 교체한다. 조향은 -100 좌회전·+100 우회전,
속도는 m/s다. `speed_limit_mps`는 추가 상한이며 목표 속도를 높이는 필드가 아니다.
신뢰도 기본 기준은 0.5, 결과 수신 지연과 센서 기준 결과 나이는 각각 최대 0.5초다.
새 결과가 없으면 과거 경로를 새 stamp로 재발행하지 않는다. Python에서는
`protocol.DrivingResult`와 `encode_result()`를 사용한다.

차선 결과가 없거나 오래되면 `SAFE_STOP`, `reason=lane_missing` 또는 해당 유효성 오류로 정지한다.
일반 모드는 객체인식·출발·위험 판단 입력도 요구한다. 후속 입력만 연결했다고 모든 출발 조건이
충족되는 것은 아니다. 자세한 공통 계약은 [팀 인계](TEAM_HANDOFF.md)를 참고한다.

## 일반 실행

1. 공식 Windows 배포본 설치를 완료하고 참가자 패키지를 통합한다.
2. 일반 설정 `config/participant.yaml`의 `cone_test_mode: false`를 유지한다.
3. 후속 차선·객체인식 노드를 팀 launch에 연결하고 공식 `실행.bat`으로 빌드·실행한다.
4. 기존 실행을 종료한 뒤 하나의 메인만 실행한다. 현재 participant launch는 메인·콘 관측·도로 관측을 포함한다.

이미 ROS 2 Jazzy와 공식 `orda_interfaces`를 빌드한 Ubuntu 24.04 셸에서 직접 재빌드할 때는 다음을 사용한다.

```bash
cd /path/to/ORDA_Qualifier/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select hanyang_autonomy
source install/setup.bash
ros2 launch hanyang_autonomy participant.launch.py
```

`/path/to`는 실제 배포본 경로로 바꾼다. 공식 실행기가 이미 launch를 실행했다면 중복 실행하지 않는다.

## 다른 파트 없이 로컬 라바콘만 시험

일반 launch를 종료하고 같은 ROS 환경·domain에서 다음을 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/ORDA_Qualifier/ros2_ws/install/setup.bash
ros2 launch hanyang_autonomy participant.launch.py \
  params_file:="$(ros2 pkg prefix --share hanyang_autonomy)/config/cone_test.yaml"
```

수동으로 입구 중앙에 정렬하고 정지·MANUAL OFF 후, 별도의 같은 환경 셸에서 실행한다.

```bash
ros2 service call /autonomy/main/enable_cone_test std_srvs/srv/SetBool '{data: true}'
ros2 topic echo /autonomy/main/status
# 종료 또는 비활성화
ros2 service call /autonomy/main/enable_cone_test std_srvs/srv/SetBool '{data: false}'
```

활성화 응답의 `success: true`를 확인한다. 정지·신선한 센서·연속 3개 이상의 유효 통로 관측·전방 여유가
필요하다. 이 모드는 다른 파트 없이 라바콘을 시험하는 용도이며 일반 제출 설정으로 사용하지 않는다.
HANDOFF 뒤 외부 차선 결과가 없으면 정지한다. 새 시험은 정지·비활성화·입구 재정렬 후 다시 활성화한다.

```bash
ros2 topic info /orda/vehicle/command --verbose
ros2 topic echo /autonomy/cone/observations
ros2 topic echo /autonomy/cone/road_entry_observations
```

차량 명령 발행자는 1개여야 한다. 관측은 새 센서 프레임에 따라 갱신되어야 한다.

## 검증과 속도

최종 빌드·단위·ROS 통합·bag 재생 79개 및 공식 구조 검사를 통과했다.
최종본의 새 실제 주행 1회에서 약 124초·속도 적분 52.73m 뒤 아스팔트 진입을 확인하고 인계했다.
최고 측정 속도 약 0.6m/s, 충돌 추가 0회·복구 추가 0회였으며 외부 차선 입력 없이 3초간 정지했다.
실제 센서 대신 가짜 완료 신호로 시험한 결과가 아니다. [최종 시험 기록](FINAL_HANDOFF_TEST.md)에 한계와 증거 위치가 있다.

기존 저속 프로필의 기본 목표는 0.6m/s, TAIL/MERGE 상한은 0.35m/s다.
12월 3일 추가한 별도 가변 속도 프로필은 80km/h 상한으로 실제 최고 20.42km/h·16.05초 인계를 확인했다.
관측·후속 차선·완료 규격은 같으며 cone_speed_plan 상태에 진단 정보를 추가했다.
최신 실행·검사·주행 기록은 [가변 속도·실주행](CONE_SPEED_TUNING.md)을 참고한다.
