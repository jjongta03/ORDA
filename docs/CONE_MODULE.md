# 라바콘 관측 모듈

2026-12-03 추가한 [가변 속도 제어·실주행](CONE_SPEED_TUNING.md)은 별도 고속 시험 프로필에서 사용한다.
80km/h 상한으로 실제 최고 20.42km/h·16.05초 인계를 확인했으며 기존 저속 설정은 유지한다.

## 역할과 연결 상태

2026-11-30에 확인한 Notion의 「메인 제어 및 파트 통합」 설계 초안을 기준으로,
라바콘 파트는 인식·측정 정보를 제공하고 메인은 구간 진입·탈출, 경로·조향·속도를 결정한다.

이 구현은 LiDAR 기반 **콘 후보와 통로 후보를 측정하고 메인에서 제어하는 모듈**이다.
출력 `/autonomy/cone/observations`를 메인에 연결했다. 기본 `cone_input_mode: observations`에서
메인의 `cone_control.py`가 센서 시각·좌표·신뢰도를 검증하고 단면 중심 경로에 Pure Pursuit를 적용한다.
관측 노드는 조향·속도를 출력하지 않는다. 최종 차량 명령은 메인 하나만 발행한다.
기존 `/autonomy/cone/result` 입력은 `cone_input_mode: legacy`일 때만 사용한다.

기준 자료:

- [Notion 메인 제어 및 파트 통합](https://app.notion.com/p/4273a284c19580bab159dd37b5b05ebf)
- [기존 GitHub 규격 기준 커밋](https://github.com/jjongta03/ORDA/tree/5a9e8711d1a9a600f88bf90226013e2c6f918eca)
- ORDA 교육자료 2의 33~35쪽: LiDAR 변환, 좌우 콘 짝짓기, 중간점 연결

## 구현 내용

1. `/orda/scan`의 유효한 거리를 평면 좌표로 변환한다.
2. 인접 광선의 점을 거리·각도 간격으로 묶는다. 결측 광선 너머의 점을 자동 연결하지 않는다.
3. 큰 점무리·깊이 변화가 큰 물체를 제외하고 작은 물체를 콘 후보로 둔다.
4. 전후 차이와 폭이 허용 범위인 후보 쌍으로 통로 단면을 만든다.
5. 여러 시작점·짝짓기를 비교해 폭과 중심 방향이 일관된 단면을 연결한다.
6. 콘 좌표, 좌우 구분, 단면의 중심·폭, 통로 유효성과 기하 점수를 발행한다.

관측 노드는 차선 검출, 주행 모드, 제어 시작·완료, 속도·조향 계산을 포함하지 않는다.
`main_node.py`와 `decision.py`를 수정해 관측을 연결했다. 검출 소실은 완료를 뜻하지 않으며,
통로 끝의 새 측정과 도로 관측을 함께 사용해 아스팔트 진입 확인과 인계를 연결했다.
도로 위 주행은 다른 담당자의 입력을 사용한다. 상세 조건은 [아스팔트 진입 인계](CONE_EXIT_INTEGRATION.md)를 참고한다.
일반 주행 모드의 객체인식·위험 판단 연결은 여전히 필요하다.

## 파일

| 파일 | 역할 |
| --- | --- |
| `hanyang_autonomy/cone_detection.py` | ROS와 독립적인 검출·좌우 배치·통로 측정, 결과 JSON |
| `hanyang_autonomy/cone_node.py` | 새 LiDAR 프레임을 받아 관측 결과 발행 |
| `hanyang_autonomy/cone_control.py` | 메인 측 입력 검증, 유효시간 검사, 중심 경로 조향 계산 |
| `hanyang_autonomy/cone_speed.py` | 가변 목표 거리·곡률·관측 거리·원본 LiDAR 기반 속도 상한 |
| `hanyang_autonomy/cone_transition.py` | 통로 끝 추종·아스팔트 진입 확인·인계 |
| `hanyang_autonomy/road_node.py` | 카메라 도로 진입 관측. 주행 결과 발행 없음 |
| `config/cone_test.yaml` | 명시적으로 활성화하는 로컬 저속 주행 시험 설정 |
| `hanyang_autonomy/cone_preview.py` | ROS 없는 JSON 입력 재현과 SVG 미리보기 |
| `hanyang_autonomy/cone_evaluate.py` | 원본 bag 또는 스캔 JSON을 입력해 초기 수치·튜닝 결과 비교 |
| `config/cone_observer.yaml` | 필터·통로 폭·좌표 변환 초기 설정 |
| `test/test_cone_detection.py` | 직선·곡선·결측·배경·좌표·직렬화 검증 |
| `test/test_cone_ros.py` | 실제 설치 노드·ROS 통신·타임스탬프 검증 |

## 관측 규격

ROS 타입은 `std_msgs/msg/String`, 본문은 JSON이다. `schema`가 기존 조향 결과와 다르다.

| 필드 | 의미 |
| --- | --- |
| `schema`, `schema_version` | `orda.cone_observations`, `1` |
| `stamp` | 사용한 LiDAR의 원본 `header.stamp` |
| `valid`, `reason` | 스캔 형식의 정상 처리 여부와 결과 설명 |
| `frame_id`, `axes`, `units` | `base_link`, `x_forward_y_left`, `m` |
| `source_frame_id` | 원본 스캔의 프레임 이름 |
| `sensor_transform` | 실제 적용한 전방·좌측 오프셋과 각도 부호 |
| `candidates` | `id`, `x_m`, `y_m`, `point_count`, `diameter_m`, `quality`, `side` |
| `gates` | 짝지은 `left_id`, `right_id`, 중심 `x_m`, `y_m`, `width_m` |
| `corridor_valid` | 최소 개수 이상의 연결 가능한 통로 단면을 찾았는지 |
| `confidence` | 통로의 기하 증거 점수. 콘일 확률이나 주행 안전 확률이 아님 |
| `raw_point_count` | 센서 범위 검사 후 남은 유한 측정점 개수 |

`side`는 `left`, `right`, `unknown` 중 하나다. 통로에 배정하지 못한 후보를 억지로
차량의 y 부호만으로 좌우 분류하지 않는다. ID는 해당 프레임 안에서만 유효하다.

정상 스캔에 물체가 없어도 `valid=true`, `corridor_valid=false`, 빈 목록을 보낸다.
잘못된 메타데이터는 `valid=false`다. 한쪽 콘이나 단면 하나만 보일 때는 후보를 보존하되
기본 설정에서 `corridor_valid=false`다. 검출 소실을 구간 완료로 바꾸지 않는다.
같은 시각·과거 시각의 스캔은 다시 발행하지 않는다. 새 스캔이 끊기면 관측 발행도 끊긴다.
수신 측은 원본 센서 시각과 수신 시각으로 유효시간을 검사해야 한다.

## 좌표와 튜닝

기본값은 각도 0을 전방, 양의 각도를 좌측으로 해석한다. 차량 기준 x는 전방, y는 좌측이다.
룰북의 LiDAR 장착 위치 Unity `(0, 0.35, 0.3)`에 따라 전방 오프셋 `0.3m`를 적용한다.
z 높이는 평면 계산에서 사용하지 않는다. 센서 축이 실제 배포본과 맞는지 첫 실측에서 확인한다.
`scan_angle_sign`으로 좌우 부호를 바꿀 수 있고, 오프셋도 설정에서 바꿀 수 있다.

후보 좌표는 빛이 닿은 표면 점의 평균이다. **라바콘의 실제 중심을 복원한 값이 아니다.**
단면 폭도 표면 추정점 사이 거리다. Pure Pursuit 등에서 사용할 물리 기준점·차폭·안전 여유는
메인 담당자가 실제 입력을 확인하며 별도로 정해야 한다.

실제 녹화본 보정 후 설정은 검출 거리 `12m`, 후보 최대 지름 `0.8m`, 통로 폭 `1.5~8m`,
기대 폭 `6m`, 유효 단면 최소 `2개`다. 대회 공식 통로 치수가 아니라 측정 후보에 맞춘 설정이다.
1.5도 간격의 희소 스캔에서 콘이 한 점으로 보일 수 있어 기본 `min_points=1`이다.

기하만으로 작은 기둥·벽 모서리·가려져 분리된 벽 조각과 콘을 확실히 구분할 수 없다.
여러 연결 조합을 비교하더라도 급회전·교차 배치·심한 가림에서는 오인할 수 있다.
전체 배치를 정답으로 간주하지 말고 실측으로 확인하고, 필요하면 카메라 후보 확인을 추가한다.
관측 노드는 프레임 간 추적이나 한쪽 경계의 임시 복원을 하지 않는다.
메인의 끝부분 제어는 직전 좌우 쌍을 새로운 측정과 대응시켜 제한적으로 사용한다.

실제 곡선 주행 시험에서 좌우 쌍의 최대 전후 차이를 `4.5m`로 보정했다.
비스듬한 단면의 법선으로 탐색 시작 방향을 계산하여, 두 번째 단면을 잇기 전까지
항상 직선 방향을 가정하던 문제를 수정했다. 폭·순서·연속성 검사와 단면 최소 2개 조건은 유지한다.

## 메인 연결과 로컬 주행 시험

일반 설정 `config/participant.yaml`은 `cone_test_mode: false`다. 센서와 객체인식 결과,
선택된 주행 결과가 유효해야 주행한다. 라바콘 관측을 연결해도 다른 파트가 준비되지 않은 상태에서
출발을 허용하지 않는다.

다른 파트 없이 라바콘만 시험할 때는 시뮬레이터를 수동으로 입구에 정렬한 뒤 아래 설정을 사용한다.
기존 메인 launch를 종료하고 하나만 실행해야 한다.

```bash
ros2 launch hanyang_autonomy participant.launch.py params_file:=/absolute/path/config/cone_test.yaml
ros2 service call /autonomy/main/enable_cone_test std_srvs/srv/SetBool '{data: true}'
# 시험 종료 및 주행 비활성화
ros2 service call /autonomy/main/enable_cone_test std_srvs/srv/SetBool '{data: false}'
```

활성화는 정지 상태, 신선한 센서, 연속 3개 이상의 유효 경로, 전방 2m 여유를 요구한다.
주행 속도 상한은 `0.6m/s`이며 조향에 따라 줄인다. 경로 소실·센서 지연은 정지 명령을 내리고,
경로 소실이 1초 지속되면 비활성화한다. 전방 장애물과 과속도 정지·비활성화 조건이다.
이 모드는 차선·객체인식 판단 없이 라바콘 제어만 시험하므로 대회 전체 주행 설정으로 사용하지 않는다.

`/autonomy/main/test_setup`은 이 시험 모드에서 비활성화 상태일 때만 받는 로컬 준비 이동 입력이다.
`{ "speed_mps": 0.4, "steering_command": 0 }` 형식이며 0.25초 안에 갱신되지 않으면 정지한다.
준비 이동 상태 이유 `test_setup_operator`는 자율 추종 `cone_observation_pursuit`와 구분해 기록한다.
이 토픽을 활성화하거나 차량 명령을 직접 발행하는 별도 노드는 제출 launch에 추가하지 않았다.

Pure Pursuit 초기 설정은 전방 거리 `4m`, 휠베이스 `2.5m`, 최대 바퀴각 `0.55rad`이다.
뒤의 두 값은 제어 보정을 위한 가정값이며 공식 차량 제원의 확인값이 아니다.
주행 결과와 남은 한계는 [실제 시뮬레이터 시험 기록](CONE_LIVE_TEST.md)에 정리한다.

## 실행

공식 배포본의 참가자 패키지 위치에 변경 파일을 통합하고 `실행.bat`으로 다시 빌드한다.
`participant.launch.py`는 메인과 관측 노드를 함께 실행한다. 관측 결과는 다음으로 확인한다.

```bash
ros2 topic echo /autonomy/cone/observations
```

별도로 관측 노드만 실행하려면 다음을 사용한다. 전체 launch가 켜진 상태에서 중복 실행하지 않는다.

```bash
ros2 run hanyang_autonomy cone_observer --ros-args --params-file <설치된_설정_경로>/cone_observer.yaml
```

전체 launch에서 관측 노드를 제외하거나 별도 설정을 지정할 수 있다.

```bash
ros2 launch hanyang_autonomy participant.launch.py enable_cone_observer:=false
ros2 launch hanyang_autonomy participant.launch.py cone_params_file:=/absolute/path/cone_observer.yaml
```

## ROS 없는 미리보기

패키지 루트에서 Python 3.12로 실행한다. 추가 Python 라이브러리는 필요 없다.

```bash
python -m hanyang_autonomy.cone_preview --demo curve --output preview/curve.svg
python -m hanyang_autonomy.cone_preview --demo one_side --output preview/one_side.svg
python -m hanyang_autonomy.cone_preview --scan-json recorded_scan.json --output preview/recorded.svg
```

입력 JSON은 `ranges`, `angle_min`, `angle_increment`, `range_min`, `range_max`,
`stamp_ns`, 선택적 `source_frame_id`를 포함한다. 거리 결측은 JSON `null`로 기록한다.
SVG와 같은 이름의 관측 JSON도 저장한다. 회색은 원본 점, 노랑은 미배정 후보,
파랑·주황은 좌우 후보, 보라는 단면과 중심 연결선이다.
`--demo` 결과는 합성 데이터이며 실제 시뮬레이터 성능 증거가 아니다.

## 테스트와 다음 실측

2026-11-30 실제 녹화본 보정 후 WSL Ubuntu 24.04 / ROS 2 Jazzy에서 빌드 성공,
기하 단위 테스트 23개·실제 스캔 회귀 테스트 2개·기존 메인 단위 테스트 20개·ROS 테스트 3개로
총 48개를 통과했다. 실제 bag 전체 재생의 526개 출력이 오프라인 결과와 일치했다.
원본 stamp 보존, 중복·과거 프레임 무시, 검출 소실, 잘못된 스캔 처리를 확인했다.
기존 메인 launch에서는 차량 명령 발행자가 하나인 것도 확인했다.

```bash
python -m unittest discover -s test -p test_cone_detection.py -v
# ROS 2 Jazzy 빌드 결과를 source하고, 시뮬레이터와 다른 domain에서 실행
ROS_DOMAIN_ID=143 ROS_LOCALHOST_ONLY=1 python3 -m unittest discover -s test -p test_cone_ros.py -v
```

이후 수집한 `cones_20261130_004143`에서 진입·내부·출구 장면을 확인하고 설정을 보정했다.
프레임 구간별 비교, 재현 명령, 검증 한계는 [실제 데이터 튜닝 기록](CONE_TUNING.md)에 정리했다.
이후 메인 통합과 최종 인계까지의 새 폐루프 주행을 완료했다. 최신 검사는 79개를 통과했으며,
[최종 실주행](FINAL_HANDOFF_TEST.md)과 [메인 인계·실행](CONE_MAIN_HANDOFF.md)을 참고한다.
다른 정렬의 반복 주행과 더 높은 속도의 검증은 추가로 필요하다.
