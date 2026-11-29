# ORDA 메인 연결 안내

작성일: 2026-11-29

## 팀 공유용 메시지

메인 기본 구조 구현과 코드 검증을 마쳤습니다. 각 파트는 아래 규격으로 결과를 발행해 주세요.
최종 속도·조향 선택과 차량 명령 발행은 메인이 담당합니다.

현재는 메인만 실행되므로 정지를 유지합니다. 파트별 노드를 연결한 뒤 원본 bag 재생과 시뮬레이터 주행 검증을 진행할 예정입니다.

## 파트별 작업

| 파트 | 구현할 내용 | 메인에 전달할 결과 |
| --- | --- | --- |
| 1. 메인 | 상태 전환, 입력 유효성 확인, 결과 선택, 속도 제한, 최종 명령 발행 | `/orda/vehicle/command`, `/autonomy/main/status` |
| 2. 차선주행 | 차선·도로 경로를 계산하고 조향값으로 변환 | 조향, 유효 여부, 신뢰도, 선택적 속도 상한 |
| 3. 라바콘 | 라바콘 통로와 조향 계산, 제어 시작·구간 완료 판정 | 차선과 같은 결과 + `active`, `completed` |
| 4. 객체인식·데이터 | 검출 결과를 출발·정지·신호·차단봉·도착 판단으로 변환하고 데이터 기록 | `PerceptionResult`와 별도 상세 검출·기록 토픽 |

메인은 박스 검출, 거리 추정, 차선 인식, 회피 경로 생성을 구현하지 않습니다.
차·사람이 화면에 보이는 경우 중 실제 진행 경로에 위험을 주는 상황을 구분하는 판단은 객체인식 파트와 협의해 연결해야 합니다.

## 공통 규격

| 항목 | 규격 |
| --- | --- |
| 차선 결과 | `/autonomy/lane/result` |
| 라바콘 결과 | `/autonomy/cone/result` |
| 객체인식 결과 | `/autonomy/perception/result` |
| 세 결과의 ROS 타입 | `std_msgs/msg/String`, JSON 본문, `schema_version: 1` |
| 조향 단위 | `steering_command`: -100 왼쪽 끝 / 0 직진 / +100 오른쪽 끝 |
| 속도 단위 | `speed_limit_mps`: m/s, `null` 또는 생략은 추가 제한 없음, 0은 정지 |
| 센서 시각 | 실제 계산에 사용한 센서의 `header.stamp`를 `stamp.sec`, `stamp.nanosec`에 복사 |
| 발행 주기 | 새 센서를 처리하며 권장 10 Hz 이상 |
| 초기 유효시간 | 수신 지연·센서 기준 결과 나이 각각 최대 0.5초 |
| 실패 처리 | `valid: false` 발행. 마지막 정상 결과를 새 센서 시각으로 재포장하지 않기 |

픽셀 오차·각도·라디안을 그대로 조향 필드에 넣지 마세요. 각 파트에서 공통 조향 범위로 변환합니다.
`get_clock().now()`는 센서 시각과 다르므로 결과의 `stamp`로 사용하지 않습니다.
동일 프레임을 반복 발행해도 유효시간이 연장되지 않으며, 과거 프레임 결과는 최신 결과를 덮어쓰지 않습니다.

각 파트는 `hanyang_autonomy.protocol`의 `DrivingResult`, `PerceptionResult`, `encode_result()`를 사용하면 규격을 맞추기 쉽습니다.
전체 필드와 발행 예시는 [패키지 README](../ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/README.md)에 있습니다.

## 차선주행 담당

`DrivingResult`에 다음 값을 채워 발행해 주세요.

- `stamp_ns`: 사용한 카메라 stamp를 나노초 정수로 변환
- `valid`: 이번 결과를 주행에 사용할 수 있는지
- `steering_command`: 공통 범위의 조향값
- `confidence`: 0~1, 초기 사용 기준 0.5 이상
- `speed_limit_mps`: 필요할 때만 추가 속도 제한

차선 결과만으로 최종 차량 명령을 발행하지 않습니다.
1차선·2차선·중앙선·최단 중 어떤 주행 전략을 사용할지는 별도 합의가 필요합니다. 데이터셋의 4가지 주행 방식이 메인의 자동 선택 기능으로 구현된 것은 아닙니다.

## 라바콘 담당

차선과 같은 `DrivingResult`를 사용하고 다음 두 값을 추가합니다.

- `active: true`: 유효한 라바콘 통로를 계산했고 메인에 제어를 요청하는 상태
- `completed: true`: 실제 구간 탈출을 확정한 상태

제어 중 콘을 놓치거나 계산이 실패하면 `valid: false`를 보내 주세요. 완료 전 `active: false`가 오면 메인은 정지하며 같은 라바콘 구간을 유지합니다.
콘이 보이지 않는다는 이유로 `completed: true`를 보내면 안 됩니다.
완료 보고는 `valid: true`, 충분한 신뢰도를 갖춰 발행하고, 메인 상태가 `LANE`으로 바뀔 때까지 새 센서 기준으로 유지해 주세요.

현재 구조는 한 실행당 라바콘 구간 1회를 처리합니다. 여러 구간 또는 여러 랩이 필요하면 메인과 구간 식별 규격을 추가로 협의해야 합니다.

## 객체인식·데이터 담당

`PerceptionResult`에 다음 상황 판단을 담아 주세요.

| 필드 | 의미 |
| --- | --- |
| `stamp_ns`, `valid` | 사용한 센서 시각과 이번 판단의 유효 여부 |
| `start_allowed` | 첫 출발 허용. 별도 출발 조건이 없으면 안전하게 준비된 상태에서 true |
| `stop_required` | 사람·차량 등으로 즉시 정지가 필요한 상황 |
| `traffic_signal` | 적용할 신호 없음 `none`, 색 불명 `unknown`, `red`, `yellow`, `green` |
| `speed_limit_mps` | 필요할 때 제안하는 속도 상한 |
| `barrier_state` | `none`, `unknown`, `closed`, `open` |
| `barrier_in_path` | 그 차단봉이 현재 진행 경로에서 정지 판단에 적용되는지 |
| `finish_confirmed` | 실제 도착 조건 충족 여부 |

출발 허용은 메인이 한 번 기억합니다. 신호 대기는 명시적 초록, 차단봉 대기는 명시적 열림으로 해제합니다.
도착 확정은 정지 상태를 고정하므로, 체커보드가 멀리서 처음 보였다는 이유로 켜면 안 됩니다.

Notion 데이터셋 설명 기준 클래스 순서는 다음과 같습니다.

| ID | 클래스 | 추가 작업 |
| --- | --- | --- |
| 0 | `person` | 진행 경로 위험 여부 판단 |
| 1 | `vehicle` | 정지·감속 필요 여부 판단 |
| 2 | `traffic_light` | 색이 라벨에 구분되어 있지 않으므로 신호등 ROI에서 색 별도 판별 |
| 3 | `finish_line` | 단순 검출과 실제 도착 조건 구분 |
| 4 | `barrier_closed` | 진행 경로에 적용할 차단봉인지 판단 |
| 5 | `barrier_open` | 열린 상태 판단 |

현재 라벨에는 콘 자체와 일반 횡단보도가 없습니다. 라바콘 경로에는 LiDAR 또는 별도 인식·라벨이 필요합니다.
2fps는 학습 이미지 추출 주기입니다. 실행 중 결과 발행 주기와 구분해 주세요.
객체 학습 시 기존 주행 단위 train/val 분리를 유지합니다.

## 데이터 기록·통합 검증

원본 bag을 재생하면 같은 입력에 대한 인식·판단을 반복 비교할 수 있습니다. 자율주행 완주 성능은 시뮬레이터에서 별도로 확인해야 합니다.
원본 센서와 팀 결과·최종 명령을 함께 기록하면 문제 원인을 추적하기 쉽습니다.

| 종류 | 기록할 토픽 |
| --- | --- |
| 원본 센서 | `/orda/camera/front/image_raw`, `/orda/scan`, `/orda/vehicle/speed` |
| 파트 결과 | `/autonomy/lane/result`, `/autonomy/cone/result`, `/autonomy/perception/result` |
| 메인 판단·명령 | `/autonomy/main/status`, `/orda/vehicle/command` |

기록은 별도 노드나 rosbag 프로세스에서 수행합니다. 메인 제어 콜백에서 대용량 파일을 쓰지 않습니다.
bag 재생 테스트는 시뮬레이터를 종료하고 별도 ROS domain에서 진행합니다. 되감기·반복 재생 시 매 회차 노드를 재시작해야 합니다.

## 코드 통합 방법

1. 공식 배포본의 `ros2_ws/src/hanyang_autonomy` 안에 각 파트의 Python 모듈·노드·모델을 추가합니다.
2. 공통 `protocol.py`의 토픽 이름과 필드를 사용합니다. 규격을 바꿔야 하면 메인 담당자와 먼저 맞춰 주세요.
3. 실행할 노드의 console script를 `setup.py`에 등록합니다.
4. `launch/participant.launch.py`에 해당 노드 실행을 추가합니다. 운영진이 이 launch 하나로 전체를 실행합니다.
5. 공식 `실행.bat`으로 빌드·실행하고 `/autonomy/main/status`에서 선택 모드와 정지 이유를 확인합니다.

`/orda/vehicle/command` 발행자는 메인 하나만 허용됩니다. 다른 노드는 결과 토픽만 발행해 주세요.

## 현재 확인한 범위

- ROS 2 Jazzy 빌드·공식 제출 구조 검사 통과
- 상태 전환·유효시간·정지 우선순위 등을 확인하는 단위 테스트 20개 통과
- 실제 launch·YAML·DDS 통신·파트 전환을 확인하는 통합 테스트 1개 통과
- 실제 bag 재생과 시뮬레이터 주행 검증은 아직 수행하지 않음
- 차선·라바콘·객체인식 노드가 연결되기 전에는 메인이 정지를 유지함

참고 자료:

- [패키지 상세 규격](../ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/README.md)
- [Notion 주행 데이터셋](https://app.notion.com/p/4263a284c19580a596e5de19ccf08273)
- [Notion 데이터 수집 절차](https://app.notion.com/p/4263a284c195800da4b3e5f5862ab3df)
