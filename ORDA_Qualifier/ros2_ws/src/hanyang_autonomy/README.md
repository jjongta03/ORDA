# ORDA 팀 통합 메인

## 신호등 크기 기준 추가 — 2026-12-03

기존 `/autonomy/perception/result` 입력과 `PerceptionResult` 규격을 유지합니다.
출발 허용·정지 요청·도착·차단봉·기존 속도 상한은 이 입력의 값을 그대로 사용합니다.
이 판단 입력이 없거나 오래되면 이전과 같이 정지를 유지하며, 원본 객체 검출로 대신 만들지 않습니다.

추가로 `/autonomy/perception/detections`에서 신호등 박스만 읽어 신호등 대기 상태와 속도 상한을 보정합니다.
신호등 박스가 없으면 기존 신호등 판단을 사용합니다. 사람·차량 검출만으로 정지하는 규칙은 추가하지 않습니다.

- `traffic_slow_height_ratio: 0.12`: 빨강·노랑·색 불명 신호의 감속 시작 비율
- `traffic_target_height_ratio: 0.238994`: 선택한 영상의 신호등 라벨 높이 약 86px / 360px, 약 24%
- `traffic_brake_lead_ratio: 0.0`: 정지 명령 기준은 `target - brake_lead`. 실제 주행 보정 전 초기값
- 같은 신호등의 초록이 0.3초 이상 지속되면 신호등 대기를 해제합니다. 기존 정지 요청·차단봉 대기는 해제하지 않습니다.
- 접근 중 신호를 잃거나 사용 중인 박스 정보가 오래되면 신호등 대기를 유지합니다.
- `/autonomy/main/status`의 `traffic`에서 관측 색·높이 비율·접근 단계를 확인할 수 있습니다.

박스 크기·ROI는 선택한 장면 기준 초기값이며 실제 모델 출력과 제동 응답은 아직 보정 전입니다.
객체인식 노드가 원본 검출만 발행하는 경우, 기존 판단 결과 토픽은 별도의 판단 코드에서 연결해야 합니다.

이 패키지는 **메인 담당자의 상태 판단·결과 선택·최종 차량 명령**을 구현합니다.
차선 검출, 라바콘 경로 계산, 객체 검출 모델은 각 파트가 구현해 아래 규격으로 연결합니다.
현재 launch는 메인·라바콘 관측·도로 진입 관측 노드를 실행합니다. 메인은 `/autonomy/cone/observations`의
중심 경로를 검증해 조향을 계산합니다. 일반 설정에서는 차선·객체인식 등 필수 입력이 준비되어야 출발합니다.
다른 파트 없이 수행하는 로컬 저속 시험은 `config/cone_test.yaml`과 명시적 활성화 서비스를 사용합니다.

라바콘 관측의 제안 규격·실행·미리보기·제약은 [라바콘 모듈 안내](../../../../docs/CONE_MODULE.md)를 참고하세요.

패키지 이름 `hanyang_autonomy`, 실행 파일 `launch/participant.launch.py`는 고정합니다.
추가 노드·모델도 이 패키지 안에 배치해야 제출에 포함됩니다. 다른 패키지 추가는 금지입니다.

## 구조와 담당 범위

```text
차선 파트 ── /autonomy/lane/result ───────┐
라바콘 관측 ─ /autonomy/cone/observations ─┼─ cone_control.py / main_node.py → /orda/vehicle/command
객체인식 파트 ─ /autonomy/perception/result ┘       │
                                                  └─ /autonomy/main/status → 기록·분석
```

| 파일 | 역할 |
| --- | --- |
| `hanyang_autonomy/main_node.py` | ROS 구독·발행, 센서 수신 확인, 상태 로그. 차량 명령의 유일한 발행자 |
| `hanyang_autonomy/decision.py` | ROS와 독립적인 상태머신, 모드별 속도 선택, 명령 변화 제한 |
| `hanyang_autonomy/protocol.py` | 팀 공통 결과 자료형, JSON 인코딩·검증, 토픽 이름 |
| `config/participant.yaml` | 속도, 신뢰도 기준, 타임아웃 등 조절값 |
| `launch/participant.launch.py` | 설정을 읽어 메인과 라바콘 관측 노드 실행. 팀 노드 추가 지점 |
| `test/` | 판단 로직 및 ROS launch·통신 검증 |

참고 저장소의 **ROS 입출력과 로직 분리, 모드별 제어 선택** 구조를 적용했습니다.
해당 저장소의 차량 속도값, IMU 기반 회전, 랩별 시나리오는 ORDA로 옮기지 않았습니다.

- 참고 코드: <https://github.com/doldolmeng2/2026-kookmin-contest-qualifier/tree/main/ericar/main/main>
- 데이터 수집 설명: <https://app.notion.com/p/4263a284c195800da4b3e5f5862ab3df>
- 주행 데이터셋 설명: <https://app.notion.com/p/4263a284c19580a596e5de19ccf08273>

## 팀 공통 규칙

- 세 결과 토픽의 ROS 타입은 모두 `std_msgs/msg/String`, 본문은 아래 JSON입니다.
  제출 패키지가 `ament_python`이고 별도 메시지 패키지를 제출할 수 없어 기존 타입을 사용합니다.
  배열 인덱스 대신 이름 있는 필드를 쓰고 `protocol.py`로 검증합니다.
- 조향은 **-100=왼쪽 끝, 0=직진, +100=오른쪽 끝**입니다. 픽셀 오차·라디안은 각 파트가 이 범위로 변환합니다.
- 속도는 **m/s**입니다. 각 파트는 선택적으로 상한만 제안하고 최종 속도는 메인이 결정합니다.
- `stamp`는 **실제 계산에 사용한 원본 센서의 `header.stamp`**입니다. `get_clock().now()` 사용 금지.
  여러 프레임을 사용하면 결과를 뒷받침하는 데이터의 나이를 숨기지 않도록 기준을 정해야 합니다.
- 런타임 결과는 새 센서를 처리하며 **권장 10 Hz 이상** 발행합니다. 2fps는 학습 이미지 추출 주기이며 실행 주기가 아닙니다.
- 검출 실패 때도 `valid: false`를 발행합니다. 마지막 정상값을 새 센서 시각으로 다시 포장하면 안 됩니다.
- 같은 센서 시각의 결과 재발행은 유효시간을 연장하지 않습니다. 늦게 도착한 과거 결과는 무시합니다.
- 모든 필수 센서(카메라·LiDAR·속도), 객체인식 결과, 현재 선택된 주행 결과가 필요합니다.
  초기 기준으로 0.5초 넘게 갱신되지 않으면 정지합니다. 처리 지연도 센서 시각 기준 0.5초 이하이어야 합니다.
- 차량 명령을 발행하는 노드는 **메인 하나뿐**입니다. 각 파트에서 `/orda/vehicle/command`를 발행하지 마세요.

### 2번 차선주행 파트

토픽: `/autonomy/lane/result`

```json
{
  "schema_version": 1,
  "stamp": {"sec": 12, "nanosec": 340000000},
  "valid": true,
  "steering_command": -15.0,
  "confidence": 0.9,
  "speed_limit_mps": null
}
```

`confidence`는 0~1이며 초기 사용 기준은 0.5 이상입니다.
`speed_limit_mps`는 선택 필드입니다. `null`/생략은 추가 제한 없음, 0은 정지입니다.
차선 기준(1차선·2차선·중앙선·최단)은 이 데이터셋의 주행 방식 구분이며 메인의 자동 모드가 아닙니다.
주행할 차선·경로 전략은 팀에서 정한 뒤 차선 노드의 설정 또는 별도 계약으로 확장하세요.

### 3번 라바콘 파트

기본 입력은 `/autonomy/cone/observations`입니다. 콘 좌표·좌우 배치·단면 중심·품질을 전달하며
속도·조향은 메인이 결정합니다. 필드와 로컬 시험 절차는 [라바콘 모듈 안내](../../../../docs/CONE_MODULE.md)를 참고하세요.
관측 기반 연결은 새 콘 측정으로 끝부분을 추종하고, 아스팔트 진입까지만 확인해 인계합니다.
이후 주행은 다른 담당자의 `/autonomy/lane/result`를 선택하며 입력이 없으면 정지합니다.
단순한 콘 소실을 완료로 처리하지 않습니다. [아스팔트 진입 인계](../../../../docs/CONE_EXIT_INTEGRATION.md)를 참고하세요.

아래는 `cone_input_mode: legacy`로 선택하는 기존 `/autonomy/cone/result` 계약입니다.
차선과 같은 필드에 다음 두 값을 추가합니다.

```json
{
  "schema_version": 1,
  "stamp": {"sec": 12, "nanosec": 340000000},
  "valid": true,
  "steering_command": 20.0,
  "confidence": 0.9,
  "speed_limit_mps": 0.5,
  "active": true,
  "completed": false
}
```

- `active: true`: 라바콘 통로를 확인했고 조향 결과를 사용해도 된다는 제어 요청입니다.
  차단봉이 열렸다는 사실만으로 이 값을 켜면 안 됩니다.
- `completed: true`: 구간을 실제로 빠져나왔다고 확정한 결과입니다. 완료 후 메인이 `LANE`으로 돌아올 때까지 유지해 발행합니다.
  완료 보고도 `valid: true`, 충분한 신뢰도를 갖춰야 합니다.
- 라바콘을 잠깐 놓치면 `valid: false`이며, **놓침을 완료로 바꾸지 않습니다.** 제어 요청을 취소한 `active: false`도 완료 전에는 정지 조건입니다. 메인은 같은 구간을 유지합니다.
- 이 초기 구조는 한 실행당 라바콘 구간 1회를 처리합니다. 완료 후 다시 `active`가 와도 재진입하지 않습니다.
  여러 구간·여러 랩이 필요하면 이후 `mission_id`와 구간 상태를 추가해야 합니다.

### 4번 객체인식·데이터 파트

토픽: `/autonomy/perception/result`

```json
{
  "schema_version": 1,
  "stamp": {"sec": 12, "nanosec": 340000000},
  "valid": true,
  "start_allowed": true,
  "stop_required": false,
  "traffic_signal": "none",
  "speed_limit_mps": null,
  "barrier_state": "none",
  "barrier_in_path": false,
  "finish_confirmed": false
}
```

| 필드 | 계약 |
| --- | --- |
| `valid` | 이번 센서에 대한 상황 판단을 사용할 수 있는지. 모델 미준비·처리 실패 시 false |
| `start_allowed` | 첫 출발 허용. 별도 출발 조건이 없으면 안전한 준비 상태에서 true. 출발 후에는 메인이 기억함 |
| `stop_required` | 진행 경로의 사람·차량 등으로 즉시 정지가 필요한지. 단순히 화면에 보이는 것과 구분 |
| `traffic_signal` | `none`: 적용할 신호 없음, `unknown`: 신호가 있으나 색 불명, `red` / `yellow` / `green` |
| `speed_limit_mps` | 접근 위험 등에 따른 속도 상한. 거리·경로 판단 로직이 결정 |
| `barrier_state` | `none` / `unknown` / `closed` / `open` |
| `barrier_in_path` | 지금 차량 경로에서 정지 판단에 적용할 차단봉인지. 멀리 보이는 박스와 구분 |
| `finish_confirmed` | 실제 도착 조건을 충족했는지. 체커보드가 화면에 처음 보였다는 뜻이 아님 |

`barrier_state`, `barrier_in_path`, `finish_confirmed`는 생략하면 각각 `none`, false, false입니다.
앞의 출발·정지·신호 필드는 명시해야 합니다.

메인으로 넘길 값은 **박스 목록 자체가 아니라 주행에 사용할 상황 판단**입니다.
차·사람의 경로 침범, 신호등 적용 여부·색, 도착 근접 조건은 객체인식 결과와 LiDAR 등을 이용한 어댑터에서 정해야 합니다.
현재 메인은 거리 추정·차량 회피 경로를 생성하지 않으며, 위험 시 정지하는 기본 동작을 제공합니다.
상세 박스·클래스·거리·원본 영상 기록은 별도 토픽/노드로 보존하세요.

## Python 발행 예시

각 파트의 ROS 노드에서 아래 패턴을 사용합니다. 실제 검출 알고리즘은 각 파트가 구현합니다.

```python
from std_msgs.msg import String
from hanyang_autonomy.protocol import (
    LANE_TOPIC, PERCEPTION_TOPIC, DrivingResult, PerceptionResult, encode_result,
)

# __init__
self.result_pub = self.create_publisher(String, LANE_TOPIC, 1)

# 새 카메라 프레임을 실제로 처리한 뒤
stamp_ns = image_msg.header.stamp.sec * 1_000_000_000 + image_msg.header.stamp.nanosec
result = DrivingResult(
    stamp_ns=stamp_ns, valid=detected,
    steering_command=steering if detected else 0.0,
    confidence=confidence if detected else 0.0,
)
self.result_pub.publish(String(data=encode_result(result)))

# 객체인식 노드는 PERCEPTION_TOPIC 발행자를 만들고 다음 결과를 사용
result = PerceptionResult(
    stamp_ns=stamp_ns, valid=perception_ready,
    start_allowed=start_allowed, stop_required=stop_required,
    traffic_signal=signal_color,
    barrier_state=barrier_state, barrier_in_path=barrier_in_path,
    finish_confirmed=arrival_confirmed,
)
```

## 메인 상태 전환

기본 흐름: `WAIT → LANE → CONE(active) → LANE(completed)`.
`initial_drive_mode: cone`이면 출발 후 CONE부터 시작합니다. 이는 설정 가능한 골격이며 코스 순서의 확정이 아닙니다.

- `WAIT`: 첫 출발 허용을 기다림. 명령은 0.
- `LANE` / `CONE`: 해당 파트의 신선하고 유효한 조향값을 선택.
- `SIGNAL_WAIT`: 빨강·노랑 또는 적용할 신호의 색 불명(`unknown`)이면 대기. 신호 소실로 출발하지 않고 명시적 초록을 기다림.
- `BARRIER_WAIT`: 경로에 있는 닫힌/상태 불명 차단봉 앞 대기. 명시적 열림을 기다림.
- `SAFE_STOP`: 센서·필수 결과 누락/지연/오류/낮은 신뢰도, 또는 `stop_required`. 정상 판단이 돌아오면 기존 구간 재개.
- `FINISHED`: 출발 이후 유효한 `finish_confirmed`가 오면 정지 상태 고정. 다시 출발하려면 세션 재실행.

필수 데이터 검사와 위험 정지는 일반 주행보다 우선합니다. 출발 허용·초록불·차단봉 열림이 위험 정지를 덮어쓰지 않습니다.
콘 완료 후 차선 결과가 아직 없으면 직진을 추정하지 않고 정지합니다.

모드별 기본 속도를 조향 크기에 따라 낮추고, 최대 속도·주행 파트 상한·객체인식 상한 중 가장 낮은 값을 적용합니다.
가속과 조향 변화는 제한하고, 정지 및 속도 상한 감소는 즉시 명령에 반영합니다.
이는 **명령값**에 대한 보장으로, 실제 차량의 제동거리·조향응답은 시뮬레이터에서 검증해야 합니다.

## 데이터셋 적용 시 주의

Notion의 주행 데이터셋 설명 기준입니다. 첨부 ZIP 내부까지 검증한 결과는 아닙니다.

| ID | 학습 클래스 | 메인에 전달하기 전에 필요한 판단 |
| --- | --- | --- |
| 0 | `person` | 진행 경로 위험 여부 → `stop_required` / 속도 제한 |
| 1 | `vehicle` | 정지·추종 필요 여부 → `stop_required` / 속도 제한 |
| 2 | `traffic_light` | **색상은 라벨에 없음**. 신호등 ROI에서 색을 별도 판별 → `traffic_signal` |
| 3 | `finish_line` | 멀리 보이는 검출과 실제 도착을 구분 → `finish_confirmed` |
| 4 | `barrier_closed` | 현재 진행 경로와의 관계 → `barrier_state`, `barrier_in_path` |
| 5 | `barrier_open` | 열린 상태 확인 → `barrier_state` |

콘과 일반 횡단보도는 이번 6개 라벨에 없습니다. 콘 경로는 LiDAR 또는 별도 인식·라벨이 필요합니다.
347장(학습 259 / 검증 88)의 2fps 이미지는 인식 개발용으로 쓰고, 메인 시간축·누락·전환 검증에는 원본 bag을 사용하세요.
주행 단위 train/val 분리를 유지해야 인접 프레임이 양쪽에 섞이는 것을 피할 수 있습니다.

## 실행·연결

Windows에서는 기존 `실행.bat`을 사용합니다. 메인은 추가 키 입력 없이 결과 토픽에 따라 동작합니다.
팀 노드의 console script를 `setup.py`에 등록하고 `participant.launch.py`에 Node 액션을 추가해야 전체가 함께 실행됩니다.
구현된 라바콘 관측 노드 외에 아직 존재하지 않는 팀 노드나 가짜 인식 노드는 자동으로 실행하지 않습니다.

```bash
ros2 launch hanyang_autonomy participant.launch.py
# 별도 설정 파일
ros2 launch hanyang_autonomy participant.launch.py params_file:=/absolute/path/participant.yaml
# 상태/정지 이유 확인 (동일 ROS 환경과 ROS_DOMAIN_ID=42 설정 후)
ros2 topic echo /autonomy/main/status
```

설정은 ROS의 읽기 전용 파라미터로 실행 시작 시 고정합니다. `use_sim_time`은 false만 지원합니다.
YAML을 수정하고 재실행하세요. 기본 속도는 통합용 초기값이며 대회 기록을 위한 튜닝값이 아닙니다.

`/autonomy/main/status`에는 현재 모드·원래 주행 구간·정지 이유·현재 속도·발행 명령·센서 시각·결과 수신 나이가 들어 있습니다.
데이터 담당자는 센서 3개, 결과 토픽 3개, 메인 상태, 차량 명령을 함께 bag에 기록하면 판단을 추적할 수 있습니다.
판단 코드는 bag을 직접 기록하지 않아 대용량 디스크 쓰기가 제어 주기를 막지 않습니다.

bag 재생 검증은 시뮬레이터를 종료하고 별도 ROS domain에서 실행하세요.
이 메인은 수신 유효시간을 단조 시계로, 센서·결과의 나이는 원본 header로 검사합니다. `/clock`을 사용하지 않습니다.
실시간 1배속을 기준으로 설정되어 있으며 느린 재생·일시정지 시 타임아웃 정지가 발생할 수 있습니다.
bag을 되감거나 `--loop`할 때는 각 회차마다 메인과 인식 노드를 재시작하세요. 도착·구간 완료 및 센서 시각을 자동 초기화하지 않습니다.
기존 수동 주행 bag은 입력 재현 자료이며, 새 자율주행 명령에 따라 센서가 달라지는 폐루프 주행 성능까지 증명하지는 않습니다.

## 검증

2026-12-03 별도 가변 속도 시험 프로필 cone_fast_test.yaml·cone_fast_observer.yaml을 추가했다.
기존 저속 설정은 보존한다. 새 모드는 곡률·관측 거리·제동 여유·원본 LiDAR로 속도를 제한하고
속도에 따라 조향 목표 거리를 조절한다. 80km/h 상한의 실제 주행에서 최고 20.42km/h,
아스팔트 진입·인계 16.05초를 확인했다. 상세 실행과 한계는 저장소의 docs/CONE_SPEED_TUNING.md를 참고한다.

패키지 루트에서 ROS 없이 판단 로직을 확인할 수 있습니다.

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. python3 -m unittest discover -s test -p test_decision.py -v
```

빌드 후 설치 환경을 source한 WSL에서는 다음 통합 검증을 실행합니다.
실제 launch, YAML 전달, DDS 통신, 구간 전환, 정지, stamp/sequence를 확인하며 시뮬레이터는 실행하지 않습니다.

```bash
ROS_DOMAIN_ID=142 ROS_LOCALHOST_ONLY=1 python3 -m unittest discover -s test -p test_ros_integration.py -v
```

공식 제출 구조 검사와 빌드는 상위 배포판의 `scripts/validate.sh`와 `실행.bat` 절차를 유지합니다.
최종 차량 명령은 원래 규격대로 최신 센서 stamp 복사, `frame_id=base_link`, 증가하는 sequence를 사용합니다.

## 객체인식 노드

6클래스 YOLO11n 가중치는 기본 v1 `models/best.pt`와 추가 학습 v2 `models/best_v2.pt`입니다.
ROS 노드를 실행하는 Python 환경에 `ultralytics`, `scipy`, `Pillow`가 필요합니다.
학습 환경의 Ultralytics 버전은 8.4.220입니다. `config/participant.yaml`의 `object_detection.ros__parameters.model_path`를 바꾸고 재실행하면 모델이 전환됩니다. 상대 경로는 설치된 패키지의 공유 폴더를 기준으로 해석하며 절대 경로도 사용할 수 있습니다.
participant launch가 객체인식 노드를 함께 실행합니다.

### 상세 검출 토픽

`/autonomy/perception/detections`는 카메라 프레임당 JSON 메시지 하나를 발행합니다.
`ros2 topic echo /autonomy/perception/detections --once`로 확인할 수 있습니다.

- 프레임 최상위의 `image_width`와 `image_height`는 입력 카메라의 원본 해상도이며 단위는 픽셀입니다.
  `stamp.sec`, `stamp.nanosec`, `frame_id`는 원본 카메라 헤더에서 가져옵니다.
- `objects` 배열에는 같은 클래스의 객체도 각각 별도 항목으로 들어갑니다. 각 항목에는
  `label`, `confidence`, `xyxy`, `signal_color`가 있습니다.
- `xyxy`는 원본 영상의 픽셀 좌표 `[x1, y1, x2, y2]`입니다. 좌상단이 원점이고,
  x는 오른쪽, y는 아래쪽으로 증가합니다. 폭은 `x2 - x1`, 높이는 `y2 - y1`입니다.

객체인식 노드는 영상 관측 결과를 발행합니다. 신호등 색은 신호등 객체별로 제공합니다.
메인이 주행 판단에 사용하는 `/autonomy/perception/result`는 별도의 판단 노드에서
발행해야 합니다. 현재 메인에 해당 결과가 들어오지 않으면 `SAFE_STOP`으로 전환합니다.

### 첫 번째 파란 차량 후보

상세 검출의 객체별 first_car는 불리언입니다. vehicle로 검출된 박스에서 파란색이
충분히 확인되면 true를 보냅니다. 나머지 객체에는 false를 보냅니다.
label은 vehicle로 유지됩니다. first_car는 프레임 단위의 색상 관측이며,
파란 차량이 여러 대면 여러 항목이 true일 수 있습니다.
회피 진입 여부는 이 관측을 받는 쪽에서 결정합니다.
# 주행·디버깅 프로필

공식 실행기의 `participant.launch.py`는 주행용 `drive.launch.py`와 같은 구성을 사용합니다.
별도 ROS 환경에서 디버깅할 때는 기존 메인을 종료하고 `ros2 launch hanyang_autonomy debug.launch.py`로 대체 실행하세요.
주행 단계에 따라 차선·도로 관측의 계산 빈도를 조절하며, 안전 판단과 원본 stamp·기존 시간 제한은 유지합니다.
디버그 영상은 구독자가 있을 때만 기본 2Hz로 만듭니다. `stage_aware_processing:=false`로 새 처리 조절만 끌 수 있습니다.
