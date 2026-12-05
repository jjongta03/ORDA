# 차선주행 파트 (lane_node)

노란 중앙선(점선)을 따라가는 조향값을 계산해 `/autonomy/lane/result`로 발행합니다.
차량 명령은 발행하지 않으며, 최종 속도·조향은 메인이 결정합니다.

## 처리 흐름

```
카메라(640x360 rgb8)
 → ① 색검출   lane/lane_mask.py   HSV 노란색 + 거리 대비 크기 필터(노란 차량 제거)
 → ② BEV      lane/bev.py         카메라 모델 기반 버드아이뷰 (X 오른쪽+, Z 전방+, m)
 → ③ 피팅     lane/lane_fit.py    X(Z) = a + bZ + cZ² 를 칼만 필터로 추정 (점선 공백 보완, 게이팅)
 → ④ 제어     lane/controller.py  전방 주시점 PD (+ 선택적 곡률 피드포워드)
 → DrivingResult(JSON) → /autonomy/lane/result
```

`hanyang_autonomy/lane/` 는 ROS에 의존하지 않습니다. `lane_node.py` 는 ROS 입출력만 담당합니다.

## 근거가 되는 측정값

| 항목 | 값 | 출처 |
| --- | --- | --- |
| 노란 중앙선 HSV | H 15~24, S ≥120, V ≥80 | 2fps 이미지 347장 실측 (중앙선 H=18/23) |
| 노란 차량 | H=20/26 → 색으로 분리 불가 | 크기 필터로 제거 (347장 중 차선 오제거 0) |
| 초점거리 | 180 / tan 31° ≈ 299.6 px | 룰북 수직 화각 62° |
| 카메라 피치 | ≈ 0° | 소실점 실측 (319.6, 179.6) |
| 카메라 높이(지면) | 약 1.4 m **(추정 ±0.1)** | bag 속도·LiDAR 비교. 룰북 1.18 m 는 차량 원점 기준으로 보임 |

카메라 높이는 BEV의 모양에는 영향이 없고 미터 스케일(약 ±7%)에만 영향을 줍니다.

bag 4개(5,523프레임) 오프라인 검증: 라바콘 구간(차선 없음)을 뺀 거의 전 구간에서 신뢰도 0.5 이상,
예측 대비 측정 횡오차 중앙값 약 2 cm / p95 약 0.25 m.

## 발행 규격

| 필드 | 값 |
| --- | --- |
| `stamp` | 사용한 카메라 이미지의 `header.stamp` |
| `valid` | 중앙선 추정 성공 여부. 실패·차선 없음(라바콘 구간 등)이면 false |
| `steering_command` | −100(왼쪽) ~ +100(오른쪽) |
| `confidence` | 칼만 필터 불확실성 기반 0~1. (재)초기화 직후 3회 측정까지는 낮게 나옴 |
| `speed_limit_mps` | `max_lat_accel > 0` 일 때만 곡률 기반 상한 제안. 기본은 제안 안 함 |

## 파라미터 (`config/participant.yaml` 의 `lane_node`)

| 이름 | 기본값 | 의미 |
| --- | --- | --- |
| `lane_offset_m` | -2.0 | 중앙선 기준 주행 라인 (0 = 중앙선 위, + = 오른쪽). -2.0 = 1차선 중앙 |
| `lookahead_base_m`, `lookahead_gain_s` | 4.0, 0.25 | 주시거리 L = base + gain × 속도 |
| `lookahead_min_m`, `lookahead_max_m` | 4.0, 12.0 | L 범위 |
| `k_e` | 20.0 | 횡오차 게인 [cmd/m] — **초기값, 튜닝 필요** |
| `k_psi` | 30.0 | 방향오차 게인 [cmd/rad] — **초기값, 튜닝 필요** |
| `k_ff` | 0.0 | 곡률 피드포워드 게인. 커브에서 바깥으로 밀리면 올려 본다 |
| `ff_preview_sec` | 0.4 | 피드포워드 곡률을 보는 시간 앞 |
| `max_lat_accel` | 0.0 | >0 이면 v ≤ √(a/κ) 속도 상한 제안 |
| `publish_debug` | false | true 면 `/autonomy/lane/debug_image` 발행 (제출 시 false) |

`steering_command` 와 실제 회전반경의 관계는 아직 측정하지 않았습니다. 커브 추종이 부족하면 측정 후 피드포워드를 매핑 기반으로 바꿉니다.

## 테스트

### 1. 단위 테스트 (ROS 불필요)

패키지 루트(`ros2_ws/src/hanyang_autonomy`)에서:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. python3 -m unittest test.test_lane -v
```

합성 영상으로 부호(오른쪽 선 → 오른쪽 조향), 커브 검출, 오프셋, 차선 소실, 노란 차량 제거를 확인합니다.

### 2. 시뮬레이터 주행 시험 (차선만, 메인 없이)

`dev_tools/lane_drive_test.py` 가 차선 결과로 **차량 명령을 직접** 보냅니다 (개발 전용, 제출 패키지 밖).
신호등·보행자·장애물은 보지 않으며, 메인 노드와 동시에 실행하면 안 됩니다 (명령 발행자 1개 규정).

```bash
# 최초 1회: 공식 패키지만 담은 WSL 작업공간 (DIST = 공식 배포본 ORDA_Qualifier 경로)
mkdir -p ~/orda_ws/src && cd ~/orda_ws/src
cp -r "$DIST"/ros2_ws/src/orda_interfaces "$DIST"/ros2_ws/src/orda_runtime .
ln -s /opt/hanyang-qualifier/ros_tcp_endpoint ros_tcp_endpoint
cd ~/orda_ws && colcon build && echo 'source ~/orda_ws/install/setup.bash' >> ~/.bashrc

# 터미널 1: 시뮬레이터 연결 서버
ros2 launch orda_runtime runtime.launch.py
# Windows: 시뮬레이터 실행 (수동연습.bat 또는 simulator/ORDA_Qualifier.exe)
# 터미널 2: 차선 단독 주행 (저장소 루트에서)
python3 dev_tools/lane_drive_test.py --speed 2 --show
```

- `--show`: 디버그 창 (초록 곡선 = 추정 중앙선, 노란 점 = 사용한 선분, 빨간 점 = 버린 덩어리, 분홍 원 = 전방 주시점)
- 창에서 `space` 일시정지/재개, `q` 종료 (종료 전 정지 명령 전송)
- 게인은 코드 수정 없이 옵션으로 바꿀 수 있습니다: `--k-e`, `--k-psi`, `--k-ff`, `--lookahead-base`, `--lookahead-gain`, `--offset`, `--max-lat-accel`
- 신뢰도가 `--min-conf`(기본 0.5) 미만이면 정지합니다.
- 좋은 값을 찾으면 `config/participant.yaml` 의 `lane_node` 파라미터에 옮깁니다.

## 1차선 주행 (기본값)

- 코스가 반시계 방향이라 커브가 전부 왼쪽 → 왼쪽(1차선)이 안쪽이라 주행 거리가 짧다.
  대략 오프셋 × 한 바퀴 총 회전각(2π) ≈ 2 m × 6.3 ≈ 12.6 m/랩 단축 (22 m/s 기준 약 0.6초/랩, 추정)
- 룰북 3.3-③: 차선 이탈·중앙선 침범은 페널티 없음. 코스 이탈로 복구될 때만 +10초
- 오프셋 -2.0 m 근거: bag `좌측주행`에서 사람이 중앙선 왼쪽 약 2.0 m(직선 1.3~2.5 m)를 유지
- 주의: 전방 주시 제어 특성상 커브에서 목표보다 약 0.7~0.9 m 안쪽으로 더 들어간다 (최고속도 기록 기준).
  커브에서 차가 중앙선 왼쪽 약 2.7~2.9 m까지 가므로, 시뮬레이터 RECOVERIES 가 올라가면 오프셋을 -1.5 쪽으로 줄인다
- 재초기화 시 선분 탐색 범위를 차량 정면 ±3.5 m 로 넓혔다 (1차선에서 중앙선이 2~3 m 오른쪽에 있으므로)

## 튜닝 순서 (권장)

1. `--speed` 를 낮게(1~3 m/s) 두고 직선에서 `k_e` 를 올려 중앙선에 붙는지 본다. 좌우로 흔들리면 `k_psi` 를 올린다.
2. 커브에서 바깥으로 밀리면 `k_ff` 를 올리거나 주시거리를 늘린다. 안쪽으로 파고들면 반대.
3. 속도를 단계적으로 올리며 1~2 를 반복한다. 속도가 오를수록 주시거리를 늘리는 쪽이 안정적이다.

## 알려진 한계

- 차선이 없는 라바콘 구간에서는 `valid: false` (라바콘 파트가 담당).
- 피팅의 차량 회전 보정은 "차량이 차선 곡률을 따라 돈다"는 가정을 쓴다. 조향 매핑을 측정하면 `LaneFitter.step(yaw=...)` 로 실제 회전량을 넣을 수 있다.
- bag 검증은 수동 주행 데이터 기준이다. 폐루프 성능은 시뮬레이터에서 확인해야 한다.

## 정지 장애물 회피 (1차 실험용)

`lane/avoidance.py`는 LiDAR 점을 중앙선 기준으로 묶어 주행 통로의 장애물을 찾습니다. 분류되지 않은 장애물은 회피하지 않고 속도 상한 0을 제안합니다. 정지차량으로 확인된 경우에만 목표 오프셋을 정하고 서서히 변경합니다. 복귀에는 속도 적분뿐 아니라 별도의 통과 확인과 기본 경로의 근거리 점검이 필요합니다. 최종 차량 명령은 메인이 발행합니다.

회피 기능은 기본적으로 꺼져 있습니다 (`avoid_enabled: false`). 차폭, 도로 경계, LiDAR 전후 위치와 각도 부호는 검증되지 않은 초기값이므로 실제 측정과 bag·시뮬레이터 시험 후 활성화하세요. 개발용 단독 시험은 `python3 dev_tools/lane_drive_test.py --speed 1 --avoid --verbose`이며, 메인과 동시에 실행하면 안 됩니다. `--road-min`, `--road-max`는 중앙선 기준 좌우 도로 경계입니다.

현재 객체인식 계약에는 장애물별 정지차량 확인이나 통과 확인이 없고, 이 값들은 노드에 연결되어 있지 않습니다. 따라서 현재 연결 상태에서는 장애물 앞에서 정지하며 자동 회피를 시작하거나 완료하지 않습니다. 보행자 정지는 메인의 객체인식 결과가 우선합니다. 장애물 뒤쪽과 노면 경계는 직접 관측하지 못하고 초기값도 튜닝 전이므로, 확인 신호의 출처·센서 시각·대상 일치 기준을 팀과 정하고 시뮬레이터에서 검증해야 합니다.

### bag 시각화

`dev_tools/inspect_avoidance_bag.py`는 ROS 없이 MCAP bag의 카메라와 가장 최근 LiDAR를 나란히 그립니다. 차선 피팅은 bag 시작부터 순서대로 처리하며, 출력 시각은 bag 시작 기준입니다. 노란색은 중앙선, 파란색은 기본 주행 통로, 자홍색은 회피 목표, 빨간 점은 통로 안 LiDAR 점입니다. 빨간 점 자체는 확정된 장애물이라는 뜻은 아닙니다.

작업 폴더에 설치한 의존성을 사용하는 PowerShell 실행 예:

```powershell
$env:PYTHONPATH = '.local_deps'
python dev_tools/inspect_avoidance_bag.py 'C:\Users\ysjin\Desktop\3학년 1학기\ORDA_자료\orda_bags\중앙선' --start 10 --end 16 --interval 0.5
```

의존성이 없다면 별도 가상환경에 `rosbags`, `opencv-python-headless`, `numpy`를 설치하세요. 이미지는 기본적으로 `.avoidance_debug`에 저장되며 Git에는 포함되지 않습니다. bag은 수동 주행 기록이므로 회피 명령을 반영한 폐루프 성능 검증은 아닙니다.
