# 시뮬레이터 물리에 맡기는 라바콘 모드

2026-12-03. 자체 가속·곡률·가시거리·제동 모델에 따른 추가 속도 제한을 적용하지 않는 모드다.
차량에는 목표 속도와 조향만 전달하고 실제 가속·제동·조향 변화는 공식 시뮬레이터가 처리한다.

2026-12-04: 같은 시험 프로필에 [라바콘 가상 중앙선](CONE_VIRTUAL_LANE.md) 추정·조향을 적용했다.
속도·가속 위임은 그대로 유지하며, 아래 첫 버전의 실주행 결과와 구분한다.

## 적용하는 값

공급된 룰북의 전진 최고속도는 80km/h(약 22.22m/s), 가속은 5m/s², 제동 감속은 20m/s²,
조향 변화 제한은 초당 200명령 단위다. 차량 명령에는 가속도 필드 없이 target_speed_mps와
steering_command가 있다. 따라서 5/20/200을 참가자 코드에서 다시 제한하지 않고 시뮬레이터에 맡긴다.

cone_use_simulator_dynamics=true이면 다음이 적용된다.

- TRACK·TAIL·MERGE의 유효한 진행 명령은 공식 80km/h 목표를 사용한다.
- 메인의 자체 가속 상승 제한·조향 변화 제한과 기존 낮은 순항 상한을 우회한다.
- 곡률·관측 경로 길이·신뢰도 점수에 비례한 가변 속도 상한을 사용하지 않는다.
- 인계 접근 시 기존 0.35m/s로 미리 감속하는 동작도 사용하지 않는다.
- 입출력은 공식 범위(전진 약 22.22m/s, 조향 -100~100)를 유지한다.
- 경로 유효성·센서 시각·장애물 정지·인계 완료 후 후속 입력 선택은 유지한다.
  일반 모드의 객체인식 정지·속도 지시는 계속 우선한다.

정지 명령을 내렸을 때 실제 제동은 시뮬레이터가 처리한다.
명령의 목표 속도를 즉시 80km/h로 보내는 것과 실제 속도가 순간적으로 80km/h가 되는 것은 다르다.

조향 목표 거리는 현재 속도에 따라 조절한다. 차량 폭·여유·경로 유효성 설정은 장애물·경로 판단용이며
추가 가속·제동 또는 순항 속도 모델이 아니다. 차선 담당자의 제어 제한은 변경하지 않는다.

## 실행

공식 배포본에 참가자 패키지를 통합·빌드하고 ROS 환경을 source한다.
기존 메인을 종료한 뒤 메인 하나만 실행한다.

```bash
ros2 launch hanyang_autonomy participant.launch.py \
  params_file:="$(ros2 pkg prefix --share hanyang_autonomy)/config/cone_simulator_test.yaml" \
  cone_params_file:="$(ros2 pkg prefix --share hanyang_autonomy)/config/cone_fast_observer.yaml"
```

수동으로 입구에 정렬하고 정지·MANUAL OFF 후 별도 같은 ROS 환경 셸에서 실행한다.

```bash
ros2 service call /autonomy/main/enable_cone_test std_srvs/srv/SetBool '{data: true}'
ros2 topic echo /autonomy/main/status
# 종료
ros2 service call /autonomy/main/enable_cone_test std_srvs/srv/SetBool '{data: false}'
```

상태의 cone_use_simulator_dynamics=true, 정상 진행 시 cone_speed_plan.reason=simulator_dynamics를 확인한다.
원본 LiDAR의 경로 내 장애물이 정지 범위에 있으면 path_obstacle_stop으로 목표 0을 보낸다.
HANDOFF 뒤 후속 차선 입력이 없으면 메인은 정지한다. 이 로컬 시험 프로필은 다른 파트 없이
라바콘만 시험하는 용도이며 전체 대회 설정은 기존 필수 팀 입력을 연결해야 한다.

## 검증 범위

새 모드와 기존 판단·관측·인계 관련 단위·ROS 통합 검사 65개 및 공식 구조 검사를 통과했다.
의도적으로 기존 max_speed_mps=0.1, 가속 제한 0.01 등의 작은 값을 넣어도 새 CONE 모드에서는
첫 진행 명령부터 공식 목표를 보내는 것을 확인했다. 조향 변화도 참가자 코드에서 추가로 제한하지 않는다.
장애물·센서 소실·외부 정지 지시, 기존 차선 모드 제한의 유지도 검사했다.

이 검사는 별도 ROS domain의 소프트웨어·메시지 검사이며 새 모드의 실제 주행 성공을 의미하지 않는다.
첫 버전의 2026-12-03 실주행에서는 실제 최고 52.56km/h에 도달했으나 경로 소실로 정지했다.
충돌 0→7, 복구 2→3이며 아스팔트 진입·인계에 실패했다. 목표 속도 상한 우회가 통과 성공을 보장하지 않는다.
이후 가상 중앙선 수정본의 검증 범위는 위의 별도 문서에 기록한다.
기존 최고 20.42km/h·16.05초 기록은 [자체 가변 속도 모드](CONE_SPEED_TUNING.md)의 결과다.
기존 cone_fast_test.yaml은 그 비교·재현을 위해 유지하며 새 모드에서는 위의 다른 프로필을 선택한다.
