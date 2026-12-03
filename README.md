# ORDA 팀 메인 제어

차선주행·라바콘·객체인식 결과를 받아 최종 차량 명령을 발행하는 ROS 2 Jazzy 메인 코드입니다.

- [팀원 전달 사항](docs/TEAM_HANDOFF.md): 파트별 구현 범위와 연결 규격
- [라바콘 메인 인계·실행](docs/CONE_MAIN_HANDOFF.md): 최종 모듈 적용, 완료 상태, 후속 차선 연결, 일반·로컬 실행
- [시뮬레이터 물리 사용 모드](docs/CONE_SIMULATOR_DYNAMICS.md): 자체 가속·곡률 속도 제한 없이 목표 명령 전달, 검사 완료·실주행 재검증 필요
- [라바콘 가변 속도·실주행](docs/CONE_SPEED_TUNING.md): 80km/h 상한 시험, 실제 최고 20.42km/h·16.05초 인계 결과
- [라바콘 관측 모듈](docs/CONE_MODULE.md): Notion의 새 역할 분담에 맞춘 LiDAR 관측 프로토타입과 제안 규격
- [실제 데이터 튜닝 결과](docs/CONE_TUNING.md): 라바콘 녹화본 기반 보정, 재생 검증, 평가 재현 방법
- [시뮬레이터 주행 시험](docs/CONE_LIVE_TEST.md): 메인 연결, 곡선 보정, 실제 주행 결과와 한계
- [아스팔트 진입 인계](docs/CONE_EXIT_INTEGRATION.md): 마지막 정지 원인, 통로 끝 추종, 도로 진입 확인·후속 담당자 인계
- [최종 수정본 실주행](docs/FINAL_HANDOFF_TEST.md): 새 시뮬레이터에서 통로 통과·아스팔트 진입·인계 후 정지 검증
- [패키지 상세 설명](ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/README.md): 메시지 예시, 설정, 실행, 검증
- [메인 ROS 노드](ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/hanyang_autonomy/main_node.py)
- [판단·제어 로직](ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/hanyang_autonomy/decision.py)
- [공통 결과 자료형](ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/hanyang_autonomy/protocol.py)

## 적용 방법

공식 Windows 배포 ZIP으로 설치를 완료한 환경에서 사용합니다. 이 저장소에는 참가자 메인 패키지만 포함하며, 시뮬레이터와 운영진 패키지는 공식 배포본을 사용합니다.

1. 이 저장소의 `ORDA_Qualifier/ros2_ws/src/hanyang_autonomy`를 공식 배포본의 같은 경로에 적용합니다. 기존 팀원 코드가 있다면 파일을 비교해 통합하세요.
2. 팀원 노드의 실행 항목을 `setup.py`에 등록하고 `launch/participant.launch.py`에 추가합니다.
3. 공식 배포본의 `실행.bat`으로 빌드·실행합니다.

현재 launch는 메인·라바콘 관측·도로 진입 관측 노드를 실행합니다. 라바콘 관측은 콘 좌표·배치를
`/autonomy/cone/observations`로 발행하며, 메인이 이 경로를 검증하고 조향을 계산합니다.
일반 설정에서는 차선·객체인식 필수 입력도 필요합니다. 명시적 로컬 시험 모드에서
다른 파트 없이 라바콘 구간의 저속 제어를 검증할 수 있습니다.

## 현재 검증 범위

사용자 요청으로 자체 가속·곡률·제동 모델의 추가 속도 제한을 우회하는 별도 모드를 추가했습니다.
관련 단위·ROS 통합 65개 및 구조 검사를 통과했으며, 새 모드의 실제 주행은 아직 검증하지 않았습니다.

2026-12-03 가변 속도 시험에서는 80km/h 상한으로 실제 최고 20.42km/h·16.05초 인계를 확인했습니다.
충돌·복구 추가 없이 후속 입력 부재 시 정지했습니다. 80km/h 도달을 검증한 결과는 아닙니다.
최신 설정·검사·주행 기록은 [가변 속도·실주행](docs/CONE_SPEED_TUNING.md)을 참고하세요.

2026-11-30 실제 시뮬레이터에서 통로 추종·도로 진입 자료를 수집하고 최종 인계 조건을 연결했습니다.
담당 범위는 아스팔트 도로 진입 확인까지이며, 이후 주행은 다른 담당자의 결과를 사용합니다.
최종 단위·ROS 통합·원본 bag 재생 검사 79개를 통과했습니다.
최종 수정본으로 새 실주행에서도 약 124초·속도 적분 약 52.7m 뒤 인계했고, 외부 입력 없이 정지하는 것을 확인했습니다.
충돌 계수는 0→0, 복구 계수는 1→1이었다. 다른 정렬과 반복 주행 검증은 추가로 필요합니다.
초기 주행 기록과 최신 검증 범위는 연결된 문서를 참고하세요.
