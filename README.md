# ORDA 팀 메인 제어

차선주행·라바콘·객체인식 결과를 받아 최종 차량 명령을 발행하는 ROS 2 Jazzy 메인 코드입니다.

- [팀원 전달 사항](docs/TEAM_HANDOFF.md): 파트별 구현 범위와 연결 규격
- [차선주행 파트](docs/LANE.md): 중앙선 검출·BEV·경로 피팅·조향, 시뮬레이터 시험 방법
- [패키지 상세 설명](ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/README.md): 메시지 예시, 설정, 실행, 검증
- [메인 ROS 노드](ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/hanyang_autonomy/main_node.py)
- [판단·제어 로직](ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/hanyang_autonomy/decision.py)
- [공통 결과 자료형](ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/hanyang_autonomy/protocol.py)

## 적용 방법

공식 Windows 배포 ZIP으로 설치를 완료한 환경에서 사용합니다. 이 저장소에는 참가자 메인 패키지만 포함하며, 시뮬레이터와 운영진 패키지는 공식 배포본을 사용합니다.

1. 이 저장소의 `ORDA_Qualifier/ros2_ws/src/hanyang_autonomy`를 공식 배포본의 같은 경로에 적용합니다. 기존 팀원 코드가 있다면 파일을 비교해 통합하세요.
2. 팀원 노드의 실행 항목을 `setup.py`에 등록하고 `launch/participant.launch.py`에 추가합니다.
3. 공식 배포본의 `실행.bat`으로 빌드·실행합니다.

메인만 실행하면 필수 인식 결과가 없어 정지합니다. 차선·라바콘·객체인식 알고리즘은 각 파트가 구현해 연결해야 합니다.

## 현재 검증 범위

2026-11-29 기준 ROS 2 Jazzy 빌드, 제출 구조 검사, 단위 테스트 20개와 ROS 통합 테스트 1개가 통과했습니다.
통합 테스트는 가상 센서·파트 결과로 실제 launch와 ROS 통신을 확인합니다. 실제 bag 재생·시뮬레이터 완주 검증은 아직 수행하지 않았습니다.


## 객체인식 확인

시뮬레이터와 객체인식 노드를 실행한 상태에서 Windows의 scripts/view_detections.bat을 열면 카메라 영상에 검출 박스가 표시됩니다.

저장소 루트의 PowerShell에서 아래 명령으로 검출 토픽을 확인할 수 있습니다. 한 건만 받으려면 마지막에 -Once를 붙입니다.

    powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\check_detections.ps1
