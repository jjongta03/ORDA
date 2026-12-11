> **2026-12-11 candidate04 보존 브랜치**: 44.700초 기록 버전의 원본 코드와 같은 버전의 7회 결과를 담았습니다. [실행·결과·버전 범위](docs/candidate04/README.md), [보행자 충돌 2건 분석](docs/candidate04/PEDESTRIAN_ANALYSIS.md)을 먼저 확인하세요. 7/7회 완주, 무벌점 6/7회이며 충돌 수정판은 아닙니다. 공식 합계에는 벌점이 이미 포함돼 있습니다. 아래 기존 설명은 과거 개발 기록이므로 이 브랜치의 검증 범위는 위 문서를 따릅니다.

# ORDA 팀 메인 제어

차선주행·라바콘·객체인식 결과를 받아 최종 차량 명령을 발행하는 ROS 2 Jazzy 메인 코드입니다.

이 브랜치는 `claude/integration`의 다른 기능을 유지하며, 라바콘 통로에는 70.92km/h 성공본의
가상 중앙선 추종과 시뮬레이터 물리 모드를 기본 적용합니다. [변경 범위·실행·검증](docs/INTEGRATION_CONE_VIRTUAL_LANE.md)을 확인하세요.

공식 실행은 주행 프로필을 사용하며, [주행·디버깅 launch와 단계별 처리](docs/PROCESSING_PROFILES.md)에서
필요 연산 활성화·전후 지연·정지 명령 횟수 비교를 확인할 수 있습니다.

- [팀원 전달 사항](docs/TEAM_HANDOFF.md): 파트별 구현 범위와 연결 규격
- [차선주행 파트](docs/LANE.md): 중앙선 검출·BEV·경로 피팅·조향, 시뮬레이터 시험 방법
- [라바콘 메인 인계·실행](docs/CONE_MAIN_HANDOFF.md): 최종 모듈 적용, 완료 상태, 후속 차선 연결, 일반·로컬 실행
- [라바콘 가상 중앙선](docs/CONE_VIRTUAL_LANE.md): 차선팀 방식 적용, 통로 최고 70.92km/h·접근 중 80km/h·4.65초 아스팔트 인계 실주행
- [시뮬레이터 물리 사용 모드](docs/CONE_SIMULATOR_DYNAMICS.md): 자체 가속·곡률 속도 제한 없이 목표 명령 전달, 첫 실패와 가상 중앙선 수정본 안내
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

2026-11-29 기준 ROS 2 Jazzy 빌드, 제출 구조 검사, 단위 테스트 20개와 ROS 통합 테스트 1개가 통과했습니다.
통합 테스트는 가상 센서·파트 결과로 실제 launch와 ROS 통신을 확인합니다. 실제 bag 재생·시뮬레이터 완주 검증은 아직 수행하지 않았습니다.


## 객체인식 확인

시뮬레이터와 객체인식 노드를 실행한 상태에서 Windows의 scripts/view_detections.bat을 열면 카메라 영상에 검출 박스가 표시됩니다.

저장소 루트의 PowerShell에서 아래 명령으로 검출 토픽을 확인할 수 있습니다. 한 건만 받으려면 마지막에 -Once를 붙입니다.

    powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\scripts\check_detections.ps1
사용자 요청으로 자체 가속·곡률·제동 모델의 추가 속도 제한을 우회하는 별도 모드를 추가했습니다.
첫 실주행에서는 최고 52.56km/h까지 가속했으나 경로 소실·충돌로 아스팔트 인계에 실패했습니다.
2026-12-04 차선팀을 참고한 가상 중앙선 추정·조향을 적용했고 관련 검사 75개와 실패 bag 재생을 검증했습니다.
수정본의 실주행 결과와 검증 범위는 [가상 중앙선](docs/CONE_VIRTUAL_LANE.md)에 기록합니다.
재시험에서는 통로 중 최고 70.92km/h, 아스팔트 접근 중 80km/h에 도달했고 약 4.65초에 인계했습니다.
충돌·복구 추가 없이 인계 뒤 외부 입력 부재 시 정지했으며, 이번 초기 정렬에서의 1회 성공입니다.

2026-12-03 가변 속도 시험에서는 80km/h 상한으로 실제 최고 20.42km/h·16.05초 인계를 확인했습니다.
충돌·복구 추가 없이 후속 입력 부재 시 정지했습니다. 80km/h 도달을 검증한 결과는 아닙니다.
최신 설정·검사·주행 기록은 [가변 속도·실주행](docs/CONE_SPEED_TUNING.md)을 참고하세요.

2026-11-30 실제 시뮬레이터에서 통로 추종·도로 진입 자료를 수집하고 최종 인계 조건을 연결했습니다.
담당 범위는 아스팔트 도로 진입 확인까지이며, 이후 주행은 다른 담당자의 결과를 사용합니다.
최종 단위·ROS 통합·원본 bag 재생 검사 79개를 통과했습니다.
최종 수정본으로 새 실주행에서도 약 124초·속도 적분 약 52.7m 뒤 인계했고, 외부 입력 없이 정지하는 것을 확인했습니다.
충돌 계수는 0→0, 복구 계수는 1→1이었다. 다른 정렬과 반복 주행 검증은 추가로 필요합니다.
초기 주행 기록과 최신 검증 범위는 연결된 문서를 참고하세요.
