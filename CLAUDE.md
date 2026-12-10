# CLAUDE.md — ORDA 예선 랩타임 개선 작업 지침

이 파일은 이 저장소에서 작업하는 Claude Code가 매 세션 시작 시 읽는 지침이다.
작성 기준: 2026-12-09, `origin/main` = `4599127`, `origin/lane_drive` = `d032490`.
사람(구민관, 차선 파트)이 Claude(claude.ai)와 함께 정리한 내용이며, 수치 중 "(추정)"은 검증되지 않은 값이다.

---

## 0. 목표와 일정

- **목표: 2랩 최종 기록(주행 시간 + 페널티) 45초 미만.** 1차 관문은 **팀 현재 코드 기록 약 56초**를 넘는 것.
- 마감: **2026-12-13(일) 23:59 KST**. 제출은 하루 최대 3회(00:00 KST 초기화), 제출본 중 최고 기록이 최종 기록.
- 팀원들도 각자 랩타임 개선을 시도 중이다. 다른 사람의 브랜치를 덮어쓰지 말 것.

### 0.1 작업 방식 (사람의 지시, 2026-12-09)
- **허락을 구하지 말고 계속 반복**한다: 구현 → 시뮬레이터 2랩 주행 → 기록 측정 → 분석 → 수정.
  56초보다 확실히 좋은 기록이 나올 때까지, 그 뒤에도 토큰이 남는 한 45초를 향해 계속 개선한다.
  사람에게 묻는 것은 시뮬레이터를 사람 손으로만 조작할 수 있을 때뿐이다.
- **룰 위반 여부는 사람에게 묻지 말고 1장(룰북)을 근거로 스스로 판단**한다. 애매하면 위반하지 않는 쪽(보수적인 쪽)을 택하고,
  그 판단과 근거를 `docs/FAST.md`에 한 줄 남긴다. 특히 좌표 하드코딩·사전 경로·Ground Truth 사용은 어떤 형태로도 하지 않는다.
- **기존 코드는 수정하지 않는다.** 새 코드는 기존 파일과 겹치지 않는 새 경로에 만든다(아래 0.2).
- **차선 인식은 기존 색 검출(HSV 노란 중앙선) + BEV + 칼만 피팅을 그대로 가져다 쓴다**(잘 동작함, `lane/` 모듈 import).
- **객체 인식은 팀원의 YOLO(`object_detection`, `models/best.pt`)를 필요하면 쓴다.**
- **bag은 코스 모양(커브 순서·방향, 구간 배치) 참고용으로만 쓴다.** bag의 주행은 최선의 주행이 아니므로 속도·시간을 목표치로 삼지 말 것.
- **2랩은 라바콘 구간(지름길)으로 간다.** 룰북상 1랩은 라바콘 입구가 차단기로 막혀 있고(정지차량 회피 구간으로 감), 2랩은 라바콘/회전 구간 선택 가능.
  1랩은 라바콘 구간이 열리지 않는다(사람이 확인함). 1랩 차단기 쪽으로 들어가려는 시도는 하지 말 것.

### 0.2 새 코드의 위치
- 제출 범위가 `hanyang_autonomy/` 안뿐이므로 새 코드도 이 패키지 안에 두되, **새 하위 폴더**를 쓴다:
  - `hanyang_autonomy/hanyang_autonomy/fast/` — 새 노드·모듈 (기존 `lane/`, `perception/` 등은 import만)
  - `hanyang_autonomy/config/fast.yaml` — 새 파라미터
  - `hanyang_autonomy/launch/fast.launch.py` — 새 실행 구성
  - `hanyang_autonomy/test/fast/` — 새 테스트
  - `hanyang_autonomy/tools_fast/` (또는 `dev_tools/fast_*.py`) — 자동 주행·측정 스크립트, `docs/FAST.md`, `docs/LAPTIME_LOG.md`
- `setup.py` entry point를 추가하지 않아도 되도록, launch에서 `python3 -m hanyang_autonomy.fast.<node>` 형태로 실행하는 방법을 먼저 검토한다.
  (`--symlink-install`이라 새 파일은 재빌드 없이 보일 가능성이 높지만, 안 보이면 `colcon build --symlink-install --packages-select hanyang_autonomy`)
- **명령 발행자는 1개**: `fast` 실행 시 기존 `hanyang_autonomy` 메인 노드와 동시에 띄우지 않는다.
  기존 노드(object_detection 등)를 재사용할 때는 그 노드들만 골라 띄운다.
- 최종 제출에 넣으려면 공식 진입점(`participant.launch.py`/`launch_config.py`)을 바꿔야 한다. 이건 기존 코드 수정이므로
  **기록이 확정된 뒤 사람과 팀에 보고하고 결정**한다. 그 전까지는 `fast.launch.py`로만 돌린다.
- git: 실험은 `laptime_fast`, 제출·공유는 `claude_v1`. 새 브랜치는 만들지 않는다(2장 브랜치 규칙).

### 0.3 무인 반복 실행에 필요한 것
- 시뮬레이터는 WSL에서 Windows exe를 직접 실행할 수 있다. 한 번의 시도 = (연결 서버 확인) → 시뮬레이터 실행(`--result-dir`로 결과 폴더 지정)
  → `fast.launch.py` 실행 → 2랩 완료 또는 시간 제한(예: 120 s)까지 대기 → 결과 파일 파싱 → 프로세스 정리. 이 과정을 스크립트로 자동화한다.
- 공식 `scripts/windows-native.ps1` 방식 그대로 흉내 낸다(사람 조작 불필요):
  ```bash
  SIM="/mnt/c/Users/rnals/OneDrive/바탕 화면/오르다 자율주행/ORDA_Qualifier-Windows/ORDA_Qualifier/simulator"
  RES_WIN='C:\Users\rnals\OneDrive\바탕 화면\오르다 자율주행\fast_results\run_001'   # Windows 경로로 넘길 것
  (cd "$SIM" && ./ORDA_Qualifier.exe --result-dir "$RES_WIN" --evaluation &)   # 연결 서버(포트 10000)가 먼저 떠 있어야 함
  # 종료: taskkill.exe /IM ORDA_Qualifier.exe /F
  ```
  - **MANUAL은 기본 OFF**(README: 버튼을 눌러야 ON). 사람이 안 누르면 자율주행 상태다.
  - **Restart 대신 시뮬레이터를 껐다 다시 켠다.** 매 시도 새 프로세스 = 깨끗한 초기 상태.
  - 시뮬레이터 창은 Windows 화면에 뜨지만 클릭할 필요는 없다. `-batchmode -nographics` 같은 Unity 무화면 옵션은
    카메라 렌더링이 꺼질 수 있어 쓰지 않는다. 창 크기만 줄이고 싶으면 `-screen-fullscreen 0 -screen-width 960 -screen-height 540`
    (Unity 표준 인자, 이 빌드에서 동작하는지 미확인 — 써 보고 카메라 토픽이 정상인지 확인).
  - `--evaluation` 유무에 따라 동작(자동 출발, 결과 저장, 종료 조건)이 다른지 첫 시도에서 둘 다 확인한다. 대회 채점과 가까운 쪽을 기본으로.
- 결과 파일 형식은 모른다(배포판 `results/`는 비어 있음). 첫 시도에서 `--result-dir` 내용을 확인하고 파서를 만든다.
  결과 파일이 2랩 완료 시에만 써진다면, 완료 감지는 결과 파일 생성 + 시간 제한(예: 150 s)으로 한다.
- WSL 경로의 한글·공백 때문에 exe 인자 경로가 깨지면 `wslpath -w`로 변환하거나 영어 경로(`C:\orda_results\...`)를 쓴다.
- 사람에게 요청하는 것은 위 방법으로도 시뮬레이터를 시작·종료할 수 없을 때뿐이다.
- 중간 결과는 매 시도마다 `docs/LAPTIME_LOG.md`에 한 줄씩(시각, 커밋, 기록, 페널티, 바꾼 점) 남긴다.

### 0.4 기록 하한에 대한 메모 (이전 추정의 정정)
- 아래 bag 표로 "2랩 최소 61초"라고 추정했었지만, **팀 코드가 이미 약 56초**를 냈으므로 이 추정은 틀렸다.
  bag이 한 바퀴보다 길게 찍혔거나, 2랩 라바콘 지름길이 회전 구간보다 많이 짧은 것으로 보인다.
- 45초를 하려면 2랩 총거리 / 평균속도로 역산해 어디서 몇 초를 줄여야 하는지 먼저 계산한다.
  예) 22.2 m/s 평균이면 45 s에 약 1.0 km. 실제 2랩 거리를 측정해 이 표와 비교할 것.

bag(수동 주행 4개)의 속도 적분 결과 — 코스 모양 참고용:

| bag | 시간 | 거리 | 평균 속도 | 5 m/s 미만으로 보낸 시간 |
| --- | --- | --- | --- | --- |
| 최단 | 42.0 s | 680 m | 16.2 m/s | 8.5 s |
| 중앙선 | 47.4 s | 706 m | 14.9 m/s | 10.0 s |
| 우측통행 | 47.4 s | 720 m | 15.2 m/s | 10.8 s |
| 좌측주행 | 48.1 s | 687 m | 14.3 m/s | 10.2 s |

- 이 거리는 bag 구간 기준이라 실제 1랩 거리와 다를 수 있다(0.4 참고).
- **첫 작업**: 실제 시뮬레이터에서 랩별 거리(`/orda/vehicle/speed` 적분)와 시간을 측정하고, 1랩(회전+정지차량)과
  2랩(라바콘 지름길) 각각의 이론 하한(거리 / 22.22 + 출발 가속 약 4.4 s + 불가피한 신호 대기)을 계산한다.

---

## 1. 룰북 핵심 (제2회 한양대 ERICA 자율주행 경진대회 예선)

### 1.1 코스와 진행
- Unity 시뮬레이터, 순환형 도로, **지정된 주행 방향으로 총 2랩**. 반시계 방향이며 커브는 전부 왼쪽(bag 기준).
- 각 랩은 **체크포인트 5개를 순서대로 통과**하고 랩 완료 지점에 도달해야 인정. 2랩 완료 시 시간 측정 자동 종료.
- 코스 요소: 신호등, 횡단보도, 보행자, 정지차량, 라바콘, 차단기.
- 주행 시나리오:
  1. 출발: 지정 위치에서 출발. **최초 출발 시에도 신호 위반 판정이 있다**(2026-11-25 운영진 공지로 수정됨).
  2. 보행자 구간: 보행자를 인식하고 충돌하지 않게 주행.
  3. **1랩 정지차량 회피 구간**: 라바콘 구간 입구가 차단기로 폐쇄 → 회전 구간으로 주행하며 정지차량을 회피.
  4. 신호등 구간·랩 전환: GREEN이면 통과, **RED/YELLOW이면 체커보드를 통과하면 안 됨**. 체크포인트 순서대로 통과 후 랩 완료 지점 통과 시 랩 완료.
  5. **2랩 라바콘 구간**: 차단기 개방. **라바콘 구간과 기존 회전 구간 중 선택 가능**.
  6. 주행 종료: 2랩 모든 체크포인트 통과 후 최종 종료 지점 도달. 종료 후 추가 페널티 없음.

### 1.2 기록과 순위
- 최종 기록 = 전체 주행 시간 + 총 페널티 시간. 정상 2랩 완주 팀을 기록순으로 순위.
- 최대 주행 시간 **600초**. 미완주 시 완주율로 평가하며 완주 팀이 항상 우선.

### 1.3 페널티 (2.8)
| 항목 | 페널티 | 기준 |
| --- | --- | --- |
| 라바콘 충돌 | +3초 | 같은 라바콘은 랩당 1회 |
| 방해차량 충돌 | +5초 | 같은 차량은 랩당 1회 |
| 보행자 충돌 | **+15초** | 즉시 적용, 차량 즉시 복구(이 복구에는 +10초 추가 없음). 복구 위치가 장애물·횡단보도와 겹치면 안전한 뒤쪽으로 조정 |
| 신호 위반 | +10초 | RED/YELLOW에서 체커보드 통과 시, 신호 구간당 1회 |
| 코스 이탈 후 복구 | +10초 | **코스 이탈 0.35초 이상 지속 시** 최근 안전 위치로 자동 복구, 발생할 때마다 |
| 맵 이탈 후 복구 | +10초 | 맵 아래로 이탈 시 즉시 |
- 라바콘·방해차량 충돌 판정은 새 랩 시작 시 초기화(라바콘 원위치).
- **차선 이탈·중앙선 침범 자체는 페널티 없음**(3.3-③). 코스 이탈로 복구될 때만 +10초.

### 1.4 수정 범위와 실격 (2.3, 2.9) — 반드시 지킬 것
- 수정 가능: `ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/` 내부만. 다른 배포 파일(시뮬레이터, `orda_interfaces`, `orda_runtime`, `orda_tools`, scripts, docker) 수정 금지.
- 실격 사유:
  - 시뮬레이터나 운영진 패키지 수정, 시뮬레이터 프로세스·채점 시스템 조작
  - 허용되지 않은 토픽·채점 정보·비공개 데이터 접근
  - **차량 실제 위치·장애물 위치 등 Ground Truth 직접 활용**
  - **코스 절대좌표를 하드코딩해 사전에 정한 경로로 주행**
  - 외부 서버 통신, 평가 환경 밖 프로그램·데이터 활용
  - `hanyang_autonomy` 외 별도 ROS2 패키지 생성·실행
  - 다른 팀 코드 사용·공유
  - 제출 코드가 빌드·실행되지 않음
- ⇒ 주행 라인 최적화, 보행자 대응 등은 **반드시 센서(카메라·LiDAR·속도)로 그 순간 인식한 정보에 근거**해야 한다.
  "몇 초 후 몇 m 지점에서 꺾는다" 같은 코스 고정 스크립트는 금지.
- 라이브러리: 평가 환경 기본 제공은 Python 표준 라이브러리, rclpy, numpy, cv2, cv_bridge, ROS2 메시지(sensor_msgs, std_msgs, geometry_msgs, orda_interfaces).
  그 외는 패키지 안 `requirements.txt`에 이름과 버전 명시하라고 되어 있으나, **채점 서버는 requirements.txt를 설치하지 않았다**
  (2026-12-10 확인: 두 번 모두 YOLO 미동작 → DNF/폴백). ⇒ **외부 의존성 0**: 기본 제공 목록 밖 라이브러리(ultralytics, torch,
  scipy, Pillow 등)를 실행 노드에서 쓰지 않는다. YOLO는 `fast/onnx_detection.py`(ONNX + cv2.dnn, `models/fast_detector.onnx`).
  서버의 cv2는 Ubuntu 24.04 기본(4.6.0), numpy 1.26 기준으로 확인한다: 로컬 시험은 `PYTHONNOUSERSITE=1`로 사용자 패키지를 가린다.
- 평가 환경: Ubuntu 24.04, ROS2 Jazzy, Python 3.12.

### 1.5 차량·센서 사양 (2.6)
| 항목 | 사양 |
| --- | --- |
| 카메라 | `/orda/camera/front/image_raw`, 640×360 rgb8, 수직 화각 62°, 최대 30 Hz. 장착 (0, 1.18, 1.35) m |
| LiDAR | `/orda/scan`, 전방 180°, 121개(1.5° 간격), 0.15~35 m, 최대 10 Hz. 장착 (0, 0.35, 0.3) m |
| 속도 | `/orda/vehicle/speed` (Float32, m/s), 최대 20 Hz |
| 명령 | `/orda/vehicle/command` (`OrdaDriveCommand`), 권장 20 Hz, 최대 수락 50 Hz. **발행자는 1개만** |
| 속도 범위 | 전진 최고 80 km/h(22.22 m/s), 후진 30 km/h |
| 가속 / 제동 | 가속 5 m/s², 제동 20 m/s² |
| 조향 | −100(좌) ~ +100(우), 무단위. **초당 최대 200 단위 변화** |
| 명령 타임아웃 | 0.5초간 유효 명령 없으면 속도·조향 0으로 감속 |
| 명령 stamp | 최신 센서 header.stamp 복사, frame_id=base_link, sequence 세션마다 증가 |
- odometry, IMU, 랩, 정답 위치, 채점 토픽, `/clock`은 제공되지 않는다.

---

## 2. 저장소와 브랜치

| 브랜치 | 내용 |
| --- | --- |
| `main` (`4599127`) | 팀 통합본. 차선 오프셋 0.0(중앙선) |
| `lane_drive` (`d032490`) | main + 1차선 기본(오프셋 −2.0) + 팀원 수정(파란 차량 표식을 차선 무관하게 인식, 회피 속도 상한 22.2, 라바콘 회전 타이밍 등). **현재 가장 앞선 브랜치** |
| `lane_drive_center` | lane_drive의 이전 시점 + 오프셋 0.0 |
| `laptime_fast` | 이 작업의 실험 브랜치 (lane_drive에서 분기) |
| `claude_v1` | 제출·공유용 (laptime_fast에서 검증된 커밋 + 제출 진입점 변경 `ed925d9`) |
| 그 외 | `claude/*`, `codex/*`, `feature/*`, `object_detection`, `cone-perception` (팀원 작업) |

- **브랜치 규칙 (사람의 지시, 2026-12-10)**: **새 브랜치를 만들지 않는다.**
  - `laptime_fast`: 실험 전용. 모든 시도·수정은 여기서만 커밋·push.
  - `claude_v1`: 제출·공유 전용(유일). 직접 실험하지 않는다. 갱신은 `laptime_fast`에서 검증된 커밋을 합쳐서만:
    `git fetch origin` → `git switch claude_v1` → `git merge --ff-only <검증된 커밋>`(안 되면 일반 merge, 충돌은 검증된 쪽 기준)
    → `git push origin claude_v1`(--force 금지) → 빠진 커밋 없는지 `git log --oneline origin/claude_v1..<검증된 커밋>`이 비어 있는지 확인.
  - 버전은 `claude_v1`에 태그로 구분한다(예: `claude_v1-45.8s`, `claude_v1-fix1`, 다음은 `claude_v1-fix2`, `claude_v1-44.9s` 등). 기존 태그는 옮기거나 지우지 않는다.
  - 제출 ZIP은 `claude_v1` 최신 커밋의 `hanyang_autonomy`로 배포판 `scripts/submit.sh`를 그대로 써서 만들고,
    `C:\Users\rnals\OneDrive\바탕 화면\오르다 자율주행\hanyang_autonomy.zip`에 둔다(기존 파일은 `hanyang_autonomy_old_<시각>.zip`으로 이름 변경, 삭제 금지).
  - main과 다른 사람 브랜치에 직접 push 금지.
- 매 실험은 작은 단위로 커밋하고, 커밋 메시지에 **측정 결과(기록, 페널티, 무엇을 바꿨는지)**를 적는다.
- 사람이 `git config credential.helper store`로 GitHub 인증을 저장해 두었다. 토큰을 출력하거나 파일에 쓰지 말 것.

---

## 3. 실행 환경과 절차 (WSL Ubuntu 24.04)

### 3.1 구성
- ROS 작업공간: `~/orda_ws` (`src/`에 공식 `orda_interfaces`, `orda_runtime`, `ros_tcp_endpoint` 심볼릭 링크, 저장소 패키지 링크
  `hanyang_autonomy -> ~/ORDA_repo/ORDA_Qualifier/ros2_ws/src/hanyang_autonomy`).
- `colcon build --symlink-install`로 빌드되어 있어, Python 파일·`participant.yaml` 수정은 재빌드 없이 다음 launch부터 반영된다.
  새 파일 추가, `setup.py` 변경 시에만 재빌드.
- `~/.bashrc`에 `source /opt/ros/jazzy/setup.bash`, `export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp`,
  `source ~/orda_ws/install/setup.bash`가 들어 있다.
- 공식 배포판(시뮬레이터 포함): `/mnt/c/Users/rnals/OneDrive/바탕 화면/오르다 자율주행/ORDA_Qualifier-Windows/ORDA_Qualifier`
  - **v3(2026-12-10 교체)**: 같은 폴더의 `ORDA_Qualifier-Windows.zip`(v3)을 새로 푼 것. `simulator/` 파일 날짜 2026-12-05 14:31.
    변경점: 라바콘 입구 투명벽 버그 수정(채점 서버에는 이미 적용). VERSION은 여전히 `1.0.0`, README·scripts·orda_interfaces·
    orda_runtime·orda_tools는 이전판과 동일(diff). **모든 측정은 v3 기준.** 이전판 기록과 직접 비교하지 말 것.
  - 이전판 폴더의 `logs/`는 `오르다 자율주행/old_sim_results/`로 옮김. 측정 결과는 `C:\orda_fast_results\`(지우지 말 것).
  - 실험용 배포판 복사본은 매번 v3 폴더에서 새로 만든다(scripts + orda_* + `git archive`한 hanyang_autonomy).
  - `~/orda_ws/src/orda_interfaces`, `orda_runtime`도 v3에서 복사(2026-12-10), build/install/log 지우고 `colcon build --symlink-install` 재빌드함.
- Python 패키지: ultralytics 8.4.220, torch(CPU), scipy, Pillow (`pip install --break-system-packages`).

### 3.2 전체 주행 순서
1. 터미널 1: `ros2 launch orda_runtime runtime.launch.py` (시뮬레이터 연결 서버, 포트 10000)
2. Windows 시뮬레이터 실행 (`수동연습.bat` 또는 `simulator/ORDA_Qualifier.exe`).
   공식 스크립트는 `--result-dir <폴더>`(결과 저장), `--evaluation`(평가 모드) 인자를 쓴다. WSL에서 Windows exe를 직접 실행할 수 있다.
3. 화면에서 **ROS2 LINK ACTIVE**와 **MANUAL: OFF** 확인
4. 터미널 2: `ros2 launch hanyang_autonomy drive.launch.py` (디버그: `debug.launch.py`, 둘을 동시에 실행하지 말 것)
5. 상태: `ros2 topic echo /autonomy/main/status`
- 차선만 시험: `python3 dev_tools/lane_drive_test.py --speed 22 --show --log <csv>` (메인과 동시 실행 금지)

### 3.3 자주 만난 문제
| 증상 | 원인·해결 |
| --- | --- |
| 시뮬레이터가 갑자기 꺼짐 | `실행.bat`이 함께 돌아 명령 발행자가 2개 → 감시 프로그램이 세션 종료. 개발 중엔 `실행.bat` 사용 금지 |
| 차가 안 움직임, 로그는 정상 | 시뮬레이터가 **MANUAL: ON**. 버튼을 눌러 OFF |
| ROS2 LINK WAITING | 연결 서버가 꺼졌거나 늦게 켜짐. 연결 서버 → 시뮬레이터 순으로 재시작 |
| `Disconnected from 127.0.0.1` | 시뮬레이터 연결 끊김. 시뮬레이터만 재시작 |
| `RTPS_TRANSPORT_SHM Error ... open_and_lock_file failed` | 강제 종료가 남긴 공유 메모리 파일. 모두 끄고 `ros2 daemon stop; rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/fast_datasharing*` |
| 카메라를 못 받음 | 690 KB 이미지는 best-effort에서 조각 손실 시 통째로 버려짐 → 카메라는 RELIABLE로 구독(이미 반영) |
| 시뮬레이터 Restart 후 멈춤 | 센서 시각이 되돌아감. 1초 이상 역행 시 상태 초기화(이미 반영) |
| `ros2 topic hz` 카메라 7 Hz | 측정 도구 한계. 노드 내부 측정으로는 약 28.6 Hz, 최대 공백 0.26 s |
| `perception_timeout`, `perception_sensor_stamp_stale_or_future` | YOLO가 CPU를 다 써서 결과가 0.5 s 넘게 늦음. `torch_threads`(현재 2), 다른 프로그램 종료 |
| `lane_missing` 지속 | 위 공유 메모리 문제 이후 발생한 적 있음. 정리 후 재시작 |

- 이 노트북은 8 스레드 CPU. 이 PC의 기록은 평가 서버와 다를 수 있다. **같은 PC에서 설정 간 차이**로 판단할 것.

---

## 4. 현재 구조 요약

- 노드 6개(`launch_config.py`): `hanyang_autonomy`(메인, 유일한 명령 발행자), `object_detection`(YOLO),
  `perception_judge`, `lane_node`(차선·회피·라바콘 입구), `cone_observer`, `road_observer`.
- 결과 토픽: `/autonomy/lane/result`, `/autonomy/cone/...`, `/autonomy/perception/result`(+`/detections`), `/autonomy/main/status`.
- 메인(`decision.py`, `main_node.py`): 결과 0.5 s 타임아웃, 센서 대비 0.5 s 넘게 오래된 결과 거부, 0.1 s 미래 허용.
- 문서: `docs/LANE.md`(차선), `docs/PROCESSING_PROFILES.md`(launch 프로필), `docs/CONE_*.md`(라바콘), `docs/TEAM_HANDOFF.md`.
- 테스트: `ORDA_Qualifier/ros2_ws/src/hanyang_autonomy/test/` (ROS 없이 도는 것은 `PYTHONPATH=. python3 -m unittest`).
  변경 후 반드시 관련 테스트를 돌리고, 새 동작에는 테스트를 추가할 것.

### 4.1 차선 파트 (구민관 담당, 자세한 근거는 `docs/LANE.md`)
- 노란 중앙선 HSV `H 15~24, S≥120, V≥80`, 지평선 y=190 위 제외, 거리 대비 크기 필터로 노란 차량 제거.
- BEV: 초점 F = 180/tan31° ≈ 299.6 px, 피치 ≈ 0(소실점 (319.6, 179.6)), **카메라 지면 높이 약 1.4 m(추정 ±0.1)**.
- 경로: 칼만 필터로 X(Z) = a + bZ + cZ² (X 오른쪽 +, Z 전방 +, m). 신뢰도는 6 m 지점 표준편차 기반.
- 제어: cmd = k_e·e_L + k_psi·ψ + k_ff·κ, 주시거리 L = 4 + 0.25·v (4~12 m). k_e 20, k_psi 30, k_ff 0.
- 차선만 22 m/s 주행(중앙선): 차선 신뢰도 상실 0%, 직선 횡오차 중앙값 0.03 m, 조향 최대 41(여유 큼),
  **커브에서 목표 라인보다 0.6~0.9 m 안쪽으로 파고듦**. 코스 커브는 최소 회전반경 약 14~19 m(추정).
- 도로 가장자리: 중앙선에서 약 3.6~3.9 m(팀원 측정, 카메라 높이 추정에 의존).

### 4.2 팀원이 남긴 중요한 관찰 (config 주석 기준)
- **보행자**: "횡단보도에 누가 있을 때 차가 횡단보도에 들어가면, 도로 가장자리에 있는 보행자라도 시뮬레이터가 차를 횡단보도 앞으로 되돌린다"
  (runs 220905, 024610). 그래서 현재는 도로 전체 폭(±4.5 m) 안의 보행자에 대해 최고 제동(20 m/s²)으로 3 m 앞 정지.
  이때 페널티(+15 s)가 붙었는지는 기록되어 있지 않다 → 확인 필요.
- **신호등**: 박스 높이로 거리 추정(K = 3.9~4.4 m), 정지 크기 0.239 ≈ 신호등 16.3 m 앞, 최고 제동으로 늦게 정지.
- **정지차량 회피**: 파란 차량(first_car) 박스가 화면 높이 4% 이상 + LiDAR 진로 물체 일치 시 회피 구간 시작, 신호등이 보이면 종료.
  구간 밖의 확인되지 않은 진로 물체는 6 m 앞 정지(`unclassified_obstacle`).
  1차선(−2.0)에서 이 구간이 시작되지 않아 정지한 적 있음 → 팀원이 `1f36d48`(차선 무관 파란 표식 인식)으로 수정 시도.
- **라바콘 진입**: 22.2 m/s 진입 시 라바콘 모듈이 감당 못 해 콘을 밀어냄 → 진입 속도 12 m/s.

---

## 5. 랩타임 개선 과제 (우선순위 순)

### 5.0 측정 체계부터 (필수, 가장 먼저)
- 한 번의 2랩 주행에서 **구간별 시간과 손실**을 자동으로 뽑는 분석 스크립트를 만든다.
  입력: `/autonomy/main/status`, `/orda/vehicle/speed`, 명령 기록(rosbag 또는 CSV). 출력: 구간(출발, 보행자, 정지차량, 신호, 라바콘/회전, 랩 완료)별
  소요 시간, 최저 속도, 정지 시간, 정지 이유, 페널티 원인.
- 시뮬레이터 화면의 TOTAL, LAP TIMES, PENALTIES, COLLISIONS, RECOVERIES와 대조한다(`--result-dir` 결과 파일이 있으면 그것을 사용).
- 기준(baseline) 기록을 먼저 2~3회 측정하고, 이후 모든 변경은 같은 방식으로 비교한다. 실험 기록은 `docs/LAPTIME_LOG.md`에 표로 누적한다.

### 5.1 주행 라인: 중앙선·1차선에 묶이지 말고 최단 시간 라인
- 사람의 요청: 차선 위치에 구애받지 말고 랩타임이 가장 짧아지는 라인으로.
- 근거 데이터: bag `최단` 주행은 한 바퀴 약 680 m로, 중앙선(706 m)보다 약 26 m 짧았다(약 1.2 s/랩 @22 m/s).
- 방향: 커브 안쪽으로 붙는 레이싱 라인. 예) 차선 곡선의 곡률 κ로 오프셋을 정함(커브 진입 전 바깥 → 정점에서 안쪽 → 탈출 바깥).
  **센서로 인식한 곡선에 기반해야 하며 코스 좌표 하드코딩은 실격 사유**.
- 제약: 도로 밖 0.35 s 이상 → 복구 +10 s. 제어기가 이미 0.6~0.9 m 안쪽으로 파고드는 것을 감안할 것.
  정지차량 회피 구간·라바콘 입구·보행자 구간에서의 동작과 충돌하지 않게(회피의 `base_offset_m`, 진입 로직이 오프셋을 기준선으로 사용).
- 검증: RECOVERIES 0, 커브별 횡위치(fit.a) 기록, 랩타임 비교.

### 5.2 보행자: 멈추지 않고 비켜 가기 (가설 검증부터)
- 사람의 가설: "보행자가 처음 4명 → 3명 → 2명 → 1명으로 줄어든다. 보행자를 보면 멈추지 말고 차선을 바꿔 피하자."
- bag 라벨(2 fps, 화면에 보인 사람 수) 분석 결과 — **가설이 확인되지는 않았다**:
  - 한 바퀴에 보행자가 보이는 장면이 4군데 정도 있다(각 bag에서 약 8~13 s, 15~20 s, 30~36 s, 41~46 s 부근).
  - 보인 인원: 좌측주행 2→1→1→최대 4, 중앙선 2→1→2→최대 4, 최단 2→1→3→1, 우측통행 2→1→2→2.
  - 즉 "랩이나 회차가 지날수록 줄어든다"는 패턴은 이 데이터로는 보이지 않는다. 다만 화면에 보인 수일 뿐이고 2 fps라 놓쳤을 수 있다.
- 해야 할 일:
  1. 시뮬레이터에서 보행자 구간별 **실제 인원, 움직임(횡단 방향·속도·주기), 랩별 차이**를 기록한다(디버그 launch 영상 + detections 기록).
  2. 팀원 관찰("횡단보도에 사람이 있으면 진입만 해도 되돌려짐")이 사실인지, 그때 **+15 s가 붙는지**, 보행자가 도로 가장자리에 있을 때도 그런지 확인한다.
  3. 위 결과에 따라 선택: (a) 비어 있는 쪽 차선으로 횡단 보행자를 피해 지나가기, (b) 감속을 최소화해 보행자가 지나간 직후 통과하기,
     (c) 현재처럼 정지. 기대값(시간 절약 vs +15 s 위험)으로 판단한다.
  - 보행자 대응도 **그 순간의 인식 결과**에 근거해야 한다(시간표나 위치 하드코딩 금지).

### 5.3 정지차량 구간: "멈칫" 제거
- 현상: 정지차량 앞에서 속도가 크게 떨어지거나 잠깐 멈춤.
- 원인 후보(로그 `avoid hold ... reason=...`, `avoid diag ...`로 확인):
  `unclassified_obstacle`(파란 차 확인 전 감속), `target_confirmation_or_range`(14 m 이내에서야 계획),
  `pass_not_confirmed`/`return_wait_clear`(통과 확인 대기), YOLO 지연(검출 0.3~0.4 s 넘으면 폐기).
- 방향: 더 멀리서 확인·계획(LiDAR 군집 + 차선 기준 위치로 조기 판단), 감속 없이 미리 옆으로 비켜 가는 라인,
  복귀 조건 완화(뒤쪽 확인을 LiDAR 측면 빔으로), 회피 중 속도 상한 재검토.
  주행 라인(5.1)에서 정지차량이 있는 쪽을 처음부터 피하는 라인을 타면 회피 자체가 필요 없어질 수 있다.
- 방해차량 충돌 +5 s와 정지(수 초)를 비교해 판단.

### 5.4 그 외 시간 손실
- 신호: 1랩 출발·랩 전환 신호에서 기다리는 시간은 줄이기 어렵지만, 정지 위치 근처에서 늦게 제동·빨리 출발(초록 인식 지연 최소화).
- 출발: 가속 5 m/s²라 0→22.2 m/s에 4.4 s. 출발 신호 인식 즉시 최대 가속.
- 2랩 라바콘 구간 vs 회전 구간: 각 경로 소요 시간을 측정해 빠른 쪽 선택(룰상 선택 자유).
- 커브: 시뮬레이터가 22 m/s 커브를 버팀(사람 bag 기준 횡가속도 약 22 m/s²). 불필요한 감속 설정이 남아 있지 않은지 점검.
- CPU: YOLO 지연이 판단 지연·정지로 이어짐. `torch_threads`, 이미지 크기, 단계별 처리(`stage_aware_processing`) 확인.

---

## 6. 작업 규칙

- 한 번에 하나의 가설만 바꾸고, 바꾸기 전후를 같은 조건(같은 PC, 시뮬레이터 Restart 후 출발)에서 최소 2회 비교한다.
- 결과는 수치로 남긴다(기록, 페널티 종류별, RECOVERIES, COLLISIONS, 구간별 시간). "잘 되는 것 같다"로 판단하지 않는다.
- 안전 판단(보행자, 신호, 센서 타임아웃)을 바꾸는 변경은 페널티 기대값(시간 절약 vs +15/+10/+5 s)을 계산해 근거를 로그에 남기고 진행한다.
  명령 발행자 1개 규칙은 절대 바꾸지 않는다.
- 룰북 1.4의 금지 사항(Ground Truth, 좌표 하드코딩, 운영진 파일 수정 등)에 걸릴 수 있는 아이디어는 구현하지 않는다(묻지 않고 스스로 배제).
- 시뮬레이터 화면 조작(MANUAL 버튼, Restart)은 사람이 해야 할 수 있다. 필요하면 명확히 요청한다.
- 커밋 전 관련 단위 테스트 통과 확인. 제출 전에는 공식 `실행.bat`(배포판 폴더에 패키지 복사) 방식으로 1회 이상 완주 확인.
- 제출 ZIP: 공식 `scripts/submit.sh`로 `hanyang_autonomy/`만 압축(최대 200 MiB). 제출은 사람이 한다.

## 7. 확정된 사항과 남은 질문
- 확정: 목표는 **2랩 기준 45초 미만**, 1차 기준선은 팀 코드 약 56초. 1랩은 라바콘 닫힘(정지차량 구간), 2랩은 라바콘 지름길.
  기존 코드 수정 금지, 새 폴더에서 작업. 허락 없이 반복 개선. 룰 판단은 스스로(룰북 근거, 애매하면 보수적으로).
  Claude Code는 `--dangerously-skip-permissions`로 실행됨 → 파일 삭제·`git push --force`·main 브랜치 조작·저장소 밖 파일 수정은 하지 않는다.
- 남은 질문(막힐 때만 사람에게): 팀 56초 기록을 낸 브랜치·launch 구성(기준선 재현용).
