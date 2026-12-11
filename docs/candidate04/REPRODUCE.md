# candidate04 실행과 분석 재현

## 공식 배포본에 적용

기존 코드와 구분할 별도 폴더에 이 브랜치를 받는다. 수정된 맵이 들어 있는 공식 ORDA Qualifier 배포본과 ROS 2 Jazzy 설치가 필요하다. 시뮬레이터 바이너리·원본 trace/bag는 이 브랜치에 새로 올리지 않았다. 모델 파일은 기존 저장소의 파일을 사용한다.

```bash
git -c core.autocrlf=false clone --branch candidate04-analysis https://github.com/jjongta03/ORDA.git ORDA-candidate04
```

1. `ORDA_Qualifier/ros2_ws/src/hanyang_autonomy` 폴더 전체를 공식 배포본의 같은 위치에 적용한다. 옛 빌드가 아닌 새 패키지를 사용하는지 확인한다.
2. 공식 배포본의 `실행.bat`으로 빌드·실행한다. `participant.launch.py`는 이 버전에서 `fast.launch.py`를 불러온다.
3. ONNX 경로를 기본으로 사용한다. ROS 환경에서 수동 실행한다면 아래처럼 빌드 후 환경을 적용한다. 공식 ROS TCP endpoint도 실행돼 있어야 한다. 공식 실행.bat이 이미 노드를 실행했다면 중복 launch하지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
cd ORDA_Qualifier/ros2_ws
colcon build --packages-select hanyang_autonomy
source install/setup.bash
ros2 launch hanyang_autonomy participant.launch.py
```

`fast.yaml`을 임의의 일반 설정으로 바꾸면 candidate04 재현이 아니다. 측정된 7회 중 1회에는 보행자 충돌 두 건이 있어, 이 브랜치를 충돌 문제가 해결된 버전으로 취급해서는 안 된다.

## 오프라인 코드 검증

빌드한 워크스페이스에서 `install/setup.bash`를 source한 뒤 저장소 루트로 이동한다. 아래 명령은 ROS 회귀 검사와 순수 로직 재현이며 시뮬레이터 주행을 하지 않는다. 원본 테스트는 모델이 설치된 패키지 share 경로도 사용한다.

```bash
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD/ORDA_Qualifier/ros2_ws/src/hanyang_autonomy:$PYTHONPATH"
pkg=ORDA_Qualifier/ros2_ws/src/hanyang_autonomy
python3 -m unittest discover -s "$pkg/test/fast" -v
python3 -m unittest discover -s "$pkg/test" -p test_cone_entry.py -v
python3 -m unittest discover -s "$pkg/test" -p test_avoidance.py -v
python3 dev_tools/candidate04/reproduce_logic.py --output /tmp/candidate04-logic.json
python3 dev_tools/candidate04/verify_snapshot.py
```

합성 입력 재현은 누락된 실제 track을 복원하지 않는다. 다른 설정을 넣는 반사실 비교는 메모리의 별도 설정 객체에만 적용하며 소스나 YAML을 바꾸지 않는다. 스냅샷 검사는 생산 항목 63개와 테스트 등을 포함한 전체 136개 파일의 원시 바이트 SHA-256을 비교한다. 원본에는 LF/CRLF가 섞여 있다. Windows Git이 줄바꿈을 바꾸면 원시 해시가 달라지므로 위 clone 명령처럼 자동 변환을 끈다.

## 저장된 주행 기록 재분석

로컬에 보관된 7개 기록 폴더를 `RECORDS` 아래에 둔다. `vehicle_candidate_01`, `best04_repeat_01`~`best04_repeat_06` 각각에 `results/race-*.json`, `trace/*.jsonl`, `stack.log`가 있는 기존 구조를 사용한다.

```bash
python3 dev_tools/candidate04/analyze_pedestrians.py \
  --records-root "$RECORDS" --output /tmp/candidate04-analysis
```

원본 trace는 대용량이어서 저장소에 업로드하지 않았다. 공개된 결과 JSON에는 공식 race 결과, 사건 전후 측정 발췌, 원본 trace의 SHA-256이 들어 있다. 따라서 공개 자료만으로 전체 trace를 다시 계산할 수는 없지만, 집계 값과 코드 경로 재현은 확인할 수 있다.
