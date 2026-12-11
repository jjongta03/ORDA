# One official-flow run of a commit on a fresh v3 copy (dev tool). Usage: tools_fast/official_run.sh NAME COMMIT
# Result: C:\orda_fast_results\NAME (race json, logs, total.jpg). Prints status / times / penalties.
S=${FAST_WORK:-$HOME/fast_runs/official_work}; mkdir -p $S
SIMROOT="/mnt/c/Users/rnals/OneDrive/바탕 화면/오르다 자율주행/ORDA_Qualifier-Windows/ORDA_Qualifier"
NAME=$1; REF=$2; REL=$S/release_run; rm -rf $REL; mkdir -p $REL/ros2_ws/src $REL/logs
cp -r "$SIMROOT/scripts" $REL/; for p in orda_interfaces orda_runtime orda_tools; do cp -r "$SIMROOT/ros2_ws/src/$p" $REL/ros2_ws/src/; done
(cd /home/orda/ORDA_repo && git archive $REF ORDA_Qualifier/ros2_ws/src/hanyang_autonomy) | tar -x --strip-components=3 -C $REL/ros2_ws/src
RES=/mnt/c/orda_fast_results/$NAME; rm -rf "$RES"; mkdir -p "$RES"
taskkill.exe /IM ORDA_Qualifier.exe /F >/dev/null 2>&1; ros2 daemon stop >/dev/null 2>&1; rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/fast_datasharing* 2>/dev/null
cd $REL; PYTHONNOUSERSITE=1 setsid bash scripts/native_ros.sh run > logs/native-ros.log 2> logs/native-ros-error.log &
t0=$(date +%s); until (echo > /dev/tcp/127.0.0.1/10000) 2>/dev/null; do sleep 0.5; [ $(( $(date +%s) - t0 )) -gt 120 ] && break; done
echo "port open after $(( $(date +%s) - t0 )) s; simulator starting"
cd "$SIMROOT/simulator"; ./ORDA_Qualifier.exe --result-dir "C:\\orda_fast_results\\$NAME" --evaluation > /dev/null 2>&1 &
t1=$(date +%s)
until ls "$RES"/race-*.json >/dev/null 2>&1; do sleep 1; el=$(( $(date +%s) - t1 ))
  if [ $el -ge 120 ] && [ $(( el % 30 )) -eq 0 ]; then powershell.exe -NoProfile -ExecutionPolicy Bypass -File 'C:\orda_fast_results\simshot.ps1' "C:\\orda_fast_results\\$NAME\\stuck_$el.jpg" >/dev/null 2>&1; fi
  [ $el -gt 300 ] && { echo "NO RESULT in 300 s (DNF/stuck)"; break; }; done
echo "result after $(( $(date +%s) - t1 )) s; showing the TOTAL screen for 5 s"
sleep 3; powershell.exe -NoProfile -ExecutionPolicy Bypass -File 'C:\orda_fast_results\simshot.ps1' "C:\\orda_fast_results\\$NAME\\total.jpg" >/dev/null 2>&1; sleep 2
cp $REL/logs/*.log "$RES/"
cd $REL; bash scripts/native_ros.sh stop >/dev/null 2>&1; sleep 2; taskkill.exe /IM ORDA_Qualifier.exe /F >/dev/null 2>&1; for p in $(pgrep -f "native_session|default_server_endpoint|participant.launch"); do kill $p 2>/dev/null; done; sleep 2
python3 -c "import json,glob;r=json.load(open(glob.glob('$RES/race-*.json')[0]));print(r['status'],'drive',round(r['totalSeconds'],2),'pen',r['penaltySeconds'],'final',round(r['totalSeconds']+r['penaltySeconds'],2),'laps',[round(x,2) for x in r['lapSeconds']],'recov',r['recoveries'],[(round(p['timeSeconds'],1),p['reason']) for p in r['penalties']])" 2>/dev/null || echo "NO RESULT FILE"
grep -m1 -o "PASS: hanyang_autonomy.*" "$RES/native-ros.log"
