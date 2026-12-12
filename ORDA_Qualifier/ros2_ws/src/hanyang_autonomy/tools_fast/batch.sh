#!/bin/bash
# Unattended batch (dev tool): tools_fast/batch.sh TAG RUNS 'name|node.param=value node.param=value' ...
# Each variant: RUNS trials via run_trial.py (participant.launch.py, --evaluation, fresh simulator each run,
# recorder without camera frames, external user packages hidden). Summary -> ~/fast_runs/batch_TAG.txt
HERE=$(cd "$(dirname "$0")" && pwd); TAG=$1; N=$2; shift 2
OUT=~/fast_runs/batch_$TAG.txt; mkdir -p ~/fast_runs
export PYTHONNOUSERSITE=1 FAST_NO_IMAGE=1
for V in "$@"; do
  NAME=${V%%|*}; SETS=${V#*|}; [ "$SETS" = "$V" ] && SETS=""
  ARGS=(); for kv in $SETS; do ARGS+=(--set "$kv"); done
  for i in $(seq 1 $N); do
    echo "=== $TAG $NAME $i/$N $(date +%H:%M:%S)" | tee -a $OUT
    for attempt in 1 2 3; do
      # Leftover FastDDS shared memory from killed stacks blocked all sensor topics (1212 01:05: 4 start
      # failures in a row, fixed by this cleanup). Nothing ROS runs between trials.
      ros2 daemon stop >/dev/null 2>&1
      rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* /dev/shm/fast_datasharing* 2>/dev/null
      D=$(python3 "$HERE/run_trial.py" "${TAG}_${NAME}_$i" --launch participant.launch.py --timeout 200 --warmup 8 "${ARGS[@]}" 2>&1 | tail -1)
      # Simulator start failure (car never left SAFE_STOP): not a result of the setting, run again.
      grep -q "mode=LANE" "$D/stack.log" 2>/dev/null && break
      echo "start failure $D (attempt $attempt), retry" >> $OUT
    done
    if python3 "$HERE/run_report.py" "$D" --brief >> $OUT 2>&1; then grep RESULT $OUT | tail -1
    else echo "report failed $D" | tee -a $OUT; fi
  done
done
