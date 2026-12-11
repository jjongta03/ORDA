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
    D=$(python3 "$HERE/run_trial.py" "${TAG}_${NAME}_$i" --launch participant.launch.py --timeout 200 --warmup 8 "${ARGS[@]}" 2>&1 | tail -1)
    python3 "$HERE/run_report.py" "$D" --brief >> $OUT 2>&1 || echo "report failed $D" >> $OUT
    grep RESULT $OUT | tail -1
  done
done
