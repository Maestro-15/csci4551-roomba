#!/usr/bin/env bash
# starts one headless run, checks Nav2 comes up and the robot starts mowing, then stops it.
#   bash tools/lab/smoke_test.sh
LAB="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$LAB/../.." && pwd)"
source "$LAB/env.sh" || exit 1
export ROS_DOMAIN_ID=99 GZ_PARTITION="mower_smoke_$$"
LOG="$REPO/smoke_test.log"
cd "$REPO"

echo "starting a headless run (log: $LOG) ..."
set -m   # run the launch in its own process group so it can be stopped as a whole
ros2 launch roomba_sensors lawn.launch.py gui:=False show_rviz:=False > "$LOG" 2>&1 &
PID=$!
set +m
cleanup() { kill -INT -- -"$PID" 2>/dev/null; sleep 10; kill -KILL -- -"$PID" 2>/dev/null; }
trap cleanup EXIT

ok=0
for i in $(seq 1 60); do
  if grep -q "Managed nodes are active" "$LOG"; then ok=1; break; fi
  if ! kill -0 "$PID" 2>/dev/null; then break; fi
  sleep 5
done
if [ $ok -ne 1 ]; then
  echo "FAIL: Nav2 did not come up within 5 minutes. Last lines of the log:"
  tail -20 "$LOG"
  exit 1
fi
echo "Nav2 is up. Waiting for coverage and the first goal ..."
for i in $(seq 1 24); do
  if grep -q "next goal" "$LOG"; then
    pct=$(timeout 20 ros2 topic echo --once --field data /coverage/percent 2>/dev/null | head -1)
    echo "PASS: the planner is sending goals, /coverage/percent = ${pct:-?}"
    exit 0
  fi
  sleep 5
done
echo "FAIL: Nav2 is up but no goal was sent in 2 minutes. Check $LOG"
grep -E "coverage_|ERROR" "$LOG" | tail -10
exit 1
