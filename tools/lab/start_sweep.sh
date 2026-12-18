#!/usr/bin/env bash
# starts the coverage sweep in a tmux session so it keeps going after you log out.
#   bash tools/lab/start_sweep.sh                    # default sweep.yaml, results in ./sweep_results
#   bash tools/lab/start_sweep.sh --parallel 3       # any extra options go to run_sweep.py
#   SWEEP_SESSION=mower_long SWEEP_OUT=sweep_results_long bash tools/lab/start_sweep.sh --config tools/sweep/long_run.yaml
LAB="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$LAB/../.." && pwd)"
source "$LAB/env.sh" || exit 1
cd "$REPO"
SESSION="${SWEEP_SESSION:-mower_sweep}"
OUT="${SWEEP_OUT:-sweep_results}"
CMD="source '$LAB/env.sh' && cd '$REPO' && python3 tools/sweep/run_sweep.py run --out '$OUT' $* 2>&1 | tee -a '$OUT.log'"

if command -v tmux >/dev/null; then
  if tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "already running. Watch it with: tmux attach -t $SESSION"
    exit 0
  fi
  tmux new-session -d -s "$SESSION" "bash -c \"$CMD; echo; echo sweep finished, press enter; read\""
  echo "started in tmux session '$SESSION'."
  echo "  watch it:     tmux attach -t $SESSION     (leave again with Ctrl-b then d)"
else
  nohup bash -c "$CMD" > /dev/null 2>&1 &
  echo "started in the background (no tmux), pid $!. Output: $REPO/$OUT.log"
fi
echo "  progress:     python3 tools/sweep/run_sweep.py status --out $OUT"
echo "  you can log out; it keeps running."
