#!/usr/bin/env bash
# Launch the SEER simulation headless (fcu:=sim), run tools/check_sim.py, always shut down. No hardware. ~3 minutes.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; source "$HERE/env.sh"; cd "$SEER_WS"; LOG="$(mktemp)"; LD="$(mktemp -d)"
setsid ros2 launch seer_sim sim.launch.py use_rviz:=false fcu:=sim log_dir:="$LD" > "$LOG" 2>&1 & LP=$!
cleanup() { kill -INT -- -$LP 2>/dev/null; for _ in $(seq 1 15); do kill -0 $LP 2>/dev/null || break; sleep 1; done; kill -KILL -- -$LP 2>/dev/null
  echo "launch log: $LOG (abnormal deaths: $(grep -c 'process has died' "$LOG"), tracebacks: $(grep -c Traceback "$LOG")); mission log dir: $LD"; }
trap cleanup EXIT; sleep 6; python3 "$HERE/check_sim.py" "$LD"
