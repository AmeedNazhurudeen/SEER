#!/usr/bin/env bash
# Start ArduSub SITL + the SEER stack in fcu:=ardusub mode, run tools/check_ardusub.py, always shut down. No hardware. ~2 minutes.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; source "$HERE/env.sh"; cd "$SEER_WS"; LOG="$(mktemp)"; SLOG="$(mktemp)"; LD="$(mktemp -d)"
setsid "$HERE/run_ardusub_sitl.sh" > "$SLOG" 2>&1 & SP=$!; sleep 4
setsid ros2 launch seer_sim sim.launch.py use_rviz:=false fcu:=ardusub log_dir:="$LD" > "$LOG" 2>&1 & LP=$!
cleanup() { kill -INT -- -$LP 2>/dev/null; for _ in $(seq 1 15); do kill -0 $LP 2>/dev/null || break; sleep 1; done; kill -KILL -- -$LP 2>/dev/null; kill -TERM -- -$SP 2>/dev/null; sleep 1; kill -KILL -- -$SP 2>/dev/null
  echo "launch log: $LOG (abnormal deaths: $(grep -c 'process has died' "$LOG"), tracebacks: $(grep -c Traceback "$LOG")); SITL log: $SLOG"; }
trap cleanup EXIT; sleep 6; python3 "$HERE/check_ardusub.py"
