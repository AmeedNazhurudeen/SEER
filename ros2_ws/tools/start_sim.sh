#!/usr/bin/env bash
# Start the SEER simulation in the background, with RViz.   tools/start_sim.sh [fcu:=sim|ardusub]   Stop: tools/stop_sim.sh
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"; cd "$SEER_WS"; mkdir -p seer_logs
[ -f .sim.pid ] && kill -0 "$(cat .sim.pid)" 2>/dev/null && { echo "already running (pid $(cat .sim.pid)); tools/stop_sim.sh first"; exit 1; }
setsid ros2 launch seer_sim sim.launch.py use_rviz:=true log_dir:="$SEER_WS/seer_logs" "$@" > seer_logs/launch_rviz.log 2>&1 &
echo $! > .sim.pid; echo "started (pid $!), log: seer_logs/launch_rviz.log"
