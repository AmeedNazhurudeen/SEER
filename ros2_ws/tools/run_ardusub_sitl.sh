#!/usr/bin/env bash
# ArduSub software-in-the-loop (the real ArduSub firmware code compiled for the PC), BlueROV2-style 6-thruster "vectored" frame.
# Listens on tcp:127.0.0.1:5760. No hardware. Needs ARDUPILOT_HOME.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
AP="${ARDUPILOT_HOME:?set ARDUPILOT_HOME to an ArduPilot checkout (Sub-4.7) built with: ./waf configure --board sitl && ./waf sub}"; BIN="$AP/build/sitl/bin/ardusub"; [ -x "$BIN" ] || { echo "missing $BIN"; exit 1; }
mkdir -p "$SEER_WS/sitl_run" && cd "$SEER_WS/sitl_run"
exec "$BIN" -w --model vectored --speedup 1 --slave 0 --defaults "$AP/Tools/autotest/default_params/sub.parm" --sim-address=127.0.0.1 -I0
