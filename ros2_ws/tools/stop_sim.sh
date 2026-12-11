#!/usr/bin/env bash
SEER_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; [ -f "$SEER_WS/.sim.pid" ] || { echo "not running"; exit 0; }
P="$(cat "$SEER_WS/.sim.pid")"; kill -INT -- -"$P" 2>/dev/null; for _ in $(seq 1 15); do kill -0 "$P" 2>/dev/null || break; sleep 1; done
kill -KILL -- -"$P" 2>/dev/null; rm -f "$SEER_WS/.sim.pid"; echo stopped
