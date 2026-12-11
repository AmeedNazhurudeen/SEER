#!/usr/bin/env bash
# With the sim running: plug a sonar, a camera sled and a water-quality probe, arm, enable autonomy and start the 2-leg mission.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
call() { ros2 service call "$@" 2>&1 | grep -E "success" | sed 's/.*success=/success=/' ; }
for s in "3 sonar SONAR" "4 camera CAMSLED" "5 water_quality WQ"; do set -- $s; echo "plug $2 -> slot $1: $(call /seer/plug_module seer_msgs/srv/PlugModule "{slot: $1, module_type: $2, name: $3}")"; done
echo "arm: $(call /seer/arm std_srvs/srv/SetBool '{data: true}')"; echo "autonomy: $(call /seer/autonomy std_srvs/srv/SetBool '{data: true}')"
echo "mission: $(call /seer/mission/start std_srvs/srv/Trigger '{}')"
