# source this:  ROS 2 Humble + SEER workspace + (pymavlink: pip install pymavlink). Isolated ROS domain, localhost only.
SEER_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; export SEER_WS
source /opt/ros/humble/setup.bash
[ -f "$SEER_WS/install/setup.bash" ] && source "$SEER_WS/install/setup.bash"
export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1 SEER_LOG_DIR="$SEER_WS/seer_logs"
