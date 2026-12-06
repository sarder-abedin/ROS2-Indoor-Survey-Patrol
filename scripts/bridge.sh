#!/usr/bin/env bash
# A robot's sensor bridge (Gazebo -> ROS 2): ros_gz_bridge's parameter_bridge with the robot's
# entries (src/survey_patrol_bringup/config/bridge_<id>.yaml, filled in by settings.py).
# Usage: scripts/bridge.sh drone|rover        DRY_RUN=1 prints the config and the command
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ID="${1:?usage: bridge.sh <robot id>}"
config="${SURVEY_LOG_DIR:-${TMPDIR:-/tmp}}/bridge_$ID.yaml"
python3 "$REPO/scripts/settings.py" bridge "$ID" > "$config"
# the node's own name per robot: two nodes with one name confuse ROS 2's tools
cmd=(ros2 run ros_gz_bridge parameter_bridge --ros-args -r "__node:=${ID}_sensor_bridge"
     -p "config_file:=$config")
if [ -n "${DRY_RUN:-}" ]; then
    cat "$config"
    echo "WOULD RUN: ${cmd[*]}"
    exit 0
fi
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"
exec "${cmd[@]}"
