#!/usr/bin/env bash
# Gazebo's clock on /clock, for every node (docs/PLAN.md part 1, step 4; survey_patrol/sim_clock.py).
# ONE bridge for the whole simulation: two publishers of /clock can deliver an older time after a
# newer one, and a node that sees time go back clears its transforms.
# Usage: scripts/clock.sh          DRY_RUN=1 prints the command
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
world="$(python3 "$REPO/scripts/settings.py" world)"
gz="/world/$world/clock"
cmd=(ros2 run ros_gz_bridge parameter_bridge "$gz@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
     --ros-args -r "__node:=clock_bridge" -r "$gz:=/clock")
if [ -n "${DRY_RUN:-}" ]; then
    echo "WOULD RUN: ${cmd[*]}"
    exit 0
fi
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"
exec "${cmd[@]}"
