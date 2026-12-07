#!/usr/bin/env bash
# ./run view [rover]: RViz on the running survey (rviz/survey.rviz of survey_patrol_bringup).
# Step 1 shows the drone's 3D lidar and cameras; later steps add the map, robots and detections.
# ./run view rover (step 5): the rover on the saved map (rviz/rover.rviz); "2D Goal Pose" drives it.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "${1:-}" in
    "")    CONFIG="$REPO/src/survey_patrol_bringup/rviz/survey.rviz" ;;
    rover) CONFIG="$REPO/src/survey_patrol_bringup/rviz/rover.rviz" ;;
    *)     echo "./run view: unknown view '$1' (none = the drone, rover = the rover)" >&2; exit 2 ;;
esac
if [ -n "${DRY_RUN:-}" ]; then echo "WOULD RUN: rviz2 -d $CONFIG"; exit 0; fi
if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    echo "This terminal has no desktop (DISPLAY is empty), so no window can open." >&2
    echo "Run it from a terminal on your desktop (not over ssh)." >&2
    exit 1
fi
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"
command -v rviz2 >/dev/null 2>&1 || { echo "rviz2 is missing: sudo apt install ros-lyrical-rviz2" >&2; exit 1; }
exec rviz2 -d "$CONFIG"
