#!/usr/bin/env bash
# The drone's step-2 parts of the drone tab (./run):
#   drone.sh slam     its map and position without GPS (launch/drone_slam.launch.py)
#   drone.sh flight   Nav2 and the pilot (launch/drone_flight.launch.py), started only once the
#                     drone's odometry exists: Nav2's costmaps need its transforms (lesson 6)
# FLIGHT_HEIGHT_M (scenario.yaml flight_height_m) is the flying height.   DRY_RUN=1 prints
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WHAT="${1:?usage: drone.sh slam|flight}"
HEIGHT="${FLIGHT_HEIGHT_M:-2.0}"
case "$WHAT" in
    slam)   cmd=(ros2 launch survey_patrol_bringup drone_slam.launch.py "height_m:=$HEIGHT") ;;
    flight) cmd=(ros2 launch survey_patrol_bringup drone_flight.launch.py "height_m:=$HEIGHT") ;;
    *) echo "usage: drone.sh slam|flight" >&2; exit 2 ;;
esac
if [ -n "${DRY_RUN:-}" ]; then
    echo "WOULD RUN: ${cmd[*]}"
    exit 0
fi
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"
if [ "$WHAT" = flight ]; then
    echo "Waiting for the drone's odometry (/drone/odometry/filtered, the slam_drone part) ..."
    SECONDS=0
    until timeout 10 ros2 topic echo --once /drone/odometry/filtered \
            --field header.stamp >/dev/null 2>&1; do
        if [ "$SECONDS" -ge "${ODOM_WAIT_S:-300}" ]; then
            echo "No odometry after ${ODOM_WAIT_S:-300} s: Nav2 is not started. Look at the" \
                 "slam_drone lines (robot_localization reads /drone/mavros/local_position/odom)." >&2
            exit 1
        fi
    done
    echo "The odometry is there: starting Nav2 and the pilot."
fi
exec "${cmd[@]}"
