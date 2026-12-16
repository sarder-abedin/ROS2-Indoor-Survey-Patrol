#!/usr/bin/env bash
# The drone's parts of the drone tab (./run):
#   drone.sh slam     its map and position without GPS (launch/drone_slam.launch.py)
#   drone.sh flight   Nav2 and the pilot (launch/drone_flight.launch.py), started only once the
#                     drone's odometry exists: Nav2's costmaps need its transforms (lesson 6)
#   drone.sh survey   the survey (launch/drone_survey.launch.py), started only once the drone
#                     flies: explore_lite, the recording, the map, back to the dock, landing
# FLIGHT_HEIGHT_M (scenario.yaml flight_height_m) is the flying height, SURVEY_TIMEOUT_MIN the
# longest exploration. The survey goes to $SURVEY_LOG_DIR/survey (the run's log folder).
# DRY_RUN=1 prints the command.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WHAT="${1:?usage: drone.sh slam|flight|survey}"
HEIGHT="${FLIGHT_HEIGHT_M:-2.0}"
LOG="${SURVEY_LOG_DIR:-$HOME/survey_logs/$(date +%Y%m%d_%H%M%S)}"
OUT="$LOG/survey"
cfg() { python3 "$REPO/scripts/settings.py" "$@"; }
case "$WHAT" in
    slam)   cmd=(ros2 launch survey_patrol_bringup drone_slam.launch.py "height_m:=$HEIGHT"
                 "truth_model:=$(cfg vehicle drone gz_model)"
                 "truth_origin:=$(cfg vehicle drone pose)" "truth_csv:=$LOG/drone_truth.csv"
                 "truth_stamped_csv:=$LOG/drone_truth_sim.csv") ;;
    flight) cmd=(ros2 launch survey_patrol_bringup drone_flight.launch.py "height_m:=$HEIGHT") ;;
    survey) cmd=(ros2 launch survey_patrol_bringup drone_survey.launch.py "out_dir:=$OUT"
                 "timeout_min:=${SURVEY_TIMEOUT_MIN:-30}"
                 "timing_csv:=$LOG/picture_timing.csv"
                 "warehouse_yaml:=$(cfg warehouse source)"
                 "record_raw:=${RECORD_RAW:-0}") ;;
    *) echo "usage: drone.sh slam|flight|survey" >&2; exit 2 ;;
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
    # Nav2's global costmap needs drone/map (flat_map, after its first scan): it gives up after
    # its transform timeout, and the lifecycle manager then aborts all of Nav2 (seen in a run
    # where the map took 90 s to come).
    echo "Waiting for the drone's map (/drone/map: flat_map has its first scan) ..."
    until timeout 10 ros2 topic echo --once /drone/map --field info.resolution \
            --qos-durability transient_local --qos-reliability reliable >/dev/null 2>&1; do
        if [ "$SECONDS" -ge "${ODOM_WAIT_S:-300}" ]; then
            echo "No map after ${ODOM_WAIT_S:-300} s: Nav2 is not started. Look at the" \
                 "slam_drone lines: drone_frames (\"PX4's pose arrived\"), mola_frames" \
                 "(\"MOLA's pose arrived\") and flat_map (\"scans in the map\")." >&2
            exit 1
        fi
    done
    echo "The odometry and the map are there: starting Nav2 and the pilot."
fi
if [ "$WHAT" = survey ]; then
    # The pilot says its state once per change, "latched" (transient local): ask for that, or a
    # late listener would never hear "flying".
    echo "Waiting until the drone flies (/drone/pilot/state, the flight_drone part) ..."
    SECONDS=0
    until timeout 10 ros2 topic echo --once /drone/pilot/state --field data \
            --qos-durability transient_local --qos-reliability reliable 2>/dev/null \
            | grep -qx flying; do
        if [ "$SECONDS" -ge "${FLY_WAIT_S:-900}" ]; then
            echo "The drone did not fly within ${FLY_WAIT_S:-900} s: the survey is not started." \
                 "Look at the flight_drone lines (the pilot says why)." >&2
            exit 1
        fi
        sleep 2
    done
    mkdir -p "$OUT"
    echo "The drone flies: starting the survey (map and recording: $OUT)."
fi
exec "${cmd[@]}"
