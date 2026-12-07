#!/usr/bin/env bash
# The rover's parts of the rover tab (./run), step 5:
#   rover.sh loc     its position on the saved map (launch/rover_localization.launch.py): wheel
#                    odometry + IMU (robot_localization), map_server + AMCL, the pose to PX4
#   rover.sh drive   Nav2 and the pilot (launch/rover_drive.launch.py), started only once the
#                    rover's odometry exists: Nav2's costmaps need its transforms (lesson 6)
# The map: with SURVEY=1 this run's survey map ($SURVEY_LOG_DIR/survey/map.yaml): both parts
# wait until the survey has saved it and closed its recording. With SURVEY=0 scenario.yaml
# rover_map (ROVER_MAP): latest = the newest survey's map.yaml. The start: the rover's dock in
# that map's frame (scripts/settings.py rover_start). DRY_RUN=1 prints it.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WHAT="${1:?usage: rover.sh loc|drive}"
cfg() { python3 "$REPO/scripts/settings.py" "$@"; }
RUN_SURVEY="${SURVEY_LOG_DIR:-$HOME/survey_logs/latest}/survey"
if [ "${SURVEY:-0}" = 1 ] && [ -z "${DRY_RUN:-}" ]; then
    echo "Waiting for this run's survey map ($RUN_SURVEY/map.yaml; the drone tab) ..."
    SECONDS=0
    limit=$(( (${SURVEY_TIMEOUT_MIN%.*} + 30) * 60 ))
    until [ -f "$RUN_SURVEY/map.yaml" ] && [ -f "$RUN_SURVEY/bag/metadata.yaml" ]; do
        if [ "$SECONDS" -ge "$limit" ]; then
            echo "No finished survey after $limit s: the rover's parts stop here. Look at the" \
                 "survey_drone lines." >&2
            exit 1
        fi
        sleep 5
    done
    echo "The survey is finished: the rover drives on its map."
fi
case "$WHAT" in
    loc)
        if [ "${SURVEY:-0}" = 1 ]; then
            map="$RUN_SURVEY/map.yaml"
        elif ! map="$(ROVER_MAP="${ROVER_MAP:-latest}" cfg rover_map)"; then
            echo "The rover has no map to drive on, so its parts stop here. (Run a survey first:" \
                 "./run with survey: true.)" >&2
            exit 1
        fi
        read -r x y yaw < <(cfg rover_start)
        echo "The rover's map: $map; its start in it: x $x m, y $y m, heading $yaw rad"
        # truth_check (diagnosis only): Gazebo's name of the rover, and where the map's origin
        # (the drone's dock) is in Gazebo's world
        cmd=(ros2 launch survey_patrol_bringup rover_localization.launch.py "map:=$map"
             "x:=$x" "y:=$y" "yaw:=$yaw"
             "truth_model:=$(cfg vehicle rover gz_model)"
             "truth_origin:=$(cfg vehicle drone pose)"
             "truth_csv:=${SURVEY_LOG_DIR:-$HOME/survey_logs/latest}/rover_truth.csv") ;;
    drive)
        cmd=(ros2 launch survey_patrol_bringup rover_drive.launch.py) ;;
    *) echo "usage: rover.sh loc|drive" >&2; exit 2 ;;
esac
if [ -n "${DRY_RUN:-}" ]; then
    echo "WOULD RUN: ${cmd[*]}"
    exit 0
fi
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"
if [ "$WHAT" = drive ]; then
    echo "Waiting for the rover's odometry (/rover/odometry/filtered, the loc_rover part) ..."
    SECONDS=0
    until timeout 10 ros2 topic echo --once /rover/odometry/filtered \
            --field header.stamp >/dev/null 2>&1; do
        if [ "$SECONDS" -ge "${ODOM_WAIT_S:-300}" ]; then
            echo "No odometry after ${ODOM_WAIT_S:-300} s: Nav2 is not started. Look at the" \
                 "loc_rover lines (robot_localization reads /rover/wheel/odometry and" \
                 "/rover/mavros/imu/data)." >&2
            exit 1
        fi
    done
    echo "The odometry is there: starting Nav2 and the pilot."
fi
exec "${cmd[@]}"
