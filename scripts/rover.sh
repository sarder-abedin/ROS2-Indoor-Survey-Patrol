#!/usr/bin/env bash
# The rover's parts of the rover tab (./run); docs/PLAN.md says why (option B):
#   rover.sh odom     its odometry, the whole run (launch/rover_odometry.launch.py): wheel and
#                     lidar odometry + IMU (robot_localization), starting at its dock in the
#                     drone's map frame; the pose to PX4; truth_check
#   rover.sh map      its map frame (rover/map -> rover/odom): AMCL (launch/
#                     rover_localization.launch.py) on a map made from the drone's data at the
#                     rover's height (step R, docs/PLAN.md 0.5; the rover makes no map of its
#                     own). With SURVEY=1 the rover waits on its dock for the drone's survey,
#                     then builds that map (python -m screening.shared_map). With SURVEY=0: the
#                     saved one (scenario.yaml rover_map) at once.
#   rover.sh drive    Nav2 and the pilot (launch/rover_drive.launch.py), started only once the
#                     rover's odometry exists: Nav2's costmaps need its transforms (lesson 6)
#   rover.sh dispatch step 6: waits for the ground PC's asset list (<run log>/dispatch/
#                     assets.yaml, scripts/mission.sh), then visits every suspicious asset for a
#                     close-up and drives back to its dock (survey_patrol dispatcher); its result:
#                     <run log>/dispatch/dispatch.yaml
# The start: the rover's dock in the drone's map frame (scripts/settings.py rover_start).
# DRY_RUN=1 prints the commands.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WHAT="${1:?usage: rover.sh odom|map|drive|dispatch}"
cfg() { python3 "$REPO/scripts/settings.py" "$@"; }

LOG="${SURVEY_LOG_DIR:-$HOME/survey_logs/latest}"
RUN_SURVEY="$LOG/survey"
# SURVEY_TIMEOUT_MIN can have a fraction (settings.py gives "30.0"): bash's $(( )) cannot read
# it and leaves LIMIT empty, so the wait below never ended by time. awk reads it.
LIMIT=$(awk -v m="${SURVEY_TIMEOUT_MIN:-30}" 'BEGIN { printf "%d", (m + 30) * 60 }')
read -r x y yaw < <(cfg rover_start)
# the clock of the `ros2 run` nodes below: Gazebo's in simulation, the computer's on the robot
SIM_TIME=true
[ "${SURVEY_MODE:-sim}" = real ] && SIM_TIME=false
HANDOVER="$LOG/dispatch/assets.yaml"

amcl_cmd() {  # sets cmd: AMCL on map yaml $1, starting at $2 $3 $4
    cmd=(ros2 launch survey_patrol_bringup rover_localization.launch.py "map:=$1"
         "x:=$2" "y:=$3" "yaw:=$4")
}

case "$WHAT" in
    odom)
        cmd=(ros2 launch survey_patrol_bringup rover_odometry.launch.py "x:=$x" "y:=$y"
             "yaw:=$yaw" "truth_model:=$(cfg vehicle rover gz_model)"
             "truth_origin:=$(cfg vehicle drone pose)" "truth_csv:=$LOG/rover_truth.csv") ;;
    map)
        if [ "${SURVEY:-0}" = 1 ]; then
            amcl_cmd "$RUN_SURVEY/shared/rover_map.yaml" "$x" "$y" "$yaw"
        elif ! map="$(ROVER_MAP="${ROVER_MAP:-latest}" cfg rover_map)"; then
            echo "The rover has no map to drive on, so its parts stop here. (Run a survey first:" \
                 "./run with survey: true.)" >&2
            exit 1
        else
            amcl_cmd "$map" "$x" "$y" "$yaw"
        fi ;;
    drive)
        cmd=(ros2 launch survey_patrol_bringup rover_drive.launch.py) ;;
    dispatch)
        cmd=(ros2 run survey_patrol dispatcher --ros-args -p "use_sim_time:=$SIM_TIME"
             -r __ns:=/rover -p "assets:=$HANDOVER" -p "out_dir:=$LOG/dispatch"
             -p "start_x:=$x" -p "start_y:=$y" -p "start_yaw:=$yaw") ;;
    *) echo "usage: rover.sh odom|map|drive|dispatch" >&2; exit 2 ;;
esac
if [ -n "${DRY_RUN:-}" ]; then
    echo "WOULD RUN: ${cmd[*]}"
    if [ "$WHAT" = map ] && [ "${SURVEY:-0}" = 1 ]; then
        echo "BEFORE: wait for the drone's survey; python -m screening.shared_map $LOG" \
             "--rover-at $x $y; python -m screening.start_place (the rover's place)"
    fi
    exit 0
fi
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"

wait_odometry() {
    echo "Waiting for the rover's odometry (/rover/odometry/filtered, the odom_rover part) ..."
    SECONDS=0
    until timeout 10 ros2 topic echo --once /rover/odometry/filtered \
            --field header.stamp >/dev/null 2>&1; do
        if [ "$SECONDS" -ge "${ODOM_WAIT_S:-300}" ]; then
            echo "No odometry after ${ODOM_WAIT_S:-300} s. Look at the odom_rover lines" \
                 "(robot_localization reads /rover/wheel/odometry and /rover/imu/data)." >&2
            exit 1
        fi
    done
}

case "$WHAT" in
    drive)
        wait_odometry
        # Nav2's global costmap needs rover/map (map_server, the map_rover part): without it,
        # it gives up and the lifecycle manager aborts Nav2 (as for the drone). With SURVEY=1
        # the map comes after the drone's survey.
        wait_map=${ODOM_WAIT_S:-300}
        [ "${SURVEY:-0}" = 1 ] && wait_map=$LIMIT
        echo "Waiting for the rover's map (/rover/map, the map_rover part) ..."
        until timeout 10 ros2 topic echo --once /rover/map --field info.resolution \
                --qos-durability transient_local --qos-reliability reliable >/dev/null 2>&1; do
            if [ "$SECONDS" -ge "$wait_map" ]; then
                echo "No map after $wait_map s: Nav2 is not started. Look at the" \
                     "map_rover lines." >&2
                exit 1
            fi
        done
        echo "The odometry and the map are there: starting Nav2 and the pilot." ;;
    dispatch)
        echo "Waiting for the ground PC's asset list ($HANDOVER, the mission part) ..."
        SECONDS=0
        until [ -f "$HANDOVER" ]; do
            if [ "$SECONDS" -ge "$LIMIT" ]; then
                echo "No asset list within $LIMIT s: no dispatch. Look at the mission lines" \
                     "(the screening)." >&2
                exit 1
            fi
            sleep 5
        done
        echo "The asset list is here: the rover visits the suspicious assets." ;;
    map)
        if [ "${SURVEY:-0}" = 1 ]; then
            # step R: the rover stands on its dock while the drone surveys; its map is made from
            # the drone's data afterwards (the rover's own SLAM slid along the aisles, P10)
            map="$RUN_SURVEY/shared/rover_map.yaml"
            if [ "${SURVEY_MODE:-sim}" = real ]; then
                # real machines: the ground PC builds the map from the drone's survey and copies
                # it here (scripts/mission.sh); the drone's recording never comes to the rover
                echo "The rover waits on its dock for its map from the ground PC ($map) ..."
                SECONDS=0
                until [ -f "$map" ]; do
                    if [ "$SECONDS" -ge "$LIMIT" ]; then
                        echo "No map from the ground PC within $LIMIT s: look at its mission" \
                             "lines." >&2
                        exit 1
                    fi
                    sleep 5
                done
            else
                echo "The rover waits on its dock for the drone's survey (its map and recording) ..."
                SECONDS=0
                until [ -f "$RUN_SURVEY/result.yaml" ] && [ -f "$RUN_SURVEY/bag/metadata.yaml" ]; do
                    if [ "$SECONDS" -ge "$LIMIT" ]; then
                        echo "The drone's survey did not end within $LIMIT s: the rover has no map." \
                             "Look at the survey_drone lines." >&2
                        exit 1
                    fi
                    sleep 5
                done
                if ! why="$(cfg survey_result "$RUN_SURVEY/result.yaml")"; then
                    echo "The rover has no map: $why" >&2
                    exit 1
                fi
                echo "The drone's survey is over: the rover's map from its data (all of it:" \
                     "$LOG/shared_map.log) ..."
                map="$RUN_SURVEY/shared/rover_map.yaml"
                if ! (cd "$REPO" && python -m screening.shared_map "$LOG" --rover-at "$x" "$y") \
                        >"$LOG/shared_map.log" 2>&1; then
                    tail -n 8 "$LOG/shared_map.log"
                    echo "The shared map FAILED (above): the rover has no map to drive on." >&2
                    exit 1
                fi
                grep -E '^shared:' "$LOG/shared_map.log" || true
            fi
            # the rover's place on that map from its lidar, near its dock (the odometry has
            # crept a little while it stood)
            echo "The rover finds its place on the map with its lidar ..."
            place="$LOG/start_place.txt"
            rm -f "$place"
            (cd "$REPO" && python -m screening.start_place "$map" "$x" "$y" "$yaw" "$place") \
                >"$LOG/start_place.log" 2>&1 || true
            grep -E '^start_place:' "$LOG/start_place.log" \
                || { tail -n 5 "$LOG/start_place.log"; echo "start_place FAILED: AMCL starts" \
                     "on the dock, NOT checked." >&2; }
            if [ -s "$place" ]; then
                read -r x y yaw < "$place"
            fi
            echo "AMCL on $map at x $x m, y $y m, heading $yaw rad."
            amcl_cmd "$map" "$x" "$y" "$yaw"
        else
            echo "The rover's map: ${cmd[3]#map:=}; its start in it: x $x m, y $y m, heading" \
                 "$yaw rad"
        fi ;;
esac
exec "${cmd[@]}"
