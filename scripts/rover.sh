#!/usr/bin/env bash
# The rover's parts of the rover tab (./run); docs/PLAN.md says why (option B):
#   rover.sh odom     its odometry, the whole run (launch/rover_odometry.launch.py): wheel and
#                     lidar odometry + IMU (robot_localization), starting at its dock in the
#                     drone's map frame; the pose to PX4; truth_check
#   rover.sh map      its map frame (rover/map -> rover/odom). With SURVEY=1: its own SLAM map
#                     during the survey (launch/rover_slam.launch.py); when both surveys are over,
#                     it builds the shared map (python -m screening.shared_map) and switches to
#                     AMCL on its rover layer (launch/rover_localization.launch.py). With
#                     SURVEY=0: AMCL on the saved map (scenario.yaml rover_map) at once.
#   rover.sh survey   SURVEY=1 only: the rover explores the floor (launch/rover_survey.launch.py),
#                     started once its pilot is ready, then drives back to its dock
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
WHAT="${1:?usage: rover.sh odom|map|survey|drive|dispatch}"
cfg() { python3 "$REPO/scripts/settings.py" "$@"; }
LOG="${SURVEY_LOG_DIR:-$HOME/survey_logs/latest}"
RUN_SURVEY="$LOG/survey"
OUT="$RUN_SURVEY/rover"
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
            cmd=(ros2 launch survey_patrol_bringup rover_slam.launch.py)
        elif ! map="$(ROVER_MAP="${ROVER_MAP:-latest}" cfg rover_map)"; then
            echo "The rover has no map to drive on, so its parts stop here. (Run a survey first:" \
                 "./run with survey: true.)" >&2
            exit 1
        else
            amcl_cmd "$map" "$x" "$y" "$yaw"
        fi ;;
    survey)
        cmd=(ros2 launch survey_patrol_bringup rover_survey.launch.py "out_dir:=$OUT"
             "timeout_min:=${SURVEY_TIMEOUT_MIN:-30}" "x:=$x" "y:=$y" "yaw:=$yaw"
             "warehouse_yaml:=$(cfg warehouse source)") ;;
    drive)
        cmd=(ros2 launch survey_patrol_bringup rover_drive.launch.py) ;;
    dispatch)
        cmd=(ros2 run survey_patrol dispatcher --ros-args -p "use_sim_time:=$SIM_TIME"
             -r __ns:=/rover -p "assets:=$HANDOVER" -p "out_dir:=$LOG/dispatch"
             -p "start_x:=$x" -p "start_y:=$y" -p "start_yaw:=$yaw") ;;
    *) echo "usage: rover.sh odom|map|survey|drive|dispatch" >&2; exit 2 ;;
esac
if [ -n "${DRY_RUN:-}" ]; then
    echo "WOULD RUN: ${cmd[*]}"
    if [ "$WHAT" = map ] && [ "${SURVEY:-0}" = 1 ]; then
        amcl_cmd "$RUN_SURVEY/shared/rover_map.yaml" "<end x>" "<end y>" "<end yaw>"
        echo "BEFORE: ros2 run survey_patrol start_pose (the odometry to the dock x $x y $y yaw $yaw)"
        echo "THEN: python -m screening.shared_map $LOG;" \
             "python -m screening.start_place (check 2); ${cmd[*]}"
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
                 "(robot_localization reads /rover/wheel/odometry and /rover/mavros/imu/data)." >&2
            exit 1
        fi
    done
}

case "$WHAT" in
    drive)
        wait_odometry
        # Nav2's global costmap needs rover/map (slam_toolbox in the survey, map_server after):
        # without it, it gives up and the lifecycle manager aborts Nav2 (as for the drone)
        echo "Waiting for the rover's map (/rover/map, the map_rover part) ..."
        until timeout 10 ros2 topic echo --once /rover/map --field info.resolution \
                --qos-durability transient_local --qos-reliability reliable >/dev/null 2>&1; do
            if [ "$SECONDS" -ge "${ODOM_WAIT_S:-300}" ]; then
                echo "No map after ${ODOM_WAIT_S:-300} s: Nav2 is not started. Look at the" \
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
    survey)
        echo "Waiting until the rover's pilot is ready (/rover/pilot/state, the drive_rover part) ..."
        SECONDS=0
        until timeout 10 ros2 topic echo --once /rover/pilot/state --field data \
                --qos-durability transient_local --qos-reliability reliable 2>/dev/null \
                | grep -Eqx 'ready|driving'; do
            if [ "$SECONDS" -ge "${FLY_WAIT_S:-900}" ]; then
                echo "The rover was not ready within ${FLY_WAIT_S:-900} s: its survey is not" \
                     "started. Look at the drive_rover lines (the pilot says why)." >&2
                exit 1
            fi
            sleep 2
        done
        mkdir -p "$OUT"
        echo "The rover is ready: starting its survey (map, track: $OUT)." ;;
    map)
        if [ "${SURVEY:-0}" = 1 ]; then
            wait_odometry
            mkdir -p "$OUT"
            # the anchor (docs/PLAN.md, section 3): SLAM's map starts where the odometry is, so
            # the odometry is set to the dock first (it may have crept since the start)
            anchor=(ros2 run survey_patrol start_pose --ros-args -p "use_sim_time:=$SIM_TIME"
                    -r __ns:=/rover -p "x:=$x" -p "y:=$y" -p "yaw:=$yaw")
            echo "Setting the rover's odometry to its dock (x $x m, y $y m, heading $yaw rad) ..."
            "${anchor[@]}" || echo "The odometry was NOT set to the dock: the rover's map may" \
                                   "start off the drone's frame (see the start_pose lines)." >&2
            echo "The rover's SLAM map during the survey (rover_slam.launch.py) ..."
            "${cmd[@]}" &
            slam=$!
            trap 'kill -INT "$slam" 2>/dev/null' EXIT
            "${anchor[@]}" -p mode:=check &     # says how far SLAM's first pose is from the dock
            echo "Waiting for both surveys to end (the drone: its map and recording; the rover:" \
                 "the survey_rover part) ..."
            SECONDS=0
            until [ -f "$RUN_SURVEY/map.yaml" ] && [ -f "$RUN_SURVEY/bag/metadata.yaml" ] \
                    && { [ -f "$OUT/end_pose.yaml" ] \
                         || grep -q '### STOPPED' "$LOG/survey_rover.log" 2>/dev/null; }; do
                if [ "$SECONDS" -ge "$LIMIT" ]; then
                    echo "The surveys did not end within $LIMIT s: the rover keeps its SLAM map" \
                         "(no shared map). Look at the survey_drone and survey_rover lines." >&2
                    wait "$slam"
                    exit 1
                fi
                sleep 5
            done
            echo "Both surveys are over: building the shared map (all of it:" \
                 "$LOG/shared_map.log) ..."
            map="$RUN_SURVEY/shared/rover_map.yaml"
            if ! (cd "$REPO" && python -m screening.shared_map "$LOG") >"$LOG/shared_map.log" 2>&1
            then
                tail -n 8 "$LOG/shared_map.log"
                echo "The shared map FAILED (above): AMCL uses the drone's map instead." >&2
                map="$RUN_SURVEY/map.yaml"
            fi
            grep -E '^shared:' "$LOG/shared_map.log" || true
            if [ -f "$OUT/end_pose.yaml" ]; then
                read -r x y yaw < <(python3 -c 'import sys, yaml
p = yaml.safe_load(open(sys.argv[1]))
print(p["x"], p["y"], p["yaw"])' "$OUT/end_pose.yaml")
            fi
            # check 2: the rover finds its place on the map with its lidar; the pose its
            # SLAM ended with is not trusted (run 20261208_152130: 2.1 m off)
            echo "Check 2: the rover finds its place on the map with its lidar ..."
            place="$OUT/start_place.txt"
            rm -f "$place"
            (cd "$REPO" && python -m screening.start_place "$map" "$x" "$y" "$yaw" "$place") \
                >"$LOG/start_place.log" 2>&1 || true
            grep -E '^start_place:' "$LOG/start_place.log" \
                || { tail -n 5 "$LOG/start_place.log"; echo "start_place FAILED: AMCL starts" \
                     "from the SLAM pose, NOT checked." >&2; }
            if [ -s "$place" ]; then
                read -r x y yaw < "$place"
            fi
            echo "Switching from SLAM to AMCL on $map at x $x m, y $y m, heading $yaw rad."
            kill -INT "$slam" 2>/dev/null || true
            wait "$slam" 2>/dev/null || true
            trap - EXIT
            amcl_cmd "$map" "$x" "$y" "$yaw"
        else
            echo "The rover's map: ${cmd[3]#map:=}; its start in it: x $x m, y $y m, heading" \
                 "$yaw rad"
        fi ;;
esac
exec "${cmd[@]}"
