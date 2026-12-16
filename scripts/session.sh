#!/usr/bin/env bash
# ./run (= ./run survey-patrol): opens ONE terminal window with a few tabs (tmux) and starts every
# part of the run in order. Copied from ROS2-Gazebo-Simulation (run_session.sh, terminal_group.sh)
# and made smaller.
#
#   sim       Gazebo and both PX4s                              (scripts/sim.sh)
#   drone     everything of the drone: sensor bridge, MAVROS,    (bridge.sh, link.sh,
#             its map and position (slam_drone), Nav2 and pilot   drone.sh slam|flight|survey)
#             (flight_drone), the survey (survey_drone)
#   rover     everything of the rover: sensor bridge, MAVROS,    (bridge.sh, link.sh,
#             its odometry (odom_rover), its map frame: SLAM in   rover.sh odom|map|drive|survey)
#             the survey, then AMCL on the shared map (map_rover),
#             Nav2 and pilot (drive_rover), its survey of the floor
#             (survey_rover, docs/PLAN.md)
#   scenario  the story of the run, one short line per event    (survey_patrol's readiness node,
#             and the mission: screening, dispatch, report)       scripts/mission.sh)
#
# Each part's whole output goes to ~/survey_logs/<date_time>/<part>.log (~/survey_logs/latest is
# the last run); a tab shows only its parts' important lines. Every part but sim waits for the
# simulator. ./run stop ends it all.
#
#   ./run [NAME=value ...]   settings of scenario.yaml for this run, e.g. ./run HEADLESS=1
#   BUILD=0      do not rebuild the workspace first (colcon, a few seconds when nothing changed)
#   DRY_RUN=1    print the tabs and their commands, start nothing
#
# In tmux: click a tab name at the bottom (or Ctrl+B then its number); Ctrl+B then d leaves it
# running in the background (./run again shows it).
set -eo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
S="$REPO/scripts"
SOCKET="${SURVEY_TMUX_SOCKET:-survey}"     # the tests use their own: never a real run's
SESSION=survey
TMUX_CMD=(env -u TMUX tmux -L "$SOCKET")

# The settings (scenario.yaml + NAME=value): checked now, before anything starts.
if ! settings="$(python3 "$S/settings.py" env "$@")"; then
    echo "Nothing was started." >&2
    exit 2
fi
eval "$settings"
python3 "$S/settings.py" check >/dev/null || { echo "Nothing was started." >&2; exit 2; }
# the Gazebo models from hardware.yaml (docs/PLAN.md 0.9); it lists the values still a guess
python3 "$S/settings.py" models || { echo "Nothing was started." >&2; exit 2; }

if [ -z "${DRY_RUN:-}" ]; then
    if ! command -v tmux >/dev/null 2>&1; then
        echo "This needs tmux (several terminals as tabs in one window): sudo apt install tmux" >&2
        exit 1
    fi
    if "${TMUX_CMD[@]}" has-session -t "$SESSION" 2>/dev/null; then
        echo "A run is already open; showing it. (To start again: ./run stop, then ./run.)"
        [ -t 1 ] && exec "${TMUX_CMD[@]}" attach -t "$SESSION"
        exit 0
    fi
    # shellcheck source=env.sh
    source "$S/env.sh"
    # What a run needs (./run doctor checks everything and says how to fix it)
    missing=""
    case " $SURVEY_ENV_MISSING " in *" ros "*) missing+=" ROS-2-Lyrical" ;; esac
    case " $SURVEY_ENV_MISSING " in *" venv "*) missing+=" .venv" ;; esac
    [ -x "$REPO/external/PX4-Autopilot/build/px4_sitl_default/bin/px4" ] || missing+=" PX4-build"
    if [ -n "$missing" ]; then
        echo "Not set up yet (missing:$missing). Run ./run setup, then ./run doctor." >&2
        exit 1
    fi
    # An earlier simulation that is still alive would get the new robots: old models, stale state.
    if timeout 6 gz topic -l 2>/dev/null | grep -q '^/world/'; then
        echo "A Gazebo simulation from an earlier run is still alive. Nothing was started." >&2
        echo "Run ./run stop, then ./run again." >&2
        exit 1
    fi
    # ROS nodes of an earlier run (or of another project) in /drone or /rover answer under the
    # same names as the new ones: a second planner, a second pose sent to PX4.
    if old="$(pgrep -a -f '__ns:=/(drone|rover)( |$)')"; then
        echo "ROS nodes of an earlier run are still alive in /drone or /rover. Nothing was started:" >&2
        echo "$old" | cut -c1-160 >&2
        echo "Run ./run stop (it stops them), then ./run again." >&2
        exit 1
    fi
    # Nodes of an earlier ./run compare use the drone's frame names (drone/base_link): left alive,
    # they give the live drone a second position (run 20261216_090311: the drone did not fly).
    if old="$(pgrep -a -f 'compare_rtabmap\.launch|imu_filter_madgwick_node|rtabmap_util/imu_to_tf|rtabmap_odom/icp_odometry|rtabmap_slam/rtabmap|mola-lidar-odometry-cli')"; then
        echo "Programs of an earlier ./run compare are still alive. Nothing was started:" >&2
        echo "$old" | cut -c1-160 >&2
        echo "Run ./run stop (it stops them), then ./run again." >&2
        exit 1
    fi
fi

LOG_DIR="${SURVEY_LOG_DIR:-$HOME/survey_logs/$(date +%Y%m%d_%H%M%S)}"
export SURVEY_LOG_DIR="$LOG_DIR"

# Rebuild the workspace (incremental: quick when nothing changed), with the venv active.
if [ -z "${DRY_RUN:-}" ] && [ "${BUILD:-1}" != 0 ]; then
    mkdir -p "$LOG_DIR"
    echo "Building the workspace (colcon; output: $LOG_DIR/build.log) ..."
    if ! (cd "$REPO" && python -m colcon build --base-paths src \
            --cmake-args -DCMAKE_BUILD_TYPE=Release >"$LOG_DIR/build.log" 2>&1); then
        tail -n 25 "$LOG_DIR/build.log" >&2
        echo "The build failed (above; all of it: $LOG_DIR/build.log). Nothing was started." >&2
        exit 1
    fi
    # shellcheck disable=SC1091
    source "$REPO/install/setup.bash"
fi

# The parts: "tab|part|command". Every command but sim's waits for the simulator first.
WAIT="$S/wait_for_sim.sh &&"
PARTS=("sim|sim|$S/sim.sh")
# Gazebo's clock on /clock: every node runs on it (docs/PLAN.md part 1, step 4)
PARTS+=("sim|clock|$WAIT $S/clock.sh")
while read -r id; do
    [ -z "$id" ] && continue
    PARTS+=("$id|bridge_$id|$WAIT $S/bridge.sh $id" "$id|link_$id|$WAIT $S/link.sh $id")
    if [ "$id" = drone ]; then     # step 2: the drone maps and flies
        PARTS+=("drone|slam_drone|$WAIT $S/drone.sh slam" "drone|flight_drone|$WAIT $S/drone.sh flight")
        if [ "$SURVEY" = 1 ]; then     # step 3: it surveys the warehouse by itself
            PARTS+=("drone|survey_drone|$WAIT $S/drone.sh survey")
        fi
    fi
    if [ "$id" = rover ]; then     # steps 5 and 6, docs/PLAN.md: odometry, map frame, driving
        PARTS+=("rover|odom_rover|$WAIT $S/rover.sh odom" "rover|map_rover|$WAIT $S/rover.sh map"
                "rover|drive_rover|$WAIT $S/rover.sh drive")
        if [ "$SURVEY" = 1 ]; then     # option B: the rover maps the floor while the drone flies
            PARTS+=("rover|survey_rover|$WAIT $S/rover.sh survey")
        fi
    fi
done < <(python3 "$S/settings.py" ids)
PARTS+=("scenario|readiness|$WAIT $S/ros.sh ros2 run survey_patrol readiness")
if [ "$DISPATCH" = 1 ]; then       # step 6: screening, the rover's dispatch, the report
    PARTS+=("scenario|mission|$WAIT $S/mission.sh")
fi

# The tabs in order, each running scripts/group.sh with its parts
TABS=(); CMDS=()
for entry in "${PARTS[@]}"; do
    tab="${entry%%|*}"
    found=""
    for i in "${!TABS[@]}"; do [ "${TABS[$i]}" = "$tab" ] && found="$i"; done
    if [ -z "$found" ]; then
        view=robot
        [ "$tab" = scenario ] && view=scenario
        TABS+=("$tab")
        CMDS+=("$(printf '%q ' "$S/group.sh" "$view" "$tab" "$LOG_DIR")")
        found=$(( ${#TABS[@]} - 1 ))
    fi
    rest="${entry#*|}"
    CMDS[found]+="$(printf '%q %q ' "${rest%%|*}" "${rest#*|}")"
done

if [ -n "${DRY_RUN:-}" ]; then
    echo "settings: HEADLESS=$HEADLESS GZ_VERBOSE=$GZ_VERBOSE FLIGHT_HEIGHT_M=$FLIGHT_HEIGHT_M" \
         "SURVEY=$SURVEY SURVEY_TIMEOUT_MIN=$SURVEY_TIMEOUT_MIN ROVER_MAP=$ROVER_MAP" \
         "DISPATCH=$DISPATCH RECORD_RAW=$RECORD_RAW"
    for entry in "${PARTS[@]}"; do
        rest="${entry#*|}"
        echo "tab ${entry%%|*}: part ${rest%%|*}: ${rest#*|}"
    done
    echo "logs: $LOG_DIR"
    echo "warehouse: $WAREHOUSE"
    exit 0
fi

mkdir -p "$LOG_DIR"
ln -sfn "$LOG_DIR" "$HOME/survey_logs/latest"
# the warehouse this run is in: the tools after the run (mapcheck, screen, shared) read it
echo "$WAREHOUSE" > "$LOG_DIR/warehouse.txt"
# Everything a part needs from this start: the settings and where the logs go
ENVS=(env "SURVEY_LOG_DIR=$LOG_DIR" "HEADLESS=$HEADLESS" "GZ_VERBOSE=$GZ_VERBOSE"
      "FLIGHT_HEIGHT_M=$FLIGHT_HEIGHT_M" "SURVEY_TIMEOUT_MIN=$SURVEY_TIMEOUT_MIN"
      "ROVER_MAP=$ROVER_MAP" "SURVEY=$SURVEY" "DISPATCH=$DISPATCH"
      "WAREHOUSE=$WAREHOUSE" "FINAL_TEST=$FINAL_TEST" "RECORD_RAW=$RECORD_RAW")
"${TMUX_CMD[@]}" -f /dev/null new-session -d -s "$SESSION" -n "${TABS[0]}" -c "$REPO" \
    "$(printf '%q ' "${ENVS[@]}")${CMDS[0]}"
# a tab whose program stopped stays on screen, so its error can be read
"${TMUX_CMD[@]}" set-option -g -w remain-on-exit on
"${TMUX_CMD[@]}" set-option -w -t "$SESSION:0" remain-on-exit on
"${TMUX_CMD[@]}" set-option -t "$SESSION" mouse on
"${TMUX_CMD[@]}" set-option -t "$SESSION" status-left-length 30
"${TMUX_CMD[@]}" set-option -t "$SESSION" status-left "#[bold] survey patrol  "
"${TMUX_CMD[@]}" set-option -t "$SESSION" status-right " Ctrl+B d = leave running | ./run stop "
"${TMUX_CMD[@]}" set-environment -t "$SESSION" SURVEY_LOG_DIR "$LOG_DIR"
for ((i = 1; i < ${#TABS[@]}; i++)); do
    "${TMUX_CMD[@]}" new-window -t "$SESSION" -n "${TABS[$i]}" -c "$REPO" \
        "$(printf '%q ' "${ENVS[@]}")${CMDS[$i]}"
done
"${TMUX_CMD[@]}" select-window -t "$SESSION:$(( ${#TABS[@]} - 1 ))"
echo "Started: ${#TABS[@]} tabs (${TABS[*]}). Logs: $LOG_DIR"
if [ -t 1 ]; then
    exec "${TMUX_CMD[@]}" attach -t "$SESSION"
fi
echo "Look at it with:  tmux -L $SOCKET attach -t $SESSION"
