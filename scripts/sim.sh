#!/usr/bin/env bash
# The `sim` part of ./run: Gazebo with the warehouse, the drone's PX4 SITL, and the two robots on
# their docks (scenario.yaml). Copied from ROS2-Gazebo-Simulation
# (src/px4_sim_bringup/scripts/run_fleet.sh) and made smaller.
#
# PX4 starts Gazebo itself (its px4-rc.gzsim): it finds no world, starts the server with
# PX4_GZ_WORLD and spawns the drone. The rover has no PX4 (step U): once the world is up, it is
# spawned through Gazebo's /world/warehouse/create service.
#   HEADLESS=1   no Gazebo window          DRY_RUN=1   print what would start, start nothing
set -eo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"
BRINGUP="$REPO/src/survey_patrol_bringup"
PX4_DIR="$REPO/external/PX4-Autopilot"
PX4_BUILD="$PX4_DIR/build/px4_sitl_default"
cfg() { python3 "$REPO/scripts/settings.py" "$@"; }

if [ -z "${DRY_RUN:-}" ]; then
    if ! command -v gz >/dev/null 2>&1 || ! gz sim --versions >/dev/null 2>&1; then
        echo "Gazebo's 'gz sim' does not work in this environment ($(command -v gz || echo 'no gz'))." >&2
        echo "Check with ./run doctor." >&2
        exit 1
    fi
    if [ ! -x "$PX4_BUILD/bin/px4" ]; then
        echo "PX4 is not built ($PX4_BUILD/bin/px4). Run: ./run setup" >&2
        exit 1
    fi
fi

# PX4's start script sources a generated gz_env.sh that sets PX4_GZ_MODELS and PX4_GZ_WORLDS back
# to PX4's own folders, so our world and models would never load. Drop those two lines (build
# output, not tracked; a no-op once done). Found in ROS2-Gazebo-Simulation.
if [ -f "$PX4_BUILD/rootfs/gz_env.sh" ] && [ -z "${DRY_RUN:-}" ]; then
    sed -i -e '/^export PX4_GZ_MODELS=/d' -e '/^export PX4_GZ_WORLDS=/d' "$PX4_BUILD/rootfs/gz_env.sh"
fi

# Where Gazebo finds models (ours, then PX4's: x500, OakD-Lite ...) and the world; the
# server's systems (physics, sensors, IMU ...) come from PX4's server.config.
export GZ_SIM_RESOURCE_PATH="$BRINGUP/models:$PX4_DIR/Tools/simulation/gz/models:$BRINGUP/worlds"
export GZ_SIM_SERVER_CONFIG_PATH="$PX4_DIR/src/modules/simulation/gz_bridge/server.config"
# Every warehouse's world is called "warehouse" (make_warehouse.py); its folder says which one
# (scenario.yaml warehouse, docs/PLAN.md part 1, step 2).
export PX4_GZ_WORLD=warehouse
PX4_GZ_WORLDS="$(cfg warehouse world_dir)"
export PX4_GZ_WORLDS
# a generated warehouse's world files are not kept in git: write them (a no-op when current)
if [ -z "${DRY_RUN:-}" ]; then
    python3 "$BRINGUP/scripts/make_warehouse.py" --name "${WAREHOUSE:-warehouse}" >/dev/null
else
    echo "WOULD USE: world $PX4_GZ_WORLDS/warehouse.sdf"
fi
export GZ_VERBOSE="${GZ_VERBOSE:-1}"
# Gazebo's window on Wayland opens and closes at once without a word (gz-sim issue 1934): use X11.
if [ "${XDG_SESSION_TYPE:-}" = wayland ] && [ -z "${QT_QPA_PLATFORM:-}" ]; then
    export QT_QPA_PLATFORM=xcb
fi
# We open the window ourselves (below), with its output in a log; PX4 would throw that away.
WANT_GUI=1
[ "${HEADLESS:-0}" = 1 ] && WANT_GUI=0
export HEADLESS=1

PIDS=()
GUI_PID=""
cleanup() {
    [ "${#PIDS[@]}" -gt 0 ] && kill "${PIDS[@]}" 2>/dev/null
    [ -n "$GUI_PID" ] && kill "$GUI_PID" 2>/dev/null
    return 0
}
trap cleanup EXIT
trap 'echo "Stopping..."; exit 130' INT TERM HUP

start_px4() {  # $1 = robot id (the drone)
    local id="$1" n model autostart pose
    n="$(cfg vehicle "$id" instance)"
    model="$(cfg vehicle "$id" model)"
    autostart="$(cfg vehicle "$id" autostart)"
    pose="$(cfg vehicle "$id" pose)"
    # PX4 keeps parameters per instance between runs, so these are set on EVERY start (PX4's rcS
    # applies PX4_PARAM_<name>=<value> before its EKF starts). Names and meanings checked in PX4
    # v1.17.0: src/modules/ekf2/params_*.yaml, src/modules/simulation/gz_bridge/parameters.c.
    #   EKF2_GPS_CTRL 0   no GPS indoors
    #   EKF2_EV_CTRL  9   fuse "external vision": horizontal position (1) + heading (8), the SLAM
    #                     pose sent through MAVROS from step 2 on
    #   EKF2_HGT_REF  0   height from the barometer (the floor is not flat under the drone:
    #                     boxes and racks would make a rangefinder height jump)
    #   SIM_GZ_EN_ODOM 0  PX4 must never read Gazebo's TRUE pose as external vision (default 1)
    local envs=(PX4_SYS_AUTOSTART="$autostart" PX4_SIM_MODEL="$model"
                PX4_GZ_MODELS="$BRINGUP/models" PX4_GZ_MODEL_POSE="$pose"
                PX4_PARAM_EKF2_GPS_CTRL=0 PX4_PARAM_EKF2_EV_CTRL=9 PX4_PARAM_EKF2_HGT_REF=0
                PX4_PARAM_SIM_GZ_EN_ODOM=0)
    # -d: no interactive PX4 shell (stdin is not a terminal here). -w: the instance's working
    # folder. The last argument, PX4's data folder (build/.../etc), is needed with -w or -s: PX4
    # then links <working folder>/etc to it, and the start scripts find etc/init.d-posix/rcS.
    # Without it PX4 looks for etc/ in the empty working folder and stops ("cannot open
    # etc/init.d-posix/rcS"). PX4 fills both in by itself only when none of -s, -w and the data
    # folder is given (v1.17.0 platforms/posix/src/px4/common/main.cpp).
    # -s: the drone's own start script: PX4's rcS, then NAV_DLL_ACT 0 (px4_rcS_drone.sh says why)
    local args=(-d -i "$n" -w "$PX4_BUILD/rootfs/$n" -s "$BRINGUP/scripts/px4_rcS_drone.sh"
                "$PX4_BUILD/etc")
    echo "Starting PX4 for '$id' (instance $n, model $model, pose $pose)"
    if [ -n "${DRY_RUN:-}" ]; then
        echo "WOULD RUN: env ${envs[*]} $PX4_BUILD/bin/px4 ${args[*]}"
        return
    fi
    mkdir -p "$PX4_BUILD/rootfs/$n"
    env "${envs[@]}" "$PX4_BUILD/bin/px4" "${args[@]}" &
    PIDS+=("$!")
}

spawn_rover() {  # the rover's model on its dock (no PX4 spawns it)
    local req
    req="$(cfg spawn rover)"
    echo "Spawning the rover ($(cfg vehicle rover gz_model)) on its dock"
    if [ -n "${DRY_RUN:-}" ]; then
        echo "WOULD RUN: gz service -s /world/warehouse/create --req '$req'"
        return
    fi
    if ! gz service -s /world/warehouse/create --reqtype gz.msgs.EntityFactory \
            --reptype gz.msgs.Boolean --timeout 10000 --req "$req" | grep -q 'data: true'; then
        echo "Gazebo did not spawn the rover (its model: $(cfg vehicle rover model); was it" \
             "built? ./run builds it from hardware.yaml)." >&2
        exit 1
    fi
}

wait_for_world() {  # PX4 starts the world: wait until it is up
    [ -n "${DRY_RUN:-}" ] && { echo "WOULD WAIT: for /world/warehouse/clock"; return; }
    echo "Waiting for the Gazebo world..."
    local tries=90
    until gz topic -l 2>/dev/null | grep -q '^/world/warehouse/clock'; do
        # PX4 starts the world: when it has stopped, no world will come
        if ! kill -0 "${PIDS[0]}" 2>/dev/null; then
            echo "PX4 stopped before the Gazebo world started (its error is above)." >&2
            exit 1
        fi
        tries=$((tries - 1))
        if [ "$tries" -le 0 ]; then
            echo "The Gazebo world did not start within 3 minutes (read the lines above)." >&2
            exit 1
        fi
        sleep 2
    done
}

start_gui() {
    [ "$WANT_GUI" = 1 ] || return 0
    local log="${SURVEY_LOG_DIR:-/tmp}/gazebo_window.log"
    if [ -n "${DRY_RUN:-}" ]; then echo "WOULD START: gz sim -g (output: $log)"; return; fi
    if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
        echo "No desktop in this terminal (DISPLAY is empty): no Gazebo window. The simulation runs."
        return 0
    fi
    gz sim -g --verbose=3 >"$log" 2>&1 &
    GUI_PID=$!
    sleep 6
    if ! kill -0 "$GUI_PID" 2>/dev/null; then
        echo "The Gazebo window closed at once. Its last lines ($log):" >&2
        tail -n 15 "$log" >&2 || true
        echo "The simulation still runs. Paste these lines when you ask for help." >&2
        GUI_PID=""
    fi
}

start_px4 drone
wait_for_world
start_gui
spawn_rover

[ -n "${DRY_RUN:-}" ] && exit 0
echo "Simulation running: Gazebo + $(cfg ids | paste -sd' ' -). Stop everything with ./run stop."
wait "${PIDS[@]}"
