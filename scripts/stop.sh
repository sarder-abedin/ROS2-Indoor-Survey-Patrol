#!/usr/bin/env bash
# ./run stop: stops everything ./run started and checks that nothing is left (a simulator left
# alive makes the next run attach to its old world). Copied from ROS2-Gazebo-Simulation
# (stop_all.sh) and changed: first it stops the run's own process groups (scripts/group.sh
# wrote their ids), and only what is still there afterwards is looked for by name.
#   DRY_RUN=1   print what it would do
set -uo pipefail
SOCKET="${SURVEY_TMUX_SOCKET:-survey}"
LOGS="${SURVEY_LOGS_ROOT:-$HOME/survey_logs}/latest"
# What a run starts, by command line: PX4 of this project, Gazebo, MAVROS, the bridges, our nodes,
# and every ROS node in the /drone or /rover namespace (Nav2, AMCL, slam_toolbox: their command
# lines hold no path of ours, only the namespace that ros2 launch gives them)
LEFT='px4_sitl_default/bin/px4|gz sim|gz-sim|mavros_node|parameter_bridge|lib/survey_patrol/'
LEFT+='|__ns:=/(drone|rover)( |$)'
# and what ./run compare starts (screening/compare.py): RTAB-Map's nodes, the IMU filter and MOLA.
# Their command lines hold neither a path of ours nor a namespace. A comparison stopped with
# Ctrl+C left them alive before compare.py stopped them itself, and a left-over imu_to_tf gave
# the live drone a second parent for drone/base_link (run 20261216_090311).
LEFT+='|compare_rtabmap\.launch|imu_filter_madgwick_node|rtabmap_util/imu_to_tf'
LEFT+='|rtabmap_odom/icp_odometry|rtabmap_slam/rtabmap|mola-lidar-odometry-cli'

if [ -n "${DRY_RUN:-}" ]; then
    echo "WOULD RUN: tmux -L $SOCKET kill-server"
    echo "WOULD STOP: the process groups in $LOGS/*.pgid"
    echo "WOULD STOP: what is left matching: $LEFT"
    exit 0
fi

stop_groups() {  # $1 = signal
    local f g
    for f in "$LOGS"/*.pgid; do
        [ -e "$f" ] || continue
        g="$(cat "$f" 2>/dev/null)"
        [[ "$g" =~ ^[0-9]+$ ]] && kill "-$1" -- "-$g" 2>/dev/null
    done
}
leftovers() { pgrep -a -f "$LEFT" | grep -v -e 'pgrep' -e 'stop\.sh' || true; }
world_alive() {  # does a Gazebo world still answer?
    (
        # shellcheck source=env.sh
        source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh" >/dev/null 2>&1
        command -v gz >/dev/null 2>&1 || exit 1
        timeout "${STOP_GZ_TIMEOUT_S:-6}" gz topic -l 2>/dev/null | grep -q '^/world/'
    )
}

command -v tmux >/dev/null 2>&1 && env -u TMUX tmux -L "$SOCKET" kill-server 2>/dev/null
stop_groups TERM
sleep 2
stop_groups KILL
left="$(leftovers)"
if [ -n "$left" ]; then
    echo "Still running after the run's own processes were stopped; stopping these too:"
    echo "$left"
    # shellcheck disable=SC2046  # one PID per word
    kill -TERM $(awk '{print $1}' <<<"$left") 2>/dev/null
    sleep 2
    left="$(leftovers)"
    # shellcheck disable=SC2046
    [ -n "$left" ] && kill -KILL $(awk '{print $1}' <<<"$left") 2>/dev/null && sleep 1
fi
left="$(leftovers)"
if [ -n "$left" ] || world_alive; then
    echo "Something is still running:" >&2
    [ -n "$left" ] && echo "$left" >&2
    world_alive && echo "A Gazebo world still answers ('gz topic -l' lists /world/...)." >&2
    echo "List it with: ps -eo pid,args | grep -E 'gz|px4|mavros' and stop it with kill -9 <pid>." >&2
    exit 1
fi
echo "Everything is stopped."
