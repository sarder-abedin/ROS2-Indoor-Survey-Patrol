#!/usr/bin/env bash
# Switches a robot's slam_toolbox on (configure, then activate), and keeps trying until it is
# active. launch/drone_slam.launch.py runs it next to slam_toolbox. Copied from
# ROS2-Gazebo-Simulation (src/px4_sim_bringup/scripts/slam_activate.sh).
#
# slam_toolbox is a lifecycle node: it makes no map until it is configured and activated. A
# one-shot request can be lost: in a real run the drone's slam_toolbox logged "failed to send
# response to /drone/slam_toolbox/change_state (timeout)" and stayed configured but inactive,
# so the drone made no map (0 SLAM corrections, "0 m2 known") and exploring waited for ever.
# This asks the node's state every couple of seconds and sends whatever step is missing.
#
# Usage: slam_activate.sh <robot id>
#   SLAM_ACTIVATE_TIMEOUT_S=180  give up after this long (the robot then makes no map)
#   SLAM_ACTIVATE_RETRY_S=2      the pause between tries
set -u
if [ $# -ne 1 ]; then
    echo "usage: $0 <robot id>" >&2
    exit 2
fi
NODE="/$1/slam_toolbox"
TIMEOUT="${SLAM_ACTIVATE_TIMEOUT_S:-180}"
RETRY="${SLAM_ACTIVATE_RETRY_S:-2}"
# --spin-time 3: time to find the node (the default 0.5 s is short on a busy computer);
# --timeout 10: a request whose answer is lost does not wait for ever
CLI=(--no-daemon --spin-time 3)
state="" said="-"
step() {  # $1 = configure | activate; says what went wrong, once per new answer
    local out
    out="$(ros2 lifecycle set "${CLI[@]}" --timeout 10 "$NODE" "$1" 2>&1)"
    if [ "$out" != "Transitioning successful" ] && [ "$1: $out" != "$said" ]; then
        echo "$NODE: $1: ${out:-no answer}"
        said="$1: $out"
    fi
}
SECONDS=0
while [ "$SECONDS" -lt "$TIMEOUT" ]; do
    state="$(ros2 lifecycle get "${CLI[@]}" --timeout 10 "$NODE" 2>&1)"
    case "$state" in
        active*)       echo "$NODE is active (making the map)."
                       exit 0 ;;
        unconfigured*) step configure ;;
        inactive*)     step activate ;;
        *) if [ "get: $state" != "$said" ]; then   # not found yet, a transition under way, ...
               echo "$NODE: not ready to switch on yet (ros2 lifecycle get: ${state:-no answer})"
               said="get: $state"
           fi ;;
    esac
    sleep "$RETRY"
done
echo "$NODE is still not active after ${TIMEOUT} s (its state: ${state:-not found}): this robot makes no map. Read its tab, or ./run logs." >&2
exit 1
