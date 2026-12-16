#!/usr/bin/env bash
# A real robot's sensor drivers (./run real <machine>, docs/PLAN.md 0.7, step S2): the part that
# takes the place of the Gazebo bridge (scripts/bridge.sh). It starts every driver named in
# hardware.yaml (`driver:` of each sensor, the arguments of `ros2 launch`). The robot software
# then reads the same topics as in simulation.
# Usage: scripts/drivers.sh drone            DRY_RUN=1 prints the commands
# A driver that stops stops the part: the robot must not go on without a sensor.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ID="${1:?usage: drivers.sh <machine>}"
mapfile -t launches < <(python3 "$REPO/scripts/settings.py" drivers "$ID")
if [ "${#launches[@]}" = 0 ]; then
    echo "hardware.yaml names no driver for the $ID (./run real checks this first)." >&2
    exit 1
fi
if [ -n "${DRY_RUN:-}" ]; then
    for line in "${launches[@]}"; do echo "WOULD RUN: ros2 launch $line"; done
    exit 0
fi
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"
pids=()
trap 'kill -INT "${pids[@]}" 2>/dev/null' EXIT
for line in "${launches[@]}"; do
    args=()
    eval "args=($line)"     # shell-quoted by settings.py (shlex.join)
    package="${args[0]}"
    if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
        echo "The driver package $package is not installed (hardware.yaml: $line)." >&2
        exit 1
    fi
    echo "Starting the driver: ros2 launch $line"
    ros2 launch "${args[@]}" &
    pids+=("$!")
done
code=0
wait -n "${pids[@]}" || code=$?
echo "A sensor driver stopped (exit $code): the $ID's drivers stop here." >&2
exit 1
