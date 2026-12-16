#!/usr/bin/env bash
# A robot's link to its PX4 (MAVROS).
#   simulation: from scenario.yaml through settings.py: PX4 instance N talks on UDP port
#               14540 + N and is MAVLink system 1 + N
#   real (SURVEY_MODE=real): the port and the system id of hardware.yaml
#               (<id>.flight_controller.real_port, real_system_id)
# Usage: scripts/link.sh drone|rover          DRY_RUN=1 prints the command
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ID="${1:?usage: link.sh <robot id>}"
cfg() { python3 "$REPO/scripts/settings.py" vehicle "$ID" "$1"; }
if [ "${SURVEY_MODE:-sim}" = real ]; then
    read -r url system < <(python3 "$REPO/scripts/settings.py" reallink "$ID")
else
    url="$(cfg fcu_url)"
    system="$(cfg tgt_system)"
fi
cmd=(ros2 launch survey_patrol_bringup vehicle_link.launch.py "namespace:=$ID"
     "fcu_url:=$url" "tgt_system:=$system")
if [ -n "${DRY_RUN:-}" ]; then
    echo "WOULD RUN: ${cmd[*]}"
    exit 0
fi
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"
exec "${cmd[@]}"
