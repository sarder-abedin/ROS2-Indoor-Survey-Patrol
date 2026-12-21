#!/usr/bin/env bash
# The network between the three real machines (SURVEY_MODE=real; docs/DEPLOYMENT.md). The
# simulation does not use this file.
#
#   network.sh server            the ROS 2 discovery server (Fast DDS), on the ground PC. Every
#                                node on the three machines finds the others through it
#                                (hardware.yaml network: ground_ip, discovery_port).
#   network.sh check <machine>   what stops a real start: the ground PC not reachable, the clock
#                                not in step with the ground PC (chrony), no ssh to the robots
#                                (from the ground PC: the files go over ssh). Exit 1 if any.
set -u
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
net() { python3 "$S/settings.py" net "$1"; }

server() {
    # shellcheck source=scripts/env.sh
    source "$S/env.sh"
    local port
    port="$(net discovery_port)" || exit 2
    echo "ROS 2 discovery server on port $port (the drone and the rover connect to it)"
    exec fastdds discovery -i 0 -l 0.0.0.0 -p "$port"
}

check() {
    local machine="$1" ground problems=0 offset limit
    ground="$(net ground_ip)" || exit 2
    limit="$(net max_clock_offset)" || exit 2
    bad() { echo "network: $*" >&2; problems=$((problems + 1)); }
    if [ "$machine" = ground ]; then
        if ! ip -4 -o addr show 2>/dev/null | grep -q " $ground/"; then
            bad "this PC does not have the ground PC's address $ground (hardware.yaml network.ground_ip)"
        fi
        for robot in drone rover; do
            target="$(python3 "$S/settings.py" ssh "$robot")" || exit 2
            if ! ssh -o BatchMode=yes -o ConnectTimeout=5 "$target" true 2>/dev/null; then
                bad "no ssh to the $robot ($target) without a password: ssh-copy-id $target"
            elif ! ssh -o BatchMode=yes "$target" command -v rsync >/dev/null 2>&1; then
                bad "the $robot has no rsync: on the $robot, sudo apt install rsync"
            fi
        done
        command -v rsync >/dev/null 2>&1 || bad "this PC has no rsync: sudo apt install rsync"
        command -v fastdds >/dev/null 2>&1 \
            || bad "no fastdds command (the discovery server): ./run setup ground"
    else
        ping -c 1 -W 2 "$ground" >/dev/null 2>&1 \
            || bad "the ground PC ($ground) does not answer: check the Wi-Fi and network.ground_ip"
        if ! command -v chronyc >/dev/null 2>&1; then
            bad "no chrony (the clock): ./run setup $machine"
        else
            # "System time : 0.000123 seconds slow of NTP time"
            offset="$(chronyc tracking 2>/dev/null | awk '/^System time/ {print $4}')"
            if [ -z "$offset" ]; then
                bad "chrony gives no clock offset: is chrony running? (sudo systemctl start chrony)"
            elif ! awk -v o="$offset" -v l="$limit" 'BEGIN {exit !(o <= l)}'; then
                bad "the clock is $offset s off the ground PC's (most $limit s): wait, or chronyc makestep"
            fi
        fi
    fi
    if [ "$problems" -gt 0 ]; then
        return 1
    fi
    echo "network: ok ($machine)"
}

case "${1:-}" in
    server) server ;;
    check) [ -n "${2:-}" ] || { echo "usage: network.sh check drone|rover|ground" >&2; exit 2; }
           check "$2" ;;
    *) echo "usage: network.sh server | check drone|rover|ground" >&2; exit 2 ;;
esac
