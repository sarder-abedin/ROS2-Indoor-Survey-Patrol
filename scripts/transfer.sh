#!/usr/bin/env bash
# File copies between the ground PC and the robots (SURVEY_MODE=real; docs/DEPLOYMENT.md). The
# ground PC is the hub: it pulls and pushes over ssh (rsync), the robots never copy. Sourced by
# scripts/mission.sh; the simulation does not use it (there the three parts share one folder).
#
#   remote_log <robot>                    this run's folder on the robot (waits for it)
#   remote_has <robot> <file>             true when the file is there
#   pull <robot> <remote path> <local>    a file or folder from the robot
#   push <robot> <local> <remote path>    a file or folder to the robot
# A copy lands as <path>.part and is then renamed, so the other side never reads half a file.
# Each command is tried 4 times (Wi-Fi drops), 5 s apart.
T_S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=5)
RUN_SLACK_S=600       # a robot's run may start this long before the ground PC's (and any time after)

target() { python3 "$T_S/settings.py" ssh "$1"; }
retry() {
    local n
    for n in 1 2 3 4; do
        "$@" && return 0
        [ "$n" -lt 4 ] && sleep 5
    done
    return 1
}
# shellcheck disable=SC2029  # the command is meant to run on the robot, as given
on() { local t; t="$(target "$1")" || return 2; shift; ssh "${SSH_OPTS[@]}" "$t" "$@"; }
# a run folder's start (its name: YYYYmmdd_HHMMSS) as seconds
run_start() {
    local n="${1##*/}"
    date -d "${n:0:8} ${n:9:2}:${n:11:2}:${n:13:2}" +%s 2>/dev/null
}

remote_log() {
    local robot="$1" folder start mine
    mine="$(run_start "$(readlink -f "$LOG")")" || return 1
    while true; do
        # shellcheck disable=SC2016  # $HOME is the robot's, so it expands there
        folder="$(retry on "$robot" 'readlink -f "$HOME/survey_logs/latest"' 2>/dev/null)" || folder=""
        start="$(run_start "$folder")" || start=0
        if [ -n "$folder" ] && [ "${start:-0}" -ge $((mine - RUN_SLACK_S)) ]; then
            echo "$folder"
            return 0
        fi
        sleep 5
    done
}

remote_has() { retry on "$1" test -f "$(printf '%q' "$2")" 2>/dev/null; }

pull() {
    local t src="$2" dst="$3"
    t="$(target "$1")" || return 2
    rm -rf "$dst.part"
    if on "$1" test -d "$(printf '%q' "$src")"; then
        retry rsync -a --partial -e "ssh ${SSH_OPTS[*]}" "$t:$src/" "$dst.part/" || return 1
    else
        mkdir -p "$(dirname "$dst")"
        retry rsync -a --partial -e "ssh ${SSH_OPTS[*]}" "$t:$src" "$dst.part" || return 1
    fi
    rm -rf "$dst" && mv "$dst.part" "$dst"
}

push() {
    local t src="$2" dst="$3" q
    t="$(target "$1")" || return 2
    q="$(printf '%q' "$dst")"
    retry on "$1" "mkdir -p \"\$(dirname $q)\" && rm -rf $q.part" || return 1
    if [ -d "$src" ]; then
        retry rsync -a --partial -e "ssh ${SSH_OPTS[*]}" "$src/" "$t:$dst.part/" || return 1
    else
        retry rsync -a --partial -e "ssh ${SSH_OPTS[*]}" "$src" "$t:$dst.part" || return 1
    fi
    retry on "$1" "rm -rf $q && mv $q.part $q"
}
