#!/usr/bin/env bash
# One tab of ./run: starts its parts, each with its whole output in its own log file, and shows
# only the lines that matter (scripts/log_view.py). Copied from ROS2-Gazebo-Simulation
# (terminal_group.sh).
#
# Usage: group.sh robot|scenario <tab name> <log folder> <part> <command> [<part> <command> ...]
# Each part leads its own process group (setsid); its id goes to <log folder>/<part>.pgid, so
# closing the tab or ./run stop reaches every process the part started (PX4 starts Gazebo, a
# launch file starts nodes). A part that stops shows "### STOPPED (exit N) ###" and its last lines.
set -u

if [ $# -lt 5 ] || [ $(( ($# - 3) % 2 )) -ne 0 ]; then
    echo "usage: $0 robot|scenario <tab> <log folder> <part> <command> [<part> <command> ...]" >&2
    exit 2
fi
VIEW="$1"; TAB="$2"; LOGDIR="$3"; shift 3
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "$LOGDIR"

names=(); groups=()
while [ $# -ge 2 ]; do
    name="$1"; cmd="$2"; shift 2
    log="$LOGDIR/$name.log"
    : > "$log"
    # the command runs in a bash of its own, so the STOPPED line comes even when it calls exit
    # shellcheck disable=SC2016  # $1 and $? belong to the inner bash
    setsid bash -c 'bash -c "$1"; echo "### STOPPED (exit $?) ###"' "$name" "$cmd" >>"$log" 2>&1 </dev/null &
    groups+=("$!"); names+=("$name")
    echo "$!" > "$LOGDIR/$name.pgid"
done

viewer=""
stop() {
    trap - EXIT INT TERM HUP
    for g in "${groups[@]}"; do kill -TERM -- "-$g" 2>/dev/null; done
    [ -n "$viewer" ] && kill -TERM "$viewer" 2>/dev/null
}
trap stop EXIT
trap 'exit 0' INT TERM HUP

echo "== $TAB: ${names[*]} =="
echo "   (the important lines; every line: $LOGDIR/<part>.log, or ./run logs)"
# In the background and waited for: bash runs the trap (tab closed, ./run stop) only after the
# command in front has finished, but a `wait` is interrupted at once.
python3 "$SCRIPT_DIR/log_view.py" "$VIEW" "$LOGDIR" "${names[@]}" &
viewer=$!
wait "$viewer"
