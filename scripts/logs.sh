#!/usr/bin/env bash
# ./run logs [N]: the last N lines (default 30) of every part of the run, in one piece, ready to
# paste into a chat. Works during the run and after it (the last run's logs: ~/survey_logs/latest).
set -uo pipefail
N="${1:-30}"
[[ "$N" =~ ^[0-9]+$ ]] || { echo "usage: ./run logs [number of lines]" >&2; exit 2; }
SOCKET="${SURVEY_TMUX_SOCKET:-survey}"
DIR="${SURVEY_LOGS_ROOT:-$HOME/survey_logs}/latest"
state="no run is open: these are the last run's logs"
if command -v tmux >/dev/null 2>&1 && env -u TMUX tmux -L "$SOCKET" has-session -t survey 2>/dev/null; then
    state="the run is open"
fi
if [ ! -d "$DIR" ]; then
    echo "No logs yet ($DIR): start a run with ./run." >&2
    exit 1
fi
DIR="$(cd "$DIR" && pwd -P)"
echo "==== ./run logs: $DIR ($state) ===="
for log in "$DIR"/*.log; do
    [ -e "$log" ] || continue
    part="$(basename "$log" .log)"
    status="running"
    grep -q '^### STOPPED' "$log" && status="$(grep '^### STOPPED' "$log" | tail -n 1)"
    [ "$state" != "the run is open" ] && [ "$status" = running ] && status="(ended with the run)"
    echo "---------------- $part: $status ----------------"
    grep -v '^[[:space:]]*$' "$log" | tail -n "$N"
done
