#!/usr/bin/env bash
# Waits until the simulator's world is up (Gazebo lists /world/warehouse/clock), then returns 0;
# gives up after WAIT_TIMEOUT_S seconds (default 900: the first start compiles shaders) with 1.
# ./run puts it in front of every part but the simulator's own.
set -o pipefail
# shellcheck source=env.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
TIMEOUT="${WAIT_TIMEOUT_S:-900}"
echo "Waiting for the simulator (look at the 'sim' tab if this takes more than a few minutes)..."
start=$SECONDS
until gz topic -l 2>/dev/null | grep -q '^/world/warehouse/clock'; do
    # the sim part has stopped (scripts/group.sh wrote its STOPPED line): no world will come
    if [ -n "${SURVEY_LOG_DIR:-}" ] && grep -qs '^### STOPPED' "$SURVEY_LOG_DIR/sim.log"; then
        echo "The simulator stopped before its world came up: read the 'sim' tab, or ./run logs." >&2
        exit 1
    fi
    if [ $((SECONDS - start)) -ge "$TIMEOUT" ]; then
        echo "Gave up after ${TIMEOUT}s: the simulator never came up. Read the 'sim' tab." >&2
        exit 1
    fi
    sleep 2
done
sleep "${SETTLE_S:-5}"
echo "Simulator is up."
