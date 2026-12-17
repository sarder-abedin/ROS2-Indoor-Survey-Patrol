#!/usr/bin/env bash
# The ground PC's part of the mission (./run, step 6; docs/PLAN.md 0.7), after the survey:
#   1. screening   YOLO on the survey's pictures -> the asset list (python -m screening.screen;
#                  its whole output: <run log>/screening.log)
#   2. hand-over   the asset list to the rover: <run log>/dispatch/assets.yaml. The rover's
#                  dispatch part (scripts/rover.sh dispatch) waits for this file, visits every
#                  suspicious asset for a close-up and writes <run log>/dispatch/dispatch.yaml
#   3. report      once that is there: one HTML page, <run log>/report.html
#                  (python -m screening.report)
# In simulation the three machines are one PC and share the run's folder; between real machines
# the files are copied (step N). With SURVEY=1 it waits for this run's survey (map saved,
# recording closed). With SURVEY=0 it uses the survey of the rover's map (scenario.yaml
# rover_map), and screens it only if it has no asset list yet. DRY_RUN=1 prints what it would do.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG="${SURVEY_LOG_DIR:-$HOME/survey_logs/latest}"
say() { echo "$(date +%H:%M:%S) $*"; }
cfg() { python3 "$REPO/scripts/settings.py" "$@"; }

if [ "${SURVEY:-0}" = 1 ]; then
    survey="$LOG/survey"
else
    map="$(ROVER_MAP="${ROVER_MAP:-latest}" cfg rover_map)" || {
        say "mission: no saved map, so no dispatch (run a survey first: ./run)"; exit 1; }
    survey="$(cfg survey_folder "$map")"
fi
HANDOVER="$LOG/dispatch/assets.yaml"      # the rover's dispatch waits for it (rover.sh dispatch)
RESULT="$LOG/dispatch/dispatch.yaml"      # the rover's dispatch writes it at its end
if [ -n "${DRY_RUN:-}" ]; then
    echo "WOULD SCREEN: $survey (python -m screening.screen)"
    echo "WOULD HAND OVER: $survey/assets.yaml -> $HANDOVER (the rover's dispatch part)"
    echo "WOULD WAIT FOR: $RESULT, then WRITE: $LOG/report.html"
    exit 0
fi

if [ "${SURVEY:-0}" = 1 ]; then
    say "mission: waiting for the survey to end (the drone tab) ..."
    SECONDS=0
    limit=$(awk -v m="${SURVEY_TIMEOUT_MIN:-30}" 'BEGIN { printf "%d", (m + 30) * 60 }')
    until [ -f "$survey/map.yaml" ] && [ -f "$survey/bag/metadata.yaml" ]; do
        if [ "$SECONDS" -ge "$limit" ]; then
            say "mission: no finished survey after $limit s: stopped (look at the survey_drone lines)"
            exit 1
        fi
        sleep 5
    done
    # the shared map (docs/PLAN.md step R): the map_rover part builds it once the drone's survey is
    # over; the screening checks the detections against its voxels, the dispatch drives on it
    say "mission: waiting for the shared map (the map_rover part) ..."
    until [ -f "$survey/shared/shared.txt" ] || grep -qE 'shared map FAILED|STOPPED' \
            "$LOG/map_rover.log" 2>/dev/null; do
        if [ "$SECONDS" -ge "$limit" ]; then
            say "mission: no shared map after $limit s: stopped (look at the map_rover lines)"
            exit 1
        fi
        sleep 5
    done
    [ -f "$survey/shared/shared.txt" ] && grep -E '^shared:' "$survey/shared/shared.txt" \
        | while read -r line; do say "$line"; done
fi
# shellcheck source=env.sh
source "$REPO/scripts/env.sh"

if [ "${SURVEY:-0}" = 1 ] || [ ! -f "$survey/assets.yaml" ]; then
    say "screening: YOLO on the survey's pictures (all of it: $LOG/screening.log) ..."
    if ! (cd "$REPO" && python -m screening.screen "$(dirname "$survey")") \
            >"$LOG/screening.log" 2>&1; then
        tail -n 8 "$LOG/screening.log"
        say "screening FAILED (above; all of it: $LOG/screening.log): no dispatch"
        exit 1
    fi
fi
python3 - "$survey/assets.yaml" <<'PY'
import sys, time, yaml
assets = (yaml.safe_load(open(sys.argv[1])) or {}).get("assets", [])
bad = [a["id"] for a in assets if a.get("suspect")]
print(time.strftime("%H:%M:%S ") + f"screening: found {len(assets)} assets, {len(bad)} "
      f"suspicious{': ' + ', '.join(bad) if bad else ''}", flush=True)
PY

mkdir -p "$(dirname "$HANDOVER")"
rm -f "$RESULT"
cp "$survey/assets.yaml" "$HANDOVER.part" && mv "$HANDOVER.part" "$HANDOVER"   # never half a file
say "mission: the asset list is handed to the rover ($HANDOVER); waiting for its dispatch ..."
code=0
SECONDS=0
limit=$(awk -v m="${DISPATCH_TIMEOUT_MIN:-90}" 'BEGIN { printf "%d", m * 60 }')
# In simulation the rover's part is on this PC: its story lines ("HH:MM:SS ...", the
# dispatcher's say()) are shown here too, and its log says when it stopped without a result.
shown=0
story() {
    [ -f "$LOG/dispatch_rover.log" ] || return 0
    local total
    total=$(wc -l < "$LOG/dispatch_rover.log")
    tail -n "+$((shown + 1))" "$LOG/dispatch_rover.log" | head -n "$((total - shown))" \
        | grep -E '^[0-9]{2}:[0-9]{2}:[0-9]{2} ' || true
    shown=$total
}
until [ -f "$RESULT" ]; do
    story
    if grep -q '### STOPPED' "$LOG/dispatch_rover.log" 2>/dev/null; then
        sleep 2
        [ -f "$RESULT" ] && break
        say "dispatch: the rover's part stopped with no result (look at the dispatch_rover lines)"
        code=1
        break
    fi
    if [ "$SECONDS" -ge "$limit" ]; then
        say "dispatch: no result after $limit s (look at the rover's dispatch_rover lines)"
        code=1
        break
    fi
    sleep 2
done
story

cd "$REPO"
if python -m screening.report "$LOG" >"$LOG/report.log" 2>&1; then
    say "report: $LOG/report.html (open it in a web browser)"
else
    tail -n 8 "$LOG/report.log"
    say "report FAILED (above; all of it: $LOG/report.log)"
    exit 1
fi
say "mission done. Stop everything with ./run stop."
exit "$code"
