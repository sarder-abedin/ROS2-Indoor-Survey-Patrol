#!/usr/bin/env bash
# The mission part of the scenario tab (./run, step 6), after the survey:
#   1. screening   YOLO on the survey's pictures -> the asset list (python -m screening.screen;
#                  its whole output: <run log>/screening.log)
#   2. dispatch    the rover visits every suspicious asset for a close-up (ros2 run survey_patrol
#                  dispatcher), in the order OR-Tools finds quickest, and drives back to its dock
#   3. report      one HTML page: <run log>/report.html (python -m screening.report)
# With SURVEY=1 it waits for this run's survey (map saved, recording closed). With SURVEY=0 it
# uses the survey of the rover's map (scenario.yaml rover_map), and screens it only if it has no
# asset list yet. DRY_RUN=1 prints what it would do.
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
    survey="$(dirname "$map")"
fi
read -r x y yaw < <(cfg rover_start)
dispatch=(ros2 run survey_patrol dispatcher --ros-args -r __ns:=/rover
          -p "assets:=$survey/assets.yaml" -p "out_dir:=$LOG/dispatch"
          -p "start_x:=$x" -p "start_y:=$y" -p "start_yaw:=$yaw")
if [ -n "${DRY_RUN:-}" ]; then
    echo "WOULD SCREEN: $survey (python -m screening.screen)"
    echo "WOULD RUN: ${dispatch[*]}"
    echo "WOULD WRITE: $LOG/report.html"
    exit 0
fi

if [ "${SURVEY:-0}" = 1 ]; then
    say "mission: waiting for the survey to end (the drone tab) ..."
    SECONDS=0
    limit=$(( (${SURVEY_TIMEOUT_MIN%.*} + 30) * 60 ))
    until [ -f "$survey/map.yaml" ] && [ -f "$survey/bag/metadata.yaml" ]; do
        if [ "$SECONDS" -ge "$limit" ]; then
            say "mission: no finished survey after $limit s: stopped (look at the survey_drone lines)"
            exit 1
        fi
        sleep 5
    done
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

code=0
"${dispatch[@]}" || code=$?
[ "$code" = 0 ] || say "dispatch: ended with an error (exit $code); the report shows what was done"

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
