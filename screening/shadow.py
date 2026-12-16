"""MOLA in shadow against slam_toolbox, on one flight (docs/PLAN.md part 1, step 5a).

    ./run shadow [RUN_FOLDER]     (default: the last run, ~/survey_logs/latest)

Both were compared with Gazebo's true pose during the flight, every 0.5 s, by truth_check:
drone_truth.csv (slam_toolbox, which flies the drone) and drone_truth_mola.csv (MOLA, which
controls nothing yet). Each is scored the same way: the position error (median, 95 %, largest),
the heading error (95 %), and the first moment its position error went over JUMP_M. The targets
are those of docs/PLAN.md 1.4. A crash or a landing on a bad position spoils the rows after it,
for both: the score stops at the first moment the drone tilted over TILT_DEG
(drone_truth_sim.csv), and says so.
"""
import argparse
import csv
import math
import os
import sys

from screening import common

TARGET_MEDIAN_M, TARGET_95_M, TARGET_HEADING_DEG = 0.10, 0.25, 1.0
JUMP_M = 0.5
TILT_DEG = 30.0


def read_errors(path):
    """[(t, error_m, error_deg)] of a truth_check CSV, in time order; [] without the file."""
    rows = []
    if not os.path.exists(path):
        return rows
    with open(path) as f:
        for r in csv.DictReader(f):
            try:
                v = (float(r["t"]), float(r["error_m"]), float(r["error_deg"]))
            except (KeyError, ValueError):
                continue
            if all(math.isfinite(x) for x in v):
                rows.append(v)
    rows.sort()
    return rows


def first_tilt(path, tilt_deg=TILT_DEG):
    """The Gazebo time the drone first tilted over tilt_deg (drone_truth_sim.csv); None."""
    if not os.path.exists(path):
        return None
    with open(path) as f:
        for r in csv.DictReader(f):
            try:
                roll, pitch = float(r["roll"]), float(r["pitch"])
            except (KeyError, ValueError):
                continue
            if math.degrees(math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch))))) \
                    > tilt_deg:
                return float(r["sim_t"])
    return None


def pct(values, q):
    v = sorted(values)
    return v[min(len(v) - 1, int(q * len(v)))] if v else math.nan


def score(rows, until=None):
    """A dict: rows, median, p95, largest, heading95 and the first time over JUMP_M."""
    rows = [r for r in rows if until is None or r[0] < until]
    if not rows:
        return None
    metres = [r[1] for r in rows]
    jump = next((r[0] for r in rows if r[1] > JUMP_M), None)
    return {"rows": len(rows), "median": pct(metres, 0.5), "p95": pct(metres, 0.95),
            "largest": max(metres), "heading95": pct([r[2] for r in rows], 0.95),
            "jump": jump, "start": rows[0][0], "end": rows[-1][0]}


def line(name, s):
    if s is None:
        return f"{name:14s} no rows (its CSV is missing or empty)"
    met = [s["median"] <= TARGET_MEDIAN_M, s["p95"] <= TARGET_95_M,
           s["heading95"] <= TARGET_HEADING_DEG, s["jump"] is None]
    jump = "none" if s["jump"] is None else f"at {s['jump'] - s['start']:.0f} s"
    return (f"{name:14s} {s['rows']:5d} rows | position median {s['median']:.2f} m, 95 % "
            f"{s['p95']:.2f} m, largest {s['largest']:.2f} m | heading 95 % "
            f"{s['heading95']:.1f} deg | over {JUMP_M:g} m: {jump} | targets met: "
            f"{sum(met)} of 4")


def report(run):
    tilt = first_tilt(os.path.join(run, "drone_truth_sim.csv"))
    slam = read_errors(os.path.join(run, "drone_truth.csv"))
    mola = read_errors(os.path.join(run, "drone_truth_mola.csv"))
    out = [f"shadow: run {run}",
           f"targets (docs/PLAN.md 1.4): median {TARGET_MEDIAN_M:g} m, 95 % {TARGET_95_M:g} m, "
           f"heading 95 % {TARGET_HEADING_DEG:g} deg, nothing over {JUMP_M:g} m"]
    if tilt is not None:
        out.append(f"the drone tilted over {TILT_DEG:g} deg at {tilt:.1f} s (Gazebo time): a "
                   "strike or a fall; the rows after it are left out")
    out.append(line("slam_toolbox", score(slam, tilt)))
    out.append(line("MOLA (shadow)", score(mola, tilt)))
    return "\n".join(out)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", nargs="?", default=os.path.join(common.LOGS, "latest"),
                        help="the run's folder (default: ~/survey_logs/latest)")
    args = parser.parse_args(argv)
    run = os.path.realpath(os.path.expanduser(args.run))
    text = report(run)
    print(text)
    with open(os.path.join(run, "shadow.txt"), "w") as f:
        f.write(text + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
