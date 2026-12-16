"""The picture timing (docs/PLAN.md part 1, step 1): how much of a picture's pose error comes from
time, and how much from SLAM.

  ./run timing [RUN]      the last (or a given) run folder

It reads two files of the run (both written while the drone flies):
  picture_timing.csv      survey_camera: each picture's times and the pose it got
  drone_truth_sim.csv     truth_check: Gazebo's true pose with Gazebo's time

For each picture it finds three poses:
  P    the pose the picture got (SLAM's x, y, heading; PX4's height and tilt)
  Tp   the true pose at the moment P stands for (the time on the SLAM pose)
  Tc   the true pose at the moment the picture was taken (Gazebo's time on the colour picture)
and splits the error P - Tc into
  timing   Tp - Tc: how far the drone truly moved between the two moments
  SLAM     P - Tp: how far the pose was from the truth at its own moment.
The height and the tilt are compared at the moment the picture was taken.

Before step 4 (docs/PLAN.md part 1) the SLAM pose and PX4's message carried this computer's time,
the pictures and the truth Gazebo's. Each row has both clocks at the moment it was written; a
straight line through all rows (sim = a * wall + b; a is the real-time factor) turns the nodes'
time into Gazebo's. Since step 4 the nodes run on Gazebo's time: the line is then sim = wall
(a = 1, b = 0), and the report says "one clock".

Truth is used only to score (docs/PLAN.md 1.2): nothing here changes the robots.
Standard library only, so the tests run without ROS.
"""

import csv
import math
import os
import sys

TRUTH_GAP_S = 0.5           # no true pose within this of a moment: the moment is not scored
TARGET = (0.10, 0.25)       # the pose target, median and 95 % (docs/PLAN.md 1.4), for the print
LEVER_M = 5.0               # a heading or tilt error moves a point this far away by lever * angle


def read_csv(path):
    with open(path, newline="") as f:
        rows = []
        for row in csv.DictReader(f):
            try:
                rows.append({k: float(v) for k, v in row.items()})
            except (TypeError, ValueError):
                continue
        return rows


def read_truth(path):
    """Sorted (t, x, y, z, yaw, roll, pitch) rows of truth_check's stamped_csv."""
    rows = [(r["sim_t"], r["x"], r["y"], r["z"], r["yaw"], r["roll"], r["pitch"])
            for r in read_csv(path)]
    rows = [r for r in rows if all(math.isfinite(v) for v in r)]
    rows.sort()
    return rows


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def truth_at(truth, t, times=None):
    """The true pose (x, y, z, yaw, roll, pitch) at Gazebo's time t, linear between the two
    nearest rows; None when t is outside the rows or the rows around it are more than
    TRUTH_GAP_S apart."""
    import bisect
    times = times if times is not None else [r[0] for r in truth]
    i = bisect.bisect_left(times, t)
    if i < len(truth) and abs(times[i] - t) < 1e-9:
        return truth[i][1:]
    if i == 0 or i == len(truth):
        return None
    a, b = truth[i - 1], truth[i]
    if b[0] - a[0] > TRUTH_GAP_S:
        return None
    f = (t - a[0]) / (b[0] - a[0])
    out = [a[k] + f * (b[k] - a[k]) for k in (1, 2, 3)]
    out += [wrap(a[k] + f * wrap(b[k] - a[k])) for k in (4, 5, 6)]
    return tuple(out)


def clock_fit(rows):
    """(a, b) of sim = a * wall + b, least squares through the rows that have both clocks.
    One row: a = 1. None without any."""
    pairs = [(r["wall"], r["sim"]) for r in rows
             if math.isfinite(r["wall"]) and math.isfinite(r["sim"])]
    if not pairs:
        return None
    if len(pairs) == 1:
        return 1.0, pairs[0][1] - pairs[0][0]
    n = len(pairs)
    mw = sum(w for w, _ in pairs) / n
    ms = sum(s for _, s in pairs) / n
    var = sum((w - mw) ** 2 for w, _ in pairs)
    if var <= 0:
        return 1.0, ms - mw
    a = sum((w - mw) * (s - ms) for w, s in pairs) / var
    return a, ms - a * mw


def analyse(rows, truth):
    """(one dict per picture that can be scored (see the module text), the real-time factor)."""
    fit = clock_fit(rows)
    if fit is None or not truth:
        return [], math.nan
    a, b = fit
    times = [r[0] for r in truth]
    z0 = truth[0][3]                 # the drone stands on its dock: PX4's height 0 there
    out = []
    for r in rows:
        pose_sim = a * r["pose_wall"] + b
        tc = truth_at(truth, r["colour_sim"], times)
        tp = truth_at(truth, pose_sim, times)
        if tc is None or tp is None:
            continue
        p = (r["x"], r["y"], r["yaw"])
        out.append({
            "colour_sim": r["colour_sim"],
            "delay_s": (a * r["wall"] + b) - r["colour_sim"],
            "pair_gap_s": r["colour_sim"] - r["depth_sim"],
            "pose_lag_s": r["colour_sim"] - pose_sim,   # > 0: the pose is older than the picture
            "timing_m": math.hypot(tp[0] - tc[0], tp[1] - tc[1]),
            "timing_deg": abs(math.degrees(wrap(tp[3] - tc[3]))),
            "slam_m": math.hypot(p[0] - tp[0], p[1] - tp[1]),
            "slam_deg": abs(math.degrees(wrap(p[2] - tp[3]))),
            "total_m": math.hypot(p[0] - tc[0], p[1] - tc[1]),
            "total_deg": abs(math.degrees(wrap(p[2] - tc[3]))),
            "height_m": abs(r["z"] - (tc[2] - z0)),
            "tilt_deg": max(abs(math.degrees(wrap(r["roll"] - tc[4]))),
                            abs(math.degrees(wrap(r["pitch"] - tc[5])))),
        })
    return out, a


def quantile(values, q):
    v = sorted(values)
    if not v:
        return math.nan
    return v[min(len(v) - 1, int(round(q * (len(v) - 1))))]


def stats(values):
    """(median, 95 %, largest)."""
    return quantile(values, 0.5), quantile(values, 0.95), max(values) if values else math.nan


def one_clock(rows):
    """True when the nodes ran on Gazebo's time (step 4): the fit is sim = wall."""
    fit = clock_fit(rows)
    return fit is not None and abs(fit[0] - 1.0) < 1e-3 and abs(fit[1]) < 0.5


def report(pictures, rtf, rows_in, one=False):
    lines = [f"timing: {len(pictures)} of {rows_in} pictures scored (the others have no true pose"
             f" within {TRUTH_GAP_S:g} s); "
             + ("one clock: the nodes ran on Gazebo's time (step 4)" if one
                else f"Gazebo ran at {rtf:.2f} x this computer's clock")]
    if not pictures:
        return lines

    def line(label, key, unit, fmt="%.2f"):
        m, p95, mx = stats([p[key] for p in pictures])
        return (f"  {label:44s} median {fmt % m} {unit}, 95 % {fmt % p95} {unit}, "
                f"largest {fmt % mx} {unit}")
    lines += [
        "times (s; Gazebo's clock):",
        line("picture taken -> published", "delay_s", "s"),
        line("colour - depth picture", "pair_gap_s", "s", "%+.2f"),
        line("picture taken - time of its SLAM pose", "pose_lag_s", "s", "%+.2f"),
        "the pose error at the picture's moment, split:",
        line("TIMING: true motion between the two moments", "timing_m", "m"),
        line("        heading", "timing_deg", "deg", "%.1f"),
        line("SLAM: pose against the truth at its moment", "slam_m", "m"),
        line("        heading", "slam_deg", "deg", "%.1f"),
        line("TOTAL: pose against the truth at the picture", "total_m", "m"),
        line("        heading", "total_deg", "deg", "%.1f"),
        line("height (PX4) at the picture", "height_m", "m"),
        line("tilt (PX4) at the picture", "tilt_deg", "deg", "%.1f"),
    ]
    tm, t95, _ = stats([p["timing_m"] for p in pictures])
    hd = stats([p["total_deg"] for p in pictures])[1]
    td = stats([p["tilt_deg"] for p in pictures])[1]
    lines.append(f"the pose target (docs/PLAN.md 1.4): median {TARGET[0]:.2f} m, 95 % "
                 f"{TARGET[1]:.2f} m; the timing part alone is {tm / TARGET[0]:.0%} and "
                 f"{t95 / TARGET[1]:.0%} of it")
    lines.append(f"a point {LEVER_M:g} m from the camera moves {LEVER_M * math.radians(hd):.2f} m "
                 f"by the heading error and {LEVER_M * math.radians(td):.2f} m by the tilt "
                 f"error (95 %)")
    return lines


def write_pictures(path, pictures):
    keys = list(pictures[0]) if pictures else []
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(keys)
        for p in pictures:
            w.writerow([f"{p[k]:.4f}" for k in keys])


def newest_run(root):
    runs = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d))
                  and d[:1].isdigit())
    return os.path.join(root, runs[-1]) if runs else None


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    run = os.path.expanduser(argv[0]) if argv else newest_run(
        os.path.expanduser("~/survey_logs"))
    if not run:
        print("timing: no run folder", file=sys.stderr)
        return 2
    timing = os.path.join(run, "picture_timing.csv")
    truth = os.path.join(run, "drone_truth_sim.csv")
    for path, what in ((timing, "survey_camera's timing_csv"),
                       (truth, "truth_check's stamped_csv")):
        if not os.path.exists(path):
            print(f"timing: {path} is missing ({what}; only runs made after docs/PLAN.md part 1"
                  " step 1 have it)", file=sys.stderr)
            return 2
    rows = read_csv(timing)
    pictures, rtf = analyse(rows, read_truth(truth))
    lines = report(pictures, rtf, len(rows), one_clock(rows))
    out_dir = os.path.join(run, "survey")
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "timing.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    if pictures:
        write_pictures(os.path.join(out_dir, "timing_pictures.csv"), pictures)
    print("\n".join(lines))
    print(f"timing: written to {out_dir}/timing.txt and timing_pictures.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
