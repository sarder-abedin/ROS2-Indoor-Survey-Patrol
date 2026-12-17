"""Can the rover's 2D lidar find its place on a map? A check before building on it (diagnosis aid).

    python3 tools/aisle_check.py RUN MAP_YAML      a map, e.g. the drone-only rover_map.yaml
    python3 tools/aisle_check.py RUN truth         the true warehouse, for comparison

Along the rover's true track in RUN (rover_truth.csv, every 2 s while it moves), the scan its
lidar would see is made from the true warehouse (worlds/*.yaml: the solids at the lidar's
height, hardware.yaml rover.lidar_2d.mount; range 12 m, 360 beams). That scan is then placed on
the map at every shift up to 1 m in x and y (0.1 m steps, true heading), and scored: the share of
its points on an occupied cell (0.1 m reach). Where many shifts score as well as the best one,
the scan does not pin the position: the "spread" in x and in y is how far those shifts reach. A
long aisle with nothing along it gives a large spread along the aisle (run 20261216_141307: the
rover's slam_toolbox slid 1.5 m in y). Also: whether the true position (shift 0) is among the
best.

No ROS: numpy and the repository's own map and warehouse readers.
"""
import csv
import math
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, "scripts"))
sys.path.insert(0, os.path.join(REPO, "src", "survey_patrol_bringup", "scripts"))
sys.path.insert(0, os.path.join(REPO, "src", "survey_patrol"))
import make_warehouse  # noqa: E402
import map_check  # noqa: E402
import settings  # noqa: E402

from screening import shared as S  # noqa: E402
from survey_patrol import hardware  # noqa: E402

# the solids the rover's lidar sees: those within 0.07 m of its beam's height
_LIDAR_Z = hardware.mount(hardware.load(), "rover.lidar_2d")[0][2]
LIDAR_BAND_M = (_LIDAR_Z - 0.07, _LIDAR_Z + 0.07)
RANGE_M, BEAMS = 12.0, 360
SHIFT_M, STEP_M = 1.0, 0.1
TIE = 0.03                       # a shift within this share of the best counts as as good


def raycast(x, y, yaw, rects):
    """World points hit by BEAMS beams from (x, y) against axis-aligned rectangles."""
    a = yaw + np.linspace(-math.pi, math.pi, BEAMS, endpoint=False)
    dx, dy = np.cos(a)[:, None], np.sin(a)[:, None]
    with np.errstate(divide="ignore", invalid="ignore"):
        tx0, tx1 = (rects[:, 0] - x) / dx, (rects[:, 2] - x) / dx
        ty0, ty1 = (rects[:, 1] - y) / dy, (rects[:, 3] - y) / dy
    tmin = np.maximum(np.minimum(tx0, tx1), np.minimum(ty0, ty1))
    tmax = np.minimum(np.maximum(tx0, tx1), np.maximum(ty0, ty1))
    t = np.where((tmax >= tmin) & (tmin > 0.05), tmin, np.inf).min(axis=1)
    hit = t < RANGE_M
    return np.stack([x + dx[hit, 0] * t[hit], y + dy[hit, 0] * t[hit]], axis=1)


def truth_grid(rects, res=0.05, margin=2.0):
    """The true solids' outlines as an occupancy grid (in the world frame)."""
    lo = rects[:, :2].min(axis=0) - margin
    hi = rects[:, 2:].max(axis=0) + margin
    w, h = (int(math.ceil(v)) for v in (hi - lo) / res)
    data = np.full((h, w), S.FREE, dtype=np.int8)
    grid = S.Grid(data, res, (lo[0], lo[1]))
    for x0, y0, x1, y1 in rects:
        n = max(2, int(2 * ((x1 - x0) + (y1 - y0)) / (res / 2)))
        s = np.linspace(0, 1, n)
        edges = np.concatenate([np.stack([x0 + (x1 - x0) * s, np.full(n, y0)], 1),
                                np.stack([x0 + (x1 - x0) * s, np.full(n, y1)], 1),
                                np.stack([np.full(n, x0), y0 + (y1 - y0) * s], 1),
                                np.stack([np.full(n, x1), y0 + (y1 - y0) * s], 1)])
        grid.mark(edges, S.OCCUPIED)
    return grid


def on_wall(grid, points, reach=0.1):
    hit = np.zeros(len(points), dtype=bool)
    for ox in (-reach, 0.0, reach):
        for oy in (-reach, 0.0, reach):
            hit |= grid.lookup(points + [ox, oy]) == S.OCCUPIED
    return hit


def main():
    run, which = os.path.expanduser(sys.argv[1]), sys.argv[2]
    s = settings.load_for_run(run)
    drone = s["fleet"]["drone"]
    heading = math.radians(drone.heading_deg)
    spec = make_warehouse.load_spec(s["files"]["source"])
    rects = map_check.true_rects(0.0, spec=spec, band=LIDAR_BAND_M)
    c, sn = math.cos(heading), math.sin(heading)

    def to_map(p):           # world -> the drone's map frame
        d = p - [drone.x, drone.y]
        return np.stack([c * d[:, 0] + sn * d[:, 1], -sn * d[:, 0] + c * d[:, 1]], axis=1)

    if which == "truth":
        grid, in_world = truth_grid(rects), True
    else:
        grid, in_world = S.read_map(os.path.expanduser(which)), False
    poses, last = [], -1e9
    with open(os.path.join(run, "rover_truth.csv")) as f:
        for r in csv.DictReader(f):
            try:
                t, x, y, yaw, v = (float(r[k]) for k in
                                   ("t", "true_x", "true_y", "true_yaw", "true_speed"))
            except (ValueError, KeyError):
                continue
            if math.isfinite(v) and v > 0.2 and t >= last + 2.0:
                poses.append((t, x, y, yaw))
                last = t
    shifts = np.arange(-SHIFT_M, SHIFT_M + 1e-9, STEP_M)
    rows = []
    for t, x, y, yaw in poses:
        w = map_check.to_world(np.array([[x, y]]), drone.x, drone.y, heading)[0]
        pts = raycast(w[0], w[1], yaw + heading, rects)
        if len(pts) < 30:
            continue
        pts = pts if in_world else to_map(pts)
        score = np.array([[on_wall(grid, pts + [dx, dy]).mean() for dx in shifts]
                          for dy in shifts])
        best = score.max()
        iy, ix = np.nonzero(score >= best - TIE)
        zero = len(shifts) // 2
        rows.append((t, x, y, best, np.ptp(shifts[ix]), np.ptp(shifts[iy]),
                     score[zero, zero] >= best - TIE))
    if not rows:
        print("aisle_check: no moving rover poses in rover_truth.csv")
        return 1
    a = np.array([r[3:6] for r in rows])
    true_best = sum(r[6] for r in rows)
    print(f"aisle_check: {which} ({s['warehouse']}), {len(rows)} rover poses along its true track")
    print(f"  scan on walls at the best shift: median {np.median(a[:, 0]):.0%}")
    for i, name in ((1, "x"), (2, "y")):
        print(f"  spread in {name} (shifts as good as the best): median {np.median(a[:, i]):.1f} m,"
              f" 90 % {np.percentile(a[:, i], 90):.1f} m; poses with 0.5 m or more: "
              f"{int((a[:, i] >= 0.5).sum())}")
    print(f"  the true position among the best: {true_best} of {len(rows)}")
    if np.median(a[:, 0]) < 0.8:
        print("  WARNING: under 80 % of the scan on walls even at the best shift: the track and the"
              " map do not share a frame (or the map misses much of what the rover sees)")
    print("  the 8 worst poses (t s, true x y in the map, on walls, spread x y m):")
    for r in sorted(rows, key=lambda r: -max(r[4], r[5]))[:8]:
        print(f"    {r[0]:7.1f}  {r[1]:6.2f} {r[2]:6.2f}  {r[3]:.0%}  {r[4]:.1f} {r[5]:.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
