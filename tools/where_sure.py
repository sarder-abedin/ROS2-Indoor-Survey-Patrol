"""Where on the floor can the rover's lidar alone fix its place? (step L, diagnosis aid, no ROS)

    python3 tools/where_sure.py [WAREHOUSE ...]      default: every development warehouse
                                                     (the held-back ones are skipped)

For each place on the free floor of the true warehouse (every STEP_M, the lidar's height band,
hardware.yaml), the scan the rover's lidar would see (reach 12 m) is made and judged with the
rover's own rules (survey_patrol/localization.py: pinning). A place is "fixed" when the scan
fixes the position in every direction within keep_away; elsewhere (a long aisle seen from its
middle, an open hall) AMCL's spread decides. Prints the share of fixed places and a coarse map:
  #  a solid at the lidar's height   F  fixed by the scan   .  not fixed in some direction
"""
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "tools"))
import aisle_check as A  # noqa: E402

from survey_patrol import hardware  # noqa: E402
from survey_patrol import localization as L  # noqa: E402

STEP_M = 1.0


def check(warehouse):
    s = A.settings.load(environ={"WAREHOUSE": warehouse})
    spec = A.make_warehouse.load_spec(s["files"]["source"])
    rects = A.map_check.true_rects(0.0, spec=spec, band=A.LIDAR_BAND_M)
    g = A.truth_grid(rects)
    data = np.where(g.data == A.S.OCCUPIED, 100, 0).astype(np.int16)
    h, w = data.shape
    lim = L.limits(hardware.load(), g.res)
    tight = L.near_walls(data.ravel(), w, h, g.res, lim["tight_m"])
    lo, hi = rects[:, :2].min(axis=0), rects[:, 2:].max(axis=0)
    rows, fixed, total = [], 0, 0
    for y in np.arange(hi[1] - STEP_M / 2, lo[1], -STEP_M):
        row = ""
        for x in np.arange(lo[0] + STEP_M / 2, hi[0], STEP_M):
            inside = ((rects[:, 0] - 0.3 <= x) & (x <= rects[:, 2] + 0.3)
                      & (rects[:, 1] - 0.3 <= y) & (y <= rects[:, 3] + 0.3)).any()
            if inside:
                row += "#"
                continue
            pts = A.raycast(x, y, 0.0, rects)
            pins = L.pinning(pts, tight, g.origin, g.res, lim["tight_m"], lim["keep_away_m"],
                             lim["min_points"])
            ok = len(pts) >= lim["min_points"] and all(f for _, f, _ in pins)
            fixed += ok
            total += 1
            row += "F" if ok else "."
        rows.append(row)
    print(f"{warehouse}: the scan alone fixes the place at {fixed} of {total} floor places "
          f"({fixed / max(total, 1):.0%}); elsewhere AMCL's spread decides")
    print("\n".join(rows))


def main():
    names = sys.argv[1:] or sorted(
        d for d in os.listdir(os.path.join(REPO, "src", "survey_patrol_bringup", "worlds",
                                           "generated")) if d.startswith("gen"))
    for name in names:
        try:
            check(name)
        except A.settings.SettingsError as error:        # the held-back maps stay unseen
            print(f"{name}: skipped ({str(error).split(':')[0]})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
