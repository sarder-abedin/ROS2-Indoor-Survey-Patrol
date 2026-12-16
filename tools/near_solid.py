"""Where the drone truly was, and how near the true solids, second by second (a diagnosis aid).

    python3 tools/near_solid.py RUN FROM_S TO_S

RUN is a run folder (~/survey_logs/...); times are Gazebo seconds, as in drone_truth.csv. From
drone_truth_sim.csv (Gazebo's own poses): the true position, height and tilt; from the warehouse's
spec: the nearest solid (wall, rack, machine, pipe, clutter) at the drone's height, and its gap to
the drone's centre. The x500's propeller tips reach about 0.5 m from its centre.
"""
import csv
import math
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "scripts"))
sys.path.insert(0, os.path.join(REPO, "src", "survey_patrol_bringup", "scripts"))
import make_warehouse  # noqa: E402
import map_check  # noqa: E402
import settings  # noqa: E402


def main():
    run, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    s = settings.load_for_run(run)
    drone = s["fleet"]["drone"]
    spec = make_warehouse.load_spec(s["files"]["source"])
    rows = []
    with open(os.path.join(run, "drone_truth_sim.csv")) as f:
        for r in csv.DictReader(f):
            try:
                v = [float(r[k]) for k in ("sim_t", "x", "y", "z", "yaw", "roll", "pitch")]
            except (ValueError, KeyError):
                continue
            if t0 - 1 <= v[0] <= t1 + 1:
                rows.append(v)
    rows.sort()
    print(f"warehouse {s['warehouse']}; dock (world) {drone.x:.2f} {drone.y:.2f} "
          f"{drone.heading_deg:.0f} deg")
    print("sim s | true x y (map) | z m | roll pitch deg | speed m/s | nearest solid at the "
          "drone's height: gap m, id")
    last = None
    for v in rows:
        t, x, y, z, yaw, roll, pitch = v
        if last is not None and t < last + 0.25:
            continue
        if t < t0 or t > t1:
            continue
        prev = [p for p in rows if t - 0.3 <= p[0] < t]
        sp = (math.hypot(x - prev[0][1], y - prev[0][2]) / (t - prev[0][0])
              if prev and t > prev[0][0] else float("nan"))
        rects, ids = map_check.true_rects(z, spec=spec, band=(z - 0.3, z + 0.3), with_ids=True)
        world = map_check.to_world(np.array([[x, y]]), drone.x, drone.y,
                                   math.radians(drone.heading_deg))
        _, d = map_check.nearest_on_rects(world, rects)
        dd = np.hypot(np.clip(world[0, 0], rects[:, 0], rects[:, 2]) - world[0, 0],
                      np.clip(world[0, 1], rects[:, 1], rects[:, 3]) - world[0, 1])
        i = int(np.argmin(dd))
        print(f"{t:6.2f} | {x:6.2f} {y:6.2f} | {z:4.2f} | {math.degrees(roll):5.0f} "
              f"{math.degrees(pitch):5.0f} | {sp:4.2f} | {d[0]:4.2f} {ids[i]}")
        last = t


if __name__ == "__main__":
    main()
