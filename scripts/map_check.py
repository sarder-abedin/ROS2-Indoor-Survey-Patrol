#!/usr/bin/env python3
"""./run mapcheck [MAP]: how well a saved survey map matches the true warehouse.

    ./run mapcheck                  the newest run's drone map (~/survey_logs/latest), in
                                    whatever warehouse it ran
    ./run mapcheck ~/survey_logs/<run>              that run's survey/map.yaml
    ./run mapcheck path/to/map.yaml
    ./run mapcheck ~/survey_logs/<run>/survey/shared/rover_map.yaml   the rover's layer of the
                                    shared map (docs/PLAN.md): compared with the true solids at
                                    0.1 to 0.7 m (pumps, conveyor, motor, pallets, desk ...)

The map's walls (its occupied cells) are put into the warehouse through the drone's dock (the
map's origin is where the drone started mapping). Each wall cell is compared with the true solids
at the slice's height (worlds/warehouse.yaml, the same file Gazebo's world is made from):

  as saved    the distance of each wall cell to the nearest true solid. A good map: most cells
              within 0.1 m.
  best fit    the shift and turn that put the map best on the truth (trimmed ICP), and the
              distances after it. A large shift with small distances after it: the map is good
              but its origin is off. Large distances after it too: the map is bent (drift).
  per region  10 m x 10 m squares of the warehouse: how far off the map is there, and in which
              direction. This shows where in the survey the drift happened.
  missing     the true solids in the band with no wall cell near them: what the map lacks.

No ROS and no simulator: plain Python with numpy. The truth is used for this check only.
"""

import argparse
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "src", "survey_patrol_bringup", "scripts"))

import make_warehouse  # noqa: E402
import settings  # noqa: E402

# the drone's lidar slice (launch/drone_slam.launch.py SLICE_BELOW_M, SLICE_ABOVE_M)
SLICE_BELOW_M, SLICE_ABOVE_M = 0.5, 0.3
GOOD_M = 0.10
SMALL_SHIFT_M, SMALL_TURN_DEG = 0.25, 1.0    # less is "on the truth", not "shifted"
REGION_M = 10.0


# ------------------------------------------------------------------ the truth
def true_rects(flight_height_m, spec=None, band=None, with_ids=False):
    """(x0, y0, x1, y1) of every solid the lidar slice cuts: walls, racks, machines, pipes,
    clutter that reach into the band flight_height_m - 0.5 .. + 0.3 m (or band: (low, high) m).
    with_ids: also the solids' ids (racks: their id)."""
    lay = make_warehouse.Layout(spec or make_warehouse.load_spec())
    lo, hi = band or (flight_height_m - SLICE_BELOW_M, flight_height_m + SLICE_ABOVE_M)
    solids = [s for s in lay.building + lay.machines + lay.clutter
              if s.visual and s.id != "ceiling"]
    boxes = [s.box for s in solids]
    ids = [s.id for s in solids]
    for rack in lay.spec["racks"]:
        x0, y0, x1, y1 = (float(v) for v in rack["rect"])
        boxes.append((x0, y0, 0.0, x1, y1, float(rack["height_m"])))
        ids.append(rack["id"])
    keep = [i for i, b in enumerate(boxes) if b[2] < hi and b[5] > lo]
    rects = np.array([(boxes[i][0], boxes[i][1], boxes[i][3], boxes[i][4]) for i in keep],
                     dtype=float)
    return (rects, [ids[i] for i in keep]) if with_ids else rects


def nearest_on_rects(points, rects):
    """For each point (N x 2): the nearest point on any rectangle, and the distance to it."""
    px, py = points[:, 0:1], points[:, 1:2]
    cx = np.clip(px, rects[:, 0], rects[:, 2])
    cy = np.clip(py, rects[:, 1], rects[:, 3])
    d = np.hypot(px - cx, py - cy)                         # N x M
    best = np.argmin(d, axis=1)
    rows = np.arange(len(points))
    return np.stack([cx[rows, best], cy[rows, best]], axis=1), d[rows, best]


# ------------------------------------------------------------------ the map
def read_pgm(path):
    """A binary (P5) or text (P2) PGM as a numpy array, row 0 at the top."""
    with open(path, "rb") as handle:
        data = handle.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            pos = data.index(b"\n", pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == b"P5":
        dtype = np.uint8 if maxval < 256 else np.dtype(">u2")
        return np.frombuffer(data[pos + 1:], dtype=dtype, count=w * h).reshape(h, w), maxval
    if magic == b"P2":
        return np.array(data[pos:].split()[:w * h], dtype=int).reshape(h, w), maxval
    raise ValueError(f"{path}: not a PGM (P2/P5) picture")


def occupied_points(map_yaml):
    """The map frame's (x, y) of the centre of every occupied cell (map_server's rules)."""
    with open(map_yaml) as handle:
        meta = yaml.safe_load(handle)
    image = meta["image"]
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image)
    pixels, maxval = read_pgm(image)
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    oyaw = float(meta["origin"][2]) if len(meta["origin"]) > 2 else 0.0
    p = pixels.astype(float) / maxval
    occ = p if int(meta.get("negate", 0)) else 1.0 - p
    rows, cols = np.nonzero(occ > float(meta.get("occupied_thresh", 0.65)))
    h = pixels.shape[0]
    x = (cols + 0.5) * res
    y = (h - 1 - rows + 0.5) * res
    c, s = math.cos(oyaw), math.sin(oyaw)
    return np.stack([ox + c * x - s * y, oy + s * x + c * y], axis=1), res


def to_world(points, x, y, heading_rad):
    c, s = math.cos(heading_rad), math.sin(heading_rad)
    return np.stack([x + c * points[:, 0] - s * points[:, 1],
                     y + s * points[:, 0] + c * points[:, 1]], axis=1)


# ------------------------------------------------------------------ the check
def best_fit(points, rects, iterations=40, keep=0.8):
    """Trimmed ICP of points onto the rectangles: (dx, dy, turn rad) about the points' centre,
    and the moved points. The nearest `keep` share of points decides each step."""
    centre = points.mean(axis=0)
    moved = points.copy()
    total = np.eye(3)
    for _ in range(iterations):
        target, d = nearest_on_rects(moved, rects)
        use = d <= np.quantile(d, keep)
        a, b = moved[use], target[use]
        ma, mb = a.mean(axis=0), b.mean(axis=0)
        u, _, vt = np.linalg.svd((a - ma).T @ (b - mb))
        r = (u @ vt).T
        if np.linalg.det(r) < 0:
            vt[1] *= -1
            r = (u @ vt).T
        t = mb - r @ ma
        moved = moved @ r.T + t
        step = np.eye(3)
        step[:2, :2], step[:2, 2] = r, t
        total = step @ total
        if np.hypot(*t) < 1e-4 and abs(math.atan2(r[1, 0], r[0, 0])) < 1e-5:
            break
    turn = math.atan2(total[1, 0], total[0, 0])
    shift = total[:2, :2] @ centre + total[:2, 2] - centre
    return float(shift[0]), float(shift[1]), turn, moved


def summary(d):
    return {"median_m": float(np.median(d)), "p90_m": float(np.quantile(d, 0.9)),
            "good_share": float(np.mean(d <= GOOD_M))}


def regions(points, rects, size=REGION_M):
    """Per size x size square: (x0, y0, cells, median distance, mean offset to the truth)."""
    target, d = nearest_on_rects(points, rects)
    keys = np.floor(points / size).astype(int)
    out = []
    for key in sorted(set(map(tuple, keys))):
        sel = np.all(keys == key, axis=1)
        if sel.sum() < 20:
            continue
        off = (target[sel] - points[sel]).mean(axis=0)
        out.append((key[0] * size, key[1] * size, int(sel.sum()), float(np.median(d[sel])),
                    float(off[0]), float(off[1])))
    return out


# the rover's layer of the shared map (screening/shared_map.py): what the rover can bump into
ROVER_BAND_M = (0.1, 0.7)
FOUND_M = 0.15       # a solid is in the map when a wall cell is this near its outline


def missing_solids(world, rects, ids, found_m=FOUND_M):
    """The ids of the true solids with no map wall cell within found_m of them."""
    out = []
    for rect, sid in zip(rects, ids):
        _, d = nearest_on_rects(world, rect.reshape(1, 4))
        if not (d <= found_m).any():
            out.append(sid)
    return out


def check(map_yaml, dock_xy, dock_heading_deg, flight_height_m, spec=None, band=None):
    raw, res = occupied_points(map_yaml)
    if len(raw) == 0:
        raise ValueError(f"{map_yaml}: no occupied cell")
    world = to_world(raw, dock_xy[0], dock_xy[1], math.radians(dock_heading_deg))
    rects, ids = true_rects(flight_height_m, spec, band, with_ids=True)
    _, d0 = nearest_on_rects(world, rects)
    dx, dy, turn, moved = best_fit(world, rects)
    _, d1 = nearest_on_rects(moved, rects)
    return {"map": map_yaml, "cells": int(len(world)), "resolution": res,
            "as_saved": summary(d0),
            "fit": {"dx_m": dx, "dy_m": dy, "turn_deg": math.degrees(turn), **summary(d1)},
            "regions": regions(world, rects),
            "band": band or (flight_height_m - SLICE_BELOW_M, flight_height_m + SLICE_ABOVE_M),
            "missing": missing_solids(world, rects, ids)}


def verdict(result):
    a, f = result["as_saved"], result["fit"]
    shift = math.hypot(f["dx_m"], f["dy_m"])
    off = [r for r in result["regions"] if r[3] > 0.3]
    where = (f"; {len(off)} square(s) off by up to {max(r[3] for r in off):.2f} m (<-): "
             "a local error there" if off else "")
    if a["median_m"] <= GOOD_M and a["p90_m"] <= 0.3:
        return "GOOD: the map lies on the true warehouse" + where
    if (f["median_m"] <= GOOD_M and f["p90_m"] <= 0.3 and shift <= SMALL_SHIFT_M
            and abs(f["turn_deg"]) <= SMALL_TURN_DEG):
        return (f"GOOD: the map lies on the true warehouse within {shift:.2f} m and "
                f"{abs(f['turn_deg']):.1f} deg" + where)
    if f["median_m"] <= GOOD_M and f["p90_m"] <= 0.3:
        return (f"SHIFTED: the map's shape is good, but it lies {shift:.2f} m and "
                f"{abs(f['turn_deg']):.1f} deg off (its origin or start heading is off)" + where)
    return ("BENT: no single shift and turn fits the whole map (drift during the survey); "
            "the regions show where")


def report(result):
    a, f = result["as_saved"], result["fit"]
    lines = [f"map: {result['map']}",
             f"{result['cells']} wall cells at {result['resolution']:.2f} m",
             f"as saved:  median {a['median_m']:.2f} m, 90% within {a['p90_m']:.2f} m, "
             f"{100 * a['good_share']:.0f}% within {GOOD_M:.2f} m",
             f"best fit:  shift ({f['dx_m']:+.2f}, {f['dy_m']:+.2f}) m, turn "
             f"{f['turn_deg']:+.1f} deg; then median {f['median_m']:.2f} m, 90% within "
             f"{f['p90_m']:.2f} m, {100 * f['good_share']:.0f}% within {GOOD_M:.2f} m",
             f"per {REGION_M:.0f} m square (warehouse x, y): cells, median off, mean offset "
             "to the truth"]
    for x0, y0, n, med, ox, oy in result["regions"]:
        mark = "  <-" if med > 0.3 else ""
        lines.append(f"  x {x0:4.0f}..{x0 + REGION_M:<3.0f} y {y0:4.0f}..{y0 + REGION_M:<3.0f} "
                     f"{n:6d}  {med:5.2f} m  ({ox:+.2f}, {oy:+.2f}) m{mark}")
    lo, hi = result["band"]
    missing = result["missing"]
    lines.append(f"true solids at {lo:g} to {hi:g} m with no wall cell within {FOUND_M:g} m: "
                 + (", ".join(missing) if missing else "none"))
    lines.append(verdict(result))
    return "\n".join(lines)


def resolve_map(arg, logs_root=None):
    if arg is None:
        # the newest run's map, whatever warehouse it ran in (the check reads the run's own
        # warehouse.txt); scenario.yaml's warehouse may be another (./run WAREHOUSE=gen1)
        latest = os.path.join(logs_root or settings.LOGS_ROOT, "latest", "survey", "map.yaml")
        if os.path.isfile(latest):
            return os.path.realpath(latest)
        return settings.rover_map(settings.load())
    path = os.path.abspath(os.path.expanduser(arg))
    if os.path.isdir(path):
        path = os.path.join(path, "survey", "map.yaml")
    if not os.path.isfile(path):
        raise settings.SettingsError(f"{arg}: no map.yaml there")
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("map", nargs="?", help="a map.yaml or a run folder (default: the newest "
                        "saved map)")
    args = parser.parse_args(argv)
    try:
        map_yaml = resolve_map(args.map)
        # the truth of the warehouse that map was made in (the run's warehouse.txt)
        s = settings.load_for_run(settings.run_of(map_yaml))
    except settings.SettingsError as exc:
        print(f"mapcheck: {exc}", file=sys.stderr)
        return 1
    drone = s["fleet"]["drone"]
    # the rover's layer of the shared map holds what is near the floor, not the drone's slice
    band = ROVER_BAND_M if os.path.basename(map_yaml) == "rover_map.yaml" else None
    spec = make_warehouse.load_spec(s["files"]["source"])
    result = check(map_yaml, (drone.x, drone.y), drone.heading_deg, s["flight_height_m"],
                   spec=spec, band=band)
    print(f"warehouse: {s['warehouse']}")
    print(report(result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
