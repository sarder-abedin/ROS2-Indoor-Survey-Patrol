#!/usr/bin/env python3
"""Makes more warehouses (docs/PLAN.md part 1, step 2), so that a change is tested on more than
the one building it was made on.

Each warehouse is a description in the format of worlds/warehouse.yaml, from a seed. What
changes from one to the next: the size, the ceiling, the wall the docks are on (west: the robots
face east; south: they face north), a partition wall with doors and a cross wall, the racks
(how many, along which axis, single or double, aisle width, height, levels), the overhead pipes,
where the machines and the clutter stand, and which wall the panels, gauges and extinguishers
hang on. What stays: the 7 asset classes and their shapes, the docks D1 .. D5 4 m apart, and a
fault table of 4 rows (motor, pump, gauge, panel).

A warehouse is kept only when its checks pass (check()): no two solids overlap; the rover can
drive from its dock to each floor asset and each dock; the drone can fly at 1.5 to 2.5 m from
its dock to within camera range of every asset. Else the next seed is tried.

    make_layouts.py           write worlds/generated/<name>/warehouse.yaml for every name
    make_layouts.py --check   exit 1 when one is not what its seed makes

gen1 .. gen3 are for development; gen4 and gen5 are HELD BACK (held_back: true): they are used
only for the final test (scenario.yaml final_test). make_warehouse.py then makes each one's
world and lists.

Standard library and PyYAML only.
"""

import argparse
import math
import os
import random
import sys
from collections import deque

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_warehouse as mw  # noqa: E402

# name: (seed, the docks' wall, held back)
WAREHOUSES = {
    "gen1": (101, "west", False),
    "gen2": (102, "south", False),
    "gen3": (103, "west", False),
    "gen4": (104, "south", True),
    "gen5": (105, "west", True),
}
TRIES = 200
WALL_T = 0.2
DOCK_GAP_M = 4.0
DOCK_ZONE_M = 6.5             # the strip along the dock wall that stays free (docks, take-off)
ROVER_R_M = 0.35              # the half diagonal of nav2_rover.yaml's footprint (0.5 m square)
DRONE_R_M = 0.6
DRONE_BAND_M = (1.5, 2.5)     # the drone flies at 2 m (scenario.yaml flight_height_m)
ROVER_BAND_M = (0.0, 0.5)
ROVER_SEES_M = 1.5            # a floor asset: a rover cell this near (its close-up)
ROVER_SEES_WALL_M = 2.0       # a wall asset
DRONE_SEES_M = 4.0            # the drone's camera range for the survey pictures
GRID_M = 0.1
ON_WALL = ("panel", "gauge", "extinguisher")   # hang on a wall: seen from a little farther
CLEAR_M = 1.2                 # free room around a standing machine: the rover passes it


# --- the canonical frame -------------------------------------------------------------------------
# Built with the docks on the wall u = 0 (u away from it, v along it); world() then puts that
# wall on the west (x = u, y = v) or the south (x = v, y = u).

class Frame:
    def __init__(self, side):
        self.side = side

    def box(self, b):
        u0, v0, z0, u1, v1, z1 = b
        return [u0, v0, z0, u1, v1, z1] if self.side == "west" else [v0, u0, z0, v1, u1, z1]

    def rect(self, r):
        u0, v0, u1, v1 = r
        return [u0, v0, u1, v1] if self.side == "west" else [v0, u0, v1, u1]

    def point(self, u, v):
        return [u, v] if self.side == "west" else [v, u]

    def shape(self, s):
        """cylinder_u / cylinder_v: a cylinder along that canonical axis."""
        if s == "cylinder_u":
            return "cylinder_x" if self.side == "west" else "cylinder_y"
        if s == "cylinder_v":
            return "cylinder_y" if self.side == "west" else "cylinder_x"
        return s

    def heading_deg(self):
        return 0.0 if self.side == "west" else 90.0


def r2(v):
    return round(float(v), 2)


def overlap(a, b, gap=0.0):
    """Two rects (u0, v0, u1, v1) closer than gap (or overlapping)."""
    return not (a[2] + gap <= b[0] or b[2] + gap <= a[0] or a[3] + gap <= b[1]
                or b[3] + gap <= a[1])


class Plan:
    """The warehouse being built, in the canonical frame."""

    def __init__(self, rng, side):
        self.rng, self.frame = rng, Frame(side)
        self.U = round(rng.uniform(32, 54) * 2) / 2
        self.V = round(rng.uniform(26, 40) * 2) / 2
        self.ceiling = rng.choice([8.0, 9.0, 10.0, 12.0])
        self.walls = []          # (u0, v0, u1, v1) segments
        self.doors = []          # (u0, v0, u1, v1) gaps kept free
        self.taken = []          # (rect, z0, z1) on the floor
        self.racks, self.pipes, self.clutter, self.assets, self.decor = [], [], [], [], []
        self.docks = []
        self.wall_faces = []     # (axis, coord, lo, hi, normal): walls things can hang on

    # --- the building
    def build(self):
        rng, U, V = self.rng, self.U, self.V
        self.wall_faces += [("u", 0.0, 0.0, V, +1), ("u", U, 0.0, V, -1),
                            ("v", 0.0, 0.0, U, +1), ("v", V, 0.0, U, -1)]
        v0 = rng.uniform(2.5, V - 2.5 - 4 * DOCK_GAP_M)
        for i in range(5):
            self.docks.append((f"D{i + 1}", 3.0, v0 + i * DOCK_GAP_M))
        # the partition wall, parallel to the dock wall, with 2 or 3 doors
        self.P = rng.uniform(8.0, 10.5)
        self._wall_with_doors("u", self.P, 0.0, V, rng.randint(2, 3))
        # a cross wall in the far part (most of the time), with 2 doors
        self.Q = None
        if rng.random() < 0.7:
            self.Q = rng.uniform(0.22, 0.32) * V if rng.random() < 0.5 else rng.uniform(
                0.68, 0.78) * V
            self._wall_with_doors("v", self.Q, self.P, U, 2)
        self._racks()
        self._pipes()

    def _wall_with_doors(self, axis, at, lo, hi, n):
        """A wall at u = at (axis "u") or v = at (axis "v") from lo to hi with n doors."""
        rng = self.rng
        doors = []
        for _ in range(200):
            if len(doors) == n:
                break
            w = rng.uniform(3.0, 4.0)
            c = rng.uniform(lo + 2.0 + w / 2, hi - 2.0 - w / 2)
            if all(abs(c - d[0]) > (w + d[1]) / 2 + 3.0 for d in doors):
                doors.append((c, w))
        doors.sort()
        edges = [lo] + [e for c, w in doors for e in (c - w / 2, c + w / 2)] + [hi]
        for a, b in zip(edges[0::2], edges[1::2]):
            if b - a > 0.05:
                self.walls.append((at, a, at, b) if axis == "u" else (a, at, b, at))
                self.wall_faces += [(axis, at - WALL_T / 2, a, b, -1),
                                    (axis, at + WALL_T / 2, a, b, +1)]
        for c, w in doors:
            if axis == "u":
                self.doors.append((at - 1.5, c - w / 2, at + 1.5, c + w / 2))
            else:
                self.doors.append((c - w / 2, at - 1.5, c + w / 2, at + 1.5))

    def wall_rects(self):
        t = WALL_T / 2
        out = []
        for u0, v0, u1, v1 in self.walls:
            if u0 == u1:
                out.append((u0 - t, min(v0, v1), u0 + t, max(v0, v1)))
            else:
                out.append((min(u0, u1), v0 - t, max(u0, u1), v0 + t))
        return out

    def _racks(self):
        """Rows of racks in the biggest room beyond the partition wall."""
        rng, U, V, P, Q = self.rng, self.U, self.V, self.P, self.Q
        lo, hi = 0.0, V
        if Q is not None:
            lo, hi = (Q, V) if V - Q > Q else (0.0, Q)
        u0, u1 = P + 3.5, U - 4.0
        v0, v1 = lo + 3.5, hi - 3.5
        along_v = rng.random() < 0.5
        across0, across1 = (u0, u1) if along_v else (v0, v1)
        run0, run1 = (v0, v1) if along_v else (u0, u1)
        double = rng.random() < 0.6
        aisle = rng.uniform(2.6, 3.6)
        height = round(rng.uniform(5.5, 7.5), 1)
        levels = rng.randint(3, 5)
        # one or two runs along the rows (a cross aisle of 3 m between them)
        runs = [(run0, run1)]
        if run1 - run0 > 20:
            mid = rng.uniform(run0 + 8, run1 - 8)
            runs = [(run0, mid - 1.5), (mid + 1.5, run1)]
        x = across0
        rows = 0
        names = iter("ABCDEFGHIJKLMNOPQRSTUVWXYZ")
        while rows < 7:
            w = 2.4 if (double and rows not in (0,)) else 1.1
            if x + w > across1:
                break
            for a, b in runs:
                rid = f"R{next(names)}"
                rect = (x, a, x + w, b) if along_v else (a, x, b, x + w)
                self.racks.append({"id": rid, "rect": rect, "height_m": height,
                                   "levels": levels})
                self.taken.append((rect, 0.0, height))
            x += w + aisle
            rows += 1

    def _pipes(self):
        """One or two pipes parallel to the partition wall, in the room's first 3 m (no racks)."""
        rng = self.rng
        n = rng.randint(1, 2)
        lo, hi = 0.1, self.V - 0.1
        if self.Q is not None:      # the cross wall is full height: the pipe ends before it
            lo, hi = (self.Q + 0.2, hi) if self.V - self.Q > self.Q else (lo, self.Q - 0.2)
        for i in range(n):
            u = self.P + 1.0 + 0.6 * i
            self.pipes.append({"id": f"PIPE{i + 1}", "u": u, "z": 4.5 + 0.5 * i,
                               "d": 0.3, "v": (lo, hi)})

    # --- placing things
    def free(self, rect, z0, z1, gap):
        """rect is inside the room beyond the dock strip, clear of walls, doors, racks and the
        rest by gap."""
        if (rect[0] < DOCK_ZONE_M or rect[1] < 0.2 or rect[2] > self.U - 0.2
                or rect[3] > self.V - 0.2):
            return False
        if any(overlap(rect, w, gap) for w in self.wall_rects()):
            return False
        if any(overlap(rect, d, 0.0) for d in self.doors):
            return False
        return not any(overlap(rect, t, gap) and z0 < tz1 and tz0 < z1
                       for t, tz0, tz1 in self.taken)

    def place_floor(self, size_u, size_v, height, gap=CLEAR_M, area=None):
        """A free rect of that size (turned at random), or None."""
        rng = self.rng
        for _ in range(400):
            su, sv = (size_u, size_v) if rng.random() < 0.5 else (size_v, size_u)
            ua, ub, va, vb = area or (DOCK_ZONE_M + 1.0, self.U - 1.0, 1.0, self.V - 1.0)
            if ub - ua < su or vb - va < sv:
                continue
            u = rng.uniform(ua, ub - su)
            v = rng.uniform(va, vb - sv)
            rect = (u, v, u + su, v + sv)
            if self.free(rect, 0.0, height, gap):
                self.taken.append((rect, 0.0, height))
                return rect
        return None

    def place_on_wall(self, width, depth, z0, z1, front=1.2):
        """A rect against a wall face (width along the wall, depth out of it) with `front` m of
        free floor in front of it, or None."""
        rng = self.rng
        for _ in range(400):
            axis, at, lo, hi, normal = rng.choice(self.wall_faces)
            if axis == "u" and at < 0.5:
                continue       # not on the dock wall: the docks are there
            if hi - lo < width + 1.0:
                continue
            c = rng.uniform(lo + 0.5 + width / 2, hi - 0.5 - width / 2)
            d0, d1 = (at, at + depth) if normal > 0 else (at - depth, at)
            f0, f1 = (d1, d1 + front) if normal > 0 else (d0 - front, d0)
            if axis == "u":
                rect, fr = (d0, c - width / 2, d1, c + width / 2), (f0, c - width / 2, f1,
                                                                    c + width / 2)
            else:
                rect, fr = (c - width / 2, d0, c + width / 2, d1), (c - width / 2, f0,
                                                                    c + width / 2, f1)
            if rect[0] < DOCK_ZONE_M and not (axis == "v"):
                continue
            if any(overlap(rect, t, 0.3) and z0 < tz1 and tz0 < z1
                   for t, tz0, tz1 in self.taken):
                continue
            if any(overlap(fr, t, 0.0) for t, _, _ in self.taken):
                continue
            if any(overlap(fr, d, 0.0) or overlap(rect, d, 0.0) for d in self.doors):
                continue
            if any(overlap(fr, w, 0.0) for w in self.wall_rects()):
                continue
            self.taken.append((rect, z0, z1))
            return rect, axis
        return None


def generate(seed, side, held_back):
    """The description (a dict in the format of worlds/warehouse.yaml) of the first seed from
    `seed` on whose checks pass; (spec, the seed used)."""
    for k in range(TRIES):
        rng = random.Random(seed * 1000 + k)
        spec = _try(rng, side, held_back)
        if spec is not None and not check(spec):
            return spec, seed * 1000 + k
    raise RuntimeError(f"no warehouse from seed {seed} passed its checks in {TRIES} tries")


def _try(rng, side, held_back):
    plan = Plan(rng, side)
    plan.build()
    f = plan.frame
    assets, clutter = [], []
    grey, blue, red = [0.3, 0.3, 0.3], [0.1, 0.3, 0.7], [0.7, 0.2, 0.1]

    def asset(aid, cls, name, parts):
        assets.append({"id": aid, "class": cls, "name": name, "parts": parts})

    def part(box, color, shape=None):
        out = {"box": [r2(v) for v in f.box(box)], "color": color}
        if shape:
            out["shape"] = f.shape(shape)
        return out

    # pumps: a base and two halves, the long side along u or v
    for i in range(rng.randint(2, 3)):
        r = plan.place_floor(1.6, 0.8, 1.0)
        if r is None:
            return None
        u0, v0, u1, v1 = r
        if u1 - u0 > v1 - v0:
            mid = u0 + 1.0
            halves = [(u0, v0 + 0.1, 0.4, mid, v1 - 0.1, 1.0),
                      (mid, v0 + 0.1, 0.4, u1, v1 - 0.1, 1.0)]
        else:
            mid = v0 + 1.0
            halves = [(u0 + 0.1, v0, 0.4, u1 - 0.1, mid, 1.0),
                      (u0 + 0.1, mid, 0.4, u1 - 0.1, v1, 1.0)]
        asset(f"P{i + 1}", "pump", f"Pump {i + 1}",
              [part((u0, v0, 0, u1, v1, 0.4), grey), part(halves[0], blue),
               part(halves[1], red)])
    for i in range(rng.randint(1, 2)):
        r = plan.place_floor(2.5, 1.5, 2.4)
        if r is None:
            return None
        asset(f"C{i + 1}", "compressor", f"Compressor {i + 1}",
              [part((r[0], r[1], 0, r[2], r[3], 2.4), [0.2, 0.5, 0.3])])
    # a conveyor with its motor at one end
    length = rng.uniform(5.0, 8.0)
    r = plan.place_floor(length + 1.0, 0.8, 1.1)
    if r is None:
        return None
    u0, v0, u1, v1 = r
    if u1 - u0 > v1 - v0:
        clutter.append({"id": "conveyor", "box": f.box((u0, v0, 0, u1 - 1.0, v1, 0.9)),
                        "color": [0.35, 0.35, 0.35]})
        asset("M1", "motor", "Conveyor motor",
              [part((u1 - 1.0, v0, 0, u1, v1, 1.1), blue, "cylinder_u")])
    else:
        clutter.append({"id": "conveyor", "box": f.box((u0, v0, 0, u1, v1 - 1.0, 0.9)),
                        "color": [0.35, 0.35, 0.35]})
        asset("M1", "motor", "Conveyor motor",
              [part((u0, v1 - 1.0, 0, u1, v1, 1.1), blue, "cylinder_v")])
    # electrical cabinets: a group of 2 or 3 on one wall
    n = rng.randint(2, 3)
    got = plan.place_on_wall(1.0 * n + 0.2 * (n - 1), 0.6, 0.0, 2.0)
    if got is None:
        return None
    (a0, b0, a1, b1), axis = got
    for i in range(n):
        if axis == "u":
            box = (a0, b0 + 1.2 * i, 0, a1, b0 + 1.2 * i + 1.0, 2.0)
        else:
            box = (a0 + 1.2 * i, b0, 0, a0 + 1.2 * i + 1.0, b1, 2.0)
        asset(f"E{i + 1}", "panel", f"Electrical cabinet {i + 1}",
              [part(box, [0.55, 0.55, 0.6])])
    # a gauge board and 2 or 3 small wall gauges
    gauges = [("G1", "Gauge board", 1.6, 0.15, 0.6, 1.6)]
    gauges += [(f"W{i + 1}", f"Wall gauge {i + 1}", 0.4, 0.1, 1.0, 1.4)
               for i in range(rng.randint(2, 3))]
    for gid, name, width, depth, z0, z1 in gauges:
        got = plan.place_on_wall(width, depth, z0, z1)
        if got is None:
            return None
        (a0, b0, a1, b1), _ = got
        asset(gid, "gauge", name, [part((a0, b0, z0, a1, b1, z1), [0.9, 0.9, 0.9])])
    for i in range(rng.randint(2, 4)):
        got = plan.place_on_wall(0.4, 0.35, 0.5, 1.1, front=0.8)
        if got is None:
            return None
        (a0, b0, a1, b1), _ = got
        asset(f"X{i + 1}", "extinguisher", f"Fire extinguisher {i + 1}",
              [part((a0, b0, 0.5, a1, b1, 1.1), [0.85, 0.05, 0.05], "cylinder_z")])
    # valves on the pipes, on their far side
    k = 0
    for pipe in plan.pipes:
        lo, hi = pipe["v"]
        for _ in range(rng.randint(1, 2)):
            k += 1
            c = rng.uniform(lo + 1.0, hi - 1.0)
            u = pipe["u"] + pipe["d"] / 2
            asset(f"V{k}", "valve", f"Valve {k}",
                  [part((u, c - 0.2, pipe["z"] - 0.2, u + 0.1, c + 0.2, pipe["z"] + 0.2),
                        [0.8, 0.1, 0.1], "cylinder_u")])
    # clutter: a forklift, pallets, bins, and a desk in the dock strip away from the docks
    r = plan.place_floor(2.5, 1.2, 2.2)
    if r is None:
        return None
    clutter.append({"id": "forklift", "box": f.box((r[0], r[1], 0, r[2], r[3], 2.2)),
                    "color": [0.9, 0.7, 0.1]})
    for i in range(rng.randint(3, 6)):
        h = round(rng.uniform(1.0, 1.6), 1)
        r = plan.place_floor(1.2, 1.2, h, gap=0.8)
        if r is None:
            return None
        clutter.append({"id": f"pallets_{i + 1}", "box": f.box((r[0], r[1], 0, r[2], r[3], h))})
    r = plan.place_floor(1.0, 1.8, 1.0, gap=0.8)
    if r is None:
        return None
    clutter.append({"id": "bins", "box": f.box((r[0], r[1], 0, r[2], r[3], 1.0)),
                    "color": [0.2, 0.4, 0.8]})
    dv = [d[2] for d in plan.docks]
    if min(dv) > 4.0:
        desk = (1.0, 1.0, 0, 2.6, 2.0, 0.75)
    else:
        desk = (1.0, plan.V - 2.0, 0, 2.6, plan.V - 1.0, 0.75)
    clutter.append({"id": "operator_desk", "box": f.box(desk), "color": [0.5, 0.5, 0.55]})
    clutter = [dict(c, box=[r2(v) for v in c["box"]]) for c in clutter]

    U, V = plan.U, plan.V
    size = f.point(U, V)
    pipes = []
    for p in plan.pipes:
        lo, hi = p["v"]
        if f.side == "west":     # along v = along y
            pipes.append({"id": p["id"], "x": r2(p["u"]), "z": p["z"], "diameter_m": p["d"],
                          "y": [r2(lo), r2(hi)]})
        else:                    # along v = along x
            pipes.append({"id": p["id"], "y": r2(p["u"]), "z": p["z"], "diameter_m": p["d"],
                          "x": [r2(lo), r2(hi)]})
    lights = []
    nu, nv = max(2, round(U / 10)), max(2, round(V / 12))
    for i in range(nu):
        for j in range(nv):
            lights.append([r2(x) for x in f.point(U * (i + 0.5) / nu, V * (j + 0.5) / nv)])
    faults = []
    for cls, aid, suspect, close_up in (("motor", "M1", "hot spot on the housing", "confirmed"),
                                        ("pump", "P2", "oil under the seal", "cleared"),
                                        ("gauge", "W1", "needle in the red", "confirmed"),
                                        ("panel", "E2", "hot spot on the door", "cleared")):
        a = next(a for a in assets if a["id"] == aid)
        at = mw.center([p["box"] for p in a["parts"]])
        faults.append({"class": cls, "at": [r2(at[0]), r2(at[1])], "suspect": suspect,
                       "close_up": close_up})
    spec = {
        "name": "warehouse",
        "held_back": held_back,
        "size": [r2(v) for v in size],
        "ceiling_m": plan.ceiling,
        "wall_thickness_m": WALL_T,
        "origin": {"latitude": 47.397971057728974, "longitude": 8.546163739800146,
                   "elevation": 0.0},
        "inner_walls": [[r2(v) for v in f.rect(w)] for w in plan.walls],
        "racks": [dict(r, rect=[r2(v) for v in f.rect(r["rect"])]) for r in plan.racks],
        "pipes": pipes,
        "docks": [{"id": d, "at": [r2(v) for v in f.point(u, v)],
                   "heading_deg": f.heading_deg()} for d, u, v in plan.docks],
        "dock_size_m": 1.5,
        "clutter": clutter,
        "classes": ["pump", "compressor", "motor", "panel", "gauge", "valve", "extinguisher"],
        "assets": assets,
        "decor": [],
        "lights": lights,
        "faults": faults,
    }
    return spec


# --- the checks ----------------------------------------------------------------------------------

def _solids(spec):
    """(box, kind, id) of every solid that is in the way: walls, racks, machines and clutter."""
    lay = mw.Layout(spec)
    out = [(s.box, "building", s.id) for s in lay.building if s.collide and s.id != "ceiling"]
    for rack in spec["racks"]:
        x0, y0, x1, y1 = rack["rect"]
        out.append(((x0, y0, 0.0, x1, y1, float(rack["height_m"])), "rack", rack["id"]))
    for s in lay.machines:
        out.append((s.box, "machine", s.id))
    for s in lay.clutter:
        out.append((s.box, "clutter", s.id))
    return out


def _grid(spec, band, radius):
    """A free grid (list of bytearrays, GRID_M cells) for a robot of `radius` at heights `band`:
    every solid that reaches into the band, grown by the radius, is not free."""
    w, h = (float(v) for v in spec["size"])
    nx, ny = int(math.ceil(w / GRID_M)), int(math.ceil(h / GRID_M))
    free = [bytearray(b"\x01" * nx) for _ in range(ny)]
    for box, _, _ in _solids(spec):
        if not (box[2] < band[1] and box[5] > band[0]):
            continue
        i0 = max(0, int((box[0] - radius) / GRID_M))
        i1 = min(nx, int(math.ceil((box[3] + radius) / GRID_M)))
        j0 = max(0, int((box[1] - radius) / GRID_M))
        j1 = min(ny, int(math.ceil((box[4] + radius) / GRID_M)))
        for j in range(j0, j1):
            free[j][i0:i1] = bytes(i1 - i0)
    # the outer walls: the robot's radius from them
    k = int(math.ceil(radius / GRID_M))
    for j in range(ny):
        if j < k or j >= ny - k:
            free[j][:] = bytes(nx)
        else:
            free[j][:k] = bytes(k)
            free[j][nx - k:] = bytes(k)
    return free


def _reach(free, start):
    """The cells reachable from start (x, y in metres), 4-connected; a set of (i, j)."""
    ny, nx = len(free), len(free[0])
    i, j = int(start[0] / GRID_M), int(start[1] / GRID_M)
    if not (0 <= i < nx and 0 <= j < ny) or not free[j][i]:
        return set()
    seen = {(i, j)}
    todo = deque([(i, j)])
    while todo:
        i, j = todo.popleft()
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < nx and 0 <= b < ny and free[b][a] and (a, b) not in seen:
                seen.add((a, b))
                todo.append((a, b))
    return seen


def _near(seen, box, dist):
    """A reachable cell within dist of the box's footprint."""
    i0, i1 = int((box[0] - dist) / GRID_M), int((box[3] + dist) / GRID_M)
    j0, j1 = int((box[1] - dist) / GRID_M), int((box[4] + dist) / GRID_M)
    for j in range(j0, j1 + 1):
        for i in range(i0, i1 + 1):
            if (i, j) in seen:
                x, y = (i + 0.5) * GRID_M, (j + 0.5) * GRID_M
                dx = max(box[0] - x, 0.0, x - box[3])
                dy = max(box[1] - y, 0.0, y - box[4])
                if math.hypot(dx, dy) <= dist:
                    return True
    return False


def check(spec, rover_dock="D4", drone_dock="D1"):
    """What is wrong with a warehouse (a list of texts; empty: it passes)."""
    problems = []
    solids = _solids(spec)
    # no two solids overlap (walls meet walls; a part of one asset touches its other parts)
    asset_of = {}
    for a in spec["assets"]:
        for i in range(len(a["parts"])):
            asset_of[f"{a['id']}_{i + 1}"] = a["id"]
    for i, (a, ka, ia) in enumerate(solids):
        for b, kb, ib in solids[i + 1:]:
            if ka == "building" and kb == "building":
                continue
            if ia in asset_of and asset_of.get(ib) == asset_of[ia]:
                continue
            inside = all(a[k] < b[k + 3] - 1e-6 and b[k] < a[k + 3] - 1e-6 for k in range(3))
            if inside:
                problems.append(f"{ia} and {ib} overlap")
    docks = {d["id"]: d["at"] for d in spec["docks"]}
    size = spec["dock_size_m"] / 2 + 0.3
    for did, (x, y) in docks.items():
        pad = (x - size, y - size, 0.0, x + size, y + size, 2.0)
        for box, _, sid in solids:
            if all(pad[k] < box[k + 3] and box[k] < pad[k + 3] for k in range(3)):
                problems.append(f"dock {did} is not clear ({sid})")
    rover = _reach(_grid(spec, ROVER_BAND_M, ROVER_R_M), docks[rover_dock])
    if not rover:
        problems.append(f"the rover cannot stand on dock {rover_dock}")
    for did, (x, y) in docks.items():
        if rover and not _near(rover, (x, y, 0, x, y, 0), 0.3):
            problems.append(f"the rover cannot reach dock {did}")
    drone = _reach(_grid(spec, DRONE_BAND_M, DRONE_R_M), docks[drone_dock])
    if not drone:
        problems.append(f"the drone cannot fly from dock {drone_dock}")
    for a in spec["assets"]:
        boxes = [p["box"] for p in a["parts"]]
        box = ([min(b[k] for b in boxes) for k in range(3)]
               + [max(b[k + 3] for b in boxes) for k in range(3)])
        if box[2] < 0.5 or a["class"] in ON_WALL:
            reach = ROVER_SEES_WALL_M if a["class"] in ON_WALL else ROVER_SEES_M
            if rover and not _near(rover, box, reach):
                problems.append(f"the rover cannot get near {a['id']}")
        if drone and not _near(drone, box, DRONE_SEES_M):
            problems.append(f"the drone cannot get near {a['id']}")
    classes = {a["class"] for a in spec["assets"]}
    for cls in spec["classes"]:
        if cls not in classes:
            problems.append(f"no {cls}")
    return problems


# --- the files -----------------------------------------------------------------------------------

def text(name, seed, used_seed, spec):
    head = (f"# Generated by src/survey_patrol_bringup/scripts/make_layouts.py: warehouse {name},"
            f" seed {seed} (used: {used_seed}).\n"
            "# Do not edit: change make_layouts.py and run it again (docs/PLAN.md part 1, step 2)."
            "\n")
    if spec["held_back"]:
        head += ("# HELD BACK for the final test: never develop or tune on it (scenario.yaml "
                 "final_test).\n")
    return head + yaml.safe_dump(spec, sort_keys=False, default_flow_style=None, width=100)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--check", action="store_true",
                        help="exit 1 when a description is not what its seed makes")
    args = parser.parse_args(argv)
    stale = []
    for name, (seed, side, held_back) in WAREHOUSES.items():
        spec, used = generate(seed, side, held_back)
        content = text(name, seed, used, spec)
        path = os.path.join(mw.GENERATED, name, "warehouse.yaml")
        current = open(path).read() if os.path.exists(path) else None
        if current == content:
            continue
        if args.check:
            stale.append(name)
            continue
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as handle:
            handle.write(content)
        print(f"wrote {os.path.relpath(path, mw.PKG)} (seed {used}, docks {side})")
    if stale:
        print("not what make_layouts.py makes: " + ", ".join(stale), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
