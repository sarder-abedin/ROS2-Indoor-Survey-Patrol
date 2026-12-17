"""The rover's dispatch (step 6), without ROS: tested without ROS (tests/test_dispatch.py).

The ROS node dispatcher.py only moves messages in and out of these functions.

* Grid: the saved map as map_server sends it (nav_msgs/OccupancyGrid: 0 free, 100 occupied, -1
  unknown; row 0 at the map's origin).
* view_poses: where the rover can stand to take a close-up of an asset: free floor with room
  around it, at a few distances from the asset, with nothing between the rover and the asset,
  facing it. Nav2's planner then says which of them it can reach.
* visit_order: the order of the visits that takes least time: Google OR-Tools' routing solver on
  the lengths of Nav2's paths (ComputePathToPose) between the dock and the viewing places. The
  rover drives at one speed, so the shortest round trip is also the quickest.
* start_blocked / start_of: Nav2's "Start occupied" answer (the cell under the rover is marked
  as an obstacle), which its default tree does not recover from (see dispatcher.py unstick).
* escape_move: a way out checked against the rover's real body and the lidar (unstick).
"""

import math
import re

FREE, OCCUPIED, UNKNOWN = 0, 100, -1
UNREACHABLE_M = 1.0e4        # the cost of a leg Nav2 found no path for
# nav2_msgs ComputePathToPose error code: the planner's start cell is an obstacle. Nav2's default
# tree (WouldAPlannerRecoveryHelp) does no recovery for it: every goal fails at once
# (run 20261207_114622: after gauge_2 the rover failed every goal from (23.94, -3.79)).
START_OCCUPIED = 205
_START = re.compile(r"failed to plan from \(\s*(-?[\d.]+),\s*(-?[\d.]+)\)")


class Grid:
    """The saved map. data: OccupancyGrid's values, row-major, row 0 at origin_y."""

    def __init__(self, width, height, resolution, origin_x, origin_y, data):
        self.width, self.height, self.res = int(width), int(height), float(resolution)
        self.ox, self.oy = float(origin_x), float(origin_y)
        self.data = data
        if len(data) != self.width * self.height:
            raise ValueError(f"the map has {len(data)} cells, not {width} x {height}")

    def cell(self, x, y):
        """(column, row) of the map point (x, y), or None outside the map."""
        c, r = int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))
        if 0 <= c < self.width and 0 <= r < self.height:
            return c, r
        return None

    def value(self, x, y):
        cr = self.cell(x, y)
        return UNKNOWN if cr is None else self.data[cr[1] * self.width + cr[0]]

    def clear(self, x, y, radius_m):
        """Every cell within radius_m of (x, y) is known free floor."""
        n = int(math.ceil(radius_m / self.res))
        centre = self.cell(x, y)
        if centre is None:
            return False
        c0, r0 = centre
        for dr in range(-n, n + 1):
            for dc in range(-n, n + 1):
                if (dc * dc + dr * dr) * self.res ** 2 > radius_m ** 2:
                    continue
                c, r = c0 + dc, r0 + dr
                if not (0 <= c < self.width and 0 <= r < self.height):
                    return False
                if self.data[r * self.width + c] != FREE:
                    return False
        return True

    def sight(self, a, b, stop_short_m=0.5):
        """No occupied cell on the line from a to b, except in the last stop_short_m (the asset
        itself is occupied, and so is what it stands on or hangs from)."""
        length = math.dist(a, b)
        steps = int(length / (self.res / 2))
        for i in range(steps + 1):
            t = i / max(1, steps)
            if length * (1 - t) < stop_short_m:
                break
            if self.value(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])) == OCCUPIED:
                return False
        return True


def view_poses(grid, target, distances=(1.2, 1.6, 2.0, 2.5), directions=24, clearance_m=0.7):
    """Places (x, y, yaw) to take a close-up of the asset at target (x, y) from, best first:
    the nearest distance first; at one distance, the free directions in turn. Each place is free
    floor with clearance_m of free floor around it, sees the asset (sight), and faces it (yaw).
    clearance_m: the rover's footprint's half diagonal and 0.35 m of room (the dispatcher gives
    it from hardware.yaml; 0.7 for the old 0.5 m footprint). With 0.45 m (run
    20261207_112007) a place 0.45 m from Pump 2 lay in Nav2's inflated zone once the rover's own
    lidar saw the pump: the rover stood still next to it ("Failed to make progress")."""
    tx, ty = target[0], target[1]
    out = []
    for d in distances:
        for i in range(directions):
            a = 2 * math.pi * i / directions
            x, y = tx + d * math.cos(a), ty + d * math.sin(a)
            if grid.clear(x, y, clearance_m) and grid.sight((x, y), (tx, ty)):
                out.append((x, y, math.atan2(ty - y, tx - x)))
    return out


def pans_all_round(pan_range_deg):
    """True when the pan-tilt turns the camera all the way round (hardware.yaml pan_range):
    then the rover needs not face the asset."""
    return pan_range_deg[0] <= -179.0 and pan_range_deg[1] >= 179.0


def arrival_heading(path, fallback, back_m=0.3):
    """The heading the rover arrives with at the end of path ((x, y) points): from the point
    back_m before the end to the end. fallback when the path is shorter or missing."""
    if not path:
        return fallback
    ex, ey = path[-1]
    for x, y in reversed(path[:-1]):
        if math.hypot(ex - x, ey - y) >= back_m:
            return math.atan2(ey - y, ex - x)
    return fallback


def aim(pose, pivot, target, pan_range_deg, tilt_range_deg):
    """The pan-tilt angles (rad) that point the camera from the rover at pose (x, y, yaw, map)
    at target (x, y, z, map): (pan, tilt, in_reach). pivot is the tilt axis in the rover's body
    (x, y, z). pan + = to the left; tilt + = down (hardware.yaml). Angles past the ranges are
    cut to them, and in_reach is then False."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = x + c * pivot[0] - s * pivot[1], y + s * pivot[0] + c * pivot[1]
    dx, dy = target[0] - px, target[1] - py
    pan = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
    tz = target[2] if len(target) > 2 else pivot[2]
    tilt = -math.atan2(tz - pivot[2], math.hypot(dx, dy))
    out = []
    for angle, (low, high) in ((pan, pan_range_deg), (tilt, tilt_range_deg)):
        out.append(min(max(angle, math.radians(low)), math.radians(high)))
    return out[0], out[1], abs(out[0] - pan) < 1e-9 and abs(out[1] - tilt) < 1e-9


def distinct(poses, apart_m=1.0):
    """The poses in their order, without one closer than apart_m to a pose kept before it: other
    places to try when one fails are then really elsewhere, not the next 15 degrees of the same
    ring (0.3 m away, in front of the same obstacle)."""
    out = []
    for pose in poses:
        if all(math.dist(pose[:2], kept[:2]) >= apart_m for kept in out):
            out.append(pose)
    return out


def path_length(points):
    """The length of a path given as (x, y) points."""
    return sum(math.dist(points[i], points[i + 1]) for i in range(len(points) - 1))


def thin(points, every_m=0.5):
    """Every point at least every_m from the one kept before it, and the last one: a path short
    enough for a file and a drawing."""
    if not points:
        return []
    out = [points[0]]
    for p in points[1:]:
        if math.dist(p, out[-1]) >= every_m:
            out.append(p)
    if out[-1] != points[-1]:
        out.append(points[-1])
    return out


def visit_order(costs, time_limit_s=2.0):
    """The order of the places 1..n-1 that makes the shortest round trip from place 0 (the dock)
    and back. costs[i][j]: metres from i to j (None: Nav2 found no path). Google OR-Tools'
    routing solver: a first tour by the cheapest next leg, then guided local search for
    time_limit_s. Returns (order, metres); order holds the places 1..n-1 once each."""
    n = len(costs)
    if n <= 1:
        return [], 0.0
    if n == 2:
        return [1], _cost(costs, 0, 1) + _cost(costs, 1, 0)
    from ortools.constraint_solver import pywrapcp, routing_enums_pb2

    manager = pywrapcp.RoutingIndexManager(n, 1, 0)
    routing = pywrapcp.RoutingModel(manager)
    # OR-Tools wants whole numbers: centimetres
    cm = [[int(round(100 * _cost(costs, i, j))) for j in range(n)] for i in range(n)]
    leg = routing.RegisterTransitCallback(
        lambda a, b: cm[manager.IndexToNode(a)][manager.IndexToNode(b)])
    routing.SetArcCostEvaluatorOfAllVehicles(leg)
    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    params.local_search_metaheuristic = (
        routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH)
    params.time_limit.FromMilliseconds(int(1000 * time_limit_s))
    solution = routing.SolveWithParameters(params)
    if solution is None:
        order = list(range(1, n))
    else:
        order, index = [], routing.Start(0)
        while not routing.IsEnd(index):
            node = manager.IndexToNode(index)
            if node != 0:
                order.append(node)
            index = solution.Value(routing.NextVar(index))
    return order, tour_length(costs, order)


def tour_length(costs, order):
    """Metres of the round trip 0 -> order ... -> 0."""
    stops = [0] + list(order) + [0]
    return sum(_cost(costs, stops[i], stops[i + 1]) for i in range(len(stops) - 1))


def _cost(costs, i, j):
    c = costs[i][j]
    return UNREACHABLE_M if c is None else float(c)


def suspects(asset_list):
    """The assets the screening suspects (assets.yaml entries with a "suspect")."""
    return [a for a in asset_list.get("assets", []) if a.get("suspect")]


NOT_SURE = "not sure of its place"   # a stop's result: reached, but no close-up (step L)


def stop_line(asset, result):
    """The scenario tab's line for one visit."""
    if result == "not reached":
        return f"rover: could not reach {asset['id']}: no close-up"
    if result == NOT_SURE:
        return (f"rover: at {asset['id']}, but not sure where it stands (step L): no close-up "
                "(a picture tied to a wrong place is worse than none)")
    return (f"rover: at {asset['id']}, close-up taken: {result} "
            f"(suspected: {asset['suspect']})")


def start_blocked(code, why):
    """True when Nav2 refused a goal because the rover's own cell is marked as an obstacle."""
    return code == START_OCCUPIED or "Start occupied" in (why or "")


def start_of(why):
    """The (x, y) the planner started from, as its error message tells it, or None."""
    found = _START.search(why or "")
    return (float(found.group(1)), float(found.group(2))) if found else None


def escape_move(ranges, angle_min, increment, lidar_x, half_length, half_width,
                clearance_m=0.03, max_m=0.5, min_m=0.1, step_rad=math.radians(10)):
    """A way out for a rover that Nav2 will not move (it calls the rover's place an obstacle):
    (turn rad, distance m, turn_is_free), or None when no move is safe.

    It is checked against the rover's REAL body (half_length x half_width, no margin) and the
    lidar's points, not against Nav2's footprint: that footprint has a margin, and a rover whose
    footprint already touches an obstacle is refused every move by Nav2's own checks (run
    20261216_154343: the 0.5 m square overlapped a wall end by one map cell, the 0.4 m body was
    clear; the path follower and the backup both refused).
      turn: on the spot, only when no point is within the body's corners (+ clearance_m), else
            0. 0 rad is straight ahead, positive to the left.
      distance: the farthest the body can drive straight on (up to max_m) with clearance_m to
            every point. Only headings the lidar sees are tried (an unseen side is not free).
    The rover drives forward only."""
    points, valid = [], 0
    for i, r in enumerate(ranges):
        if r == math.inf:
            valid += 1                                   # a beam with no hit: free that way
        elif math.isfinite(r) and r > 0:
            valid += 1
            a = angle_min + i * increment
            points.append((lidar_x + r * math.cos(a), r * math.sin(a)))
    if not valid or increment <= 0:
        return None                                      # no usable scan: nothing is known
    corner = math.hypot(half_length, half_width) + clearance_m
    turn_free = all(math.hypot(x, y) > corner for x, y in points)
    seen_lo = angle_min + math.radians(20)
    seen_hi = angle_min + increment * (len(ranges) - 1) - math.radians(20)
    headings = [0.0]
    if turn_free:
        h = -math.pi
        while h <= math.pi:
            if seen_lo <= h <= seen_hi:
                headings.append(h)
            h += step_rad
    best = None
    for h in headings:
        c, s_ = math.cos(h), math.sin(h)
        room = max_m
        for x, y in points:
            u, v = x * c + y * s_, -x * s_ + y * c          # the point, seen along heading h
            if abs(v) <= half_width + clearance_m and u >= -half_length:
                room = min(room, u - half_length - clearance_m)
        if best is None or room > best[1] + 1e-6 or (
                abs(room - best[1]) <= 1e-6 and abs(h) < abs(best[0])):
            best = (h, room)
    if best is None or best[1] < min_m:
        return None
    return best[0], best[1], turn_free
