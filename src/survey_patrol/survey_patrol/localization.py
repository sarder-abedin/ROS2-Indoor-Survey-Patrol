"""Is the rover's position right? (step L, docs/PLAN.md). No ROS here: tests/test_localization.py.

Two measures, at every lidar scan:

  on walls  the share of the scan's points that end on the map's walls, with the scan placed at
            the rover's pose (AMCL). A wrong pose (the rover was moved, AMCL took a look-alike
            place) puts the points beside the walls. A blocked or broken lidar gives no points.
  spread    AMCL's own spread of its position (2 sigma of its covariance, the larger axis).

Three states, from these:

  sure      the points fit (share_sure) and the spread is within keep_away
  unsure    neither sure nor lost: the rover takes no new goal
  lost      the points do not fit (below share_lost), the lidar sees almost nothing, or no scan
            came for scan_timeout_s: the rover stops

The limits (limits()) come from hardware.yaml, not from a run:
  near_m        a point is on a wall when a wall cell is within 3 x the lidar's noise (1 sigma),
                plus the map's cell, plus keep_away (below): a pose that far off still fits
  spread_sure_m keep_away: Nav2 keeps this much room beyond the footprint, so a position error
                within it does not bring the body to a wall. Both measures allow the same error
  min_points    a tenth of the lidar's beams: fewer, and the scan cannot tell where the rover is
  share_sure, share_lost: PROPOSALS (0.5 and 0.25), not from the sensor or the size: how much of
                what the lidar sees is on the map depends on what was moved since the survey
                (people, pallets). The run logs the share, so the limits can be checked.
A state gets worse when its reason holds for hold_s, and better when it holds for back_s: one
scan blurred in a fast turn does not stop the rover, one good scan does not start it again.
"""

import math

import numpy as np

SURE, UNSURE, LOST = "sure", "unsure", "lost"
RANK = {SURE: 0, UNSURE: 1, LOST: 2}
OCCUPIED = 65                 # map_server's trinary map: 100 occupied, 0 free, -1 unknown


def limits(hw, resolution_m):
    rover = hw["rover"]
    body, lidar = rover["body"], rover["lidar_2d"]
    return {
        "near_m": 3 * float(lidar["noise"]) + resolution_m + float(body["keep_away"]),
        "spread_sure_m": float(body["keep_away"]),
        "min_points": max(1, int(lidar["samples"]) // 10),
        "share_sure": 0.5,
        "share_lost": 0.25,
        "hold_s": 1.0,
        "back_s": 2.0,
        "scan_timeout_s": 1.0,
    }


def near_walls(cells, width, height, resolution_m, near_m):
    """A boolean grid (height x width, row 0 at the map's origin): True where an occupied cell
    is within near_m. cells: the map's data (row-major, as OccupancyGrid)."""
    wall = np.asarray(cells, dtype=np.int16).reshape(height, width) >= OCCUPIED
    r = int(math.ceil(near_m / resolution_m))
    near = np.zeros_like(wall)
    padded = np.pad(wall, r)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                near |= padded[r + dy:r + dy + height, r + dx:r + dx + width]
    return near


def share_on_walls(points, near, origin_xy, resolution_m):
    """The share of points (N x 2, map frame) on a cell of near (near_walls). Points off the
    map count as off the walls."""
    if len(points) == 0:
        return 0.0
    i = np.floor((points[:, 0] - origin_xy[0]) / resolution_m).astype(int)
    j = np.floor((points[:, 1] - origin_xy[1]) / resolution_m).astype(int)
    h, w = near.shape
    inside = (i >= 0) & (i < w) & (j >= 0) & (j < h)
    hits = np.zeros(len(points), dtype=bool)
    hits[inside] = near[j[inside], i[inside]]
    return float(hits.mean())


def scan_in_map(ranges, angle_min, angle_increment, range_min, range_max, pose):
    """The scan's points (N x 2) in the map frame; pose: the lidar's (x, y, yaw) in the map."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    x, y, yaw = pose
    return np.stack([x + r[ok] * np.cos(a[ok] + yaw), y + r[ok] * np.sin(a[ok] + yaw)], axis=1)


def spread_m(covariance):
    """2 sigma of the position along the larger axis, from a 6 x 6 pose covariance (row-major,
    as PoseWithCovariance)."""
    xx, xy, yy = covariance[0], covariance[1], covariance[7]
    half_trace, det = (xx + yy) / 2, xx * yy - xy * xy
    largest = half_trace + math.sqrt(max(half_trace * half_trace - det, 0.0))
    return 2 * math.sqrt(max(largest, 0.0))


def judge(share, points, spread, lim):
    """(state, reason) of one scan. spread None: AMCL has not reported one yet."""
    if points < lim["min_points"]:
        return LOST, f"the lidar sees almost nothing ({points} points, fewer than " \
                     f"{lim['min_points']})"
    if share < lim["share_lost"]:
        return LOST, f"{share:.0%} of the lidar's points on the map's walls (lost below " \
                     f"{lim['share_lost']:.0%})"
    if share < lim["share_sure"]:
        return UNSURE, f"{share:.0%} of the lidar's points on the map's walls (sure from " \
                       f"{lim['share_sure']:.0%})"
    if spread is None:
        return UNSURE, "no spread from AMCL yet"
    if spread > lim["spread_sure_m"]:
        return UNSURE, f"AMCL's spread {spread:.2f} m (sure up to {lim['spread_sure_m']:.2f} m)"
    return SURE, f"{share:.0%} of the lidar's points on the map's walls, AMCL's spread " \
                 f"{spread:.2f} m"


class Hold:
    """The published state: worse after the scans were worse for hold_s, better after they were
    better for back_s (a scan as good as the state resets both)."""

    def __init__(self, hold_s, back_s, state=UNSURE):
        self.hold_s, self.back_s = hold_s, back_s
        self.state = state
        self.worse, self.better = None, None      # since when the scans were worse, better

    def update(self, t, state):
        """The state at time t (s) given this scan's state; True when it changed."""
        if state == self.state:
            self.worse = self.better = None
            return False
        if RANK[state] > RANK[self.state]:
            self.better = None
            self.worse = t if self.worse is None else self.worse
            ready = t - self.worse >= self.hold_s
        else:
            self.worse = None
            self.better = t if self.better is None else self.better
            ready = t - self.better >= self.back_s
        if ready:
            self.state = state
            self.worse = self.better = None
        return ready
