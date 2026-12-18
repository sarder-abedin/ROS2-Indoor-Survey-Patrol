"""Is the rover's position right? (step L, docs/PLAN.md). No ROS here: tests/test_localization.py.

Three measures, at every lidar scan, all from the map, the lidar and the rover's size:

  on walls  the share of the scan's points that end on the map's walls, with the scan placed at
            AMCL's pose. A wrong pose (the rover was moved, AMCL took a look-alike place) puts
            the points beside the walls. A blocked or broken lidar gives no points.
  pinning   in which directions this scan fixes the position (pinning()). The scan is slid along
            DIRECTIONS directions (over 180 deg) and counted on the walls at each offset. Where
            walls cross a direction, the count has a clear peak: the scan fixes the position
            along it, and the peak's offset is how far AMCL's pose is off along it. Where all
            walls run along a direction (a long aisle seen from its middle), the count stays
            flat: the scan cannot tell where the rover is along it.
  spread    AMCL's own spread (2 sigma, the larger axis). Only an estimate from AMCL's settings,
            so it is used only along a direction the scan cannot fix.
  turn      the scan turned round the lidar (best_turn()): every heading TURN_MIN_DEG or more
            from AMCL's, in TURN_STEP_DEG steps. When the scan fits clearly better turned
            (share_sure or more, and turn_margin more than at AMCL's heading), AMCL's heading
            is wrong: lost. Run 2026-12-18 (the rover turned 90 deg by hand): 40 % at AMCL's
            heading, so only unsure; the rover drove on 28 s while AMCL was 2 to 7.6 m and
            90 deg off. Where the scan fits as well turned (a symmetric aisle, a square room)
            nothing is clearly better, and the check says nothing.

Three states:

  sure      the points fit (share_sure) and the position is known within keep_away: by the scan
            in every direction, or, where the scan cannot fix a direction, by AMCL's spread
  unsure    the rover drives on (Nav2 avoids obstacles with the live lidar whatever AMCL
            believes, and AMCL needs motion to correct itself), but takes no close-up
  lost      the points do not fit (below share_lost), the lidar sees almost nothing, or no scan
            came for scan_timeout_s: the rover stops

The limits (limits()) come from hardware.yaml, not from a run:
  near_m        a point is on a wall when a wall cell is within 3 x the lidar's noise (1 sigma),
                plus the map's cell, plus keep_away: a pose that far off still fits
  tight_m       for the pinning: 3 x the noise, plus the map's cell, plus the rover's travel
                during one scan (its top speed / the lidar's rate)
  keep_away     Nav2 keeps this much room beyond the footprint: a position error within it does
                not bring the body to a wall
  min_points    a tenth of the lidar's beams: fewer, and the scan tells nothing (a blocked lidar;
                a direction with fewer points that leave the walls when slid is not fixed)
  body          the rover's footprint seen from the lidar (hardware.lidar_body): points inside
                it are left out. They cannot be walls (Nav2 keeps the footprint clear), and
                counted at a wrong pose next to a wall they looked like walls: run
                20261218_101632, a box over the lidar, AMCL moved 0.7 m and the scan said sure
  share_sure, share_lost: PROPOSALS (0.5 and 0.25), not from the sensor or the size: how much of
                what the lidar sees is on the map depends on what was moved since the survey
                (people, pallets). The run logs the share, so the limits can be checked.
  turn_margin   PROPOSAL (0.25, the gap between share_lost and share_sure): how much better a
                turned scan must fit to call AMCL's heading wrong
A state gets worse when its reason holds for hold_s, and better when it holds for back_s: one
scan blurred in a fast turn does not stop the rover, one good scan does not start it again.
"""

import math

import numpy as np

from survey_patrol import hardware

SURE, UNSURE, LOST = "sure", "unsure", "lost"
RANK = {SURE: 0, UNSURE: 1, LOST: 2}
OCCUPIED = 65                 # map_server's trinary map: 100 occupied, 0 free, -1 unknown
DIRECTIONS = 8                # slid along every 22.5 deg: an aisle is at most 11.25 deg from one
TURN_STEP_DEG = 5             # the scan turned in these steps (best_turn)
# the scan turned from this far from AMCL's heading: a smaller heading error lowers the share,
# which the share limits catch
TURN_MIN_DEG = 15


def limits(hw, resolution_m):
    rover = hw["rover"]
    body, lidar = rover["body"], rover["lidar_2d"]
    return {
        "near_m": 3 * float(lidar["noise"]) + resolution_m + float(body["keep_away"]),
        "tight_m": 3 * float(lidar["noise"]) + resolution_m
        + float(rover["limits"]["speed"]) / float(lidar["rate"]),
        "keep_away_m": float(body["keep_away"]),
        "min_points": max(1, int(lidar["samples"]) // 10),
        "share_sure": 0.5,
        "share_lost": 0.25,
        "turn_margin": 0.25,
        "hold_s": 1.0,
        "back_s": 2.0,
        "scan_timeout_s": 1.0,
        "body": hardware.lidar_body(hw),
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
    """The share of points (N x 2, map frame) on a cell of near (near_walls)."""
    return float(on_cells(points, near, origin_xy, resolution_m).mean()) if len(points) else 0.0


def scan_in_map(ranges, angle_min, angle_increment, range_min, range_max, pose, body=None):
    """The scan's points (N x 2) in the map frame; pose: the lidar's (x, y, yaw) in the map.
    body (limits()["body"]): the points inside the rover's own footprint are left out."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    if body is not None:
        mx, my, myaw, fx, fy = body
        lx, ly = np.where(ok, r, 0.0) * np.cos(a), np.where(ok, r, 0.0) * np.sin(a)
        bx = mx + lx * math.cos(myaw) - ly * math.sin(myaw)
        by = my + lx * math.sin(myaw) + ly * math.cos(myaw)
        ok &= (np.abs(bx) > fx) | (np.abs(by) > fy)
    x, y, yaw = pose
    return np.stack([x + r[ok] * np.cos(a[ok] + yaw), y + r[ok] * np.sin(a[ok] + yaw)], axis=1)


def spread_m(covariance):
    """2 sigma of the position along the larger axis, from a 6 x 6 pose covariance (row-major,
    as PoseWithCovariance)."""
    xx, xy, yy = covariance[0], covariance[1], covariance[7]
    half_trace, det = (xx + yy) / 2, xx * yy - xy * xy
    largest = half_trace + math.sqrt(max(half_trace * half_trace - det, 0.0))
    return 2 * math.sqrt(max(largest, 0.0))


def on_cells(points, near, origin_xy, resolution_m):
    """For points (... x 2, map frame): True where the point is on a cell of near. Points off
    the map are not."""
    i = np.floor((points[..., 0] - origin_xy[0]) / resolution_m).astype(int)
    j = np.floor((points[..., 1] - origin_xy[1]) / resolution_m).astype(int)
    h, w = near.shape
    inside = (i >= 0) & (i < w) & (j >= 0) & (j < h)
    hits = np.zeros(points.shape[:-1], dtype=bool)
    hits[inside] = near[j[inside], i[inside]]
    return hits


def pinning(points, tight, origin_xy, resolution_m, tight_m, keep_away_m, min_points):
    """Per direction (DIRECTIONS, 0 to 180 deg in the map): (angle_deg, fixed, offset_m).
    The scan (points N x 2, map frame) is slid along the direction, -3 to +3 keep_away; at each
    offset its points on tight (near_walls at tight_m) are counted. The offsets where the count
    is within min_points of its best form the band where the scan fits: its middle is how far
    AMCL's pose is off along this direction. A scan always fits over 2 tight_m (its tolerance);
    the direction is fixed when the band is at most 2 (tight_m + keep_away) wide and does not
    reach the ends of the slide (walls only along the direction keep the count flat; look-alike
    places side by side give two far bands)."""
    k = int(round(3 * keep_away_m / resolution_m))
    offsets = resolution_m * np.arange(-k, k + 1)
    out = []
    for d in range(DIRECTIONS):
        a = math.pi * d / DIRECTIONS
        u = np.array([math.cos(a), math.sin(a)])
        shifted = points[None, :, :] + offsets[:, None, None] * u
        counts = on_cells(shifted, tight, origin_xy, resolution_m).sum(axis=1)
        good = np.nonzero(counts >= counts.max() - min_points)[0]
        lo, hi = offsets[good[0]], offsets[good[-1]]
        fixed = (good[0] > 0 and good[-1] < 2 * k
                 and hi - lo <= 2 * (tight_m + keep_away_m) + 1e-9)
        out.append((math.degrees(a), bool(fixed), float((lo + hi) / 2)))
    return out


def best_turn(points, centre_xy, near, origin_xy, resolution_m):
    """(turn_deg, share) of the best fit of the scan (points N x 2, map frame) turned round
    centre_xy (the lidar at AMCL's pose) by TURN_MIN_DEG .. 360 - TURN_MIN_DEG; None without
    points."""
    if not len(points):
        return None
    turns = np.radians(np.arange(TURN_MIN_DEG, 360 - TURN_MIN_DEG + 1, TURN_STEP_DEG))
    c, s = np.cos(turns)[:, None], np.sin(turns)[:, None]
    dx, dy = points[:, 0] - centre_xy[0], points[:, 1] - centre_xy[1]
    turned = np.stack([centre_xy[0] + c * dx - s * dy, centre_xy[1] + s * dx + c * dy], axis=-1)
    shares = on_cells(turned, near, origin_xy, resolution_m).mean(axis=1)
    i = int(np.argmax(shares))
    deg = round(math.degrees(turns[i]))
    return (deg - 360 if deg > 180 else deg), float(shares[i])


def judge(share, points, spread, pins, lim, turn=None):
    """(state, reason) of one scan. spread None: AMCL has not reported one yet. pins: pinning()
    of this scan; turn: best_turn() of it."""
    if points < lim["min_points"]:
        return LOST, f"the lidar sees almost nothing beyond the rover's footprint ({points} " \
                     f"points, fewer than {lim['min_points']})"
    if turn is not None and turn[1] >= lim["share_sure"] \
            and turn[1] - share >= lim["turn_margin"]:
        return LOST, f"the scan fits {turn[1]:.0%} turned {turn[0]:+.0f} deg and {share:.0%} " \
                     f"at AMCL's heading: AMCL's heading is wrong"
    if share < lim["share_lost"]:
        return LOST, f"{share:.0%} of the lidar's points on the map's walls (lost below " \
                     f"{lim['share_lost']:.0%})"
    if share < lim["share_sure"]:
        return UNSURE, f"{share:.0%} of the lidar's points on the map's walls (sure from " \
                       f"{lim['share_sure']:.0%})"
    keep = lim["keep_away_m"]
    off = max((abs(o) for _, fixed, o in pins if fixed), default=0.0)
    if off > keep:
        return UNSURE, f"the scan fits best {off:.2f} m from AMCL's pose (sure within " \
                       f"{keep:.2f} m)"
    loose = [a for a, fixed, _ in pins if not fixed]
    if not loose:
        return SURE, f"{share:.0%} of the lidar's points on the map's walls; the scan fixes " \
                     f"the place in every direction, within {off:.2f} m of AMCL's pose"
    along = f"the scan cannot fix the place along {', '.join(f'{a:.0f}' for a in loose)} deg " \
            f"(walls only along it, as in a long aisle)"
    if spread is None:
        return UNSURE, f"{along}, and AMCL has no spread yet"
    if spread > keep:
        return UNSURE, f"{along}, and AMCL's spread is {spread:.2f} m (sure up to {keep:.2f} m)"
    return SURE, f"{along}; AMCL's spread {spread:.2f} m"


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
