"""The pure parts of the shared map (docs/PLAN.md, option B): grids, scan matching against a map,
voxels, the rover's layer and the line-of-sight check. numpy only, so the tests run without ROS.

Frames: one, the drone's map frame (its origin is the drone's dock). A grid's cell (row, col) has
its centre at (origin_x + (col + 0.5) * res, origin_y + (row + 0.5) * res): row 0 is the LOWEST
y (map_server's pictures have row 0 at the top; read_map and write_map turn them).

Cell values: UNKNOWN -1, FREE 0, OCCUPIED 100 (as nav_msgs/OccupancyGrid).
"""

import math
import os

import numpy as np
import yaml

UNKNOWN, FREE, OCCUPIED = -1, 0, 100


# ------------------------------------------------------------------ grids
class Grid:
    """A 2D occupancy grid: data[row, col], row 0 at the lowest y."""

    def __init__(self, data, res, origin):
        self.data = np.asarray(data, dtype=np.int8)
        self.res = float(res)
        self.origin = (float(origin[0]), float(origin[1]))

    @property
    def shape(self):
        return self.data.shape

    def centres(self, mask):
        """(x, y) of the centre of every cell where mask is true: N x 2."""
        rows, cols = np.nonzero(mask)
        return np.stack([self.origin[0] + (cols + 0.5) * self.res,
                         self.origin[1] + (rows + 0.5) * self.res], axis=1)

    def cell(self, points):
        """(rows, cols, inside) of the cells holding the points (N x 2)."""
        cols = np.floor((points[:, 0] - self.origin[0]) / self.res).astype(np.int64)
        rows = np.floor((points[:, 1] - self.origin[1]) / self.res).astype(np.int64)
        inside = (rows >= 0) & (rows < self.shape[0]) & (cols >= 0) & (cols < self.shape[1])
        return rows, cols, inside

    def mark(self, points, value):
        """Set the cells holding the points to value."""
        rows, cols, inside = self.cell(np.asarray(points, dtype=float).reshape(-1, 2))
        self.data[rows[inside], cols[inside]] = value

    def lookup(self, points, outside=UNKNOWN):
        rows, cols, inside = self.cell(points)
        out = np.full(len(points), outside, dtype=np.int16)
        out[inside] = self.data[rows[inside], cols[inside]]
        return out


def read_pgm(path):
    """A binary (P5) or text (P2) PGM: (pixels, maxval), row 0 at the top."""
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


def read_map(map_yaml):
    """A map_server map (yaml + picture) as a Grid, with map_server's rules (negate, thresholds).
    A turned origin (origin yaw) is not supported: slam_toolbox's maps have none."""
    with open(map_yaml) as handle:
        meta = yaml.safe_load(handle)
    image = meta["image"]
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image)
    pixels, maxval = read_pgm(image)
    if len(meta["origin"]) > 2 and abs(float(meta["origin"][2])) > 1e-6:
        raise ValueError(f"{map_yaml}: a turned origin is not supported")
    shade = pixels.astype(float) / maxval
    occ = shade if int(meta.get("negate", 0)) else 1.0 - shade
    data = np.full(pixels.shape, UNKNOWN, dtype=np.int8)
    data[occ > float(meta.get("occupied_thresh", 0.65))] = OCCUPIED
    data[occ < float(meta.get("free_thresh", 0.25))] = FREE
    return Grid(data[::-1], float(meta["resolution"]), meta["origin"][:2])


def write_map(grid, map_yaml):
    """grid as map_server's trinary map: <name>.pgm (occupied 0, free 254, unknown 205) and
    <name>.yaml. free_thresh 0.15 puts 205 (0.196) into unknown under any map_server version."""
    base = os.path.splitext(map_yaml)[0]
    pixels = np.full(grid.shape, 205, dtype=np.uint8)
    pixels[grid.data == FREE] = 254
    pixels[grid.data == OCCUPIED] = 0
    pixels = pixels[::-1]
    with open(base + ".pgm", "wb") as handle:
        handle.write(f"P5\n{grid.shape[1]} {grid.shape[0]}\n255\n".encode())
        handle.write(pixels.tobytes())
    meta = {"image": os.path.basename(base) + ".pgm", "mode": "trinary",
            "resolution": grid.res, "origin": [grid.origin[0], grid.origin[1], 0.0],
            "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.15}
    with open(map_yaml, "w") as handle:
        yaml.safe_dump(meta, handle, default_flow_style=None, sort_keys=False)


def union_grid(grids, res):
    """An empty (unknown) grid at res that covers every grid in grids."""
    x0 = min(g.origin[0] for g in grids)
    y0 = min(g.origin[1] for g in grids)
    x1 = max(g.origin[0] + g.shape[1] * g.res for g in grids)
    y1 = max(g.origin[1] + g.shape[0] * g.res for g in grids)
    shape = (int(math.ceil((y1 - y0) / res)), int(math.ceil((x1 - x0) / res)))
    return Grid(np.full(shape, UNKNOWN, dtype=np.int8), res, (x0, y0))


# ------------------------------------------------------------------ rigid motions (2D)
def transform(points, motion):
    """points (N x 2, or N x 3: z kept) turned by th about the origin, then moved by (tx, ty)."""
    tx, ty, th = motion
    c, s = math.cos(th), math.sin(th)
    out = np.array(points, dtype=float, copy=True)
    x, y = out[:, 0].copy(), out[:, 1].copy()
    out[:, 0] = c * x - s * y + tx
    out[:, 1] = s * x + c * y + ty
    return out


def compose(a, b):
    """The motion a after b."""
    moved = transform(np.array([[b[0], b[1]]]), a)[0]
    return float(moved[0]), float(moved[1]), _wrap(a[2] + b[2])


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ------------------------------------------------------------------ matching against a map
class MapMatcher:
    """Scan matching of points against the occupied cells of a grid (point-to-line ICP).

    For each grid cell it keeps the nearest occupied cell within max_m (found by spreading the
    nearest one cell at a time, whole arrays at once) and the wall's normal at each occupied cell
    (from the spread of the occupied cells around it)."""

    def __init__(self, grid, max_m=1.0, normal_cells=3):
        self.grid = grid
        occ = grid.data == OCCUPIED
        self.nearest_r, self.nearest_c = _nearest(occ, int(math.ceil(max_m / grid.res)))
        self.normal = _normals(occ, normal_cells)
        self.count = int(occ.sum())

    def pairs(self, points):
        """For each point: the nearest wall point q (N x 2), its normal n (N x 2), and whether
        there is one (N)."""
        rows, cols, inside = self.grid.cell(points)
        ok = inside.copy()
        nr = np.full(len(points), -1, dtype=np.int64)
        nc = np.full(len(points), -1, dtype=np.int64)
        nr[inside] = self.nearest_r[rows[inside], cols[inside]]
        nc[inside] = self.nearest_c[rows[inside], cols[inside]]
        ok &= nr >= 0
        q = np.zeros((len(points), 2))
        n = np.zeros((len(points), 2))
        res, (ox, oy) = self.grid.res, self.grid.origin
        q[ok, 0] = ox + (nc[ok] + 0.5) * res
        q[ok, 1] = oy + (nr[ok] + 0.5) * res
        n[ok] = self.normal[nr[ok], nc[ok]]
        return q, n, ok

    def match(self, points, guess=(0.0, 0.0, 0.0), iterations=30, max_d=(1.0, 0.3), keep=0.8,
              point_weight=0.1, centre=(0.0, 0.0)):
        """The motion (tx, ty, th) that puts points (N x 2) on the walls, from guess.

        Each step turns about `centre` (give the sensor's position): a turn about the map's
        origin, 40 m away, would move the points metres for a small turn, and the steps would
        mix turn and shift. The motion returned is, as always, a turn about the map's origin
        then a shift (transform()).

        Returns (motion, rms m, share of points within 0.15 m of a wall after it). The
        distance to pair up shrinks from max_d[0] to max_d[1]; the worst (1 - keep) of the pairs
        are left out each round (moving objects, things the map lacks). point_weight adds a
        little point-to-point pull, so a long corridor (no wall across it) does not run away."""
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        motion = tuple(float(v) for v in guess)
        if len(pts) < 10 or self.count < 10:
            return motion, math.inf, 0.0
        for i in range(iterations):
            limit = max_d[0] + (max_d[1] - max_d[0]) * min(1.0, i / max(1, iterations // 2))
            moved = transform(pts, motion)
            q, n, ok = self.pairs(moved)
            d = np.hypot(*(moved - q).T)
            ok &= d <= limit
            if ok.sum() < 10:
                break
            idx = np.nonzero(ok)[0]
            cut = np.quantile(d[idx], keep)
            idx = idx[d[idx] <= cut]
            p, qq, nn = moved[idx], q[idx], n[idx]
            # rows: n . (dt + dth * J (p - c)) = n . (q - p);  J r = (-r_y, r_x)
            jp = np.stack([-(p[:, 1] - centre[1]), p[:, 0] - centre[0]], axis=1)
            a_line = np.stack([nn[:, 0], nn[:, 1], (nn * jp).sum(axis=1)], axis=1)
            b_line = (nn * (qq - p)).sum(axis=1)
            w = math.sqrt(point_weight)
            a_px = w * np.stack([np.ones(len(p)), np.zeros(len(p)), jp[:, 0]], axis=1)
            a_py = w * np.stack([np.zeros(len(p)), np.ones(len(p)), jp[:, 1]], axis=1)
            a = np.vstack([a_line, a_px, a_py])
            b = np.concatenate([b_line, w * (qq[:, 0] - p[:, 0]), w * (qq[:, 1] - p[:, 1])])
            step, *_ = np.linalg.lstsq(a, b, rcond=None)
            # the step turned about the centre: as a turn about the origin, then a shift
            c, s = math.cos(step[2]), math.sin(step[2])
            step = (float(step[0] + centre[0] - (c * centre[0] - s * centre[1])),
                    float(step[1] + centre[1] - (s * centre[0] + c * centre[1])), float(step[2]))
            motion = compose(step, motion)
            if math.hypot(step[0], step[1]) < 1e-4 and abs(step[2]) < 1e-5:
                break
        moved = transform(pts, motion)
        q, n, ok = self.pairs(moved)
        d = np.hypot(*(moved - q).T)
        near = ok & (d <= 0.15)
        rms = float(np.sqrt(np.mean(d[near] ** 2))) if near.any() else math.inf
        return motion, rms, float(near.mean())


def _shift(a, dr, dc, fill):
    out = np.full_like(a, fill)
    h, w = a.shape
    rs, rd = (slice(dr, h), slice(0, h - dr)) if dr >= 0 else (slice(0, h + dr), slice(-dr, h))
    cs, cd = (slice(dc, w), slice(0, w - dc)) if dc >= 0 else (slice(0, w + dc), slice(-dc, w))
    out[rs, cs] = a[rd, cd]
    return out


def _nearest(occ, max_cells):
    """(rows, cols) of the nearest occupied cell for every cell (-1: none within max_cells)."""
    h, w = occ.shape
    rr, cc = np.indices((h, w))
    nr = np.where(occ, rr, -1)
    nc = np.where(occ, cc, -1)
    best = np.where(occ, 0.0, np.inf)
    for _ in range(max_cells + 1):
        changed = False
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            cr, ccn = _shift(nr, dr, dc, -1), _shift(nc, dr, dc, -1)
            have = cr >= 0
            dist = np.where(have, np.hypot(rr - cr, cc - ccn), np.inf)
            better = dist < best - 1e-9
            if better.any():
                changed = True
                best = np.where(better, dist, best)
                nr = np.where(better, cr, nr)
                nc = np.where(better, ccn, nc)
        if not changed:
            break
    far = best > max_cells
    nr[far], nc[far] = -1, -1
    return nr, nc


def _box_sum(a, k):
    """The sum of a over the (2k+1) x (2k+1) square around each cell."""
    p = np.pad(a, k)
    c = np.zeros((p.shape[0] + 1, p.shape[1] + 1))
    c[1:, 1:] = p.cumsum(0).cumsum(1)
    n = 2 * k + 1
    return c[n:, n:] - c[:-n, n:] - c[n:, :-n] + c[:-n, :-n]


def _normals(occ, k):
    """The unit normal of the wall at each occupied cell (rows, cols, 2: x, y), from the spread
    of the occupied cells in the (2k+1)-square around it; zero where it is not clear."""
    h, w = occ.shape
    rr, cc = np.indices((h, w)).astype(float)
    o = occ.astype(float)
    n = _box_sum(o, k)
    with np.errstate(invalid="ignore", divide="ignore"):
        mx, my = _box_sum(o * cc, k) / n, _box_sum(o * rr, k) / n
        sxx = _box_sum(o * cc * cc, k) / n - mx * mx
        syy = _box_sum(o * rr * rr, k) / n - my * my
        sxy = _box_sum(o * cc * rr, k) / n - mx * my
    major = 0.5 * np.arctan2(2 * sxy, sxx - syy)
    out = np.stack([-np.sin(major), np.cos(major)], axis=-1)
    out[~occ | (n < 3) | ~np.isfinite(major)] = 0.0
    return out


# ------------------------------------------------------------------ voxels
class Voxels:
    """Occupied 3D cells (voxel_m cubes) from many lidar keyframes. A cell counts only when
    min_keyframes keyframes hit it (one stray hit or a robot passing once is not a wall)."""

    def __init__(self, voxel_m=0.1):
        self.voxel_m = float(voxel_m)
        self.hits = {}           # key (ix, iy, iz) -> number of keyframes that hit it

    def add(self, points):
        keys = np.unique(np.floor(np.asarray(points, dtype=float) / self.voxel_m)
                         .astype(np.int64), axis=0)
        for key in map(tuple, keys):
            self.hits[key] = self.hits.get(key, 0) + 1

    def occupied(self, min_keyframes=2):
        """The occupied cells' keys: K x 3 (int)."""
        keys = [k for k, n in self.hits.items() if n >= min_keyframes]
        return np.array(keys, dtype=np.int64).reshape(-1, 3)

    def centres(self, keys):
        return (np.asarray(keys, dtype=float) + 0.5) * self.voxel_m


def floor_height(points, step_m=0.02, search=(-1.0, 1.0), min_count=1):
    """The floor's z in the map frame: the most common z of the points between search[0] and
    search[1]. The map's z is the height above the drone's body at its start (PX4's local
    frame), not above the floor. None when no point is there, or fewer than min_count in the
    most common step."""
    z = np.asarray(points, dtype=float).reshape(-1, 3)[:, 2]
    z = z[(z >= search[0]) & (z <= search[1])]
    if len(z) == 0:
        return None
    counts, edges = np.histogram(z, bins=np.arange(search[0], search[1] + step_m, step_m))
    i = int(np.argmax(counts))
    if counts[i] < min_count:
        return None
    return float((edges[i] + edges[i + 1]) / 2)


def band(centres, low_m, high_m):
    """The (x, y) of the voxel centres between low_m and high_m above the floor."""
    keep = (centres[:, 2] >= low_m) & (centres[:, 2] <= high_m)
    return centres[keep, :2]


def remove_near_track(centres, track_xy, radius_m=0.35, below_m=0.8):
    """Leave out voxels lower than below_m within radius_m of where the rover drove: the rover
    itself, seen by the drone's lidar, is not an obstacle."""
    if len(track_xy) == 0 or len(centres) == 0:
        return centres
    keep = np.ones(len(centres), dtype=bool)
    low = np.nonzero(centres[:, 2] < below_m)[0]
    track = np.asarray(track_xy, dtype=float)
    for start in range(0, len(low), 4096):
        idx = low[start:start + 4096]
        d = np.hypot(centres[idx, 0:1] - track[:, 0], centres[idx, 1:2] - track[:, 1])
        keep[idx[d.min(axis=1) <= radius_m]] = False
    return centres[keep]


def disc_mark(grid, points, radius_m, value):
    """Set every cell within radius_m of a point to value."""
    k = int(math.ceil(radius_m / grid.res))
    offsets = [(dr, dc) for dr in range(-k, k + 1) for dc in range(-k, k + 1)
               if math.hypot(dr, dc) * grid.res <= radius_m]
    rows, cols, inside = grid.cell(np.asarray(points, dtype=float).reshape(-1, 2))
    rows, cols = rows[inside], cols[inside]
    h, w = grid.shape
    for dr, dc in offsets:
        r, c = rows + dr, cols + dc
        ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
        grid.data[r[ok], c[ok]] = value


def rover_layer(shape_grid, low_obstacles, floor_seen, rover_map=None, track_xy=(),
                rover_radius_m=0.3):
    """The rover's map: a copy of shape_grid's size, all unknown, then
      free      where the drone's lidar hit the floor (floor_seen, x y; each hit frees its cell
                and the 8 around it), where the rover's own map is free, and under its track
      occupied  the drone's voxels at the rover's height (low_obstacles, x y) and the rover's
                own map's occupied cells (both win over free)."""
    g = Grid(np.full(shape_grid.shape, UNKNOWN, dtype=np.int8), shape_grid.res, shape_grid.origin)
    disc_mark(g, floor_seen, 1.5 * g.res, FREE)
    if rover_map is not None:
        g.mark(rover_map.centres(rover_map.data == FREE), FREE)
    disc_mark(g, track_xy, rover_radius_m, FREE)
    g.mark(low_obstacles, OCCUPIED)
    if rover_map is not None:
        g.mark(rover_map.centres(rover_map.data == OCCUPIED), OCCUPIED)
    return g


def agreement(points, matcher, within_m=0.1, near_m=0.5):
    """How well points (N x 2) lie on matcher's walls: (median distance m, share within
    within_m) over the points that have a wall within near_m."""
    q, _, ok = matcher.pairs(points)
    d = np.hypot(*(points - q).T)
    ok &= d <= near_m
    if not ok.any():
        return math.inf, 0.0
    return float(np.median(d[ok])), float((d[ok] <= within_m).mean())


SQUARE_M = 10.0            # the rover's map is checked in squares this large ...
SQUARE_NEAR_M = 0.3        # ... a rover wall agrees when a drone wall is this near ...
SQUARE_GOOD_SHARE = 0.5    # ... and a square fails when fewer of its walls agree
SQUARE_MIN_WALLS = 20      # a square with fewer rover wall cells (1 m of wall) is not judged
SQUARE_DRONE_MARGIN_M = 2.0  # the drone saw a square when it has walls in it or this near


def check_squares(rover_walls, drone_walls, matcher, size_m=SQUARE_M, near_m=SQUARE_NEAR_M,
                  good_share=SQUARE_GOOD_SHARE, min_walls=SQUARE_MIN_WALLS,
                  margin_m=SQUARE_DRONE_MARGIN_M):
    """The rover's map against the drone's, square by square: {(x0, y0): (status, n, share)}
    for each size_m square that holds rover walls.

    The drone's map is the reference (it passed its truth check in every run). One fit over the
    whole map hides a part that is metres off when that part is small: run 20261208_152130, the
    rover's SLAM jumped 2.2 m and drew its walls again 1 to 2 m off, and the whole map's median
    stayed 0.05 m. Square by square it shows. status:
      "ok"           at least good_share of the square's rover walls (N x 2) have a drone wall
                     (matcher, the drone's walls at the rover's height) within near_m
      "off"          fewer: the rover's pose was wrong while it drew them
      "not checked"  the drone has no wall (drone_walls, N x 2) in the square or within
                     margin_m of it: nothing to compare with
      "few"          fewer than min_walls rover walls: too few to judge"""
    pts = np.asarray(rover_walls, dtype=float).reshape(-1, 2)
    if not len(pts):
        return {}
    drone = np.asarray(drone_walls, dtype=float).reshape(-1, 2)
    q, _, ok = matcher.pairs(pts)
    near = ok & (np.hypot(*(pts - q).T) <= near_m)
    keys = np.floor(pts / size_m).astype(np.int64)
    out = {}
    for key in sorted({tuple(int(v) for v in k) for k in keys}):
        inside = (keys[:, 0] == key[0]) & (keys[:, 1] == key[1])
        n = int(inside.sum())
        share = float(near[inside].mean())
        x0, y0 = key[0] * size_m, key[1] * size_m
        seen = ((drone[:, 0] >= x0 - margin_m) & (drone[:, 0] < x0 + size_m + margin_m)
                & (drone[:, 1] >= y0 - margin_m) & (drone[:, 1] < y0 + size_m + margin_m))
        if not seen.any():
            status = "not checked"
        elif n < min_walls:
            status = "few"
        else:
            status = "ok" if share >= good_share else "off"
        out[(x0, y0)] = (status, n, share)
    return out


def in_squares(points, squares, size_m=SQUARE_M):
    """Which points (N x 2) lie in one of the squares (their (x0, y0) corners)."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if not len(pts) or not squares:
        return np.zeros(len(pts), dtype=bool)
    keys = np.floor(pts / size_m).astype(np.int64)
    wanted = np.array([[round(x / size_m), round(y / size_m)] for x, y in squares], dtype=np.int64)
    big = 1 << 20
    return np.isin(keys[:, 0] * big + keys[:, 1], wanted[:, 0] * big + wanted[:, 1])


def without_squares(grid, squares, size_m=SQUARE_M):
    """grid with every cell in the squares set to unknown (a copy)."""
    out = Grid(grid.data.copy(), grid.res, grid.origin)
    if squares:
        rows, cols = np.indices(grid.shape)
        centres = np.stack([grid.origin[0] + (cols.ravel() + 0.5) * grid.res,
                            grid.origin[1] + (rows.ravel() + 0.5) * grid.res], axis=1)
        out.data.ravel()[in_squares(centres, squares, size_m)] = UNKNOWN
    return out


# ------------------------------------------------------------------ line of sight
def hidden(camera, point, occupied_keys, voxel_m, margin_m=0.3, step_m=None):
    """True when an occupied voxel lies on the line from camera to point (x y z), more than
    margin_m from both ends: the camera could not have seen the point (it is behind a wall)."""
    camera, point = np.asarray(camera, dtype=float), np.asarray(point, dtype=float)
    length = float(np.linalg.norm(point - camera))
    step = step_m or voxel_m / 2
    if length <= 2 * margin_m:
        return False
    t = np.arange(margin_m, length - margin_m, step) / length
    samples = camera + t[:, None] * (point - camera)
    keys = np.floor(samples / voxel_m).astype(np.int64)
    return any(tuple(k) in occupied_keys for k in keys)
