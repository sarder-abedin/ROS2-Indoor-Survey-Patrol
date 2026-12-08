"""The pure parts of the screening: from a detection in a picture to a point on the map, merging
the views of one asset, the fault table, and the score. Standard library only, so the tests run
without ROS, numpy or ultralytics.

Frames (the same as survey_camera.py writes them):
  camera     Gazebo's camera convention: x forward (the view), y left, z up
  picture    u to the right, v down, pixels; the ideal pinhole Gazebo renders
  map        the drone's SLAM map (<id>/map): its origin is the drone's start on its dock
  warehouse  the world of warehouse.yaml; map -> warehouse is the dock's pose, which the robots
             know (maps/warehouse_docks.yaml). Only the fault table and the score use it.
"""

import math


def rotate(q, v):
    """The vector v turned by the unit quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 q_vec x v ; v' = v + w t + q_vec x t
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def quaternion_rpy(roll, pitch, yaw):
    """(x, y, z, w) of Rz(yaw) Ry(pitch) Rx(roll). Pitch > 0 turns the x axis down."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def pinhole(width, height, hfov):
    """(fx, fy, cx, cy) of Gazebo's ideal camera: square pixels, the centre in the middle."""
    fx = (width / 2.0) / math.tan(hfov / 2.0)
    return fx, fx, width / 2.0, height / 2.0


def ray(u, v, k):
    """The view direction of picture point (u, v) in the camera frame, with x = 1."""
    fx, fy, cx, cy = k
    return 1.0, -(u - cx) / fx, -(v - cy) / fy


def depth_at(depth, box, k, k_depth, depth_size, grid=9, share=0.5, quantile=0.3):
    """The distance (along the camera's x) of the object in `box` (u0, v0, u1, v1) of the colour
    picture, from the depth picture `depth` (rows of metres; depth[v][u]).

    Both pictures come from the same place (survey_camera.py) but differ in size and field of
    view, so each sample point is moved through its view direction. Samples: a grid over the
    middle `share` of the box (the edges hold the background). The `quantile` (0.3) prefers the
    near values: what is in front of the background. None when fewer than 5 values are valid
    (outside the depth picture, nothing in range)."""
    u0, v0, u1, v1 = box
    du, dv = (u1 - u0) * share / 2, (v1 - v0) * share / 2
    mu, mv = (u0 + u1) / 2, (v0 + v1) / 2
    fx_d, fy_d, cx_d, cy_d = k_depth
    w, h = depth_size
    values = []
    for i in range(grid):
        for j in range(grid):
            u = mu - du + 2 * du * i / (grid - 1)
            v = mv - dv + 2 * dv * j / (grid - 1)
            _, y, z = ray(u, v, k)
            ud, vd = int(round(cx_d - fx_d * y)), int(round(cy_d - fy_d * z))
            if 0 <= ud < w and 0 <= vd < h:
                d = float(depth[vd][ud])
                if math.isfinite(d) and d > 0.05:
                    values.append(d)
    if len(values) < 5:
        return None
    values.sort()
    return values[int(quantile * (len(values) - 1))]


def to_map(u, v, d, k, position, orientation):
    """The map point at distance d (along the camera's x) behind picture point (u, v); the
    camera's pose in the map is `position` (x, y, z) and `orientation` (quaternion)."""
    r = ray(u, v, k)
    p = rotate(orientation, (r[0] * d, r[1] * d, r[2] * d))
    return position[0] + p[0], position[1] + p[1], position[2] + p[2]


def width_m(box, d, k):
    """The width of `box` in metres at distance d."""
    return (box[2] - box[0]) * d / k[0]


def map_to_warehouse(point, dock):
    """A map point (x, y[, z]) in the warehouse frame. dock = (x, y, heading_deg): where the
    drone started, which is the map's origin."""
    a = math.radians(dock[2])
    x, y = point[0], point[1]
    out = (dock[0] + x * math.cos(a) - y * math.sin(a), dock[1] + x * math.sin(a) + y * math.cos(a))
    return out + tuple(point[2:])


def quat_mul(a, b):
    """The quaternion a * b (x, y, z, w): b first, then a."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def read_corrections(path):
    """shared/corrections.csv (screening/shared_map.py): [(t, (tx, ty, th))] of the keyframes
    whose match was used, by time. [] when the file is not there."""
    try:
        with open(path) as handle:
            lines = handle.read().splitlines()[1:]
    except OSError:
        return []
    rows = []
    for line in lines:
        t, tx, ty, th, _, _, used = line.split(",")
        if used.strip() == "1":
            rows.append((float(t), (float(tx), float(ty), float(th))))
    return sorted(rows)


def correction_at(rows, t, max_gap_s=5.0):
    """The pose correction at time t: linear between the two keyframes around t, the nearer one
    alone past the ends, None when no keyframe is within max_gap_s."""
    if not rows:
        return None
    times = [r[0] for r in rows]
    import bisect
    i = bisect.bisect_left(times, t)
    if i < len(rows) and i > 0:
        (t0, a), (t1, b) = rows[i - 1], rows[i]
        if t1 - t0 <= 2 * max_gap_s and min(t - t0, t1 - t) <= max_gap_s:
            f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            dth = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2] + f * dth)
    j = min(range(len(rows)), key=lambda k: abs(times[k] - t))
    return rows[j][1] if abs(times[j] - t) <= max_gap_s else None


def corrected_pose(position, orientation, motion):
    """A camera pose (position x y z, quaternion) moved by a 2D motion (tx, ty, th) of the map:
    turned by th about the map's z axis through its origin, then moved by (tx, ty)."""
    tx, ty, th = motion
    c, s = math.cos(th), math.sin(th)
    x, y, z = position
    q = quat_mul((0.0, 0.0, math.sin(th / 2), math.cos(th / 2)), orientation)
    return (c * x - s * y + tx, s * x + c * y + ty, z), q


def baseline(members):
    """The largest distance between two camera places of an asset's views (m): one place seen
    twice is weak evidence; two places 1 m apart see the asset from two directions."""
    cams = [m["camera"] for m in members if "camera" in m]
    best = 0.0
    for i in range(len(cams)):
        for j in range(i + 1, len(cams)):
            best = max(best, math.dist(cams[i][:2], cams[j][:2]))
    return best


def merge(detections, radius=0.7, min_views=2):
    """One asset per object seen in several pictures.

    detections: dicts with "class", "at" (map x, y, z), "conf" and "size" (width in metres). The
    most confident first; a detection joins the nearest asset of its class within that asset's
    radius (radius, or 0.6 x the widest view of it for a large object such as the compressor,
    at most 2 m), else it starts a new one. Assets seen in fewer than `min_views` pictures are
    dropped (a single wrong detection). Returns dicts: class, at (median of the views), views,
    conf (the best), best (the best detection), members."""
    assets = []
    for det in sorted(detections, key=lambda d: -d["conf"]):
        best, best_dist = None, None
        for asset in assets:
            if asset["class"] != det["class"]:
                continue
            dist = math.dist(asset["at"][:2], det["at"][:2])
            if dist <= asset["radius"] and (best is None or dist < best_dist):
                best, best_dist = asset, dist
        if best is None:
            best = {"class": det["class"], "members": [], "radius": radius, "best": det,
                    "conf": det["conf"]}
            assets.append(best)
        best["members"].append(det)
        best["radius"] = max(best["radius"], min(2.0, 0.6 * det.get("size", 0.0)))
        best["at"] = tuple(_median([m["at"][i] for m in best["members"]]) for i in range(3))
    out = []
    for asset in assets:
        if len(asset["members"]) >= min_views:
            asset["views"] = len(asset["members"])
            out.append(asset)
    return out


def _median(values):
    values = sorted(values)
    n = len(values)
    return values[n // 2] if n % 2 else (values[n // 2 - 1] + values[n // 2]) / 2


def name_assets(assets, classes):
    """Ids pump_1, pump_2 ... in the order of `classes`, then x, then y (warehouse frame)."""
    order = sorted(assets, key=lambda a: (classes.index(a["class"]), round(a["at_wh"][0], 1),
                                          round(a["at_wh"][1], 1)))
    count = {}
    for asset in order:
        count[asset["class"]] = count.get(asset["class"], 0) + 1
        asset["id"] = f"{asset['class']}_{count[asset['class']]}"
    return order


def apply_faults(assets, faults, radius=1.5):
    """THE FAULT TABLE (scenario.yaml): the asset of the fault's class nearest to its `at`
    (warehouse frame), within `radius`, gets its "suspect" text and its "close_up" result.
    Returns the faults that matched no detected asset."""
    unmatched = []
    for fault in faults:
        near = [(math.dist(a["at_wh"][:2], fault["at"]), a) for a in assets
                if a["class"] == fault["class"] and "suspect" not in a]
        near = [pair for pair in near if pair[0] <= radius]
        if not near:
            unmatched.append(fault)
            continue
        asset = min(near, key=lambda pair: pair[0])[1]
        asset["suspect"] = fault["suspect"]
        asset["close_up"] = fault["close_up"]
    return unmatched


def box_distance(point, box):
    """The level (x, y) distance from a point to an asset's box [x0, y0, z0, x1, y1, z1]."""
    dx = max(box[0] - point[0], 0.0, point[0] - box[3])
    dy = max(box[1] - point[1], 0.0, point[1] - box[4])
    return math.hypot(dx, dy)


def score(found, truth, match_m=1.0):
    """The detector's score against THE TRUTH (maps/warehouse_assets.yaml): never used to make
    the asset list, only to grade it.

    found: dicts with "id", "class", "at_wh" (warehouse x, y). truth: its "assets" list. A found
    asset matches a true one of the same class when it is within `match_m` of its box; each true
    asset matches at most once, the nearest pairs first. Returns a dict: matches [(found id,
    true id, distance)], false (found ids that match nothing), missed (true ids), precision,
    recall."""
    pairs = []
    for f in found:
        for t in truth:
            if f["class"] == t["class"]:
                dist = box_distance(f["at_wh"], t["box"])
                if dist <= match_m:
                    pairs.append((dist, f["id"], t["id"]))
    used_f, used_t, matches = set(), set(), []
    for dist, fid, tid in sorted(pairs):
        if fid not in used_f and tid not in used_t:
            used_f.add(fid)
            used_t.add(tid)
            matches.append((fid, tid, dist))
    false = [f["id"] for f in found if f["id"] not in used_f]
    missed = [t["id"] for t in truth if t["id"] not in used_t]
    return {"matches": matches, "false": false, "missed": missed,
            "precision": len(matches) / len(found) if found else 0.0,
            "recall": len(matches) / len(truth) if truth else 0.0}
