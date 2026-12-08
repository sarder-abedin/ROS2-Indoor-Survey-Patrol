"""Check 2 (docs/PLAN.md): before the dispatch, the rover finds its place on the shared map with
its lidar, and does not trust the pose its SLAM ended with.

    python -m screening.start_place MAP_YAML X Y YAW OUT_FILE

scripts/rover.sh runs it at the switch from the rover's SLAM to AMCL. X Y YAW is the pose the
rover's SLAM ended with (end_pose.yaml); OUT_FILE gets "x y yaw", the pose AMCL starts from.

Why: run 20261208_152130, the rover's SLAM jumped 2.2 m in one scan in the middle of its survey
and kept the error; AMCL started from that pose and the whole dispatch was 2.1 m off.

How: one lidar scan (/rover/localization/scan) is placed on the map's walls at many poses around
the SLAM pose (up to REACH_M and TURN_RAD away); the best few are refined by scan matching
(shared.MapMatcher). The SLAM pose is kept unless another place fits clearly better (BETTER):
in a warehouse many places look alike, and a jump to a look-alike is what went wrong.

The search (place_scan) has no ROS in it: tests/test_shared.py tests it.
"""

import math
import os
import sys

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from screening import shared as S  # noqa: E402

NS = "rover"
REACH_M, STEP_M = 3.0, 0.25           # the search: positions up to REACH_M from the SLAM pose
TURN_RAD, TURN_STEP_RAD = math.radians(15), math.radians(5)   # ... and headings
NEAR_M = 0.15                         # a scan point on a wall: one within this distance
GOOD_SHARE = 0.5                      # a place fits when this share of the scan is on walls
BETTER = 0.15                         # another place wins only by this much more
REFINE = 8                            # the best places refined by scan matching


def scan_points(ranges, angle_min, angle_increment, range_min, range_max):
    """The scan's points (N x 2) in the lidar's frame."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


def on_walls(points, matcher):
    """The share of points (N x 2, map frame) with a wall within NEAR_M."""
    q, _, ok = matcher.pairs(points)
    return float((ok & (np.hypot(*(points - q).T) <= NEAR_M)).mean()) if len(points) else 0.0


def place_scan(points, matcher, guess, reach_m=REACH_M, step_m=STEP_M, turn=TURN_RAD,
               turn_step=TURN_STEP_RAD):
    """Where the scan (points N x 2 in the rover's base frame) fits the map best, near guess
    (x, y, yaw: the SLAM pose). Returns {"pose", "share", "guess_share", "moved_m", "status"}:
      "kept"   the SLAM pose fits (refined by scan matching), no other place clearly better
      "moved"  another place fits clearly better (BETTER) and well (GOOD_SHARE)
      "no fit" no place fits well: the SLAM pose is returned as it is"""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)

    def refine(start):
        motion, _, share = matcher.match(S.transform(pts, start), centre=start[:2])
        return S.compose(motion, start), share

    kept, kept_share = refine(tuple(guess))
    offsets = np.arange(-reach_m, reach_m + 1e-9, step_m)
    turns = np.arange(-turn, turn + 1e-9, turn_step)
    scored = []
    for dx in offsets:
        for dy in offsets:
            if math.hypot(dx, dy) > reach_m:
                continue
            for dth in turns:
                cand = (guess[0] + dx, guess[1] + dy, guess[2] + dth)
                scored.append((on_walls(S.transform(pts, cand), matcher), cand))
    scored.sort(key=lambda s: -s[0])
    best, best_share = kept, kept_share
    for _, cand in scored[:REFINE]:
        pose, share = refine(cand)
        if share > best_share:
            best, best_share = pose, share
    moved = math.hypot(best[0] - guess[0], best[1] - guess[1])
    if best is not kept and best_share >= GOOD_SHARE and best_share >= kept_share + BETTER:
        status, pose, share = "moved", best, best_share
    elif kept_share >= GOOD_SHARE:
        status, pose, share = "kept", kept, kept_share
    else:
        status, pose, share = "no fit", tuple(guess), kept_share
    return {"pose": tuple(float(v) for v in pose), "share": share, "guess_share": kept_share,
            "moved_m": math.hypot(pose[0] - guess[0], pose[1] - guess[1]) if status != "no fit"
            else 0.0, "best_m": moved, "best_share": best_share, "status": status}


def read_scan(timeout_s=30.0):
    """One lidar scan from the running rover, as points in its base frame."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = Node("start_place")
    buffer = Buffer()
    TransformListener(buffer, node)
    got = []
    node.create_subscription(LaserScan, f"/{NS}/localization/scan", got.append,
                             qos_profile_sensor_data)
    end = node.get_clock().now().nanoseconds + timeout_s * 1e9
    points, mount = None, None
    try:
        while rclpy.ok() and node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(node, timeout_sec=0.2)
            if not got:
                continue
            scan = got[-1]
            try:
                tf = buffer.lookup_transform(f"{NS}/base_link", scan.header.frame_id, Time())
            except Exception:       # tf2 TransformException: the fixed transform not yet here
                continue
            t, r = tf.transform.translation, tf.transform.rotation
            mount = (t.x, t.y, math.atan2(2.0 * (r.w * r.z + r.x * r.y),
                                          1.0 - 2.0 * (r.y * r.y + r.z * r.z)))
            points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                 scan.range_min, scan.range_max)
            break
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if points is None:
        return None
    return S.transform(points, mount)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 5:
        print(__doc__.split("\n")[2].strip(), file=sys.stderr)
        return 2
    map_yaml, out = argv[0], argv[4]
    guess = tuple(float(v) for v in argv[1:4])
    points = read_scan()
    if points is None or len(points) < 20:
        print("start_place: WARN no lidar scan in 30 s (/rover/localization/scan): AMCL starts "
              "from the SLAM pose, NOT checked")
        return 1
    result = place_scan(points, S.MapMatcher(S.read_map(map_yaml)), guess)
    x, y, yaw = result["pose"]
    head = (f"start_place: the SLAM pose ({guess[0]:.2f}, {guess[1]:.2f}) m "
            f"{math.degrees(guess[2]):.0f} deg: {100 * result['guess_share']:.0f}% of the scan on "
            f"the map's walls; the best place within {REACH_M:g} m: "
            f"{100 * result['best_share']:.0f}%, {result['best_m']:.2f} m away")
    if result["status"] == "moved":
        print(f"{head}. WARN: the rover is NOT where its SLAM says: AMCL starts at ({x:.2f}, "
              f"{y:.2f}) m {math.degrees(yaw):.0f} deg, {result['moved_m']:.2f} m from it")
    elif result["status"] == "kept":
        print(f"{head}. The SLAM pose is right: AMCL starts at ({x:.2f}, {y:.2f}) m "
              f"{math.degrees(yaw):.0f} deg")
    else:
        print(f"{head}. WARN: no place fits the scan well: AMCL starts from the SLAM pose, NOT "
              "checked")
    with open(out, "w") as handle:
        handle.write(f"{x:.3f} {y:.3f} {yaw:.4f}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
