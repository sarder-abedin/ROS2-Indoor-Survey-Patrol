"""The shared map (docs/PLAN.md, option B): after both surveys, one map from all their data.

    python -m screening.shared_map [RUN_FOLDER]      (default: ~/survey_logs/latest)

scripts/rover.sh runs it (the map_rover part) when the drone's and the rover's surveys are over.

Reads, in <run>/survey/:
  map.yaml                the drone's SLAM map (the slice at the flying height), final
  bag                     the drone's 3D lidar keyframes (survey/cloud + survey/cloud_origin,
                          survey_patrol's survey_cloud), stamped by the computer's clock, and
                          slam_toolbox's own poses (slam_toolbox/new_node_event: each new scan's
                          pose when it was added; slam_toolbox/pose_graph: all of them as
                          corrected, after each loop closure)
  rover/map.yaml          the rover's SLAM map (the floor level, at its lidar's height)
  rover/track.csv         where the rover drove
Writes <run>/survey/shared/:
  corrections.csv         per SLAM scan (node): the motion SLAM itself gave that pose since it was
                          added (its loop closures). A keyframe or a picture was stamped with
                          SLAM's pose of its moment, so it moves with the last node before it.
                          The screening corrects the pictures' poses with it.
  voxels.npz              the occupied 0.1 m voxels (keys, voxel_m), from the corrected keyframes,
                          without the rover where it drove
  rover_map.yaml/.pgm     the rover's map: occupied where the rover's map or the drone's voxels at
                          0.1 to 0.7 m have something; free where the rover drove or saw free
                          floor, or the drone's lidar hit the floor; unknown elsewhere
  shared.txt              the numbers, one "shared: ..." line each (the scenario tab shows them)

No ROS is needed but rosbag2_py for the keyframes (a run without them gets no voxels).
"""

import argparse
import csv
import math
import os
import sys

import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from screening import assets as geo  # noqa: E402
from screening import common  # noqa: E402
from screening import shared as S  # noqa: E402

NS = "drone"
CLOUD, ORIGIN = f"/{NS}/survey/cloud", f"/{NS}/survey/cloud_origin"
NODES, GRAPH = f"/{NS}/slam_toolbox/new_node_event", f"/{NS}/slam_toolbox/pose_graph"
SLICE_BELOW_M, SLICE_ABOVE_M = 0.5, 0.3     # launch/drone_slam.launch.py: the map's slice
# above the floor (shared.floor_height finds the floor's z in the map frame)
LOW_BAND_M = (0.1, 0.7)                     # what the rover bumps into (body, mast, camera)
FLOOR_BAND_M = (-0.08, 0.06)                # a lidar hit here is the floor: free below the drone
GOOD_SHARE = 0.5                            # the rover map's match is used above this share
ROVER_MAX_SHIFT_M, ROVER_MAX_TURN = 1.0, math.radians(5)
FLOOR_MIN_POINTS = 50                       # a keyframe's floor: at least this many hits in it
TRUTH_GAP_S = 0.6                           # drone_truth.csv has a row each 0.5 s


def read_recording(bag):
    """The drone's recording: {"keyframes": [(stamp_s, origin xyz, points N x 3)],
    "nodes": {id: (stamp_s, (x, y, yaw))}, "graph": {id: (x, y, yaw)} or None, "graphs": n}.

    nodes: each SLAM scan's pose when slam_toolbox added it (new_node_event), the pose the TF
    map -> odom was set from. graph: the last pose_graph, every node as corrected by the loop
    closures; None when slam_toolbox never published one (no loop closure, or a survey from
    before these topics were recorded)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    out = {"keyframes": [], "nodes": {}, "graph": None, "graphs": 0}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in (CLOUD, ORIGIN, NODES, GRAPH)}
    if not types:
        return out
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    clouds, origins = {}, {}
    while reader.has_next():
        topic, data, _ = reader.read_next()[:3]
        msg = deserialize_message(data, types[topic])
        if topic == NODES:
            out["nodes"][msg.new_node_id] = (msg.stamp.sec + msg.stamp.nanosec * 1e-9,
                                             pose2d(msg.pose))
            continue
        if topic == GRAPH:
            out["graph"] = {n.node_id: pose2d(n.pose) for n in msg.nodes}
            out["graphs"] += 1
            continue
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic == CLOUD:
            clouds[stamp] = cloud_xyz(msg)
        else:
            p = msg.pose.position
            origins[stamp] = (p.x, p.y, p.z)
    out["keyframes"] = [(t, origins[t], clouds[t]) for t in sorted(clouds) if t in origins]
    return out


def pose2d(pose):
    """(x, y, yaw) of a geometry_msgs/Pose."""
    q = pose.orientation
    return (pose.position.x, pose.position.y,
            math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def cloud_xyz(msg):
    """The x, y, z of a PointCloud2 (float32 fields) as N x 3."""
    offsets = {f.name: f.offset for f in msg.fields}
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(-1, msg.point_step)
    return np.stack([raw[:, offsets[c]:offsets[c] + 4].copy().view(np.float32)[:, 0]
                     for c in "xyz"], axis=1).astype(float)


def read_track(path):
    if not os.path.isfile(path):
        return np.zeros((0, 2))
    with open(path) as handle:
        rows = list(csv.DictReader(handle))
    return np.array([[float(r["x"]), float(r["y"])] for r in rows]).reshape(-1, 2)


def moved_by(motion, origin):
    """How far motion moves the point origin (x, y): the keyframe's own correction, m."""
    here = np.asarray(origin[:2], dtype=float).reshape(1, 2)
    return float(np.linalg.norm(S.transform(here, motion)[0] - here[0]))


def node_corrections(nodes, graph):
    """[(stamp, (tx, ty, th), id)] by time: for each SLAM node, the motion that takes its pose
    when it was added to its pose in the last pose graph (a turn about the map's origin, then a
    shift: S.transform).

    This is SLAM's own correction, not a new estimate. slam_toolbox set the TF map -> odom from
    the node's pose when it added it, and kept that TF until the next node; a keyframe or a
    picture between two nodes was stamped through that TF, so the last node before it moves it
    by exactly this motion (the drone's odometry between two nodes, 0.5 m apart, is the same in
    both). A node the last pose graph lacks was added after the last loop closure: its pose was
    not changed (no motion)."""
    rows = []
    for node, (stamp, (x, y, yaw)) in nodes.items():
        fx, fy, fyaw = (graph or {}).get(node, (x, y, yaw))
        th = math.atan2(math.sin(fyaw - yaw), math.cos(fyaw - yaw))
        c, s = math.cos(th), math.sin(th)
        rows.append((stamp, (fx - (c * x - s * y), fy - (s * x + c * y), th), node))
    return sorted(rows)


def write_corrections(rows, path):
    with open(path, "w") as handle:
        handle.write("t,tx,ty,th,node\n")
        for stamp, (tx, ty, th), node in rows:
            handle.write(f"{stamp:.3f},{tx:.4f},{ty:.4f},{th:.5f},{node}\n")


def build(run, height_m, log=print):
    survey = os.path.join(run, "survey")
    out_dir = os.path.join(survey, "shared")
    os.makedirs(out_dir, exist_ok=True)
    lines = []

    def say(text):
        lines.append("shared: " + text)
        log("shared: " + text)

    drone_map = S.read_map(os.path.join(survey, "map.yaml"))
    recording = {"keyframes": [], "nodes": {}, "graph": None, "graphs": 0}
    bag = os.path.join(survey, "bag")
    if os.path.isfile(os.path.join(bag, "metadata.yaml")):
        recording = read_recording(bag)
    keyframes = recording["keyframes"]
    rows = node_corrections(recording["nodes"], recording["graph"])
    write_corrections(rows, os.path.join(out_dir, "corrections.csv"))
    motions = [geo.correction_at(rows, stamp) or (0.0, 0.0, 0.0) for stamp, _, _ in keyframes]
    if not keyframes:
        say("drone keyframes: none in the recording, so no voxels (look at the survey_cloud "
            "lines in survey_drone.log; a survey from before the shared map has none)")
    elif not rows:
        say(f"drone keyframes {len(keyframes)}; no SLAM poses in the recording (slam_toolbox's "
            "new_node_event: a survey from before they were recorded), so each keyframe stays at "
            "SLAM's pose of its moment, without the later loop closures")
    else:
        shifts = [moved_by(m, k[1]) for m, k in zip(motions, keyframes)]
        say(f"drone keyframes {len(keyframes)}, SLAM nodes {len(rows)}, pose graphs "
            f"{recording['graphs']} (one after each loop closure): each keyframe moved as SLAM "
            f"moved the node before it: median {np.median(shifts):.2f} m, 95 % "
            f"{np.percentile(shifts, 95):.2f} m, largest {max(shifts):.2f} m, turn largest "
            f"{max(abs(math.degrees(m[2])) for m in motions):.1f} deg")

    # each keyframe's own floor: PX4's height (the barometer, EKF2_HGT_REF 0) drifts during the
    # flight, and a keyframe stamped 0.2 m too high puts its floor into the rover's band (run
    # 20261208_110328: 153 m2 "occupied", most of it on open floor). Heights above the floor
    # seen in the same keyframe do not depend on that height.
    voxels, level = S.Voxels(0.1), S.Voxels(0.1)
    floors = []
    for (stamp, _, points), motion in zip(keyframes, motions):
        moved = S.transform(points, motion)
        voxels.add(moved)
        floor = S.floor_height(moved, min_count=FLOOR_MIN_POINTS)
        if floor is not None:
            floors.append(floor)
            level.add(moved - np.array([0.0, 0.0, floor]))
    keys = voxels.occupied()
    sample = np.vstack([p[::10] for _, _, p in keyframes]) if keyframes else np.zeros((0, 3))
    floor_z = S.floor_height(sample)
    if floor_z is None:
        floor_z = 0.0
    if floors:
        lo, mid, hi = np.percentile(floors, [5, 50, 95])
        say(f"floor per keyframe: z {mid:+.2f} m in the map frame, 5 to 95 %: {lo:+.2f} to "
            f"{hi:+.2f} m (PX4's height drift); {len(keyframes) - len(floors)} keyframes with too "
            f"little floor left out of the rover's layer")
    truth = keyframe_truth(os.path.join(run, "drone_truth.csv"), keyframes, motions)
    if truth:
        say(truth)

    rover_map, rover_note = None, "no rover map (the rover's survey did not save one)"
    off_note = None
    rover_yaml = os.path.join(survey, "rover", "map.yaml")
    track = read_track(os.path.join(survey, "rover", "track.csv"))
    centres = S.remove_near_track(level.centres(level.occupied()), track)
    low = S.band(centres, LOW_BAND_M[0], LOW_BAND_M[1])
    floor = S.band(level.centres(np.array(list(level.hits), dtype=np.int64).reshape(-1, 3)),
                   FLOOR_BAND_M[0], FLOOR_BAND_M[1])
    if os.path.isfile(rover_yaml):
        rover_map = S.read_map(rover_yaml)
        rover_occ = rover_map.centres(rover_map.data == S.OCCUPIED)
        if len(low) >= 50:
            low_grid = S.union_grid([drone_map, rover_map], 0.1)
            low_grid.data[:] = S.FREE
            low_grid.mark(low, S.OCCUPIED)
            matcher = S.MapMatcher(low_grid)
            before = S.agreement(rover_occ, matcher)
            motion, _, share = matcher.match(rover_occ)
            ok = (share >= GOOD_SHARE and math.hypot(motion[0], motion[1]) <= ROVER_MAX_SHIFT_M
                  and abs(motion[2]) <= ROVER_MAX_TURN)
            if ok:
                rover_map = moved_grid(rover_map, motion)
                track = S.transform(track, motion) if len(track) else track
            after = S.agreement(S.transform(rover_occ, motion) if ok else rover_occ, matcher)
            rover_note = (f"rover map against the drone's voxels at {LOW_BAND_M[0]:g} to "
                          f"{LOW_BAND_M[1]:g} m: median {before[0]:.2f} m, {100 * before[1]:.0f}% "
                          f"within 0.10 m; best fit ({motion[0]:+.2f}, {motion[1]:+.2f}) m "
                          f"{math.degrees(motion[2]):+.1f} deg "
                          f"({'applied' if ok else 'NOT applied: a poor match'}); after: "
                          f"median {after[0]:.2f} m, {100 * after[1]:.0f}% within 0.10 m")
            # check 1: the rover's map square by square against the drone's; the rover's data
            # in a square that fails is left out (walls, free floor and track)
            squares = S.check_squares(rover_map.centres(rover_map.data == S.OCCUPIED), low,
                                      matcher)
            off = sorted(k for k, v in squares.items() if v[0] == "off")
            unchecked = sorted(k for k, v in squares.items() if v[0] == "not checked")
            if off:
                rover_map = S.without_squares(rover_map, off)
                if len(track):
                    track = track[~S.in_squares(track, off)]
            judged = sum(1 for v in squares.values() if v[0] in ("ok", "off"))
            off_note = (f"rover map checked against the drone's in {S.SQUARE_M:.0f} m squares "
                        f"(map frame): {judged} judged, {len(off)} failed"
                        + (f" and LEFT OUT (the rover's pose was wrong while it drew them): "
                           f"{named_squares(off, squares)}" if off else "")
                        + (f"; not checked (the drone saw nothing there): "
                           f"{named_squares(unchecked, squares)}"
                           if unchecked else ""))
        else:
            rover_note = "rover map used as it is (too few drone voxels to compare)"
    say(rover_note)
    if off_note:
        say(off_note)

    shape = S.union_grid([g for g in (drone_map, rover_map) if g is not None], drone_map.res)
    layer = S.rover_layer(shape, low, floor, rover_map, track)
    S.write_map(layer, os.path.join(out_dir, "rover_map.yaml"))
    np.savez_compressed(os.path.join(out_dir, "voxels.npz"), keys=keys,
                        voxel_m=np.array(voxels.voxel_m), floor_z=np.array(floor_z))
    cell_m2 = layer.res ** 2
    say(f"rover's map: {(layer.data == S.FREE).sum() * cell_m2:.0f} m2 free, "
        f"{(layer.data == S.OCCUPIED).sum() * cell_m2:.0f} m2 occupied "
        f"({len(low)} drone voxels at the rover's height, rover track {len(track)} poses): "
        f"{os.path.join(out_dir, 'rover_map.yaml')}")
    with open(os.path.join(out_dir, "shared.txt"), "w") as handle:
        handle.write("\n".join(lines) + "\n")
    return lines


def keyframe_truth(path, keyframes, motions):
    """Simulation only: each keyframe's pose error against Gazebo's true pose, before and after its
    correction. truth_check's drone_truth.csv has, in one row, the true pose and the SLAM pose
    of the same moment (map frame; the computer's clock, as the keyframes): their difference is
    SLAM's error then. Comparing the keyframe's own position with the true position instead
    would count the drone's motion between the two stamps (up to 0.25 s, at up to 1 m/s) as an
    error. The error changes slowly, so the row nearest the keyframe gives it. A correction is
    right when it moves the keyframe by that error. A text line, or None without the file."""
    try:
        with open(path) as handle:
            rows = [(float(r["t"]), float(r["true_x"]) - float(r["amcl_x"]),
                     float(r["true_y"]) - float(r["amcl_y"])) for r in csv.DictReader(handle)]
    except (OSError, KeyError, ValueError):
        return None
    rows = [r for r in rows if all(math.isfinite(v) for v in r)]
    if not rows or not keyframes:
        return None
    rows.sort()
    times = np.array([r[0] for r in rows])
    before, after = [], []
    for (stamp, origin, _), motion in zip(keyframes, motions):
        i = int(np.clip(np.searchsorted(times, stamp), 1, len(times) - 1)) if len(times) > 1 else 0
        if i > 0 and abs(times[i - 1] - stamp) < abs(times[i] - stamp):
            i -= 1
        if abs(times[i] - stamp) > TRUTH_GAP_S:
            continue
        error = np.array(rows[i][1:3])
        here = np.array(origin[:2], dtype=float)
        moved_by = S.transform(here.reshape(1, 2), motion)[0] - here
        before.append(float(np.linalg.norm(error)))
        after.append(float(np.linalg.norm(error - moved_by)))
    if not before:
        return None
    b, a = np.array(before), np.array(after)
    worse = int((a > b + 0.2).sum())
    return (f"keyframe poses against Gazebo's truth (simulation only, {len(b)} keyframes): "
            f"SLAM's error before the correction median {np.median(b):.2f} m, 95 % "
            f"{np.percentile(b, 95):.2f} m, largest {b.max():.2f} m; after: median "
            f"{np.median(a):.2f} m, 95 % {np.percentile(a, 95):.2f} m, largest {a.max():.2f} m; "
            f"made worse by more than 0.2 m: {worse}")


def named_squares(keys, squares):
    return ", ".join(f"x {x:.0f}..{x + S.SQUARE_M:.0f} y {y:.0f}..{y + S.SQUARE_M:.0f} "
                     f"({squares[(x, y)][1]} walls, {100 * squares[(x, y)][2]:.0f}% agree)"
                     for x, y in keys)


def moved_grid(grid, motion):
    """grid moved by motion (its occupied and free cells; a new grid of the same size)."""
    out = S.Grid(np.full(grid.shape, S.UNKNOWN, dtype=np.int8), grid.res, grid.origin)
    for value in (S.FREE, S.OCCUPIED):
        out.mark(S.transform(grid.centres(grid.data == value), motion), value)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("run", nargs="?", default=os.path.join(common.LOGS, "latest"),
                        help="the run's folder (default: ~/survey_logs/latest)")
    args = parser.parse_args(argv)
    run = os.path.realpath(args.run)
    common.need_file(os.path.join(run, "survey", "map.yaml"),
                     "No survey map there. Run a survey first: ./run")
    height = common.settings(run)["flight_height_m"]
    build(run, height)
    return 0


if __name__ == "__main__":
    sys.exit(main())
