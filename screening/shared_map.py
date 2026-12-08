"""The shared map (docs/PLAN.md, option B): after both surveys, one map from all their data.

    python -m screening.shared_map [RUN_FOLDER]      (default: ~/survey_logs/latest)

scripts/rover.sh runs it (the map_rover part) when the drone's and the rover's surveys are over.

Reads, in <run>/survey/:
  map.yaml                the drone's SLAM map (the slice at the flying height), final
  bag                     the drone's 3D lidar keyframes (survey/cloud + survey/cloud_origin,
                          survey_patrol's survey_cloud), stamped by the computer's clock
  rover/map.yaml          the rover's SLAM map (the floor level, lidar at 0.26 m)
  rover/track.csv         where the rover drove
Writes <run>/survey/shared/:
  corrections.csv         per drone keyframe: the motion that puts its slice on the drone's final
                          map (SLAM moved the past poses when it closed loops; the keyframe was
                          stamped with the pose of that moment). The screening corrects the
                          pictures' poses with it.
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

from screening import common  # noqa: E402
from screening import shared as S  # noqa: E402

NS = "drone"
CLOUD, ORIGIN = f"/{NS}/survey/cloud", f"/{NS}/survey/cloud_origin"
SLICE_BELOW_M, SLICE_ABOVE_M = 0.5, 0.3     # launch/drone_slam.launch.py: the map's slice
# above the floor (shared.floor_height finds the floor's z in the map frame)
LOW_BAND_M = (0.1, 0.7)                     # what the rover bumps into (body, mast, camera)
FLOOR_BAND_M = (-0.08, 0.06)                # a lidar hit here is the floor: free below the drone
GOOD_SHARE = 0.5                            # a keyframe match is used above this share ...
MAX_SHIFT_M, MAX_TURN = 2.0, math.radians(15)   # ... and below these corrections
ROVER_MAX_SHIFT_M, ROVER_MAX_TURN = 1.0, math.radians(5)
FLOOR_MIN_POINTS = 50                       # a keyframe's floor: at least this many hits in it
TRUTH_GAP_S = 0.6                           # drone_truth.csv has a row each 0.5 s


def read_keyframes(bag):
    """[(stamp_s, origin xyz, points N x 3)] of the drone's lidar keyframes in the bag."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in (CLOUD, ORIGIN)}
    if len(types) < 2:
        return []
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    clouds, origins = {}, {}
    while reader.has_next():
        topic, data, _ = reader.read_next()[:3]
        msg = deserialize_message(data, types[topic])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic == CLOUD:
            clouds[stamp] = cloud_xyz(msg)
        else:
            p = msg.pose.position
            origins[stamp] = (p.x, p.y, p.z)
    return [(t, origins[t], clouds[t]) for t in sorted(clouds) if t in origins]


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


def correct_keyframes(keyframes, drone_map, height_m):
    """Each keyframe's correction against the drone's final map: [(stamp, motion, rms, share,
    used)].

    The match turns about the drone's position, and its limits (MAX_SHIFT_M, MAX_TURN) are on how
    far the drone's position moves and turns: a motion is a turn about the map's origin, so
    far from it a turn of a few degrees is metres of (tx, ty) (run 20261208_110328: corrections
    at 2.00 m, the old limit on (tx, ty)). SLAM's error changes slowly, so each match starts
    from the last used correction as well as from none; the better match is kept (SLAM was
    1.1 to 1.6 m and up to 13 deg off in the middle of that flight: too far for a start at
    none)."""
    matcher = S.MapMatcher(drone_map)
    lo, hi = height_m - SLICE_BELOW_M, height_m + SLICE_ABOVE_M
    out = []
    last = (0.0, 0.0, 0.0)
    for stamp, origin, points in keyframes:
        level = S.band(points, lo, hi)
        centre = tuple(float(v) for v in origin[:2])
        best = None
        for guess in {(0.0, 0.0, 0.0), last}:
            motion, rms, share = matcher.match(level, guess=guess, centre=centre)
            if best is None or (share, -rms) > (best[2], -best[1]):
                best = (motion, rms, share)
        motion, rms, share = best
        used = (share >= GOOD_SHARE and moved_by(motion, origin) <= MAX_SHIFT_M
                and abs(motion[2]) <= MAX_TURN)
        if used:
            last = motion
        out.append((stamp, motion if used else (0.0, 0.0, 0.0), rms, share, used))
    return out


def write_corrections(rows, path):
    with open(path, "w") as handle:
        handle.write("t,tx,ty,th,rms,share,used\n")
        for stamp, (tx, ty, th), rms, share, used in rows:
            handle.write(f"{stamp:.3f},{tx:.4f},{ty:.4f},{th:.5f},{rms:.4f},{share:.3f},"
                         f"{int(used)}\n")


def build(run, height_m, log=print):
    survey = os.path.join(run, "survey")
    out_dir = os.path.join(survey, "shared")
    os.makedirs(out_dir, exist_ok=True)
    lines = []

    def say(text):
        lines.append("shared: " + text)
        log("shared: " + text)

    drone_map = S.read_map(os.path.join(survey, "map.yaml"))
    keyframes = []
    bag = os.path.join(survey, "bag")
    if os.path.isfile(os.path.join(bag, "metadata.yaml")):
        keyframes = read_keyframes(bag)
    corrections = correct_keyframes(keyframes, drone_map, height_m)
    write_corrections(corrections, os.path.join(out_dir, "corrections.csv"))
    used = [c for c in corrections if c[4]]
    if corrections:
        shifts = [moved_by(c[1], k[1]) for c, k in zip(corrections, keyframes) if c[4]] or [0.0]
        say(f"drone keyframes {len(corrections)}, matched to its final map {len(used)}; "
            f"pose corrections median {np.median(shifts):.2f} m, largest {max(shifts):.2f} m")
    else:
        say("drone keyframes: none in the recording, so no voxels (look at the survey_cloud "
            "lines in survey_drone.log; a survey from before the shared map has none)")

    # each keyframe's own floor: PX4's height (the barometer, EKF2_HGT_REF 0) drifts during the
    # flight, and a keyframe stamped 0.2 m too high puts its floor into the rover's band (run
    # 20261208_110328: 153 m2 "occupied", most of it on open floor). Heights above the floor
    # seen in the same keyframe do not depend on that height.
    voxels, level = S.Voxels(0.1), S.Voxels(0.1)
    floors = []
    for (stamp, _, points), (_, motion, _, _, _) in zip(keyframes, corrections):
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
    truth = keyframe_truth(os.path.join(run, "drone_truth.csv"), keyframes, corrections)
    if truth:
        say(truth)

    rover_map, rover_note = None, "no rover map (the rover's survey did not save one)"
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
        else:
            rover_note = "rover map used as it is (too few drone voxels to compare)"
    say(rover_note)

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


def keyframe_truth(path, keyframes, corrections):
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
    for (stamp, origin, _), (_, motion, _, _, _) in zip(keyframes, corrections):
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
    height = common.settings()["flight_height_m"]
    build(run, height)
    return 0


if __name__ == "__main__":
    sys.exit(main())
