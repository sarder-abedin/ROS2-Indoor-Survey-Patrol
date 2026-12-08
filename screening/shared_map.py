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


def correct_keyframes(keyframes, drone_map, height_m):
    """Each keyframe's correction against the drone's final map: [(stamp, motion, rms, share,
    used)]."""
    matcher = S.MapMatcher(drone_map)
    lo, hi = height_m - SLICE_BELOW_M, height_m + SLICE_ABOVE_M
    out = []
    for stamp, _, points in keyframes:
        level = S.band(points, lo, hi)
        motion, rms, share = matcher.match(level)
        used = (share >= GOOD_SHARE and math.hypot(motion[0], motion[1]) <= MAX_SHIFT_M
                and abs(motion[2]) <= MAX_TURN)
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
        shifts = [math.hypot(c[1][0], c[1][1]) for c in used] or [0.0]
        say(f"drone keyframes {len(corrections)}, matched to its final map {len(used)}; "
            f"pose corrections median {np.median(shifts):.2f} m, largest {max(shifts):.2f} m")
    else:
        say("drone keyframes: none in the recording, so no voxels (look at the survey_cloud "
            "lines in survey_drone.log; a survey from before the shared map has none)")

    voxels = S.Voxels(0.1)
    for (stamp, _, points), (_, motion, _, _, _) in zip(keyframes, corrections):
        voxels.add(S.transform(points, motion))
    keys = voxels.occupied()
    centres = voxels.centres(keys)
    sample = np.vstack([p[::10] for _, _, p in keyframes]) if keyframes else np.zeros((0, 3))
    floor_z = S.floor_height(sample)
    if floor_z is None:
        floor_z = 0.0
    else:
        say(f"the floor is at z {floor_z:+.2f} m in the map frame (the drone's start height)")

    rover_map, rover_note = None, "no rover map (the rover's survey did not save one)"
    rover_yaml = os.path.join(survey, "rover", "map.yaml")
    track = read_track(os.path.join(survey, "rover", "track.csv"))
    centres = S.remove_near_track(centres, track)
    low = S.band(centres, floor_z + LOW_BAND_M[0], floor_z + LOW_BAND_M[1])
    floor = S.band(voxels.centres(np.array(list(voxels.hits), dtype=np.int64).reshape(-1, 3)),
                   floor_z + FLOOR_BAND_M[0], floor_z + FLOOR_BAND_M[1])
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
