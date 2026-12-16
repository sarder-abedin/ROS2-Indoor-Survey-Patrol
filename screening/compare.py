"""The offline comparison of 3D methods (docs/PLAN.md part 1, step 3): RTAB-Map and MOLA on the
drone's raw recording, scored against Gazebo's truth.

  ./run compare [RUN] [--only rtabmap|mola] [--score-only]

RUN is a run folder made with ./run RECORD_RAW=1 (default: the newest). It needs:
  survey/raw/            the raw recording (drone_survey.launch.py, record_raw:=true)
  drone_truth_sim.csv    Gazebo's true pose with Gazebo's time (truth_check)

Each method gets the same recording, and only what a real drone would give it: the 3D lidar
cloud, the IMU's gyro and accelerometer (no orientation) and the clock. The true pose in the
recording is for the score only.

  mola      mola-lidar-odometry-cli (mola_lidar_odometry), pipeline lidar3d-default.yaml, reads
            the recording directly, as fast as it can. Lidar odometry, no loop closure.
  rtabmap   launch/compare_rtabmap.launch.py while `ros2 bag play` plays the recording at real
            time, its Gazebo clock as /clock. Three results:
              rtabmap-odom   the lidar odometry (icp_odom)
              rtabmap-map    the pose with the loop closures at each moment (what a drone flies on)
              rtabmap-final  the optimized path at the end (what a map would be built from)

The score of each result, in compare/<method>/score.txt and together in survey/compare.txt:
  * each pose against the truth at its moment: horizontal, height, heading (median, 95 %, largest)
  * jumps: a step between two poses that differs from the true step by more than JUMP_M
  * gaps: no pose for more than GAP_S
  * processor time: CPU seconds of the method / seconds its poses cover = the processor cores it
    needs at real time (1.0 = one full core). For rtabmap it includes the few idle seconds before
    and after the replay, and the small nodes around it (the IMU filter, the pose recorder).

How a method's poses are put in the map frame: each method starts its own frame where the drone
is when the recording starts. Its first pose is placed on the true pose at that moment, the same
for every method; after that, only the method's own poses count. So the score is the error the
method adds after its start (the drift and the jumps).

Truth is used only to score (docs/PLAN.md 1.2). The score part is standard library only, so the
tests run without ROS; the replay needs the project's ROS environment (./run runs it in it).
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import time

from screening import timing

JUMP_M = 0.5                     # docs/PLAN.md 1.4: no jump above 0.5 m
GAP_S = 1.0                      # no pose for longer than this: a gap
STEP_MAX_S = 1.0                 # a jump is judged only between poses this close in time
TARGET = {"median": 0.10, "p95": 0.25, "height": 0.10, "heading": 1.0}   # docs/PLAN.md 1.4
LIDAR_HZ = 10.0                  # the lidar's scans a second (models/x500_survey)
LIDAR_Z_M = 0.30                 # the lidar's mount above base_link (models/x500_survey)
MOLA_PIPELINE = "lidar3d-default.yaml"
# the state estimator the CLI requires (--state-estimator-param-file is REQUIRED in 3.7.0): the one
# MOLA's own docs use with this pipeline (docs/mola_lo_apps.rst, "Process a ROS 2 bag")
MOLA_STATE_ESTIMATOR = "state-estimation-simple.yaml"


# ------------------------------------------------------------------------------------------ score
def yaw_of(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def read_tum(path):
    """Sorted (t, x, y, z, yaw) rows of a TUM file (t x y z qx qy qz qw); # lines skipped."""
    rows = []
    with open(path) as handle:
        for line in handle:
            parts = line.split()
            if not parts or parts[0].startswith("#") or len(parts) < 8:
                continue
            try:
                t, x, y, z, qx, qy, qz, qw = (float(v) for v in parts[:8])
            except ValueError:
                continue
            if all(math.isfinite(v) for v in (t, x, y, z, qx, qy, qz, qw)):
                rows.append((t, x, y, z, yaw_of(qx, qy, qz, qw)))
    rows.sort()
    return rows


def anchored(poses, start):
    """The poses moved so that the first one lies on `start` (x, y, z, yaw): each pose's offset
    from the first one, in the first one's frame, is kept (a level move: x, y, yaw, and z)."""
    t0, x0, y0, z0, w0 = poses[0]
    sx, sy, sz, sw = start
    turn = sw - w0
    c, s = math.cos(turn), math.sin(turn)
    out = []
    for t, x, y, z, w in poses:
        dx, dy = x - x0, y - y0
        out.append((t, sx + c * dx - s * dy, sy + s * dx + c * dy, sz + (z - z0),
                    timing.wrap(sw + (w - w0))))
    return out


def score(poses, truth):
    """The score of a method's poses (sorted (t, x, y, z, yaw), in its own frame) against
    truth_check's rows (timing.read_truth). None when no pose has a true pose."""
    times = [r[0] for r in truth]
    first = next((i for i, p in enumerate(poses)
                  if timing.truth_at(truth, p[0], times) is not None), None)
    if first is None:
        return None
    poses = poses[first:]
    start = timing.truth_at(truth, poses[0][0], times)
    placed = anchored(poses, start[:4])
    horiz, height, heading = [], [], []
    trues = []
    for p in placed:
        tr = timing.truth_at(truth, p[0], times)
        trues.append(tr)
        if tr is None:
            continue
        horiz.append(math.hypot(p[1] - tr[0], p[2] - tr[1]))
        height.append(abs(p[3] - tr[2]))
        heading.append(abs(math.degrees(timing.wrap(p[4] - tr[3]))))
    jumps, gaps = [], 0
    for (a, ta), (b, tb) in zip(zip(placed, trues), zip(placed[1:], trues[1:])):
        dt = b[0] - a[0]
        if dt > GAP_S:
            gaps += 1
        if dt > STEP_MAX_S or ta is None or tb is None:
            continue
        step = (b[1] - a[1], b[2] - a[2], b[3] - a[3])
        true = (tb[0] - ta[0], tb[1] - ta[1], tb[2] - ta[2])
        off = math.sqrt(sum((s - u) ** 2 for s, u in zip(step, true)))
        if off > JUMP_M:
            jumps.append((b[0], off))
    span = placed[-1][0] - placed[0][0]
    return {"poses": len(placed), "scored": len(horiz), "start": placed[0][0], "span": span,
            "rate": (len(placed) - 1) / span if span > 0 else math.nan,
            "horizontal": timing.stats(horiz), "height": timing.stats(height),
            "heading": timing.stats(heading),
            "jumps": jumps, "gaps": gaps, "final": horiz[-1] if horiz else math.nan}


def verdict(s):
    """The targets of docs/PLAN.md 1.4 this score meets and misses: (met, missed) lists."""
    checks = [("median %.2f m <= %.2f" % (s["horizontal"][0], TARGET["median"]),
               s["horizontal"][0] <= TARGET["median"]),
              ("95 %% %.2f m <= %.2f" % (s["horizontal"][1], TARGET["p95"]),
               s["horizontal"][1] <= TARGET["p95"]),
              ("height 95 %% %.2f m <= %.2f" % (s["height"][1], TARGET["height"]),
               s["height"][1] <= TARGET["height"]),
              ("heading 95 %% %.1f deg <= %.1f" % (s["heading"][1], TARGET["heading"]),
               s["heading"][1] <= TARGET["heading"]),
              ("jumps above %.1f m: %d" % (JUMP_M, len(s["jumps"])), not s["jumps"])]
    return [c for c, ok in checks if ok], [c for c, ok in checks if not ok]


def lines_of(name, s, cpu=None):
    """The report lines of one result."""
    if s is None:
        return [f"{name}: no pose has a true pose at its moment (nothing to score)"]
    h, z, w = s["horizontal"], s["height"], s["heading"]
    out = [f"{name}: {s['poses']} poses over {s['span']:.0f} s ({s['rate']:.1f} a second; the "
           f"lidar gives {LIDAR_HZ:.0f}), {s['gaps']} gaps over {GAP_S:.0f} s",
           "  horizontal  median %.2f m, 95 %% %.2f m, largest %.2f m; at the end %.2f m" % (
               h[0], h[1], h[2], s["final"]),
           "  height      median %.2f m, 95 %% %.2f m, largest %.2f m" % z,
           "  heading     median %.1f deg, 95 %% %.1f deg, largest %.1f deg" % w,
           "  jumps above %.1f m: %d%s" % (JUMP_M, len(s["jumps"]), "".join(
               " (%.1f m at %.1f s)" % (off, t - s["start"]) for t, off in s["jumps"][:5]))]
    if cpu is not None:
        out.append("  processor   %.0f CPU s for %.0f s of poses: %.2f cores at real time"
                   % (cpu[0], cpu[1], cpu[0] / cpu[1] if cpu[1] > 0 else math.nan))
    met, missed = verdict(s)
    out.append("  targets met: %s" % ("; ".join(met) or "none"))
    out.append("  targets MISSED: %s" % ("; ".join(missed) or "none"))
    return out


# ----------------------------------------------------------------------------------------- replay
def child_cpu(proc):
    """Waits for proc; its CPU seconds (user + system, with the children it waited for). Sets
    proc.returncode as subprocess would (negative: stopped by that signal)."""
    _, status, usage = os.wait4(proc.pid, 0)
    proc.returncode = os.waitstatus_to_exitcode(status)
    return usage.ru_utime + usage.ru_stime


def mcap_of(raw_dir):
    files = sorted(f for f in os.listdir(raw_dir) if f.endswith(".mcap"))
    if not files:
        raise FileNotFoundError(f"no .mcap file in {raw_dir}")
    return [os.path.join(raw_dir, f) for f in files]


def share_of(package):
    out = subprocess.run(["ros2", "pkg", "prefix", package], capture_output=True, text=True)
    if out.returncode != 0:
        raise FileNotFoundError(f"ROS package {package} is not installed (./run setup)")
    return os.path.join(out.stdout.strip(), "share", package)


def run_mola(raw_dir, out_dir, log):
    """mola-lidar-odometry-cli on the recording: (TUM path, CPU seconds)."""
    share = share_of("mola_lidar_odometry")
    pipeline = os.path.join(share, "pipelines", MOLA_PIPELINE)
    estimator = os.path.join(share, "state-estimator-params", MOLA_STATE_ESTIMATOR)
    tum = os.path.join(out_dir, "mola.tum")
    if os.path.exists(tum):
        os.remove(tum)                # an old result must not be scored as this one
    env = dict(os.environ, LIDAR_POSE_Z=str(LIDAR_Z_M), MOLA_USE_FIXED_LIDAR_POSE="true",
               MOLA_USE_FIXED_IMU_POSE="true")
    cmd = ["mola-lidar-odometry-cli", "-c", pipeline,
           "--state-estimator-param-file", estimator,
           "--input-rosbag2", ",".join(mcap_of(raw_dir)),
           "--lidar-sensor-label", "/drone/points", "--imu-sensor-label", "/drone/imu/raw",
           "--base-link-frame-id", "drone/base_link", "--output-tum-path", tum]
    log.write("$ " + " ".join(cmd) + "\n")
    log.flush()
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env)
    cpu = child_cpu(proc)
    if proc.returncode != 0:
        raise RuntimeError(f"mola-lidar-odometry-cli ended with {proc.returncode}; the last "
                           f"lines of {log.name} say why")
    if not os.path.exists(tum):
        raise RuntimeError(f"mola-lidar-odometry-cli wrote no poses; see {log.name}")
    return tum, cpu


# The replay's QoS (ros2 bag play --qos-profile-overrides-path; the format: rosbag2's README,
# "Overriding QoS Profiles"). rosbag2 replays each topic with the QoS it was recorded with: the
# bridge's SENSOR_DATA, best effort. RTAB-Map's example subscribes RELIABLE (qos: 1), and a reliable
# subscriber gets nothing from a best-effort publisher: in run 20261215_094443 icp_odometry got no
# scan at all ("Dropping imu data!": its IMU queue overflowed). A reliable publisher serves both
# kinds of subscriber, so the replay publishes the sensors reliable.
REPLAYED = ("/drone/points", "/drone/imu/raw", "/drone/clock")
# The replay's own ROS domain. The live simulation uses ROS's default domain (0; scripts/env.sh sets
# none), with the same topic and frame names. In runs 20261215_094443 and 20261215_120116 the
# simulation was still running during the replay: RTAB-Map saw the live bridge's /drone/points
# ("offering incompatible QoS") and the live drone's transforms (2.5 million TF_OLD_DATA
# warnings). In another domain the two cannot see each other. Fast DDS takes its ports from the
# domain (config/fastdds_localhost.xml gives the peer address only), so discovery still works.
REPLAY_DOMAIN = os.environ.get("SURVEY_COMPARE_DOMAIN", "42")


def replay_env():
    """The environment of the replay's processes: the project's, in the replay's own domain."""
    return dict(os.environ, ROS_DOMAIN_ID=REPLAY_DOMAIN)


def qos_overrides():
    """The text of the replay's QoS override file: every replayed topic reliable."""
    return "".join(f"{topic}:\n  history: keep_last\n  depth: 100\n  reliability: reliable\n"
                   f"  durability: volatile\n" for topic in REPLAYED)


def run_rtabmap(raw_dir, out_dir, log, settle_s=5.0):
    """compare_rtabmap.launch.py while the recording plays: CPU seconds of the launch."""
    for name in ("odom.tum", "map.tum", "final.tum"):   # an old result must not be scored
        if os.path.exists(os.path.join(out_dir, name)):
            os.remove(os.path.join(out_dir, name))
    launch = subprocess.Popen(["ros2", "launch", "survey_patrol_bringup",
                               "compare_rtabmap.launch.py", f"out_dir:={out_dir}"],
                              stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                              env=replay_env())
    try:
        time.sleep(settle_s)  # the nodes subscribe before the first message is played
        overrides = os.path.join(out_dir, "qos_overrides.yaml")
        with open(overrides, "w") as handle:
            handle.write(qos_overrides())
        play = subprocess.run(["ros2", "bag", "play", raw_dir, "--remap", "/drone/clock:=/clock",
                               "--read-ahead-queue-size", "2000",
                               "--qos-profile-overrides-path", overrides,
                               "--topics"] + list(REPLAYED),
                              stdout=log, stderr=subprocess.STDOUT, env=replay_env())
        time.sleep(settle_s)  # the last scans are processed
    finally:
        # Always, also on Ctrl+C or an error: the launch runs in its own process group
        # (start_new_session), so Ctrl+C in the terminal does not reach it. Left alive, its nodes
        # kept running after the comparison: in run 20261216_090311 (gen2) a left-over imu_to_tf
        # gave the live drone a second parent for drone/base_link (TF_OLD_DATA 250 times a
        # second) and the drone did not fly its survey.
        cpu = stop_group(launch)
    if play.returncode != 0:
        raise RuntimeError(f"ros2 bag play failed ({play.returncode}); see {log.name}")
    odom = os.path.join(out_dir, "odom.tum")
    if not os.path.exists(odom) or os.path.getsize(odom) == 0:
        raise RuntimeError(f"RTAB-Map gave no odometry; see {log.name}")
    return cpu


def stop_group(launch, limit_s=30.0):
    """SIGINT to the launch's process group, SIGKILL after limit_s: its CPU seconds."""
    try:
        os.killpg(launch.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        return child_cpu_timeout(launch, limit_s)
    except TimeoutError:
        try:
            os.killpg(launch.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        return child_cpu(launch)


def child_cpu_timeout(proc, limit_s):
    end = time.monotonic() + limit_s
    while time.monotonic() < end:
        pid, _, usage = os.wait4(proc.pid, os.WNOHANG)
        if pid:
            proc.returncode = 0
            return usage.ru_utime + usage.ru_stime
        time.sleep(0.2)
    raise TimeoutError


def recording_span(truth):
    return truth[-1][0] - truth[0][0] if truth else math.nan


# ------------------------------------------------------------------------------------------- main
# The lidar's range noise, measured in the recording itself, so a run shows that the noise in the
# model (models/x500_survey: the OS1 Rev7 datasheet's worst precision, 3 cm, 1 sigma) reached the
# data: a noise-free recording gives 0. The drone stands on its dock at the start of the recording,
# so two scans in a row see the same walls, and the change of each beam's range between them is
# noise only. Its spread is sqrt(2) x the noise of one scan. The median absolute deviation is used,
# so beams that hit an edge (a jump between two surfaces) do not count.
NOISE_SCANS = 20
NOISE_SPREAD_LIMIT_M = 0.5  # a beam that changes more than this is not noise (an edge, a rotor)


def range_noise(scans):
    """The range noise (1 sigma, m) from scans taken while the lidar stood still: a list of N x 3
    arrays, each beam in the same row in every scan (Gazebo's organized cloud). None when no two
    scans have the same number of beams."""
    import numpy as np
    diffs = []
    for a, b in zip(scans, scans[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        if a.shape != b.shape:
            continue
        ra, rb = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1)
        ok = np.isfinite(ra) & np.isfinite(rb)
        d = ra[ok] - rb[ok]  # out-of-range beams (inf) left out before, not after, subtracting
        diffs.append(d[np.abs(d) < NOISE_SPREAD_LIMIT_M])
    if not diffs:
        return None
    d = np.concatenate(diffs)
    if d.size == 0:
        return None
    mad = float(np.median(np.abs(d - np.median(d))))
    return 1.4826 * mad / math.sqrt(2.0)


def first_scans(raw_dir, count=NOISE_SCANS):
    """The first scans of the recording, N x 3 each (needs ROS: rosbag2_py)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from screening.shared_map import cloud_xyz
    scans = []
    for path in mcap_of(raw_dir):
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
                    rosbag2_py.ConverterOptions("", ""))
        reader.set_filter(rosbag2_py.StorageFilter(topics=["/drone/points"]))
        while reader.has_next() and len(scans) < count:
            scans.append(cloud_xyz(deserialize_message(reader.read_next()[1], PointCloud2)))
        if len(scans) >= count:
            break
    return scans


def noise_line(noise):
    if noise is None:
        return "lidar range noise: not measured (no two scans with the same beams)"
    kind = "a noise-free recording" if noise < 0.002 else "a recording with lidar noise"
    return (f"lidar range noise in the recording (first {NOISE_SCANS} scans, on the dock): "
            f"{noise * 100:.1f} cm, 1 sigma ({kind}; the model sets 3.0 cm)")


def results_of(cmp_dir):
    """(name, TUM path) of each result a replay left in compare/."""
    return [("mola", os.path.join(cmp_dir, "mola", "mola.tum")),
            ("rtabmap-odom", os.path.join(cmp_dir, "rtabmap", "odom.tum")),
            ("rtabmap-map", os.path.join(cmp_dir, "rtabmap", "map.tum")),
            ("rtabmap-final", os.path.join(cmp_dir, "rtabmap", "final.tum"))]


def read_cpu(path):
    """The CPU seconds a replay wrote, or None."""
    try:
        with open(path) as handle:
            return float(handle.read().split()[0])
    except (OSError, ValueError, IndexError):
        return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("run", nargs="?", help="a run folder (default: the newest)")
    parser.add_argument("--only", choices=("rtabmap", "mola"), help="replay one method only")
    parser.add_argument("--score-only", action="store_true",
                        help="score what an earlier replay left, replay nothing")
    args = parser.parse_args(argv)
    run = os.path.expanduser(args.run) if args.run else timing.newest_run(
        os.path.expanduser("~/survey_logs"))
    if not run:
        print("compare: no run folder", file=sys.stderr)
        return 2
    raw_dir = os.path.join(run, "survey", "raw")
    truth_path = os.path.join(run, "drone_truth_sim.csv")
    if not os.path.exists(truth_path):
        print(f"compare: {truth_path} is missing (truth_check's stamped_csv)", file=sys.stderr)
        return 2
    truth = timing.read_truth(truth_path)
    cmp_dir = os.path.join(run, "survey", "compare")
    if not args.score_only:
        if not os.path.isdir(raw_dir):
            print(f"compare: {raw_dir} is missing: make the run with ./run RECORD_RAW=1",
                  file=sys.stderr)
            return 2
        methods = [args.only] if args.only else ["mola", "rtabmap"]
        for method in methods:
            out_dir = os.path.join(cmp_dir, method)
            os.makedirs(out_dir, exist_ok=True)
            print(f"compare: {method} on {raw_dir} (its output: {out_dir}/log.txt) ...",
                  flush=True)
            with open(os.path.join(out_dir, "log.txt"), "w") as log:
                try:
                    if method == "mola":
                        _, cpu = run_mola(raw_dir, out_dir, log)
                    else:
                        cpu = run_rtabmap(raw_dir, out_dir, log)
                except (OSError, RuntimeError) as exc:
                    print(f"compare: {method} FAILED: {exc}", file=sys.stderr)
                    continue
            with open(os.path.join(out_dir, "cpu.txt"), "w") as handle:
                handle.write(f"{cpu:.1f}\n")
    lines = [f"compare: run {run}; truth {len(truth)} rows over {recording_span(truth):.0f} s",
             "each method's first pose is placed on the true pose at that moment; the score is "
             "what it adds after that (docs/PLAN.md part 1, step 3)",
             "targets (docs/PLAN.md 1.4): median %.2f m, 95 %% %.2f m, height %.2f m, heading "
             "%.1f deg (95 %%), no jump above %.1f m" % (
                 TARGET["median"], TARGET["p95"], TARGET["height"], TARGET["heading"], JUMP_M)]
    if os.path.isdir(raw_dir):
        try:
            lines.append(noise_line(range_noise(first_scans(raw_dir))))
        except (ImportError, OSError, RuntimeError) as exc:
            lines.append(f"lidar range noise: not measured ({exc})")
    found = 0
    for name, path in results_of(cmp_dir):
        if not os.path.exists(path):
            lines.append(f"{name}: no result ({path} is missing)")
            continue
        found += 1
        poses = read_tum(path)
        if not poses:
            lines.append(f"{name}: no poses ({path} is empty: the method gave none)")
            continue
        method_dir = os.path.dirname(path)
        cpu = read_cpu(os.path.join(method_dir, "cpu.txt"))
        # one processor line per method (the three RTAB-Map results share one run)
        s = score(poses, truth) if poses else None
        show_cpu = None
        if cpu is not None and s is not None and name in ("mola", "rtabmap-odom"):
            show_cpu = (cpu, s["span"])
        lines += lines_of(name, s, show_cpu)
    os.makedirs(cmp_dir, exist_ok=True)
    with open(os.path.join(run, "survey", "compare.txt"), "w") as handle:
        handle.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"compare: written to {run}/survey/compare.txt")
    return 0 if found else 1


if __name__ == "__main__":
    sys.exit(main())
