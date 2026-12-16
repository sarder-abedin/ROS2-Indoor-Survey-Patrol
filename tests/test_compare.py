"""Step 3 (docs/PLAN.md part 1): the raw recording and the offline comparison's score
(screening/compare.py). Without ROS: these prove that the score measures what it says, on
made-up poses with a known answer. Only a real replay shows how RTAB-Map and MOLA do.
"""
import importlib
import math
import os
import subprocess
import sys
import types
from unittest import mock

from conftest import REPO
from test_drone_config import launch_module

from screening import compare, timing


def truth_rows(seconds=60.0, step=0.1, speed=0.5, start=(2.0, 3.0, 2.0, 0.3)):
    """truth_check rows (t, x, y, z, yaw, roll, pitch): a straight line at `speed` along the
    heading `start[3]`, from 100 s of Gazebo's time on."""
    x0, y0, z0, yaw = start
    rows = []
    for i in range(int(seconds / step) + 1):
        t = 100.0 + i * step
        d = speed * (t - 100.0)
        rows.append((t, x0 + d * math.cos(yaw), y0 + d * math.sin(yaw), z0, yaw, 0.0, 0.0))
    return rows


def own_frame(truth, turn=1.2, shift=(5.0, -7.0, 0.4), every=1, t_from=0.0):
    """The truth as a method would give it in its own frame: turned and shifted (any start)."""
    c, s = math.cos(turn), math.sin(turn)
    out = []
    for t, x, y, z, yaw, _, _ in truth[::every]:
        if t < t_from:
            continue
        out.append((t, c * x - s * y + shift[0], s * x + c * y + shift[1], z + shift[2],
                    timing.wrap(yaw + turn)))
    return out


def write_tum(path, poses):
    with open(path, "w") as handle:
        handle.write("# t x y z qx qy qz qw\n")
        for t, x, y, z, yaw in poses:
            handle.write("%.3f %.4f %.4f %.4f 0 0 %.6f %.6f\n" % (
                t, x, y, z, math.sin(yaw / 2), math.cos(yaw / 2)))


def test_read_tum_gives_time_place_and_heading(tmp_path):
    path = tmp_path / "a.tum"
    path.write_text("# comment\n2.0 1 2 3 0 0 0.7071068 0.7071068\nbad line\n"
                    "1.0 0 0 0 0 0 0 1\n3.0 nan 0 0 0 0 0 1\n")
    rows = compare.read_tum(str(path))
    assert [r[0] for r in rows] == [1.0, 2.0]                     # sorted, bad and nan left out
    assert rows[1][1:4] == (1.0, 2.0, 3.0)
    assert abs(rows[1][4] - math.pi / 2) < 1e-6


def test_a_perfect_method_in_its_own_frame_scores_zero():
    """A method's frame starts anywhere: its first pose is placed on the truth, then only its own
    motion counts. Without the placing, this method would be metres off."""
    truth = truth_rows()
    s = compare.score(own_frame(truth), truth)
    assert s["scored"] == len(truth)
    assert s["horizontal"][2] < 1e-6 and s["height"][2] < 1e-6 and s["heading"][2] < 1e-6
    assert s["jumps"] == [] and s["gaps"] == 0
    met, missed = compare.verdict(s)
    assert missed == [] and len(met) == 5


def test_a_jump_is_found_and_counted_once():
    truth = truth_rows()
    poses = own_frame(truth, turn=0.0, shift=(0, 0, 0))
    # from 130 s on, the method is 1 m to the side: one jump, then a constant 1 m error
    poses = [(t, x, y + (1.0 if t >= 130.0 else 0.0), z, w) for t, x, y, z, w in poses]
    s = compare.score(poses, truth)
    assert len(s["jumps"]) == 1
    assert abs(s["jumps"][0][0] - 130.0) < 0.05 and abs(s["jumps"][0][1] - 1.0) < 1e-6
    assert abs(s["horizontal"][2] - 1.0) < 1e-6 and abs(s["final"] - 1.0) < 1e-6
    assert any(m.startswith("jumps") for m in compare.verdict(s)[1])


def test_a_sideways_drift_grows_the_error_and_misses_the_targets():
    """The method moves 2 deg off the true line while its heading is right: after 30 m along the
    line, about 1 m off. The error is in the place, not in the heading."""
    truth = truth_rows()
    bias = math.radians(2.0)
    poses = own_frame(truth, turn=bias, shift=(0, 0, 0))
    # the frame turned by `bias`, but the first pose's heading says no turn: the motion bends
    poses = [(t, x, y, z, timing.wrap(w - bias)) for t, x, y, z, w in poses]
    s = compare.score(poses, truth)
    assert 0.9 < s["final"] < 1.15                                 # 30 m * sin(2 deg) = 1.05 m
    assert s["horizontal"][1] > compare.TARGET["p95"]
    assert s["heading"][2] < 1e-6
    assert s["jumps"] == []                                        # drift is not a jump


def test_gaps_and_a_late_start_are_reported():
    truth = truth_rows()
    poses = own_frame(truth, every=5, t_from=110.0)               # 2 Hz, starts 10 s late
    poses = [p for p in poses if not 140.0 < p[0] < 145.0]         # 5 s without a pose
    s = compare.score(poses, truth)
    assert s["gaps"] == 1
    assert abs(s["start"] - 110.0) < 1e-6
    assert abs(s["rate"] - 91 / 50) < 1e-6                         # 92 poses over 50 s
    assert s["horizontal"][2] < 1e-6


def test_poses_before_the_truth_are_skipped():
    truth = truth_rows()
    poses = [(90.0, 0, 0, 0, 0.0)] + own_frame(truth)              # one pose before any truth
    s = compare.score(poses, truth)
    assert s["start"] == 100.0 and s["horizontal"][2] < 1e-6
    assert compare.score([(10.0, 0, 0, 0, 0.0)], truth) is None


def test_score_only_writes_the_report(tmp_path):
    run = tmp_path / "20261211_120000"
    (run / "survey" / "compare" / "mola").mkdir(parents=True)
    truth = truth_rows()
    with open(run / "drone_truth_sim.csv", "w") as handle:
        handle.write("sim_t,x,y,z,yaw,roll,pitch\n")
        for row in truth:
            handle.write(",".join("%.4f" % v for v in row) + "\n")
    write_tum(run / "survey" / "compare" / "mola" / "mola.tum", own_frame(truth))
    (run / "survey" / "compare" / "mola" / "cpu.txt").write_text("30.0\n")
    assert compare.main([str(run), "--score-only"]) == 0
    text = (run / "survey" / "compare.txt").read_text()
    assert "mola: 601 poses over 60 s (10.0 a second; the lidar gives 10)" in text
    assert "0.50 cores at real time" in text                       # 30 CPU s for 60 s
    assert "targets MISSED: none" in text
    assert "rtabmap-odom: no result" in text


def test_score_only_without_any_result_fails(tmp_path):
    run = tmp_path / "20261211_120000"
    run.mkdir()
    (run / "drone_truth_sim.csv").write_text("sim_t,x,y,z,yaw,roll,pitch\n100,0,0,0,0,0,0\n")
    assert compare.main([str(run), "--score-only"]) == 1


def test_a_run_without_the_raw_recording_says_how_to_make_one(tmp_path, capsys):
    run = tmp_path / "20261211_120000"
    run.mkdir()
    (run / "drone_truth_sim.csv").write_text("sim_t,x,y,z,yaw,roll,pitch\n100,0,0,0,0,0,0\n")
    assert compare.main([str(run)]) == 2
    assert "RECORD_RAW=1" in capsys.readouterr().err


# ------------------------------------------------------------------------------- the recording
def test_the_raw_recording_has_no_true_orientation():
    """The raw recording takes the IMU without Gazebo's true orientation (imu/raw), never the
    bridged one (imu/gz); the true pose is recorded for the score only."""
    module = launch_module("drone_survey.launch.py")
    cmd = module.raw_bag_command("/tmp/run/survey")
    assert cmd[4] == "/tmp/run/survey/raw"
    assert cmd[cmd.index("-s") + 1] == "mcap"
    assert cmd[cmd.index("--storage-preset-profile") + 1] == "zstd_fast"
    topics = cmd[cmd.index("--topics") + 1:]
    assert topics == ["/drone/points", "/drone/imu/raw", "/drone/clock", "/drone/truth/pose"]
    assert module.is_true("1") and module.is_true("true") and not module.is_true("0")


def test_the_imu_bridge_entry_is_lazy_and_named_for_the_cleaner():
    import yaml
    path = os.path.join(REPO, "src", "survey_patrol_bringup", "config", "bridge_drone.yaml")
    with open(path) as handle:
        entries = {e["ros_topic_name"]: e for e in yaml.safe_load(handle)}
    imu = entries["drone/imu/gz"]
    assert imu["ros_type_name"] == "sensor_msgs/msg/Imu" and imu["gz_type_name"] == "gz.msgs.IMU"
    assert imu["gz_topic_name"].endswith("/link/base_link/sensor/imu_sensor/imu")
    assert imu["lazy"] is True and imu["frame_id"] == "drone/base_link"


def imu_module():
    node = types.ModuleType("rclpy.node")
    node.Node = object
    stand_ins = {m: mock.MagicMock() for m in ("rclpy", "rclpy.qos", "rclpy.executors",
                                               "sensor_msgs", "sensor_msgs.msg")}
    stand_ins["rclpy.node"] = node
    with mock.patch.dict(sys.modules, stand_ins):
        sys.modules.pop("survey_patrol.imu_without_truth", None)
        module = importlib.import_module("survey_patrol.imu_without_truth")
    sys.modules.pop("survey_patrol.imu_without_truth", None)
    return module


def test_imu_without_truth_clears_the_orientation_only():
    module = imu_module()
    q = types.SimpleNamespace(x=0.1, y=0.2, z=0.3, w=0.9)
    msg = types.SimpleNamespace(orientation=q, orientation_covariance=[0.01] * 9,
                                angular_velocity=(1, 2, 3), linear_acceleration=(0, 0, 9.8),
                                header="stamp")
    out = module.without_truth(msg)
    assert (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 0.0)
    assert out.orientation_covariance[0] == -1.0                  # ROS: no orientation given
    assert out.angular_velocity == (1, 2, 3) and out.linear_acceleration == (0, 0, 9.8)
    assert out.header == "stamp"


def test_drone_survey_passes_record_raw(sandbox):
    env, _ = sandbox
    done = subprocess.run([os.path.join(REPO, "scripts", "drone.sh"), "survey"],
                          env=dict(env, DRY_RUN="1", SURVEY_LOG_DIR="/tmp/r1", RECORD_RAW="1"),
                          capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    assert "record_raw:=1" in done.stdout


def test_record_raw_is_a_setting_off_by_default():
    sys.path.insert(0, os.path.join(REPO, "scripts"))
    try:
        import settings
    finally:
        sys.path.pop(0)
    assert settings.SCALARS["record_raw"] is bool
    assert settings.load(os.path.join(REPO, "scenario.yaml"))["record_raw"] is False


def test_the_rtabmap_replay_uses_the_examples_settings_and_no_truth():
    module = launch_module("compare_rtabmap.launch.py")
    shared = module.shared(0.1)
    assert shared["use_sim_time"] is True and shared["frame_id"] == "drone/base_link"
    assert shared["Icp/MaxCorrespondenceDistance"] == "1.0"        # the example: voxel * 10
    odom = module.odometry(0.1)
    assert odom["guess_frame_id"] == "drone/base_link_stabilized" and odom["deskewing"] is False
    assert module.IMU_RAW == "/drone/imu/raw"                      # the cleaned IMU
    assert module.LIDAR_XYZ == ("0", "0", "0.30")                  # models/x500_survey
    assert module.mapping("/x")["database_path"] == "/x/rtabmap.db"


def fake_tools(tmp_path, mola_body):
    """`ros2` and `mola-lidar-odometry-cli` stand-ins on PATH: ros2 gives a package prefix, the
    MOLA stand-in runs mola_body (sh) and records its arguments."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    (bin_dir / "ros2").write_text("#!/bin/sh\necho /opt/ros/lyrical\n")
    (bin_dir / "mola-lidar-odometry-cli").write_text(
        "#!/bin/sh\necho \"$@\" > \"%s\"\n%s\n" % (tmp_path / "args.txt", mola_body))
    for f in bin_dir.iterdir():
        f.chmod(0o755)
    raw = tmp_path / "raw"
    raw.mkdir()
    (raw / "0_raw.mcap").write_text("")
    out = tmp_path / "out"
    out.mkdir()
    return str(bin_dir), str(raw), str(out)


def test_mola_gets_the_state_estimator_it_requires_and_a_failure_is_reported(tmp_path):
    """Run 20261215_094443: mola-lidar-odometry-cli 3.7.0 stopped at once with
    "--state-estimator-param-file is required", and the replay went on as if it had run."""
    import pytest
    bin_dir, raw, out = fake_tools(tmp_path, "exit 106")
    with mock.patch.dict(os.environ, {"PATH": bin_dir + os.pathsep + os.environ["PATH"]}):
        with open(os.path.join(out, "log.txt"), "w") as log, pytest.raises(RuntimeError) as err:
            compare.run_mola(raw, out, log)
    assert "ended with 106" in str(err.value)
    args = (tmp_path / "args.txt").read_text().split()
    estimator = args[args.index("--state-estimator-param-file") + 1]
    assert estimator == ("/opt/ros/lyrical/share/mola_lidar_odometry/state-estimator-params/"
                         "state-estimation-simple.yaml")


def test_mola_that_writes_no_poses_is_a_failure_and_an_old_result_is_removed(tmp_path):
    import pytest
    bin_dir, raw, out = fake_tools(tmp_path, "exit 0")
    old = os.path.join(out, "mola.tum")
    with open(old, "w") as handle:
        handle.write("1 0 0 0 0 0 0 1\n")
    with mock.patch.dict(os.environ, {"PATH": bin_dir + os.pathsep + os.environ["PATH"]}):
        with open(os.path.join(out, "log.txt"), "w") as log, pytest.raises(RuntimeError) as err:
            compare.run_mola(raw, out, log)
    assert "wrote no poses" in str(err.value) and not os.path.exists(old)


def test_mola_that_runs_gives_its_poses(tmp_path):
    bin_dir, raw, out = fake_tools(tmp_path, "")
    tum = os.path.join(out, "mola.tum")
    with open(tmp_path / "bin" / "mola-lidar-odometry-cli", "a") as handle:
        handle.write("echo '1 0 0 0 0 0 0 1' > '%s'\n" % tum)
    with mock.patch.dict(os.environ, {"PATH": bin_dir + os.pathsep + os.environ["PATH"]}):
        with open(os.path.join(out, "log.txt"), "w") as log:
            path, cpu = compare.run_mola(raw, out, log)
    assert path == tum and cpu >= 0.0


def test_an_empty_result_says_the_method_gave_no_poses(tmp_path):
    """Run 20261215_094443: RTAB-Map's odom.tum was there but empty, and the report said "no pose
    has a true pose at its moment", which points at the truth, not at the method."""
    run = tmp_path / "20261215_094443"
    (run / "survey" / "compare" / "rtabmap").mkdir(parents=True)
    (run / "drone_truth_sim.csv").write_text("sim_t,x,y,z,yaw,roll,pitch\n100,0,0,0,0,0,0\n")
    (run / "survey" / "compare" / "rtabmap" / "odom.tum").write_text("")
    compare.main([str(run), "--score-only"])
    text = (run / "survey" / "compare.txt").read_text()
    assert "rtabmap-odom: no poses (" in text and "the method gave none" in text


def test_the_replay_publishes_the_sensors_reliable():
    """Run 20261215_094443: rosbag2 replayed the sensors best effort (as the bridge published
    them), and RTAB-Map's reliable subscription got no scan. The replay now publishes them
    reliable, which serves reliable and best-effort subscribers alike."""
    import yaml
    overrides = yaml.safe_load(compare.qos_overrides())
    assert set(overrides) == {"/drone/points", "/drone/imu/raw", "/drone/clock"}
    for profile in overrides.values():
        assert profile["reliability"] == "reliable" and profile["history"] == "keep_last"
    assert "/drone/truth/pose" not in compare.REPLAYED     # the truth is never replayed


def recorder_module():
    node = types.ModuleType("rclpy.node")
    node.Node = object
    stand_ins = {m: mock.MagicMock() for m in (
        "rclpy", "rclpy.duration", "rclpy.qos", "rclpy.time", "nav_msgs", "nav_msgs.msg",
        "tf2_ros")}
    stand_ins["rclpy.node"] = node
    with mock.patch.dict(sys.modules, stand_ins):
        sys.modules.pop("survey_patrol.pose_recorder", None)
        module = importlib.import_module("survey_patrol.pose_recorder")
    sys.modules.pop("survey_patrol.pose_recorder", None)
    return module


def test_the_optimized_graph_gets_each_nodes_own_time():
    """Run 20261215_094443: RTAB-Map's mapPath gave its 498 poses one time (the latest update's),
    so they were all scored at one moment (17 m off). Each node now gets its own time from
    RTAB-Map's info messages, by node id; a node with no known time is left out and counted."""
    module = recorder_module()

    def pose(x):
        return types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=0.0, z=0.0),
                                     orientation=types.SimpleNamespace(x=0, y=0, z=0, w=1.0))
    ids = [3, 1, 2, 7]
    times = {1: 100.0, 2: 100.5, 3: 101.0, 9: 105.0}         # node 7: no time known
    lines, untimed = module.graph_lines(ids, [pose(3.0), pose(1.0), pose(2.0), pose(7.0)], times)
    assert untimed == 1
    assert [float(line.split()[0]) for line in lines] == [100.0, 100.5, 101.0]
    assert [float(line.split()[1]) for line in lines] == [1.0, 2.0, 3.0]
    same = module.graph_lines([1, 2], [pose(1.0), pose(2.0)], {1: 5.0, 2: 5.0})[0]
    assert len(same) == 2                                     # equal times do not fail


def test_the_rtabmap_replay_records_the_graph_not_the_path():
    module = launch_module("compare_rtabmap.launch.py")
    assert module.MAP_FRAME == "new_map"
    text = open(os.path.join(REPO, "src", "survey_patrol_bringup", "launch",
                             "compare_rtabmap.launch.py")).read()
    assert '("map_graph", "mapGraph")' in text and '"mapPath")' not in text


def test_the_rtabmap_replay_runs_in_its_own_ros_domain(tmp_path):
    """Runs 20261215_094443 and 20261215_120116: the simulation still ran during the replay, in
    ROS's default domain with the same topic and frame names, and RTAB-Map got the live drone's
    cloud publisher and transforms. Every replay process now runs in its own domain."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    out = tmp_path / "out"
    out.mkdir()
    seen = tmp_path / "domains.txt"
    # ros2 stand-in: notes its domain; `launch` writes one pose and waits to be stopped
    (bin_dir / "ros2").write_text(
        "#!/bin/sh\necho \"$1 ${ROS_DOMAIN_ID:-unset}\" >> '%s'\n"
        "if [ \"$1\" = launch ]; then echo '1 0 0 0 0 0 0 1' > '%s/odom.tum'; "
        "trap 'exit 0' INT; while true; do sleep 0.1; done; fi\n" % (seen, out))
    (bin_dir / "ros2").chmod(0o755)
    raw = tmp_path / "raw"
    raw.mkdir()
    env = {"PATH": str(bin_dir) + os.pathsep + os.environ["PATH"]}
    with mock.patch.dict(os.environ, env):
        os.environ.pop("ROS_DOMAIN_ID", None)
        with open(out / "log.txt", "w") as log:
            compare.run_rtabmap(str(raw), str(out), log, settle_s=0.3)
    lines = seen.read_text().split("\n")
    assert "launch 42" in lines and "bag 42" in lines
    assert compare.replay_env()["ROS_DOMAIN_ID"] == compare.REPLAY_DOMAIN != "0"


def _still_scans(noise_m, count=20, seed=1):
    import numpy as np
    rng = np.random.default_rng(seed)
    # one lidar standing still: 32 x 512 beams, each with its own true range (walls 1 to 20 m)
    az = np.linspace(-math.pi, math.pi, 512, endpoint=False)
    el = np.linspace(-0.39, 0.39, 32)
    a, e = np.meshgrid(az, el)
    direction = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], -1)
    direction = direction.reshape(-1, 3)
    true_range = rng.uniform(1.0, 20.0, len(direction))
    true_range[::50] = np.inf                       # beams with no return
    scans = []
    for _ in range(count):
        r = true_range + rng.normal(0.0, noise_m, len(direction))
        scans.append(direction * r[:, None])
    return scans


def test_range_noise_finds_the_noise_of_a_still_lidar():
    assert compare.range_noise(_still_scans(0.0)) < 1e-6
    assert abs(compare.range_noise(_still_scans(0.03)) - 0.03) < 0.002
    assert abs(compare.range_noise(_still_scans(0.005)) - 0.005) < 0.0005


def test_range_noise_needs_two_matching_scans():
    import numpy as np
    assert compare.range_noise([]) is None
    assert compare.range_noise([np.zeros((5, 3)), np.zeros((6, 3))]) is None


def test_noise_line_says_which_kind_of_recording():
    assert "noise-free" in compare.noise_line(0.0)
    assert "3.0 cm" in compare.noise_line(0.03) and "with lidar noise" in compare.noise_line(0.03)
    assert "not measured" in compare.noise_line(None)


def test_an_interrupted_rtabmap_replay_leaves_no_node_alive(tmp_path):
    """Run 20261216_090311 (gen2): a comparison stopped with Ctrl+C left RTAB-Map's nodes alive
    (their own process group), and a left-over imu_to_tf gave the live drone a second parent
    for drone/base_link: the drone did not fly its survey. The launch is now stopped always."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    out = tmp_path / "out"
    out.mkdir()
    pid_file = tmp_path / "launch.pid"
    # ros2 stand-in: `launch` notes its pid and ignores nothing but SIGINT; `bag` is stopped
    # by Ctrl+C (KeyboardInterrupt below, raised by the patched subprocess.run)
    (bin_dir / "ros2").write_text(
        "#!/bin/sh\nif [ \"$1\" = launch ]; then echo $$ > '%s'; "
        "trap 'exit 0' INT; while true; do sleep 0.1; done; fi\n" % pid_file)
    (bin_dir / "ros2").chmod(0o755)
    raw = tmp_path / "raw"
    raw.mkdir()

    def interrupted(*args, **kwargs):
        raise KeyboardInterrupt

    env = {"PATH": str(bin_dir) + os.pathsep + os.environ["PATH"]}
    with mock.patch.dict(os.environ, env), mock.patch.object(compare.subprocess, "run",
                                                             interrupted):
        with open(out / "log.txt", "w") as log:
            try:
                compare.run_rtabmap(str(raw), str(out), log, settle_s=0.3)
            except KeyboardInterrupt:
                pass
            else:
                raise AssertionError("the Ctrl+C must still reach the caller")
    pid = int(pid_file.read_text())
    assert not os.path.exists(f"/proc/{pid}") or open(f"/proc/{pid}/stat").read().split(
        ")")[1].split()[0] == "Z"


def test_stop_and_a_new_run_know_the_compare_programs():
    """./run stop stops what ./run compare leaves; ./run refuses to start while it is alive."""
    stop = open(os.path.join(REPO, "scripts", "stop.sh")).read()
    session = open(os.path.join(REPO, "scripts", "session.sh")).read()
    for name in ("imu_filter_madgwick_node", "rtabmap_util/imu_to_tf", "rtabmap_odom/icp_odometry",
                 "rtabmap_slam/rtabmap", "mola-lidar-odometry-cli"):
        assert name in stop and name in session
