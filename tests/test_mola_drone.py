"""Step 5a (docs/PLAN.md part 1): MOLA gives the drone its position; flat_map makes its map."""
import math
import os
import random
import subprocess
from types import SimpleNamespace

import numpy as np

from test_drone_config import launch_module

from survey_patrol import flat_map, mola_frames

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LAUNCH = os.path.join(REPO, "src", "survey_patrol_bringup", "launch")
PKG = os.path.join(REPO, "src", "survey_patrol")


def read(*parts):
    return open(os.path.join(REPO, *parts)).read()


def test_mola_gets_only_the_drones_own_sensors_and_its_own_frames():
    module = launch_module("drone_slam.launch.py")
    args = module.mola_args()
    assert args["lidar_topic_name"] == "/drone/points"
    assert args["imu_topic_name"] == "/drone/imu/raw"           # Gazebo's true orientation gone
    # the sensor mounts are fixed numbers: the TF has PX4's tilt in it (the circle B3)
    assert args["ignore_lidar_pose_from_tf"] == "true"
    assert args["ignore_imu_pose_from_tf"] == "true"
    assert module.LIDAR_Z_M == 0.30                               # models/x500_survey lidar3d_link
    # its own frames: drone/map and drone/base_link have parents already (mola_frames joins them)
    frames = {args["mola_tf_base_link"], args["mola_lo_reference_frame"],
              args["mola_state_estimator_reference_frame"]}
    assert frames == {"drone/mola_base_link", "drone/mola_map"}
    assert args["publish_localization_following_rep105"] == "False"
    assert args["use_sim_time"] == "True"
    assert args["use_mola_gui"] == "False" and args["use_rviz"] == "False"


def test_the_lidar_mount_matches_the_model():
    from survey_patrol import hardware
    template = read("src", "survey_patrol_bringup", "models", "x500_survey", "model.sdf.in")
    sdf = hardware.drone_sdf(hardware.load(), template)
    link = sdf[sdf.index('<link name="lidar3d_link">'):]
    pose = link[link.index("<pose"):link.index("</pose>")]
    assert [float(v) for v in pose.split(">")[1].split()[:3]] == [0.0, 0.0, 0.30]


def test_the_drones_slam_part_is_mola_and_flat_map_not_slam_toolbox():
    text = read("src", "survey_patrol_bringup", "launch", "drone_slam.launch.py")
    code = text[text.index('"""', 3) + 3:]                     # the docstring may name it
    assert 'executable="imu_without_truth"' in code
    assert "*mola_actions()" in code
    assert 'executable="mola_frames"' in code and 'executable="flat_map"' in code
    assert "slam_toolbox" not in code and "slam_activate" not in code
    assert not os.path.exists(os.path.join(REPO, "src", "survey_patrol_bringup", "config",
                                           "slam_drone.yaml"))
    # one IMU cleaner only: the survey part no longer starts its own
    assert 'executable="imu_without_truth"' not in read("src", "survey_patrol_bringup", "launch",
                                                        "drone_survey.launch.py")
    # nor the rover (step R: it localizes on the drone's map)
    assert not os.path.exists(os.path.join(REPO, "src", "survey_patrol_bringup", "launch",
                                           "rover_slam.launch.py"))


def test_the_new_nodes_are_installed():
    setup = read("src", "survey_patrol", "setup.py")
    assert '"mola_frames = survey_patrol.mola_frames:main"' in setup
    assert '"flat_map = survey_patrol.flat_map:main"' in setup


def test_the_survey_freezes_the_flat_map_once_landed():
    text = read("src", "survey_patrol", "survey_patrol", "survey_mission.py")
    assert 'create_client(Trigger, "flat_map/freeze")' in text
    assert "slam_toolbox.srv" not in text and "def do_freeze_map" in text
    node = read("src", "survey_patrol", "survey_patrol", "flat_map.py")
    assert '"flat_map/freeze"' in node


def test_no_shadow_left(sandbox):
    env, _ = sandbox
    done = subprocess.run([os.path.join(REPO, "scripts", "drone.sh"), "slam"],
                          env=dict(env, DRY_RUN="1", SURVEY_LOG_DIR="/x/run"),
                          capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    assert "mola_truth_csv" not in done.stdout
    assert "shadow" not in read("run")
    assert not os.path.exists(os.path.join(REPO, "screening", "shadow.py"))


# --- mola_frames: drone/map -> drone/odom from MOLA's pose and the odometry -----------------

def _transform(x, y, yaw, z=0.0, roll=0.0, pitch=0.0):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    q = SimpleNamespace(w=cr * cp * cy + sr * sp * sy, x=sr * cp * cy - cr * sp * sy,
                        y=cr * sp * cy + sr * cp * sy, z=cr * cp * sy - sr * sp * cy)
    return SimpleNamespace(translation=SimpleNamespace(x=x, y=y, z=z), rotation=q)


def test_mola_frames_keeps_only_x_y_and_heading():
    x, y, yaw = mola_frames.pose2d_of(_transform(1.5, -2.0, 2.5, z=2.1, roll=0.1, pitch=-0.05))
    assert (round(x, 6), round(y, 6)) == (1.5, -2.0)
    assert abs(yaw - 2.5) < 0.01                    # small tilts barely change the heading


def test_map_to_odom_puts_the_drone_where_mola_says():
    rng = random.Random(5)
    for _ in range(200):
        mola = (rng.uniform(-40, 40), rng.uniform(-40, 40), rng.uniform(-math.pi, math.pi))
        odom = (rng.uniform(-40, 40), rng.uniform(-40, 40), rng.uniform(-math.pi, math.pi))
        got = mola_frames.compose(mola_frames.map_to_odom(mola, odom), odom)
        assert abs(got[0] - mola[0]) < 1e-9 and abs(got[1] - mola[1]) < 1e-9
        assert abs(math.remainder(got[2] - mola[2], 2 * math.pi)) < 1e-9


def test_mola_frames_has_no_stand_in_pose():
    """No pose before MOLA's first, and no odometry of another moment (it would add error)."""
    text = read("src", "survey_patrol", "survey_patrol", "mola_frames.py")
    body = text[text.index("def tick"):text.index("def report")]
    assert "lookup_transform(self.odom, self.base, stamp)" in body     # at MOLA's moment
    assert body.count("lookup_transform") == 2
    assert "if self.correction is None:\n                return" in body


# --- flat_map: the log-odds grid ---------------------------------------------------------------

def _room_scan(pose, half=5.0, beams=720):
    """Ranges from pose to the walls of a square room |x|, |y| <= half (no other solid)."""
    x, y, yaw = pose
    angles = np.linspace(-math.pi, math.pi, beams, endpoint=False)
    out = []
    for a in angles:
        dx, dy = math.cos(a + yaw), math.sin(a + yaw)
        ts = [(s * half - x) / dx for s in (-1, 1) if abs(dx) > 1e-9] + \
             [(s * half - y) / dy for s in (-1, 1) if abs(dy) > 1e-9]
        out.append(min(t for t in ts if t > 0))
    return angles, np.array(out)


def _cell(m, x, y):
    col = int(math.floor((x - m.origin[0]) / m.res))
    row = int(math.floor((y - m.origin[1]) / m.res))
    return m.occupancy()[row, col]


def test_flat_map_marks_walls_free_space_and_unknown():
    m = flat_map.FlatMap()
    for _ in range(3):
        m.add_scan((0.0, 0.0, 0.3), *_room_scan((0.0, 0.0, 0.3)), 0.3, 30.0)
    assert _cell(m, 5.01, 0.0) == 100 and _cell(m, 0.0, -4.99) == 100       # walls
    assert _cell(m, 2.0, 2.0) == 0 and _cell(m, -3.0, 1.0) == 0              # inside
    assert _cell(m, 7.0, 0.0) == -1                                          # behind a wall
    assert 90.0 < m.known_m2() < 110.0                                       # the 10 m room


def test_flat_map_grows_as_the_drone_flies():
    m = flat_map.FlatMap(margin=1.0)
    m.add_scan((0.0, 0.0, 0.0), *_room_scan((0.0, 0.0, 0.0), half=3.0), 0.3, 30.0)
    first = m.grid.shape
    angles, ranges = _room_scan((0.0, 0.0, 0.0), half=3.0)
    m.add_scan((20.0, 10.0, 0.0), angles, ranges, 0.3, 30.0)               # a room further on
    assert m.grid.shape[0] > first[0] and m.grid.shape[1] > first[1]
    assert _cell(m, 23.01, 10.0) == 100 and _cell(m, 3.01, 0.0) == 100     # both rooms kept


def test_flat_map_no_return_is_free_space_and_nan_is_nothing():
    m = flat_map.FlatMap()
    m.add_scan((0.0, 0.0, 0.0), [0.0, math.pi / 2], [float("inf"), float("nan")], 0.3, 30.0)
    assert _cell(m, 10.0, 0.0) == 0                     # open: free up to free_range (15 m)
    assert _cell(m, 16.0, 0.0) == -1
    assert not (m.occupancy() == 100).any()             # no wall where nothing was hit
    assert _cell(m, 0.0, 3.0) == -1                     # NaN: no measurement


def test_one_stray_hit_is_cleared_by_later_passes():
    m = flat_map.FlatMap()
    m.add_scan((0.0, 0.0, 0.0), [0.0], [3.0], 0.3, 30.0)               # e.g. the rover passing
    assert _cell(m, 3.0, 0.0) == 100
    for _ in range(4):
        m.add_scan((0.0, 0.0, 0.0), [0.0], [6.0], 0.3, 30.0)
    assert _cell(m, 3.0, 0.0) == 0 and _cell(m, 6.0, 0.0) == 100


# --- the startup race of run 20261216_134751: never silent again -------------------------------

def test_silent_topic_speaks_only_when_a_publisher_sends_nothing():
    from survey_patrol.silent_topic import SilentTopic
    s = SilentTopic(start_s=100.0, limit_s=10.0, repeat_s=30.0)
    assert not s.check(105.0, publishers=1)            # too early
    assert not s.check(115.0, publishers=0)            # nobody publishes: nothing to say
    assert s.check(111.0, publishers=1)                # the race
    assert not s.check(120.0, publishers=1)            # not every tick
    assert s.check(141.0, publishers=1)                # again after repeat_s
    s.got()
    assert not s.check(500.0, publishers=1)            # a message came: all is well


def test_both_px4_readers_watch_for_the_race():
    for name, callback in (("drone_frames.py", "self.on_pose"), ("slam_to_px4.py", "self.on_px4")):
        text = read("src", "survey_patrol", "survey_patrol", name)
        assert "self.px4_silence.got()" in text and "def watch_px4" in text, name
        body = text[text.index("def watch_px4"):]
        assert "self.destroy_subscription(self.px4_sub)" in body, name
        assert callback in body, name


def test_px4_gets_molas_own_pose_and_strays_no_more_than_the_margin():
    # docs/PLAN.md 0.5b, V1: map -> base_link moves with PX4's own velocity between MOLA poses;
    # sent to PX4 it told PX4 its own motion back. MOLA's pose only, at MOLA's moment.
    text = read("src", "survey_patrol", "survey_patrol", "slam_to_px4.py")
    send = text[text.index("def send"):text.index("def on_px4")]
    assert "lookup_transform(self.mola_map, self.mola_base" in send
    assert "self.map_frame, self.base_frame" not in text
    launch = read("src", "survey_patrol_bringup", "launch", "drone_slam.launch.py")
    assert '"keep_distance_m": float(HW[NS]["body"]["position_margin"])' in launch
    assert '"mola_base_frame": MOLA_BASE_FRAME' in launch
