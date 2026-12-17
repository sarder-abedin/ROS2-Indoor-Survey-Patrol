"""One clock (docs/PLAN.md part 1, step 4): every node runs on Gazebo's time, and the sensors'
own stamps are kept. These tests fail when a launch file, a config, a script or a node goes back
to the computer's clock."""
import glob
import os
import re
import subprocess
import sys

import yaml
from conftest import REPO, run
from test_drone_config import launch_module

from survey_patrol import sim_clock

BRINGUP = os.path.join(REPO, "src", "survey_patrol_bringup")
NODES = os.path.join(REPO, "src", "survey_patrol", "survey_patrol")
LAUNCHES = sorted(glob.glob(os.path.join(BRINGUP, "launch", "*.launch.py")))


def test_the_simulation_runs_on_gazebos_time():
    assert sim_clock.USE_SIM_TIME is True and sim_clock.PARAMS == {"use_sim_time": True}


def _mode(value):
    code = "from survey_patrol import sim_clock as c; print(c.MODE, c.SIM, c.USE_SIM_TIME)"
    env = dict(os.environ, SURVEY_MODE=value)
    return subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True,
                          cwd=os.path.join(REPO, "src", "survey_patrol"))


def test_a_real_robot_runs_on_the_computers_clock():
    assert _mode("real").stdout.split() == ["real", "False", "False"]
    assert _mode("sim").stdout.split() == ["sim", "True", "True"]
    bad = _mode("gazebo")
    assert bad.returncode != 0 and "SURVEY_MODE" in bad.stderr


def test_every_launch_file_puts_its_nodes_on_gazebos_time():
    assert len(LAUNCHES) >= 9
    for path in LAUNCHES:
        text = open(path).read()
        name = os.path.basename(path)
        # SetParameter first: it reaches every node started after it, also Nav2's and MAVROS's
        assert "sim_clock.launch_action()" in text, name
        assert not re.search(r'"use_sim_time":\s*False', text), name


def test_no_config_sets_the_clock():
    # a value in a node's own file wins over the launch file's SetParameter, so it would keep
    # Gazebo's time on a real robot (or the computer's in simulation): the mode alone decides
    for path in glob.glob(os.path.join(BRINGUP, "config", "*.yaml")):
        doc = yaml.safe_load(open(path)) or {}
        nodes = doc.values() if isinstance(doc, dict) else []
        for node in nodes:
            params = node.get("ros__parameters", {}) if isinstance(node, dict) else {}
            assert "use_sim_time" not in params, os.path.basename(path)


def test_mavros_runs_on_gazebos_time(tmp_path):
    src = tmp_path / "px4_config.yaml"
    src.write_text("/**/imu:\n  ros__parameters:\n    frame_id: base_link\n")
    out = yaml.safe_load(launch_module("vehicle_link.launch.py").robot_config(str(src), "drone"))
    assert out["/**"]["ros__parameters"]["use_sim_time"] is True


def test_the_recordings_use_gazebos_time():
    module = launch_module("drone_survey.launch.py")
    assert "--use-sim-time" in module.bag_command("/tmp/s")
    assert "--use-sim-time" in module.raw_bag_command("/tmp/s")


def test_the_scans_keep_their_own_stamp():
    # before step 4 drone_frames (and rover_scan, removed in step U) put the arrival time on
    # each scan
    for name in ("drone_frames.py",):
        text = open(os.path.join(NODES, name)).read()
        assert "get_clock().now()" not in text, name
    frames = open(os.path.join(NODES, "drone_frames.py")).read()
    assert "stamp = msg.header.stamp" in frames


def test_the_truth_files_use_the_nodes_clock():
    # the truth rows are matched with message stamps (screening/shared_map.py): one clock
    for name in ("truth_check.py", "survey_mission.py"):
        assert "time.time()" not in open(os.path.join(NODES, name)).read(), name


def test_the_ros2_run_commands_take_the_clock_from_the_mode(sandbox):
    found = 0
    for name in ("mission.sh", "rover.sh"):
        for line in open(os.path.join(REPO, "scripts", name)):
            if re.search(r"\(ros2 run survey_patrol (dispatcher|start_pose)", line):
                found += 1
                assert "use_sim_time:=$SIM_TIME" in line, (name, line)
    assert found == 2
    env, _ = sandbox
    for mode, value in (("sim", "true"), ("real", "false")):
        done = run(["scripts/rover.sh", "dispatch"], dict(env, DRY_RUN="1", SURVEY_MODE=mode))
        assert done.returncode == 0, done.stderr
        assert f"use_sim_time:={value}" in done.stdout


def test_the_real_recordings_use_the_computers_clock():
    code = ("import sys; sys.path.insert(0, 'tests'); from test_drone_config import launch_module;"
            "m = launch_module('drone_survey.launch.py');"
            "print(m.bag_command('/s')); print(m.raw_bag_command('/s')); print(m.floor_m2('x'))")
    done = subprocess.run([sys.executable, "-c", code], cwd=REPO, capture_output=True, text=True,
                          env=dict(os.environ, SURVEY_MODE="real"))
    assert done.returncode == 0, done.stderr
    bag, raw, floor = done.stdout.splitlines()
    assert "--use-sim-time" not in bag and "--use-sim-time" not in raw
    # no Gazebo clock or truth on a real drone; PX4's IMU (hardware.yaml drone.imu.real_topic)
    assert "/drone/clock" not in raw and "/drone/truth/pose" not in raw
    assert "/drone/mavros/imu/data_raw" in raw and "/drone/points" in raw
    assert floor == "0.0"


def test_one_clock_bridge_starts_with_the_simulation(sandbox):
    env, _ = sandbox
    done = run(["scripts/clock.sh"], dict(env, DRY_RUN="1"))
    assert done.returncode == 0, done.stderr
    assert "/world/warehouse/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" in done.stdout
    assert "/world/warehouse/clock:=/clock" in done.stdout
    done = run(["./run", "SURVEY=1"], dict(env, DRY_RUN="1"))
    assert done.returncode == 0, done.stderr
    assert done.stdout.count("part clock:") == 1


def test_a_real_drone_starts_no_gazebo_truth():
    code = ("import sys; sys.path.insert(0, 'tests'); from test_drone_config import launch_module;"
            "m = launch_module('drone_slam.launch.py');"
            "cfg = dict(truth_model='m', truth_csv='', truth_stamped_csv='',"
            " truth_origin='0,0,0,0,0,0');"
            "print(len(m.sim_only(cfg)), m.imu_topic())")
    out = {}
    for mode in ("sim", "real"):
        done = subprocess.run([sys.executable, "-c", code], cwd=REPO, capture_output=True,
                              text=True, env=dict(os.environ, SURVEY_MODE=mode))
        assert done.returncode == 0, done.stderr
        out[mode] = done.stdout.split()
    assert out["sim"] == ["2", "/drone/imu/raw"]          # truth_check, imu_without_truth
    assert out["real"] == ["0", "/drone/mavros/imu/data_raw"]
