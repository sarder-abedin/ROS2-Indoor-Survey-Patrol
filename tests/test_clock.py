"""One clock (docs/PLAN.md part 1, step 4): every node runs on Gazebo's time, and the sensors'
own stamps are kept. These tests fail when a launch file, a config, a script or a node goes back
to the computer's clock."""
import glob
import os
import re

import yaml
from conftest import REPO, run
from test_drone_config import launch_module

from survey_patrol import sim_clock

BRINGUP = os.path.join(REPO, "src", "survey_patrol_bringup")
NODES = os.path.join(REPO, "src", "survey_patrol", "survey_patrol")
# compare_rtabmap.launch.py replays a recording and sets use_sim_time itself (step 3)
LAUNCHES = sorted(p for p in glob.glob(os.path.join(BRINGUP, "launch", "*.launch.py"))
                  if not p.endswith("compare_rtabmap.launch.py"))


def test_the_simulation_runs_on_gazebos_time():
    assert sim_clock.USE_SIM_TIME is True and sim_clock.PARAMS == {"use_sim_time": True}


def test_every_launch_file_puts_its_nodes_on_gazebos_time():
    assert len(LAUNCHES) >= 9
    for path in LAUNCHES:
        text = open(path).read()
        name = os.path.basename(path)
        # SetParameter first: it reaches every node started after it, also Nav2's and MAVROS's
        assert "sim_clock.launch_action()" in text, name
        assert not re.search(r'"use_sim_time":\s*False', text), name


def test_no_config_turns_gazebos_time_off():
    for path in glob.glob(os.path.join(BRINGUP, "config", "*.yaml")):
        text = open(path).read()
        assert not re.search(r"use_sim_time:\s*false", text, re.I), os.path.basename(path)
    for name in ("ekf_drone.yaml", "ekf_rover.yaml", "slam_drone.yaml", "slam_rover.yaml"):
        doc = yaml.safe_load(open(os.path.join(BRINGUP, "config", name)))
        values = [p["ros__parameters"]["use_sim_time"] for p in doc.values()
                  if "use_sim_time" in p.get("ros__parameters", {})]
        assert values == [True], name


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
    # before step 4 rover_scan and drone_frames put the arrival time on each scan
    for name in ("rover_scan.py", "drone_frames.py"):
        text = open(os.path.join(NODES, name)).read()
        assert "get_clock().now()" not in text, name
    frames = open(os.path.join(NODES, "drone_frames.py")).read()
    assert "stamp = msg.header.stamp" in frames


def test_the_truth_files_use_the_nodes_clock():
    # the truth rows are matched with message stamps (screening/shared_map.py): one clock
    for name in ("truth_check.py", "survey_mission.py"):
        assert "time.time()" not in open(os.path.join(NODES, name)).read(), name


def test_the_ros2_run_commands_use_gazebos_time():
    for name in ("mission.sh", "rover.sh"):
        for line in open(os.path.join(REPO, "scripts", name)):
            if re.search(r"\(ros2 run survey_patrol (dispatcher|start_pose)", line):
                assert "use_sim_time:=true" in line, (name, line)


def test_one_clock_bridge_starts_with_the_simulation(sandbox):
    env, _ = sandbox
    done = run(["scripts/clock.sh"], dict(env, DRY_RUN="1"))
    assert done.returncode == 0, done.stderr
    assert "/world/warehouse/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" in done.stdout
    assert "/world/warehouse/clock:=/clock" in done.stdout
    done = run(["./run", "SURVEY=1"], dict(env, DRY_RUN="1"))
    assert done.returncode == 0, done.stderr
    assert done.stdout.count("part clock:") == 1
