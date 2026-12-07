"""Step 2's configuration: frames, topics and the rules of lessons 5 and 6 (spec section 6)."""
import importlib.util
import os
import subprocess
import sys
from unittest import mock

import yaml

from conftest import REPO

BRINGUP = os.path.join(REPO, "src", "survey_patrol_bringup")


def load(name):
    with open(os.path.join(BRINGUP, "config", name)) as handle:
        return yaml.safe_load(handle)


# The launch files' helpers are plain Python; the launch libraries are stand-ins here (no ROS).
STAND_INS = ("launch", "launch.actions", "launch.substitutions", "launch.event_handlers",
             "launch.events",
             "launch.launch_description_sources", "launch_ros", "launch_ros.actions",
             "launch_ros.descriptions", "ament_index_python", "ament_index_python.packages")


def launch_module(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(BRINGUP, "launch", name))
    module = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, {m: mock.MagicMock() for m in STAND_INS}):
        spec.loader.exec_module(module)
    return module


def test_slam_toolbox_frames_and_map_name():
    p = load("slam_drone.yaml")["/**"]["ros__parameters"]
    assert (p["odom_frame"], p["map_frame"], p["base_frame"]) == (
        "drone/odom", "drone/map", "drone/base_link")
    assert p["scan_topic"] == "/drone/scan"
    assert p["map_name"] == "/drone/map"           # lesson 5: not the absolute /map
    assert p["mode"] == "mapping"


def test_odometry_fuses_only_velocities():
    p = load("ekf_drone.yaml")["/**"]["ros__parameters"]
    assert p["two_d_mode"] is True
    assert (p["odom_frame"], p["base_link_frame"], p["world_frame"]) == (
        "drone/odom", "drone/base_link", "drone/odom")
    c = p["odom0_config"]
    assert not any(c[0:6]), "never PX4's position: it follows the SLAM pose"
    assert c[6] and c[7] and c[11]


def test_nav2_frames_and_omni_controller():
    p = load("nav2_drone.yaml")["/**"]
    text = yaml.safe_dump(p)
    assert "<ID>" not in text and " map\n" not in text
    assert p["bt_navigator"]["ros__parameters"]["global_frame"] == "drone/map"
    follow = p["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["motion_model"] == "omni"
    assert follow["omni"]["plugin"] == "mppi::OmniMotionModel"
    glob = p["global_costmap"]["global_costmap"]["ros__parameters"]
    assert glob["static_layer"]["map_topic"] == "/drone/map"
    assert glob["obstacle_layer"]["scan"]["topic"] == "/drone/scan"
    local = p["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local["global_frame"] == "drone/odom"


def test_flight_launch_has_no_bond_and_no_tf_remap():
    text = open(os.path.join(BRINGUP, "launch", "drone_flight.launch.py")).read()
    container = open(os.path.join(BRINGUP, "..", "survey_patrol", "survey_patrol",
                                  "nav2_container.py")).read()
    assert "nav2_container.container(" in text and '"bond_timeout": 0.0' in container
    assert "remappings" not in text and "remappings" not in container  # lesson 6: no /tf remap


def test_slice_is_at_the_flying_height():
    module = launch_module("drone_slam.launch.py")
    p = module.slice_params(2.0)
    assert p["target_frame"] == "drone/base_link"
    assert p["min_height"] < 2.0 < p["max_height"]


def test_mavros_frames_start_with_the_robot_id(tmp_path):
    module = launch_module("vehicle_link.launch.py")
    src = tmp_path / "px4_config.yaml"
    src.write_text("/**/local_position:\n  ros__parameters:\n    frame_id: map\n"
                   "    tf.send: false\n    tf.child_frame_id: base_link\n"
                   "/**/imu:\n  ros__parameters:\n    frame_id: base_link\n")
    out = yaml.safe_load(module.robot_config(str(src), "drone"))
    lp = out["/**/local_position"]["ros__parameters"]
    assert lp["tf.child_frame_id"] == "drone/base_link" and lp["frame_id"] == "drone/map"
    assert lp["tf.send"] is False
    assert out["/**/imu"]["ros__parameters"]["frame_id"] == "drone/base_link"


def test_drone_script_dry_run(sandbox):
    env, _ = sandbox
    for what, launch in (("slam", "drone_slam.launch.py"), ("flight", "drone_flight.launch.py")):
        done = subprocess.run([os.path.join(REPO, "scripts", "drone.sh"), what],
                              env=dict(env, DRY_RUN="1", FLIGHT_HEIGHT_M="2.5"),
                              capture_output=True, text=True)
        assert done.returncode == 0, done.stderr
        assert launch in done.stdout and "height_m:=2.5" in done.stdout
