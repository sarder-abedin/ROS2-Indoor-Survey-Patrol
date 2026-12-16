"""Step 5's configuration: the rover's frames, topics and controller, its start on the saved
map, and the run's parts and views."""
import math
import os
import subprocess
import time

import pytest
import yaml

import settings
from conftest import REPO
from test_drone_config import BRINGUP, launch_module, load


def test_odometry_is_wheels_plus_imu_turn_rate():
    p = load("ekf_rover.yaml")["/**"]["ros__parameters"]
    assert p["two_d_mode"] is True
    assert (p["odom_frame"], p["base_link_frame"], p["world_frame"]) == (
        "rover/odom", "rover/base_link", "rover/odom")
    assert p["odom0"] == "/rover/wheel/odometry"
    assert p["imu0"] == "/rover/mavros/imu/data"
    odom, imu = p["odom0_config"], p["imu0_config"]
    assert [i for i, on in enumerate(odom) if on] == [6, 7]       # vx, vy
    assert [i for i, on in enumerate(imu) if on] == [11]          # vyaw only, never PX4's yaw


def test_nav2_is_rover_framed_and_forward_only():
    p = load("nav2_rover.yaml")["/**"]
    text = yaml.safe_dump(p)
    assert "drone" not in text and "<ID>" not in text
    assert p["bt_navigator"]["ros__parameters"]["global_frame"] == "rover/map"
    follow = p["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["motion_model"] == "DiffDrive"
    # Nav2 1.5.3 loads the motion model as a plugin named under the model's name: without it
    # controller_server fails to configure (your first step-5 run)
    assert follow["DiffDrive"]["plugin"] == "mppi::DiffDriveMotionModel"
    assert follow["vx_min"] == 0.0, "PX4's OFFBOARD velocity drives forward only (drive.py)"
    assert follow["vy_max"] == 0.0
    glob = p["global_costmap"]["global_costmap"]["ros__parameters"]
    assert glob["static_layer"]["map_topic"] == "/rover/map"
    assert glob["obstacle_layer"]["scan"]["topic"] == "/rover/localization/scan"
    assert p["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] is False


def test_amcl_and_map_server():
    p = load("nav2_rover.yaml")["/**"]
    amcl = p["amcl"]["ros__parameters"]
    assert (amcl["global_frame_id"], amcl["odom_frame_id"], amcl["base_frame_id"]) == (
        "rover/map", "rover/odom", "rover/base_link")
    assert amcl["scan_topic"] == "/rover/localization/scan"
    assert amcl["map_topic"] == "/rover/map"
    assert amcl["set_initial_pose"] is True
    server = p["map_server"]["ros__parameters"]
    assert (server["frame_id"], server["topic_name"]) == ("rover/map", "/rover/map")


def test_localization_launch_fills_in_the_map_and_start():
    module = launch_module("rover_localization.launch.py")
    map_params, pose = module.localization_params("/m/map.yaml", 0.0, 12.0, 0.5)
    assert map_params == {"yaml_filename": "/m/map.yaml"}
    assert (pose["initial_pose.x"], pose["initial_pose.y"], pose["initial_pose.yaw"]) == (
        0.0, 12.0, 0.5)
    odometry = launch_module("rover_odometry.launch.py")
    assert set(odometry.SENSORS) == {"lidar_link", "camera_link"}
    # the odometry starts at the dock in the drone's frame: the rover's SLAM map is in it too
    state = odometry.initial_state(0.0, 12.0, 0.5)
    assert len(state) == 15 and (state[0], state[1], state[5]) == (0.0, 12.0, 0.5)


def test_one_view_shows_both_robots():
    # the rover's map frame is the drone's (docs/PLAN.md, section 3): a fixed identity transform
    # joins the two TF trees, so ./run view draws the rover on the drone's map
    text = open(os.path.join(BRINGUP, "launch", "rover_odometry.launch.py")).read()
    assert '"--frame-id", "drone/map", "--child-frame-id", f"{NS}/map"' in text
    view = yaml.safe_load(open(os.path.join(BRINGUP, "rviz", "survey.rviz")))
    view = view["Visualization Manager"]
    assert view["Global Options"]["Fixed Frame"] == "drone/map"
    shown = {d["Name"]: d for d in view["Displays"]}
    assert shown["frames"]["Frames"]["rover/base_link"]["Value"] is True
    lidar = shown["rover 2D lidar (green)"]
    assert lidar["Enabled"] and lidar["Topic"]["Value"] == "/rover/localization/scan"


def test_rover_launches_have_no_bond_and_no_tf_remap():
    # rover_drive's lifecycle manager is in the Nav2 container (survey_patrol/nav2_container.py)
    container = open(os.path.join(BRINGUP, "..", "survey_patrol", "survey_patrol",
                                  "nav2_container.py")).read()
    assert '"bond_timeout": 0.0' in container and "remappings" not in container
    for name in ("rover_localization.launch.py", "rover_drive.launch.py",
                 "rover_survey.launch.py"):
        text = open(os.path.join(BRINGUP, "launch", name)).read()
        assert '"bond_timeout": 0.0' in text or "nav2_container.container(" in text, name
        assert "remappings" not in text, name


def test_the_rover_starts_at_its_dock_in_the_drones_map():
    s = settings.load(environ={})
    x, y, yaw = settings.rover_start(s)
    drone, rover = s["fleet"]["drone"], s["fleet"]["rover"]
    assert math.isclose(math.hypot(x, y), math.hypot(rover.x - drone.x, rover.y - drone.y))
    assert math.isclose(x, 0.0, abs_tol=1e-9) and math.isclose(y, 12.0) and yaw == 0.0


def test_rover_map_latest_path_and_none(tmp_path):
    s = settings.load(environ={})
    with pytest.raises(settings.SettingsError, match="no saved map"):
        settings.rover_map(s, logs_root=str(tmp_path))
    maps = []
    for run in ("run_a", "run_b"):
        path = tmp_path / run / "survey" / "map.yaml"
        path.parent.mkdir(parents=True)
        path.write_text("image: map.pgm\n")
        maps.append(path)
    now = time.time()
    os.utime(maps[0], (now, now))
    os.utime(maps[1], (now - 100, now - 100))
    assert settings.rover_map(s, logs_root=str(tmp_path)) == str(maps[0])
    assert settings.rover_map({**s, "rover_map": str(maps[1])}) == str(maps[1])
    with pytest.raises(settings.SettingsError, match="no such file"):
        settings.rover_map({**s, "rover_map": str(tmp_path / "nothing.yaml")})


def test_rviz_rover_view_clicks_go_to_the_rover():
    with open(os.path.join(BRINGUP, "rviz", "rover.rviz")) as handle:
        rviz = yaml.safe_load(handle)
    manager = rviz["Visualization Manager"]
    assert manager["Global Options"]["Fixed Frame"] == "rover/map"
    tools = {t["Class"].split("/")[-1]: t for t in manager["Tools"]}
    assert tools["SetGoal"]["Topic"]["Value"] == "/rover/goal_pose"
    assert tools["SetInitialPose"]["Topic"]["Value"] == "/rover/initialpose"
    topics = {d.get("Topic", {}).get("Value") for d in manager["Displays"]}
    assert {"/rover/map", "/rover/localization/scan", "/rover/plan"} <= topics


def test_run_view_rover_picks_the_rover_view():
    env = {**os.environ, "DRY_RUN": "1"}
    out = subprocess.run([os.path.join(REPO, "run"), "view", "rover"], env=env,
                         capture_output=True, text=True, check=True).stdout
    assert out.strip().endswith("rviz/rover.rviz")
    bad = subprocess.run([os.path.join(REPO, "run"), "view", "nope"], env=env,
                         capture_output=True, text=True)
    assert bad.returncode == 2


def test_wheels_do_not_outvote_the_lidar():
    # run 20261208_091036: wheels 0.00 m/s, lidar 0.22 m/s, true 0.25 m/s; AMCL 1.1 m behind
    p = load("ekf_rover.yaml")["/**"]["ros__parameters"]
    assert p["odom1"] == "/rover/scan/odometry"
    assert 0 < p["odom0_twist_rejection_threshold"] <= 3.0
    assert "odom1_twist_rejection_threshold" not in p     # the lidar is never dropped
    with open(os.path.join(REPO, "src/survey_patrol/survey_patrol/wheel_odometry.py")) as f:
        text = f.read()
    assert "MAX_RATE_HZ = 30.0" in text and "min_period_ns" in text


def test_rover_map_latest_prefers_the_shared_map(tmp_path):
    s = settings.load(environ={})
    path = tmp_path / "run_a" / "survey" / "map.yaml"
    path.parent.mkdir(parents=True)
    path.write_text("image: map.pgm\n")
    assert settings.rover_map(s, logs_root=str(tmp_path)) == str(path)
    shared = path.parent / "shared" / "rover_map.yaml"
    shared.parent.mkdir()
    shared.write_text("image: rover_map.pgm\n")
    assert settings.rover_map(s, logs_root=str(tmp_path)) == str(shared)
    assert settings.survey_folder(str(shared)) == str(path.parent)
    assert settings.survey_folder(str(path)) == str(path.parent)


def test_rover_slam_is_in_the_drones_frame():
    p = load("slam_rover.yaml")["/**"]["ros__parameters"]
    assert (p["map_frame"], p["odom_frame"], p["base_frame"]) == (
        "rover/map", "rover/odom", "rover/base_link")
    assert p["scan_topic"] == "/rover/localization/scan" and p["map_name"] == "/rover/map"
    assert p["mode"] == "mapping"
    text = open(os.path.join(BRINGUP, "launch", "rover_odometry.launch.py")).read()
    assert '"initial_state": initial_state(x, y, yaw)' in text


def test_the_ekf_holds_the_pose_while_the_wheels_stand_still():
    # run 20261208_100357: the pose crept 0.52 m on the dock (the lidar odometry's noise)
    p = load("ekf_rover.yaml")["/**"]["ros__parameters"]
    assert p["odom2"] == "/rover/wheel/still"
    c = p["odom2_config"]
    assert c[6] and c[7] and c[11] and not any(c[0:6])
    assert "odom2_twist_rejection_threshold" not in p           # it must not be dropped
    text = open(os.path.join(REPO, "src/survey_patrol/survey_patrol/wheel_odometry.py")).read()
    assert '"wheel/still"' in text


def test_start_pose_error():
    from survey_patrol.start_pose import pose_error
    metres, degrees = pose_error((0.313, 11.583, 0.0), (0.0, 12.0, 0.0))
    assert abs(metres - 0.521) < 0.001 and degrees == 0.0
    assert abs(pose_error((0, 0, math.pi - 0.01), (0, 0, -math.pi + 0.01))[1] - 1.146) < 0.01


def test_nav2_hard_limit_is_the_rovers_body_and_the_room_is_a_cost():
    # run 20261216_152127: robot_radius 0.3 (body and margin) touched a rack while the body
    # was clear; the planner and the drive away then refused every way out
    p = load("nav2_rover.yaml")["/**"]
    for costmap in ("local_costmap", "global_costmap"):
        params = p[costmap][costmap]["ros__parameters"]
        assert "robot_radius" not in params
        corners = yaml.safe_load(params["footprint"])
        assert max(abs(c) for corner in corners for c in corner) <= 0.25   # body 0.2 + 0.05
        assert params["inflation_layer"]["inflation_radius"] > 0.35       # beyond the corners
    mppi = p["controller_server"]["ros__parameters"]["FollowPath"]
    assert mppi["CostCritic"]["consider_footprint"] and \
        mppi["TrajectoryValidator"]["consider_footprint"]
