"""Step 3: the survey's logic (survey_patrol/survey.py) and its launch file's helpers. Without ROS:
these prove the code does what was meant, not that the drone explores (only a real run shows that).
"""
import math
import os
import subprocess

from conftest import REPO
from test_drone_config import launch_module

from survey_patrol.survey import (EXPLORATION_COMPLETE, Keyframes, Survey, camera_pose,
                                  intrinsics, quaternion_rpy)


def run_survey(s, t=0.0):
    return s.tick(t), s.take_lines()


def test_survey_full_order():
    s = Survey(floor_m2=1000.0)
    s.start(0.0)
    assert s.state == "exploring"
    s.map_area(5.0)
    actions, lines = run_survey(s)
    assert actions == [] and any("0% of the floor" in line for line in lines)
    s.map_area(250.0)
    assert any("20% of the floor mapped (250 m2" in line for line in s.take_lines())
    s.map_area(260.0)
    assert s.take_lines() == []                       # no new 10 % step: quiet
    s.explore_status("exploration_in_progress")
    assert s.state == "exploring"
    s.explore_status(EXPLORATION_COMPLETE)
    actions, lines = run_survey(s)
    assert actions == ["save_map"] and s.state == "saving_map"
    assert any("no unmapped edge left" in line for line in lines)
    s.map_saved(True, "/x/survey/map.yaml")
    actions, lines = run_survey(s)
    assert actions == ["go_dock"] and "map saved: /x/survey/map.yaml" in lines
    s.dock_reached(True)
    assert run_survey(s)[0] == ["land"] and s.state == "landing"
    s.pilot("landing")
    assert run_survey(s)[0] == []
    s.pilot("landed")
    actions, lines = run_survey(s)
    assert actions == ["done"] and s.state == "done"
    assert any("survey is done" in line for line in lines)


def test_survey_timeout_stops_exploring():
    s = Survey(floor_m2=1000.0, timeout_s=60.0)
    s.start(0.0)
    assert run_survey(s, 59.0)[0] == []
    actions, lines = run_survey(s, 60.0)
    assert actions == ["stop_explore", "save_map"]
    assert any("time is up (1 min)" in line for line in lines)
    assert run_survey(s, 120.0)[0] == []              # once only


def test_survey_dock_retry_then_land_where_it_is():
    s = Survey(floor_m2=1000.0, dock_tries=2)
    s.start(0.0)
    s.explore_status(EXPLORATION_COMPLETE)
    s.map_saved(True, "m.yaml")
    run_survey(s)
    s.dock_reached(False)
    assert run_survey(s)[0] == ["go_dock"]
    s.dock_reached(False)
    actions, lines = run_survey(s)
    assert actions == ["land"] and any("landing where the drone is" in line for line in lines)


def test_survey_px4_takes_over_saves_the_map_and_stops():
    s = Survey(floor_m2=1000.0)
    s.start(0.0)
    s.pilot("px4_control")
    assert run_survey(s)[0] == ["save_map"]
    s.map_saved(True, "m.yaml")
    actions, lines = run_survey(s)
    assert actions == ["done"] and any("stopped early" in line for line in lines)


def test_survey_ignores_late_and_repeated_events():
    s = Survey(floor_m2=1000.0)
    s.start(0.0)
    s.map_saved(True, "m.yaml")                       # nobody asked: ignored
    s.dock_reached(True)
    assert s.state == "exploring" and run_survey(s)[0] == []
    s.explore_status(EXPLORATION_COMPLETE)
    s.explore_status(EXPLORATION_COMPLETE)            # explore_lite says it twice
    assert run_survey(s)[0] == ["save_map"]


def test_keyframes_by_distance_and_turn():
    k = Keyframes(distance_m=1.0, turn_rad=math.radians(30))
    assert k.due(0, 0, 0)
    k.taken(0, 0, 0)
    assert not k.due(0.5, 0.5, math.radians(20))
    assert k.due(0.8, 0.7, 0)                         # 1.06 m
    assert k.due(0, 0, math.radians(31))
    k.taken(0, 0, math.radians(175))
    assert not k.due(0, 0, math.radians(-175))        # 10 degrees across +-180


def test_camera_pose_level_and_tilted():
    (px, py, pz), q = camera_pose(2.0, 3.0, math.pi / 2, 2.0, 0.0, 0.0, (0.13, 0.0, 0.26))
    assert (round(px, 3), round(py, 3), round(pz, 3)) == (2.0, 3.13, 2.26)
    half = round(math.sin(math.pi / 4), 4)
    assert [round(v, 4) for v in q] == [0.0, 0.0, half, half]
    # nose down 10 degrees (pitch +10 about y): the camera in front goes down a little
    (px, _, pz), _ = camera_pose(0.0, 0.0, 0.0, 2.0, 0.0, math.radians(10), (0.13, 0.0, 0.26))
    assert pz < 2.26 and px > 0.13


def test_quaternion_matches_yaw_only():
    x, y, z, w = quaternion_rpy(0.0, 0.0, 1.0)
    assert (round(x, 6), round(y, 6)) == (0.0, 0.0)
    assert math.isclose(2 * math.atan2(z, w), 1.0)


def test_intrinsics_of_the_oakd_lite():
    fx, fy, cx, cy = intrinsics(1920, 1080, 1.204)
    assert fx == fy and (cx, cy) == (960.0, 540.0)
    assert 1390 < fx < 1400                           # 960 / tan(0.602) = 1394
    assert intrinsics(640, 480, 1.274)[0] < 500


def test_survey_launch_helpers():
    module = launch_module("drone_survey.launch.py")
    p = module.explore_params()
    assert p["robot_base_frame"] == "drone/base_link"
    assert p["costmap_topic"] == "global_costmap/costmap"     # relative: /drone/global_costmap/...
    assert p["return_to_init"] is False and p["use_sim_time"] is False
    world = os.path.join(REPO, "src", "survey_patrol_bringup", "worlds", "warehouse.yaml")
    assert module.floor_m2(world) == 1200.0
    cmd = module.bag_command("/tmp/run/survey")
    assert cmd[:4] == ["ros2", "bag", "record", "-o"] and cmd[4] == "/tmp/run/survey/bag"
    topics = cmd[cmd.index("--topics") + 1:]
    assert "/drone/survey/image" in topics and "/drone/survey/camera_pose" in topics


def test_explore_params_are_explore_lites(tmp_path):
    """Every parameter given is one explore_lite declares (m-explore-ros2 326cf8a explore.cpp and
    costmap_client.cpp), and use_sim_time."""
    known = {"planner_frequency", "progress_timeout", "visualize", "potential_scale",
             "orientation_scale", "gain_scale", "min_frontier_size", "return_to_init",
             "robot_base_frame", "costmap_topic", "costmap_updates_topic", "transform_tolerance",
             "use_sim_time"}
    assert set(launch_module("drone_survey.launch.py").explore_params()) <= known


def test_drone_script_survey_dry_run(sandbox):
    env, _ = sandbox
    done = subprocess.run([os.path.join(REPO, "scripts", "drone.sh"), "survey"],
                          env=dict(env, DRY_RUN="1", SURVEY_LOG_DIR="/tmp/r1",
                                   SURVEY_TIMEOUT_MIN="12"),
                          capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    assert "drone_survey.launch.py" in done.stdout
    assert "out_dir:=/tmp/r1/survey" in done.stdout and "timeout_min:=12" in done.stdout


def test_survey_ends_when_the_drone_never_reports_landed():
    """A drone on its side does not disarm: the survey still ends (and the recording closes)."""
    s = Survey(floor_m2=1000.0, landing_timeout_s=90.0)
    s.start(0.0)
    s.explore_status(EXPLORATION_COMPLETE)
    s.map_saved(True, "m.yaml")
    s.dock_reached(False)
    s.dock_reached(False)
    assert s.state == "landing"
    assert run_survey(s, 100.0)[0] == ["save_map", "go_dock", "go_dock", "land"]
    assert run_survey(s, 189.0)[0] == []
    actions, lines = run_survey(s, 190.0)
    assert actions == ["done"] and any("did not report 'landed'" in line for line in lines)


def test_the_rovers_survey_ends_on_its_dock_without_landing():
    # docs/PLAN.md option B: the rover surveys the floor; it has nothing to land
    s = Survey(1200.0, lands=False)
    s.start(0.0)
    assert "drives there" in " ".join(s.take_lines())
    s.explore_status("exploration_complete")
    assert s.tick(1.0) == ["save_map"]
    s.map_saved(True, "/x/rover/map.yaml")
    assert s.tick(2.0) == ["go_dock"]
    assert "driving back" in " ".join(s.take_lines())
    s.dock_reached(True)
    assert s.tick(3.0) == ["done"] and s.state == "done"
    assert "back on the dock" in " ".join(s.take_lines())
