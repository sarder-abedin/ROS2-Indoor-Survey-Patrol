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


def test_survey_in_a_building_with_no_known_floor_area():
    # a real building (SURVEY_MODE real): no floor area, so the lines give m2 only
    s = Survey(floor_m2=0.0)
    s.start(0.0)
    s.map_area(40.0)
    assert s.take_lines()[-1] == "40 m2 mapped"
    s.map_area(90.0)
    assert s.take_lines() == []                       # no new 100 m2 step: quiet
    s.map_area(230.0)
    assert s.take_lines() == ["230 m2 mapped"]
    s.explore_status(EXPLORATION_COMPLETE)
    line = s.take_lines()[0]
    assert line.endswith("230 m2 known") and "%" not in line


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
    # the map is saved at the end, with the whole flight, as slam_toolbox's last pose graph
    assert actions == ["go_dock"] and s.state == "to_dock"
    assert any("no unmapped edge left" in line for line in lines)
    s.map_saved(True, "/x/survey/map.yaml")                    # nobody asked yet: ignored
    s.dock_reached(True)
    assert run_survey(s)[0] == ["land"] and s.state == "landing"
    s.pilot("landing")
    assert run_survey(s)[0] == []
    s.pilot("landed")
    actions, lines = run_survey(s, 10.0)
    # landed: the drone's flat map takes no more scans, then the map waits for its last update
    assert actions == ["freeze_map"] and s.state == "settling"
    assert run_survey(s, 15.9)[0] == []
    assert run_survey(s, 16.0)[0] == ["save_map"] and s.state == "saving_map"
    s.map_saved(True, "/x/survey/map.yaml")
    actions, lines = run_survey(s, 17.0)
    assert actions == ["done"] and s.state == "done"
    assert "map saved: /x/survey/map.yaml" in lines
    assert any("survey is done" in line for line in lines)
    assert s.result() == {"complete": True, "why": "no unmapped edge left (explore_lite)"}


def test_survey_timeout_stops_exploring():
    s = Survey(floor_m2=1000.0, timeout_s=60.0)
    s.start(0.0)
    assert run_survey(s, 59.0)[0] == []
    actions, lines = run_survey(s, 60.0)
    assert actions == ["stop_explore", "go_dock"]
    assert any("time is up (1 min)" in line for line in lines)
    assert run_survey(s, 120.0)[0] == []              # once only


def test_survey_dock_retry_then_land_where_it_is():
    s = Survey(floor_m2=1000.0, dock_tries=2)
    s.start(0.0)
    s.explore_status(EXPLORATION_COMPLETE)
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
    assert s.result() == {"complete": False, "why": "PX4 took over"}


def test_survey_landed_early_is_not_complete():
    # the pilot lands the drone when PX4 stops following the SLAM pose (a lost position): the
    # map may be wrong after that moment, so the result says the survey is not complete
    s = Survey(floor_m2=1000.0)
    s.start(0.0)
    s.pilot("landing")
    assert run_survey(s)[0] == ["save_map"]
    s.map_saved(True, "m.yaml")
    assert s.result() == {"complete": False, "why": "the drone lands"}


def test_survey_time_up_is_complete():
    s = Survey(floor_m2=1000.0, timeout_s=60.0)
    s.start(0.0)
    run_survey(s, 60.0)
    assert s.result()["complete"] is True


def test_survey_ignores_late_and_repeated_events():
    s = Survey(floor_m2=1000.0)
    s.start(0.0)
    s.map_saved(True, "m.yaml")                       # nobody asked: ignored
    s.dock_reached(True)
    assert s.state == "exploring" and run_survey(s)[0] == []
    s.explore_status(EXPLORATION_COMPLETE)
    s.explore_status(EXPLORATION_COMPLETE)            # explore_lite says it twice
    assert run_survey(s)[0] == ["go_dock"]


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
    assert p["return_to_init"] is False and p["use_sim_time"] is True   # Gazebo's time (step 4)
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
    """A drone on its side does not disarm: the survey still ends (map saved, recording closed)."""
    s = Survey(floor_m2=1000.0, landing_timeout_s=90.0, settle_s=6.0)
    s.start(0.0)
    s.explore_status(EXPLORATION_COMPLETE)
    s.dock_reached(False)
    s.dock_reached(False)
    assert s.state == "landing"
    assert run_survey(s, 100.0)[0] == ["go_dock", "go_dock", "land"]
    assert run_survey(s, 189.0)[0] == []
    actions, lines = run_survey(s, 190.0)
    assert actions == ["freeze_map"] and any("did not report 'landed'" in line for line in lines)
    assert run_survey(s, 196.0)[0] == ["save_map"]
    s.map_saved(False, "m.yaml")
    actions, lines = run_survey(s, 197.0)
    assert actions == ["done"] and "map NOT saved" in lines[0]


def _survey_cloud_module():
    """survey_cloud.py with stand-ins for ROS (only its own logic is tested)."""
    import importlib
    import sys
    import types
    from unittest import mock
    node = types.ModuleType("rclpy.node")
    node.Node = object
    stand_ins = {m: mock.MagicMock() for m in (
        "rclpy", "rclpy.qos", "rclpy.time", "geometry_msgs", "geometry_msgs.msg",
        "sensor_msgs", "sensor_msgs.msg", "std_msgs", "std_msgs.msg", "tf2_ros")}
    stand_ins["rclpy.node"] = node
    with mock.patch.dict(sys.modules, stand_ins):
        sys.modules.pop("survey_patrol.survey_cloud", None)
        module = importlib.import_module("survey_patrol.survey_cloud")
    sys.modules.pop("survey_patrol.survey_cloud", None)
    return module


def test_survey_cloud_waits_for_the_tf_at_the_clouds_stamp():
    # run 20261208_100357: a lookup at the cloud's stamp ("now") at once always failed, and
    # no keyframe was recorded. Now the cloud waits for its TF, and a drop is counted.
    import types
    from unittest import mock

    import numpy
    module = _survey_cloud_module()
    clock = {"t": 100.0}
    tf = types.SimpleNamespace(transform=types.SimpleNamespace(
        translation=types.SimpleNamespace(x=1.0, y=2.0, z=0.5),
        rotation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
    ready = {"ok": False}
    node = types.SimpleNamespace(
        get_clock=lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(
            nanoseconds=int(clock["t"] * 1e9))),
        buffer=types.SimpleNamespace(can_transform=lambda *a: ready["ok"],
                                     lookup_transform=lambda *a: tf),
        np=numpy, pc2=mock.MagicMock(), map_frame="drone/map", period_s=1.0, voxel_m=0.1,
        max_wait_s=0.5, flying=True, last=None, pending=None, sent=0, sent_30s=0, dropped=0,
        dropped_30s=0, pub_cloud=mock.MagicMock(), pub_origin=mock.MagicMock())
    node.pc2.read_points_numpy.return_value = numpy.array([[3.0, 0.0, 0.0], [0.1, 0.0, 0.0]])
    cloud = types.SimpleNamespace(header=types.SimpleNamespace(stamp=None,
                                                               frame_id="drone/lidar3d_link"))
    Cloud = module.SurveyCloud
    Cloud.on_cloud(node, cloud)
    Cloud.keyframe(node)                        # the TF is not there yet: it waits
    assert node.pending is not None and node.sent == 0 and node.dropped == 0
    clock["t"] += 0.05
    ready["ok"] = True
    Cloud.keyframe(node)                        # now it is: sent, the body point dropped
    assert node.pending is None and node.sent == 1
    points = node.pc2.create_cloud_xyz32.call_args[0][1]
    assert points == [[4.0, 2.0, 0.5]]
    clock["t"] += 0.5                           # too soon for the next keyframe
    Cloud.on_cloud(node, cloud)
    assert node.pending is None
    clock["t"] += 1.0                           # the next one gets no TF in 0.5 s: dropped
    ready["ok"] = False
    Cloud.on_cloud(node, cloud)
    clock["t"] += 0.6
    Cloud.keyframe(node)
    assert node.pending is None and node.dropped == 1 and node.sent == 1
