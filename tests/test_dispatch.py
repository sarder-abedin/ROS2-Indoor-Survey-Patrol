"""Step 6: the dispatch's logic (survey_patrol/dispatch.py), the report page (screening/report.py)
and how ./run wires the mission. No ROS, no simulator: a real run is the only proof that the rover
drives and takes the close-ups."""

import math
import os
import subprocess

import pytest

from screening import report
from survey_patrol import dispatch, nav2_watch

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def room(width_m=10.0, height_m=8.0, res=0.1, boxes=()):
    """A free room with walls around it and occupied boxes (x0, y0, x1, y1) in it; origin (0, 0)."""
    w, h = int(width_m / res), int(height_m / res)
    data = []
    for r in range(h):
        for c in range(w):
            x, y = (c + 0.5) * res, (r + 0.5) * res
            wall = c in (0, w - 1) or r in (0, h - 1)
            inside = any(b[0] <= x <= b[2] and b[1] <= y <= b[3] for b in boxes)
            data.append(dispatch.OCCUPIED if wall or inside else dispatch.FREE)
    return dispatch.Grid(w, h, res, 0.0, 0.0, data)


def test_grid_cells_values_and_clearance():
    g = room()
    assert g.cell(0.05, 0.05) == (0, 0) and g.cell(-0.1, 1.0) is None
    assert g.value(5.0, 4.0) == dispatch.FREE and g.value(0.05, 4.0) == dispatch.OCCUPIED
    assert g.value(20.0, 4.0) == dispatch.UNKNOWN
    assert g.clear(5.0, 4.0, 0.45) and not g.clear(0.4, 4.0, 0.45)
    with pytest.raises(ValueError):
        dispatch.Grid(2, 2, 0.1, 0, 0, [0, 0, 0])


def test_view_poses_are_free_in_sight_and_face_the_asset():
    # an asset (a box) in the middle; a wall between it and the right side of the room
    asset = (5.0, 4.0)
    g = room(boxes=[(4.8, 3.8, 5.2, 4.2), (6.4, 2.0, 6.6, 6.0)])
    poses = dispatch.view_poses(g, asset)
    assert poses
    for x, y, yaw in poses:
        assert g.clear(x, y, 0.45)
        assert x < 6.4                           # never behind the wall at x 6.4 .. 6.6
        assert abs(math.atan2(asset[1] - y, asset[0] - x) - yaw) < 1e-9
    assert math.dist(poses[0][:2], asset) == pytest.approx(1.2)   # the nearest ring first


def test_an_asset_in_a_closed_corner_has_no_view_pose():
    assert dispatch.view_poses(room(), (0.2, 0.2), distances=(1.2,)) == [
        p for p in dispatch.view_poses(room(), (0.2, 0.2), distances=(1.2,))
        if room().sight(p[:2], (0.2, 0.2))]
    walled = room(boxes=[(0.0, 0.0, 3.5, 3.5)])
    assert dispatch.view_poses(walled, (1.0, 1.0)) == []


def test_visit_order_is_the_shortest_round_trip():
    # the dock at 0 and three stops on a line: 0 -- 3 -- 1 -- 2, 10 m apart
    at = {0: 0.0, 1: 20.0, 2: 30.0, 3: 10.0}
    costs = [[abs(at[i] - at[j]) for j in range(4)] for i in range(4)]
    order, metres = dispatch.visit_order(costs, time_limit_s=0.5)
    assert order in ([3, 1, 2], [2, 1, 3])
    assert metres == pytest.approx(60.0)
    assert dispatch.tour_length(costs, [1, 3, 2]) == pytest.approx(80.0)


def test_visit_order_puts_an_unreachable_leg_last_resort_and_handles_small_cases():
    costs = [[0, 5, None], [5, 0, 4], [None, 4, 0]]
    order, metres = dispatch.visit_order(costs, time_limit_s=0.5)
    assert sorted(order) == [1, 2] and metres >= dispatch.UNREACHABLE_M
    assert dispatch.visit_order([[0]]) == ([], 0.0)
    assert dispatch.visit_order([[0, 3], [4, 0]]) == ([1], 7.0)


def test_path_helpers_and_suspects():
    points = [(0, 0), (0.1, 0), (0.2, 0), (1.0, 0), (1.0, 0.2)]
    assert dispatch.path_length(points) == pytest.approx(1.2)
    assert dispatch.thin(points, 0.5) == [(0, 0), (1.0, 0), (1.0, 0.2)]
    assert dispatch.thin([]) == []
    listing = {"assets": [{"id": "motor_1", "suspect": "hot", "close_up": "confirmed"},
                          {"id": "pump_1"}]}
    assert [a["id"] for a in dispatch.suspects(listing)] == ["motor_1"]
    assert "confirmed" in dispatch.stop_line(listing["assets"][0], "confirmed")
    assert "could not reach motor_1" in dispatch.stop_line(listing["assets"][0], "not reached")
    assert "no close-up" in dispatch.stop_line(listing["assets"][0], dispatch.NOT_SURE)


def test_report_page_tells_results_and_the_fault_table():
    assets = [{"id": "motor_1", "class": "motor", "at_map": [35.0, 17.0, 0.5], "at": [38.0, 27.0],
               "views": 9, "confidence": 0.91, "suspect": "hot spot <housing>",
               "close_up": "confirmed"},
              {"id": "pump_1", "class": "pump", "at_map": [27.8, 6.4, 0.5], "at": [30.8, 16.4],
               "views": 4, "confidence": 0.8}]
    disp = {"order": ["motor_1"], "planned_m": 61.4, "driven_s": 240, "back_on_dock": True,
            "unreachable": ["gauge_1"],
            "stops": [{"id": "motor_1", "class": "motor", "suspect": "hot spot <housing>",
                       "at_map": [35.0, 17.0, 0.5], "result": "confirmed"}]}
    numbers = report.summary(assets, disp)
    assert numbers["suspected"] == 1 and numbers["confirmed"] == 1
    assert numbers["not_checked"] == 1
    text = report.page("t", numbers, None, assets, {}, disp["stops"], {}, disp["unreachable"],
                       "precision 1.00")
    assert "fault table" in text and "confirmed" in text and "gauge_1" in text
    assert "&lt;housing&gt;" in text and "<housing>" not in text
    assert "motor_1 &rarr; dock" in text and "precision 1.00" in text
    assert report.find_survey("/r", disp) == "/r/survey"
    assert report.find_survey("/r", {"assets": "/old/survey/assets.yaml"}) == "/old/survey"


def test_report_main_writes_one_page(tmp_path):
    survey = tmp_path / "survey"
    survey.mkdir()
    (survey / "assets.yaml").write_text(
        "assets:\n- {id: pump_1, class: pump, at_map: [1.0, 2.0, 0.5], at: [4.0, 12.0], "
        "views: 3, confidence: 0.7}\n")
    assert report.main([str(tmp_path)]) == 0
    text = (tmp_path / "report.html").read_text()
    assert "pump_1" in text and "No dispatch in this run." in text


def _env():
    return {k: v for k, v in os.environ.items()
            if not k.startswith(("SURVEY", "DISPATCH", "ROVER_MAP", "DRY_RUN"))}


def test_run_starts_the_mission_only_with_dispatch():
    env = dict(_env(), DRY_RUN="1", SURVEY_TMUX_SOCKET="test-dispatch")
    on = subprocess.run(["./run"], cwd=REPO, env=env, capture_output=True, text=True)
    assert on.returncode == 0, on.stderr
    assert "part mission:" in on.stdout and "DISPATCH=1" in on.stdout
    off = subprocess.run(["./run", "DISPATCH=0"], cwd=REPO, env=env, capture_output=True,
                         text=True)
    assert off.returncode == 0 and "part mission:" not in off.stdout


def test_the_ground_hands_the_asset_list_to_the_rovers_dispatch(tmp_path):
    # docs/PLAN.md 0.7: the ground PC screens and writes the report; the rover drives. They meet
    # at one file each way: dispatch/assets.yaml (ground -> rover), dispatch/dispatch.yaml (back)
    env = dict(_env(), DRY_RUN="1", SURVEY="1", SURVEY_LOG_DIR=str(tmp_path))
    ground = subprocess.run(["scripts/mission.sh"], cwd=REPO, env=env, capture_output=True,
                            text=True)
    assert ground.returncode == 0, ground.stderr
    assert f"WOULD SCREEN: {tmp_path}/survey" in ground.stdout
    assert f"-> {tmp_path}/dispatch/assets.yaml" in ground.stdout
    assert f"WAIT FOR: {tmp_path}/dispatch/dispatch.yaml" in ground.stdout
    assert "survey_patrol dispatcher" not in ground.stdout     # it drives nothing itself
    rover = subprocess.run(["scripts/rover.sh", "dispatch"], cwd=REPO, env=env,
                           capture_output=True, text=True)
    assert rover.returncode == 0, rover.stderr
    assert "survey_patrol dispatcher" in rover.stdout and "__ns:=/rover" in rover.stdout
    assert f"assets:={tmp_path}/dispatch/assets.yaml" in rover.stdout
    assert f"out_dir:={tmp_path}/dispatch" in rover.stdout
    dispatcher = open(os.path.join(REPO, "src", "survey_patrol", "survey_patrol",
                                   "dispatcher.py")).read()
    assert '"dispatch.yaml"' in dispatcher


def test_run_starts_the_rovers_dispatch_with_the_mission():
    env = dict(_env(), DRY_RUN="1", SURVEY_TMUX_SOCKET="test-dispatch")
    on = subprocess.run(["./run"], cwd=REPO, env=env, capture_output=True, text=True)
    assert "tab rover: part dispatch_rover:" in on.stdout
    off = subprocess.run(["./run", "DISPATCH=0"], cwd=REPO, env=env, capture_output=True,
                         text=True)
    assert "part dispatch_rover:" not in off.stdout


def test_nav2_watch_finishes_a_stopped_bringup_in_order():
    W = nav2_watch
    # run 20261207_111409: three servers active, bt_navigator left inactive
    states = {"controller_server": W.ACTIVE, "planner_server": W.ACTIVE,
              "behavior_server": W.ACTIVE, "bt_navigator": W.INACTIVE}
    assert W.repair_steps(states) == [("bt_navigator", W.ACTIVATE)]
    states = {"controller_server": W.ACTIVE, "planner_server": W.UNCONFIGURED,
              "behavior_server": None, "bt_navigator": W.UNCONFIGURED}
    assert W.repair_steps(states) == [("planner_server", W.CONFIGURE),
                                      ("planner_server", W.ACTIVATE),
                                      ("bt_navigator", W.CONFIGURE),
                                      ("bt_navigator", W.ACTIVATE)]
    assert W.repair_steps({s: W.ACTIVE for s in W.SERVERS}) == []


def test_both_nav2_launches_start_the_watch():
    for name in ("rover_drive.launch.py", "drone_flight.launch.py"):
        text = open(os.path.join(REPO, "src", "survey_patrol_bringup", "launch", name)).read()
        assert 'executable="nav2_watch"' in text, name


def test_nav2_runs_in_one_container_per_robot():
    # run 20261207_113929: as separate processes, bt_navigator did not find "wait" in 60 s
    from survey_patrol import nav2_container
    assert [name for *_, name in nav2_container.SERVERS] + ["collision_monitor"] == \
        list(nav2_watch.SERVERS)
    assert ("nav2_behaviors", "behavior_server::BehaviorServer", "behavior_server") in \
        nav2_container.SERVERS
    for name in ("rover_drive.launch.py", "drone_flight.launch.py"):
        text = open(os.path.join(REPO, "src", "survey_patrol_bringup", "launch", name)).read()
        assert "nav2_container.container(NS, params, common, monitor)" in text, name
        assert "hardware.collision_monitor(hardware.load(), NS)" in text, name
        assert 'executable="controller_server"' not in text and "NAV2_NODES" not in text, name
    package = open(os.path.join(REPO, "src", "survey_patrol_bringup", "package.xml")).read()
    assert "<exec_depend>rclcpp_components</exec_depend>" in package


def test_other_places_to_try_are_really_elsewhere():
    # run 20261207_112007: the place next to Pump 2 failed; the next one must not be 0.3 m away
    asset = (5.0, 4.0)
    g = room(boxes=[(4.8, 3.8, 5.2, 4.2)])
    poses = dispatch.view_poses(g, asset)
    kept = dispatch.distinct(poses, 1.0)
    assert kept[0] == poses[0] and len(kept) >= 3
    for i, a in enumerate(kept):
        for b in kept[i + 1:]:
            assert math.dist(a[:2], b[:2]) >= 1.0
    for x, y, _ in poses:                       # room: 0.7 m to anything, the default
        assert g.clear(x, y, 0.7)


def test_dispatcher_tries_other_places_not_the_same_one_again():
    text = open(os.path.join(REPO, "src", "survey_patrol", "survey_patrol",
                             "dispatcher.py")).read()
    assert "dispatch.distinct(dispatch.view_poses(" in text
    assert "trying another place" in text and "trying once more" not in text


def test_bt_navigator_waits_a_minute_for_its_action_servers():
    import yaml
    for name in ("nav2_rover.yaml", "nav2_drone.yaml"):
        cfg = yaml.safe_load(open(os.path.join(REPO, "src", "survey_patrol_bringup", "config",
                                               name)))
        top = next(iter(cfg.values())) if "bt_navigator" not in cfg else cfg
        params = top["bt_navigator"]["ros__parameters"]
        assert params["wait_for_service_timeout"] >= 60000, name


def test_start_occupied_is_recognised_with_its_place():
    # run 20261207_114622: after gauge_2 every goal failed at once with this answer
    why = ('GridBasedplugin failed to plan from (23.94, -3.79) [q: 0.00, 0.00, 0.97, 0.26] '
           '(yaw: 2.62) to (36.25, 16.32) [q: 0.00, 0.00, 1.00, 0.00] (yaw: 3.14): '
           '"Start occupied"')
    assert dispatch.start_blocked(None, why) and dispatch.start_blocked(205, "")
    assert not dispatch.start_blocked(208, "no valid path") and not dispatch.start_blocked(0, None)
    assert dispatch.start_of(why) == (23.94, -3.79)
    assert dispatch.start_of("not done after 300 s") is None


def test_dispatcher_frees_a_rover_that_stands_in_an_obstacle():
    text = open(os.path.join(REPO, "src", "survey_patrol", "survey_patrol",
                             "dispatcher.py")).read()
    assert "dispatch.start_blocked(code, why)" in text and "def unstick(" in text
    for name in ("clear_entirely_{c}", "get_cost_global_costmap", '"spin"',
                 '"drive_on_heading"'):
        assert name in text, name


def test_truth_check_compares_in_the_map_frame():
    # run 20261207_142359: AMCL jumped 4 to 9 m; truth_check measures it against Gazebo
    from survey_patrol import truth_check as T
    origin = (3.0, 10.0, 0.0)                    # the drone's dock D1: the map's origin
    assert T.to_map((3.0, 22.0, 0.0), origin) == pytest.approx((0.0, 12.0, 0.0))  # dock D4
    turned = T.to_map((4.0, 10.0, math.pi), (3.0, 10.0, math.pi / 2))
    assert turned == pytest.approx((0.0, -1.0, math.pi / 2))
    assert T.error((0, 0, 3.1), (3, 4, -3.1)) == pytest.approx((5.0, 2 * math.pi - 6.2))
    assert T.yaw_of((0, 0, math.sin(0.5), math.cos(0.5))) == pytest.approx(1.0)


def test_truth_check_is_started_and_bridged():
    text = open(os.path.join(REPO, "src", "survey_patrol_bringup", "launch",
                             "rover_odometry.launch.py")).read()
    assert 'executable="truth_check"' in text
    bridge = open(os.path.join(REPO, "src", "survey_patrol_bringup", "config",
                               "bridge_rover.yaml")).read()
    # run 20261207_145040: dynamic_pose/info has no names; the model's own PosePublisher instead
    assert '"/{model}/pose"' in bridge and "rover/truth/pose" in bridge
    assert "dynamic_pose" not in bridge.split("Not /world")[0]
    sdf = open(os.path.join(REPO, "src", "survey_patrol_bringup", "models", "ugv_rover",
                            "model.sdf.in")).read()
    assert "gz-sim-pose-publisher-system" in sdf
    assert "<publish_model_pose>true</publish_model_pose>" in sdf
    rover = open(os.path.join(REPO, "scripts", "rover.sh")).read()
    assert "truth_origin:=$(cfg vehicle drone pose)" in rover


def _scan_of_wall(distance_m, direction_deg, n=1080, fov_deg=270.0, lidar_x=0.1):
    """A 2D scan (lidar 0.1 m ahead of the rover's centre) of a straight wall distance_m from
    the rover's centre, in direction_deg (0 ahead, positive left)."""
    a0, inc = math.radians(-fov_deg / 2), math.radians(fov_deg) / (n - 1)
    d = math.radians(direction_deg)
    nx, ny = math.cos(d), math.sin(d)
    ranges = []
    for i in range(n):
        a = a0 + i * inc
        ux, uy = math.cos(a), math.sin(a)
        along = ux * nx + uy * ny
        gap = distance_m - lidar_x * nx                  # the wall seen from the lidar
        ranges.append(gap / along if along > 1e-6 and gap / along < 20 else math.inf)
    return ranges, a0, inc


def test_escape_turns_away_from_a_wall_its_footprint_touches():
    # run 20261216_154343: a wall 0.33 m from the centre, ahead-left at 60 deg; the 0.5 m
    # square (Nav2's footprint) touched it, the 0.4 m body did not
    ranges, a0, inc = _scan_of_wall(0.33, 60)
    heading, distance, turn_free = dispatch.escape_move(ranges, a0, inc, 0.1, 0.2, 0.2)
    assert turn_free and math.degrees(heading) < -20 and distance == pytest.approx(0.5)


def test_escape_drives_straight_when_a_turn_would_hit():
    # a wall 0.30 m to the left: inside the corners, so no turn; straight on is free
    ranges, a0, inc = _scan_of_wall(0.30, 90)
    heading, distance, turn_free = dispatch.escape_move(ranges, a0, inc, 0.1, 0.2, 0.2)
    assert not turn_free and heading == 0.0 and distance == pytest.approx(0.5)


def test_escape_refuses_when_no_move_is_safe():
    ranges, a0, inc = _scan_of_wall(0.28, 0)            # a wall just ahead, too near to turn
    assert dispatch.escape_move(ranges, a0, inc, 0.1, 0.2, 0.2) is None
    assert dispatch.escape_move([math.nan] * 50, 0.0, 0.05, 0.1, 0.2, 0.2) is None
    free = dispatch.escape_move([math.inf] * 50, -1.0, 0.04, 0.1, 0.2, 0.2)
    assert free[0] == 0.0 and free[1] == pytest.approx(0.5)


def test_dispatcher_turns_to_the_open_side():
    text = open(os.path.join(REPO, "src", "survey_patrol", "survey_patrol",
                             "dispatcher.py")).read()
    assert "dispatch.escape_move(" in text and "disable_collision_checks" in text
    assert "turn.target_yaw = math.pi" not in text


def test_truth_check_logs_both_speeds_and_amcl_follows_turns():
    # run 20261207_151635: the wheels missed about 1 m of a turn; AMCL stayed 1.2 m off
    text = open(os.path.join(REPO, "src", "survey_patrol", "survey_patrol",
                             "truth_check.py")).read()
    assert "true_speed,wheel_speed" in text and '"wheel/odometry"' in text
    import yaml
    nav = yaml.safe_load(open(os.path.join(REPO, "src", "survey_patrol_bringup", "config",
                                           "nav2_rover.yaml")))
    amcl = nav["/**"]["amcl"]["ros__parameters"]
    # run 20261208_085615: with alpha4 0.8 AMCL jumped next to Pump 2 (not in the 2 m map)
    assert amcl["alpha4"] <= 0.3 and amcl["do_beamskip"] is True


def _cast(pose, walls, n=1080, amin=-math.radians(135), fov=math.radians(270), lidar_x=0.1):
    """A 2D lidar's ranges at pose (x, y, yaw) among wall segments, as Gazebo's lidar gives them."""
    x, y, th = pose
    ox, oy = x + lidar_x * math.cos(th), y + lidar_x * math.sin(th)
    inc = fov / (n - 1)
    out = []
    for i in range(n):
        a = th + amin + i * inc
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for (x1, y1), (x2, y2) in walls:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
            u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        out.append(best if best < 12 else math.inf)
    return out, amin, inc


def test_scan_odometry_finds_the_motion_between_two_scans():
    # run 20261207_154321: a turn on the spot of 175 deg moved the rover 3.1 m; the wheels saw
    # 0.07 m/s. The lidar sees the walls move, slip or not.
    np = pytest.importorskip("numpy")
    from survey_patrol.scan_odometry import match, scan_points
    room = [((-3, -2), (6, -2)), ((6, -2), (6, 4)), ((6, 4), (-3, 4)), ((-3, 4), (-3, -2)),
            ((1, 1), (1.6, 1)), ((1.6, 1), (1.6, 1.5)), ((3, -1), (3.5, -0.5))]
    start = (0.0, 0.0, 0.3)
    rng = np.random.default_rng(1)
    for motion in [(0.05, 0.0, 0.0), (0.03, -0.02, -0.1), (0.0, 0.0, 0.12)]:
        c, s = math.cos(start[2]), math.sin(start[2])
        end = (start[0] + c * motion[0] - s * motion[1], start[1] + s * motion[0] + c * motion[1],
               start[2] + motion[2])
        r1, a0, inc = _cast(start, room)
        r2, _, _ = _cast(end, room)
        noisy = [[r + rng.normal(0, 0.01) for r in rs] for rs in (r1, r2)]
        (x, y, th), share = match(scan_points(noisy[0], a0, inc), scan_points(noisy[1], a0, inc))
        assert (x, y, th) == pytest.approx(motion, abs=0.005) and share > 0.9
    # two parallel walls only: the motion along them is not known -> None (the wheels count)
    corridor = [((-20, -1), (20, -1)), ((-20, 1), (20, 1))]
    r1, a0, inc = _cast((0, 0, 0), corridor)
    r2, _, _ = _cast((0.05, 0, 0), corridor)
    assert match(scan_points(r1, a0, inc), scan_points(r2, a0, inc)) is None


def test_scan_odometry_uses_beams_about_0_75_deg_apart_on_any_lidar():
    # run 20261217_125137, the UGV Rover's 450-beam lidar (0.8 deg): every 3rd beam gave 139 of
    # 868 matches off by more than 0.3 m/s; every beam gave none. The old lidar had 0.25 deg.
    from survey_patrol.scan_odometry import beam_step
    assert beam_step(math.radians(0.25)) == 3          # the old lidar: as before
    assert beam_step(math.radians(0.8)) == 1           # the UGV Rover's D500
    assert beam_step(2 * math.pi / 2000) == 4          # a denser lidar
    assert beam_step(0.0) == 1 and beam_step(math.nan) == 1


def test_scan_odometry_drops_a_match_faster_than_the_rover_can_move():
    # run 20261217_122302: matches of 9 to 28 m/s went to the EKF and moved the position 15 m
    from survey_patrol.scan_odometry import plausible
    turn = math.radians(45)
    assert plausible((0.05, 0.0, 0.0), 0.1, 0.5, turn)                  # 0.5 m/s
    assert plausible((0.08, 0.02, 0.1), 0.1, 0.5, turn)                 # skid slip, in margin
    assert not plausible((0.9, 0.0, 0.0), 0.1, 0.5, turn)               # 9 m/s
    assert not plausible((0.0, 0.0, 0.3), 0.1, 0.5, turn)               # 170 deg/s
    launch = open(os.path.join(REPO, "src", "survey_patrol_bringup", "launch",
                               "rover_odometry.launch.py")).read()
    assert '"max_speed": float(hw["rover"]["limits"]["speed"])' in launch


def test_scan_odometry_is_started_and_fused():
    import yaml
    launch = open(os.path.join(REPO, "src", "survey_patrol_bringup", "launch",
                               "rover_odometry.launch.py")).read()
    assert 'executable="scan_odometry"' in launch
    ekf = yaml.safe_load(open(os.path.join(REPO, "src", "survey_patrol_bringup", "config",
                                           "ekf_rover.yaml")))["/**"]["ros__parameters"]
    assert ekf["odom1"] == "/rover/scan/odometry"
    assert ekf["odom1_config"][6:8] == [True, True]
    setup = open(os.path.join(REPO, "src", "survey_patrol", "setup.py")).read()
    assert "scan_odometry = survey_patrol.scan_odometry:main" in setup


def test_the_pan_tilt_points_the_camera_at_the_asset():
    rad = math.radians
    full, tilt_range = [-180, 180], [-45, 90]
    # the asset straight to the rover's left, at the camera's height: pan +90, no tilt
    pan, tilt, ok = dispatch.aim((0.0, 0.0, 0.0), (0.0, 0.0, 0.2), (0.0, 2.0, 0.2),
                                 full, tilt_range)
    assert ok and abs(pan - rad(90)) < 1e-9 and abs(tilt) < 1e-9
    # behind the rover, facing +y: the asset at -y is behind; 1 m up at 1 m away: tilt -45 (up)
    pan, tilt, ok = dispatch.aim((0.0, 0.0, math.pi / 2), (0.0, 0.0, 0.2), (0.0, -1.0, 1.2),
                                 full, tilt_range)
    assert ok and abs(abs(pan) - math.pi) < 1e-9 and abs(tilt - rad(-45)) < 1e-9
    # the pivot sits ahead of the body's centre: the angle is from the pivot, not the centre
    pan, _, _ = dispatch.aim((0.0, 0.0, 0.0), (1.0, 0.0, 0.2), (1.0, 1.0, 0.2), full, tilt_range)
    assert abs(pan - rad(90)) < 1e-9
    # past the ranges: cut, and said
    pan, tilt, ok = dispatch.aim((0.0, 0.0, 0.0), (0.0, 0.0, 0.2), (-2.0, 0.1, 5.0),
                                 [-90, 90], tilt_range)
    assert not ok and abs(pan - rad(90)) < 1e-9 and abs(tilt - rad(-45)) < 1e-9


def test_with_an_all_round_pan_the_rover_arrives_as_its_path_comes_in():
    assert dispatch.pans_all_round([-180, 180])
    assert not dispatch.pans_all_round([-90, 90])
    path = [(0.0, 0.0), (1.0, 0.0), (1.0, 0.2), (1.0, 1.0)]
    assert abs(dispatch.arrival_heading(path, 0.5) - math.pi / 2) < 1e-9
    assert dispatch.arrival_heading([(0.0, 0.0), (0.1, 0.0)], 0.5) == 0.5
    assert dispatch.arrival_heading(None, 0.5) == 0.5
