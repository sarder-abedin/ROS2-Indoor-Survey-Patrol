"""hardware.yaml (docs/PLAN.md 0.9): one file for the simulation and the real robots."""
import math
import os
import re
import subprocess
import sys

import pytest
import yaml

from conftest import REPO
from test_drone_config import launch_module

from survey_patrol import hardware

MODELS = os.path.join(REPO, "src", "survey_patrol_bringup", "models")
TEMPLATE = os.path.join(MODELS, "x500_survey", "model.sdf.in")


def changed(tmp_path, monkeypatch, edit):
    """A copy of hardware.yaml with edit(dict) applied, used from now on."""
    hw = yaml.safe_load(open(os.path.join(REPO, "hardware.yaml")))
    edit(hw)
    out = tmp_path / "hardware.yaml"
    out.write_text(yaml.safe_dump(hw))
    monkeypatch.setenv("SURVEY_HARDWARE", str(out))
    return out


def test_the_repositorys_file_is_valid():
    hw = hardware.load(os.path.join(REPO, "hardware.yaml"))
    assert hw["drone"]["lidar_3d"]["rate"] > 0
    assert hardware.problems(hw) == []


def test_bad_values_are_all_listed(tmp_path, monkeypatch):
    def edit(hw):
        hw["drone"]["lidar_3d"]["range"] = [5.0, 1.0]
        hw["drone"]["camera"]["horizontal_fov"] = 200
        del hw["drone"]["limits"]["speed"]
    changed(tmp_path, monkeypatch, edit)
    with pytest.raises(hardware.HardwareError) as err:
        hardware.load()
    text = str(err.value)
    assert "drone.lidar_3d.range" in text and "drone.camera.horizontal_fov" in text
    assert "drone.limits.speed: missing" in text


def test_a_lidar_mount_that_mola_cannot_take_is_refused(tmp_path, monkeypatch):
    changed(tmp_path, monkeypatch, lambda hw: hw["drone"]["lidar_3d"].update(
        mount=[0.05, 0, 0.3, 0, 0, 0]))
    with pytest.raises(hardware.HardwareError, match="only a lidar straight above"):
        hardware.load()


def test_guesses_come_from_the_comments(tmp_path):
    f = tmp_path / "h.yaml"
    f.write_text("drone:\n  body:\n    mass: 2.0   # guess: weigh it\n"
                 "    width: 0.7  # datasheet\n  limits:\n    speed: 1  # Guess\n")
    assert hardware.guesses(str(f)) == ["drone.body.mass", "drone.limits.speed"]


def test_the_drone_model_is_built_from_the_file(tmp_path, monkeypatch):
    template = open(TEMPLATE).read()
    sdf = hardware.drone_sdf(hardware.load(), template)
    assert "${" not in sdf and "$" not in sdf.replace("$(", "")
    # a changed mount and noise move the sensor in the model, with no other change
    changed(tmp_path, monkeypatch, lambda hw: hw["drone"]["lidar_3d"].update(
        mount=[0, 0, 0.42, 0, 0, 0], noise=0.01, rate=20))
    sdf = hardware.drone_sdf(hardware.load(), template)
    link = sdf[sdf.index('<link name="lidar3d_link">'):]
    assert re.search(r'<pose relative_to="base_link">0 0 0.42 0 0 0</pose>', link)
    assert "<stddev>0.01</stddev>" in link and "<update_rate>20</update_rate>" in link


def test_settings_builds_the_models(tmp_path, monkeypatch):
    out = tmp_path / "models"
    import shutil
    shutil.copytree(MODELS, out, ignore=shutil.ignore_patterns("model.sdf"))
    import settings
    monkeypatch.setattr(settings, "MODELS_DIR", str(out))
    assert settings.build_models(hardware.load()) == ["ugv_rover", "x500_survey"]
    for name in ("ugv_rover", "x500_survey"):
        assert (out / name / "model.sdf").read_text().startswith("<?xml")
    done = subprocess.run([sys.executable, os.path.join(REPO, "scripts", "settings.py"),
                           "models"], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    assert "still a guess" in done.stdout


def test_the_launch_files_take_the_mounts_from_the_file(tmp_path, monkeypatch):
    changed(tmp_path, monkeypatch, lambda hw: (
        hw["drone"]["lidar_3d"].update(mount=[0, 0, 0.42, 0, 0, 0], horizontal_samples=1024,
                                       rate=20),
        hw["drone"]["camera"].update(mount=[0.2, 0, 0.1, 0, 0, 0], horizontal_fov=90)))
    slam = launch_module("drone_slam.launch.py")
    assert slam.LIDAR_Z_M == 0.42
    p = slam.slice_params(2.0)
    assert p["angle_increment"] == pytest.approx(2 * math.pi / 1024)
    assert p["scan_time"] == pytest.approx(0.05)
    cam = launch_module("drone_survey.launch.py").camera_params(hardware.load())
    assert cam["camera_xyz"] == pytest.approx([0.21233, -0.03, 0.11878])
    assert cam["colour_hfov"] == pytest.approx(math.pi / 2)


def test_nav2_gets_the_drones_size_and_limits(tmp_path, monkeypatch):
    changed(tmp_path, monkeypatch, lambda hw: (
        hw["drone"]["body"].update(width_with_props=1.0, position_margin=0.2, keep_away=0.3),
        hw["drone"]["limits"].update(speed=0.2, yaw_rate=45)))
    text = open(os.path.join(REPO, "src", "survey_patrol_bringup", "config",
                             "nav2_drone.yaml")).read()
    root = yaml.safe_load(hardware.nav2_params(text, hardware.load(), "drone"))["/**"]
    for costmap in ("local_costmap", "global_costmap"):
        params = root[costmap][costmap]["ros__parameters"]
        assert params["robot_radius"] == pytest.approx(0.7)
        assert params["inflation_layer"]["inflation_radius"] == pytest.approx(1.0)
    follow = root["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["vx_max"] == 0.2 and follow["vy_max"] == 0.2 and follow["vx_min"] == -0.2
    assert follow["wz_max"] == pytest.approx(math.pi / 4, abs=1e-4)
    # the behaviour trees' $(find-pkg-share ...) stays for the launch to fill in
    assert "$(find-pkg-share" in hardware.nav2_params(text, hardware.load(), "drone")


def test_no_drone_mount_is_written_in_the_launch_files():
    # rule 9: the mounts come from hardware.yaml, never typed in a second place
    for name in ("drone_slam.launch.py", "drone_survey.launch.py"):
        code = open(os.path.join(REPO, "src", "survey_patrol_bringup", "launch", name)).read()
        assert "0.30" not in code and "0.242" not in code and "0.13233" not in code, name


def test_the_real_problems_name_what_to_fix():
    hw = hardware.load()
    found = hardware.real_problems(hw, "drone", exists=lambda _: True)
    assert len(found) == 2 and all("driver is not set" in f for f in found)
    hw["drone"]["lidar_3d"]["driver"] = "a_driver a.launch.py x:=1"
    hw["drone"]["camera"]["driver"] = "b_driver b.launch.py"
    assert hardware.real_problems(hw, "drone", exists=lambda _: True) == []
    assert hardware.drivers(hw, "drone")[0] == [
        ("lidar_3d", ["a_driver", "a.launch.py", "x:=1"]), ("camera", ["b_driver", "b.launch.py"])]
    found = hardware.real_problems(hw, "drone", exists=lambda _: False)
    assert len(found) == 1 and "/dev/ttyTHS1" in found[0]
    assert hardware.serial_device("udp://:14540@") is None
    assert hardware.real_problems(hw, "ground") == []
    # the rover: no PX4, four drivers (its base, its lidar, its pan-tilt, its camera)
    found = hardware.real_problems(hw, "rover", exists=lambda _: False)
    assert len(found) == 4 and all("driver is not set" in f for f in found)


def test_the_real_imu_topic_is_checked():
    hw = hardware.load()
    hw["drone"]["imu"]["real_topic"] = "imu data"
    assert any("drone.imu.real_topic" in p for p in hardware.problems(hw))


def test_nav2_gets_the_rovers_footprint_and_limits(tmp_path, monkeypatch):
    # step U: the rover's hard limit is its body over the wheels and the margin, a rectangle
    changed(tmp_path, monkeypatch, lambda hw: (
        hw["rover"]["body"].update(length=0.40, width=0.30, position_margin=0.05, keep_away=0.1),
        hw["rover"]["limits"].update(speed=0.4, yaw_rate=60)))
    text = open(os.path.join(REPO, "src", "survey_patrol_bringup", "config",
                             "nav2_rover.yaml")).read()
    root = yaml.safe_load(hardware.nav2_params(text, hardware.load(), "rover"))["/**"]
    for costmap in ("local_costmap", "global_costmap"):
        params = root[costmap][costmap]["ros__parameters"]
        assert yaml.safe_load(params["footprint"]) == [[0.25, 0.2], [0.25, -0.2], [-0.25, -0.2],
                                                       [-0.25, 0.2]]
        assert "robot_radius" not in params
        assert params["inflation_layer"]["inflation_radius"] == pytest.approx(
            math.hypot(0.25, 0.2) + 0.1, abs=1e-4)
    follow = root["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["vx_max"] == 0.4 and follow["vx_min"] == -0.2 and follow["vy_max"] == 0.0
    assert follow["wz_max"] == pytest.approx(math.pi / 3, abs=1e-4)


@pytest.mark.parametrize("change, words", [
    (lambda hw: hw["rover"]["base"].update(wheel_separation=0.3), "wheel_separation"),
    (lambda hw: hw["rover"]["base"].update(wheel_base=0.3), "wheel_base"),
    (lambda hw: hw["rover"]["lidar_2d"].update(mount=[0, 0, 0.08, 0, 0, 0]), "above the wheels"),
    (lambda hw: hw["rover"]["lidar_2d"].update(mount=[0, 0, 0.15, 0, 0, 90]), "level lidar"),
    (lambda hw: hw["rover"]["pan_tilt"].update(mount=[0, 0, 0.16, 0, 0, 90]), "level pan-tilt"),
    (lambda hw: hw["rover"]["pan_tilt"].update(tilt_range=[10, 90]), "must hold 0"),
])
def test_rover_sizes_that_do_not_fit_together_are_named(change, words):
    hw = hardware.load()
    change(hw)
    assert any(words in p for p in hardware.problems(hw))


def test_the_rover_model_follows_the_file(tmp_path, monkeypatch):
    changed(tmp_path, monkeypatch, lambda hw: (
        hw["rover"]["base"].update(wheel_separation=0.24, wheel_base=0.30, wheel_radius=0.05),
        hw["rover"]["body"].update(length=0.42, width=0.30, height=0.30),
        hw["rover"]["lidar_2d"].update(mount=[0.05, 0, 0.25, 0, 0, 0], samples=720)))
    template = open(os.path.join(MODELS, "ugv_rover", "model.sdf.in")).read()
    sdf = hardware.rover_sdf(hardware.load(), template)
    assert '<pose relative_to="base_link">0.15 0.12 0.05 0 0 0</pose>' in sdf   # left front
    assert '<pose relative_to="base_link">-0.15 -0.12 0.05 0 0 0</pose>' in sdf  # right rear
    assert "<wheel_separation>0.24</wheel_separation>" in sdf
    assert '<pose relative_to="base_link">0.05 0 0.25 0 0 0</pose>' in sdf
    assert "<samples>720</samples>" in sdf


def _inside(points, x, y):
    return all(abs(px) <= x + 1e-9 and abs(py) <= y + 1e-9 for px, py in points)


def test_the_emergency_stop_gets_the_rovers_outline_and_braking():
    # step G3: the zone is the body (no position margin) plus 3 x the lidar's noise; a point
    # inside the body itself is the rover; the look-ahead is speed / braking
    hw = hardware.load()
    hw["rover"]["body"].update(length=0.40, width=0.30, position_margin=0.05)
    hw["rover"]["lidar_2d"].update(noise=0.01, rate=10)
    hw["rover"]["limits"].update(speed=0.4, braking=0.8)
    p = hardware.collision_monitor(hw, "rover")
    assert yaml.safe_load(p["body.points"]) == [[0.23, 0.18], [0.23, -0.18], [-0.23, -0.18],
                                                [-0.23, 0.18]]
    assert yaml.safe_load(p["self.points"]) == [[0.2, 0.15], [0.2, -0.15], [-0.2, -0.15],
                                                [-0.2, 0.15]]
    assert p["body.action_type"] == "approach" and p["body.time_before_collision"] == 0.5
    assert p["source_timeout"] == 0.5 and p["self.enabled"] is True
    assert p["observation_sources"] == ["scan"] and p["scan.exclusion_zones"] == ["self"]
    # between Nav2 and the pilot, and reading the lidar, not the map or the position
    assert (p["cmd_vel_in_topic"], p["cmd_vel_out_topic"]) == ("cmd_vel_nav", "cmd_vel")
    assert (p["base_frame_id"], p["odom_frame_id"]) == ("rover/base_link", "rover/odom")
    # the zone lies inside Nav2's hard limit, so no path Nav2 plans is blocked by it
    assert _inside(yaml.safe_load(p["body.points"]), *hardware.footprint(hw)[0])


def test_the_emergency_stop_reads_the_drones_3d_lidar_at_its_own_height():
    hw = hardware.load()
    hw["drone"]["body"].update(width_with_props=0.8, height=0.4, position_margin=0.1)
    hw["drone"]["lidar_3d"].update(noise=0.02, mount=[0, 0, 0.3, 0, 0, 0], range=[0.2, 40.0])
    p = hardware.collision_monitor(hw, "drone")
    assert p["body.type"] == "circle" and p["body.radius"] == pytest.approx(0.46)
    assert p["self.radius"] == pytest.approx(0.4)
    assert p["points.type"] == "pointcloud" and p["points.topic"] == "points"
    assert p["points.min_height"] == pytest.approx(-0.1)    # 0.4 m below the lidar's top
    assert p["points.max_height"] == pytest.approx(0.36)
    assert p["points.min_range"] == 0.2
    assert p["body.radius"] <= hardware.robot_radius(hw, "drone")


@pytest.mark.parametrize("robot, lidar", [("drone", "lidar_3d"), ("rover", "lidar_2d")])
def test_a_position_margin_smaller_than_the_stop_zone_is_a_problem(robot, lidar):
    hw = hardware.load()
    hw[robot][lidar]["noise"] = 0.05
    hw[robot]["body"]["position_margin"] = 0.1
    found = hardware.problems(hw)
    assert any(f.startswith(f"{robot}.body.position_margin") and "step G3" in f for f in found)


def test_every_nav2_speed_passes_the_emergency_stop():
    from survey_patrol import nav2_container as C
    assert C.NODE_NAMES[-1] == "collision_monitor"
    assert set(C.SPEED_SOURCES) == {"controller_server", "behavior_server"}
    code = open(os.path.join(REPO, "src", "survey_patrol", "survey_patrol",
                             "nav2_container.py")).read()
    assert '("cmd_vel", "cmd_vel_nav")' in code
    package = open(os.path.join(REPO, "src", "survey_patrol_bringup", "package.xml")).read()
    assert "<exec_depend>nav2_collision_monitor</exec_depend>" in package
