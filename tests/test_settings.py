import os

import yaml
import pytest

import settings
from settings import SettingsError


def write(tmp_path, data):
    path = tmp_path / "scenario.yaml"
    path.write_text(yaml.safe_dump(data))
    return str(path)


@pytest.fixture
def base():
    with open(settings.DEFAULT_FILE) as handle:
        return yaml.safe_load(handle)


def test_the_repo_scenario_is_valid():
    s = settings.load(environ={})
    assert set(s["fleet"]) == {"drone", "rover"}
    assert s["fleet"]["drone"].fcu_url == "udp://:14541@"
    assert s["fleet"]["drone"].tgt_system == 2
    assert s["fleet"]["rover"].fcu_url == "udp://:14542@"
    assert s["fleet"]["rover"].tgt_system == 3
    assert s["fleet"]["drone"].gz_model == s["fleet"]["drone"].model + "_1"


def test_precedence_argument_environment_file(tmp_path, base):
    base["headless"] = False
    path = write(tmp_path, base)
    assert settings.load(path, environ={})["headless"] is False
    assert settings.load(path, environ={"HEADLESS": "1"})["headless"] is True
    assert settings.load(path, ["HEADLESS=0"], environ={"HEADLESS": "1"})["headless"] is False


@pytest.mark.parametrize("override", ["HEADLES=1", "headless=1", "FLEET=x", "HEADLESS"])
def test_unknown_overrides_are_refused(override):
    with pytest.raises(SettingsError, match="not a setting"):
        settings.load(overrides=[override], environ={})


def test_bad_value_names_its_source():
    with pytest.raises(SettingsError, match="command line"):
        settings.load(overrides=["HEADLESS=maybe"], environ={})
    with pytest.raises(SettingsError, match="environment"):
        settings.load(environ={"GZ_VERBOSE": "loud"})


def test_unknown_key_is_refused(tmp_path, base):
    base["headles"] = True
    with pytest.raises(SettingsError, match="unknown setting"):
        settings.load(write(tmp_path, base), environ={})


def test_two_robots_on_one_dock_are_refused(tmp_path, base):
    base["fleet"]["rover"]["dock"] = base["fleet"]["drone"]["dock"]
    with pytest.raises(SettingsError, match="both start on dock"):
        settings.load(write(tmp_path, base), environ={})


def test_unknown_dock_and_model_are_refused(tmp_path, base):
    base["fleet"]["rover"]["dock"] = "D99"
    with pytest.raises(SettingsError, match="does not exist"):
        settings.load(write(tmp_path, base), environ={})
    base["fleet"]["rover"]["dock"] = "D4"
    base["fleet"]["rover"]["model"] = "no_such_model"
    with pytest.raises(SettingsError, match="is not in"):
        settings.load(write(tmp_path, base), environ={})


def test_a_fault_must_name_a_real_asset():
    """The fault table is in the warehouse's file (docs/PLAN.md part 1, step 2)."""
    assets = settings.make_warehouse.files()["assets"]
    fault = {"class": "motor", "at": [5, 5], "suspect": "x", "close_up": "confirmed"}
    with pytest.raises(SettingsError, match="no motor within"):
        settings._faults([fault], "warehouse.yaml", assets)
    with pytest.raises(SettingsError, match="is not one of"):
        settings._faults([dict(fault, **{"class": "robot"})], "warehouse.yaml", assets)
    assert settings._faults([dict(fault, at=[38.0, 27.0])], "warehouse.yaml", assets)


def test_bridge_config_is_filled_in():
    fleet = settings.load(environ={})["fleet"]
    for vid, vehicle in fleet.items():
        entries = yaml.safe_load(settings.bridge_yaml(vehicle))
        assert entries
        for e in entries:
            assert "{" not in e["gz_topic_name"]
            assert e["ros_topic_name"].startswith(vid + "/")
            if e["direction"] == "GZ_TO_ROS":      # sensors: best effort
                assert e["qos_profile"] == "SENSOR_DATA"
            if "frame_id" in e:
                assert e["frame_id"].startswith(vid + "/")
    drone = yaml.safe_load(settings.bridge_yaml(fleet["drone"]))
    topics = {e["ros_topic_name"] for e in drone}
    assert {"drone/points", "drone/camera/image_raw", "drone/camera/depth"} <= topics
    points = next(e for e in drone if e["ros_topic_name"] == "drone/points")
    assert f"/model/{fleet['drone'].gz_model}/" in points["gz_topic_name"]


def test_env_lines_and_cli(capsys):
    assert settings.main(["env", "HEADLESS=1"]) == 0
    assert "export HEADLESS=1" in capsys.readouterr().out
    assert settings.main(["vehicle", "drone", "instance"]) == 0
    assert capsys.readouterr().out.strip() == "1"
    assert settings.main(["vehicle", "nobody", "instance"]) == 2
    assert settings.main(["env", "BOGUS=1"]) == 2


def test_survey_settings(tmp_path):
    base = open(settings.DEFAULT_FILE).read()
    got = settings.load(overrides=["SURVEY=0", "SURVEY_TIMEOUT_MIN=5"], environ={})
    assert got["survey"] is False and got["survey_timeout_min"] == 5.0
    bad = tmp_path / "s.yaml"
    bad.write_text(base.replace("survey_timeout_min: 30", "survey_timeout_min: 0.5"))
    try:
        settings.load(str(bad), environ={})
    except settings.SettingsError as exc:
        assert "survey_timeout_min" in str(exc)
    else:
        raise AssertionError("a timeout under 1 minute was accepted")


def test_the_rover_is_spawned_on_its_dock():
    # step U: no PX4 spawns the rover; Gazebo's create service puts it on its dock, facing the
    # dock's heading, with the name the bridge and truth_check use
    rover = settings.load(environ={})["fleet"]["rover"]
    rover.heading_deg = 90.0
    req = rover.spawn_request()
    assert 'name: "ugv_rover_2"' in req and rover.gz_model == "ugv_rover_2"
    assert f"x: {rover.x:g} y: {rover.y:g}" in req
    assert "z: 0.707107 w: 0.707107" in req
    assert req.split('"')[1].endswith(os.path.join("models", "ugv_rover", "model.sdf"))


def test_survey_result_refuses_an_early_or_missing_survey(tmp_path):
    path = tmp_path / "result.yaml"
    assert "no survey result" in settings.survey_result(str(path))
    path.write_text(yaml.safe_dump({"complete": True, "why": "time is up (30 min)"}))
    assert settings.survey_result(str(path)) is None
    path.write_text(yaml.safe_dump({"complete": False, "why": "the drone lands"}))
    why = settings.survey_result(str(path))
    assert "did not end by itself (the drone lands)" in why and "not used" in why
