"""The parts for the three real machines (docs/DEPLOYMENT.md): hardware.yaml's network section,
the real sites, the ground PC's discovery server, and that the simulation stays as it was."""
import os
import subprocess

import pytest
import yaml

from conftest import REPO
from test_hardware import changed

import settings
from settings import SettingsError
from survey_patrol import hardware
from screening import report, screen

REAL = {"SURVEY_MODE": "real"}


def test_the_network_section_gives_the_ros_and_clock_settings():
    hw = hardware.load()
    net = hw["network"]
    env = hardware.network_env(hw)
    assert env["ROS_DISCOVERY_SERVER"] == f"{net['ground_ip']}:{net['discovery_port']}"
    assert env["ROS_SUPER_CLIENT"] == "TRUE" and env["ROS_DOMAIN_ID"] == str(net["ros_domain_id"])
    assert hardware.ssh_target(hw, "rover") == net["rover_ssh"]
    with pytest.raises(ValueError):
        hardware.ssh_target(hw, "ground")
    assert hardware.chrony_conf(hw, "ground") == [f"allow {net['subnet']}", "local stratum 10"]
    assert hardware.chrony_conf(hw, "drone")[0] == f"server {net['ground_ip']} iburst prefer"


def test_bad_network_values_are_all_named(tmp_path, monkeypatch):
    def edit(hw):
        hw["network"].update(ground_ip="192.168.1.300", subnet="192.168.1.0", discovery_port=80,
                             ros_domain_id=200, drone_ssh="192.168.1.11")
    changed(tmp_path, monkeypatch, edit)
    with pytest.raises(hardware.HardwareError) as err:
        hardware.load()
    for key in ("ground_ip", "subnet", "discovery_port", "ros_domain_id", "drone_ssh"):
        assert f"network.{key}" in str(err.value)


def test_a_real_run_reads_its_site_not_a_warehouse():
    s = settings.load(environ=REAL)
    assert s["place"] == "site:example"
    assert s["files"]["source"].endswith(os.path.join("sites", "example", "site.yaml"))
    assert s["faults"] and all(f["close_up"] == "to review" for f in s["faults"])
    sim = settings.load(environ={})
    assert sim["place"] == sim["warehouse"]
    assert all(f["close_up"] in ("confirmed", "cleared") for f in sim["faults"])


def write_site(tmp_path, monkeypatch, inspect):
    folder = tmp_path / "sites" / "here"
    folder.mkdir(parents=True)
    site = yaml.safe_load(open(os.path.join(REPO, "sites", "example", "site.yaml")))
    site["inspect"] = inspect
    (folder / "site.yaml").write_text(yaml.safe_dump(site))
    monkeypatch.setattr(settings, "SITES", str(tmp_path / "sites"))


@pytest.mark.parametrize("inspect, words", [
    ([{"class": "pump", "at": [1, 2]}], "exactly class, at and reason"),
    ([{"class": "robot", "at": [1, 2], "reason": "x"}], "is not one of"),
    ([{"class": "pump", "at": "here", "reason": "x"}], "at must be [x, y]"),
])
def test_a_bad_inspection_request_is_named(tmp_path, monkeypatch, inspect, words):
    write_site(tmp_path, monkeypatch, inspect)
    with pytest.raises(SettingsError) as err:
        settings.load(overrides=["SITE=here"], environ=REAL)
    assert words in str(err.value)


def test_an_unknown_site_lists_the_sites_there():
    with pytest.raises(SettingsError, match="have: example"):
        settings.load(overrides=["SITE=nowhere"], environ=REAL)


def test_a_real_runs_tools_read_its_site(tmp_path):
    (tmp_path / "warehouse.txt").write_text("site:example\n")
    assert settings.load_for_run(str(tmp_path), environ={})["place"] == "site:example"


def test_only_the_ground_pc_runs_the_discovery_server():
    s = settings.load(environ=REAL)
    ground = [p[1] for p in settings.parts(s, "real", "ground")]
    assert ground[0] == "discovery"
    for machine in ("drone", "rover"):
        assert "discovery" not in [p[1] for p in settings.parts(s, "real", machine)]
    assert "discovery" not in [p[1] for p in settings.parts(settings.load(environ={}), "sim")]


def test_a_real_screening_has_no_score():
    lines = screen.real_summary(
        [{"id": "pump_1", "suspect": "oil"}, {"id": "motor_1"}],
        [{"class": "valve", "at": [3.0, 4.0], "suspect": "ticket 2"}])
    assert "no score" in lines[0] and "to visit: 1" in lines[1]
    assert any("no valve found near [3.0, 4.0]" in line for line in lines)


def test_the_report_counts_the_close_ups_to_review():
    dispatch = {"stops": [{"result": "to review"}, {"result": "confirmed"}], "unreachable": []}
    numbers = report.summary([{"id": "a", "suspect": "x"}], dispatch)
    assert numbers["to_review"] == 1 and numbers["confirmed"] == 1
    text = report.page("t", numbers, None, [], {}, [], {}, [], None, report.REAL_SITE)
    assert "to review" in text and "inspection requests" in text


def test_setup_refuses_an_unknown_machine():
    done = subprocess.run(["bash", os.path.join(REPO, "scripts", "setup.sh"), "laptop"],
                          capture_output=True, text=True)
    assert done.returncode == 2 and "ground|drone|rover" in done.stderr


@pytest.mark.parametrize("script", ["network.sh", "transfer.sh", "mission.sh", "rover.sh"])
def test_the_deployment_scripts_parse(script):
    done = subprocess.run(["bash", "-n", os.path.join(REPO, "scripts", script)],
                          capture_output=True, text=True)
    assert done.returncode == 0, done.stderr


def test_the_simulation_keeps_ros_on_this_computer():
    env_sh = open(os.path.join(REPO, "scripts", "env.sh")).read()
    assert "fastdds_localhost.xml" in env_sh and "unset ROS_DISCOVERY_SERVER" in env_sh
