"""The lessons of ROS2-Gazebo-Simulation, kept by tests: discovery, MAVROS plugins, PX4 params."""
import os
import xml.etree.ElementTree as ET

import yaml

from conftest import REPO, run

NS = {"d": "http://www.eprosima.com"}


def test_fastdds_profile_is_localhost_udp_only_100_peers():
    root = ET.parse(os.path.join(REPO, "config", "fastdds_localhost.xml")).getroot()
    transport = root.find(".//d:transport_descriptor", NS)
    assert transport.find("d:type", NS).text == "UDPv4"
    assert transport.find("d:maxInitialPeersRange", NS).text == "100"
    participant = root.find(".//d:participant", NS)
    assert participant.get("is_default_profile") == "true"
    assert participant.find(".//d:useBuiltinTransports", NS).text == "false"
    peers = [a.text for a in participant.findall(".//d:initialPeersList//d:address", NS)]
    assert peers == ["127.0.0.1"]


def test_fastdds_profile_asks_for_4_mib_udp_buffers():
    # run 20261207_113327: full 208 KiB buffers lost discovery packets for minutes
    root = ET.parse(os.path.join(REPO, "config", "fastdds_localhost.xml")).getroot()
    transport = root.find(".//d:transport_descriptor", NS)
    for name in ("sendBufferSize", "receiveBufferSize"):
        assert int(transport.find(f"d:{name}", NS).text) == 4 * 1024 * 1024, name


def test_env_sh_sets_discovery_whatever_the_shell_had(sandbox, tmp_path):
    env, _ = sandbox
    fake_ros = tmp_path / "no_ros" / "setup.bash"
    fake_ros.parent.mkdir()
    fake_ros.write_text("export ROS_LOCALHOST_ONLY=1\n"
                        "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST\n"
                        "export FAKE_ROS_SOURCED=1\n")
    env = dict(env, ROS_STATIC_PEERS="10.0.0.9", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp")
    done = run(["bash", "-c", "source scripts/env.sh; env"], env)
    assert done.returncode == 0, done.stderr
    out = dict(line.split("=", 1) for line in done.stdout.splitlines() if "=" in line)
    assert out["FAKE_ROS_SOURCED"] == "1"
    assert out["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "SYSTEM_DEFAULT"
    assert out["RMW_IMPLEMENTATION"] == "rmw_fastrtps_cpp"
    profile = os.path.join(REPO, "config", "fastdds_localhost.xml")
    assert out["FASTDDS_DEFAULT_PROFILES_FILE"] == profile
    assert out["GZ_IP"] == "127.0.0.1"
    assert "ROS_LOCALHOST_ONLY" not in out
    assert "ROS_STATIC_PEERS" not in out
    assert "ros" not in out["SURVEY_ENV_MISSING"].split()


def test_env_sh_names_what_is_missing(sandbox):
    env, _ = sandbox
    done = run(["bash", "-c", "source scripts/env.sh; echo \"[$SURVEY_ENV_MISSING]\""], env)
    assert "ros" in done.stdout


def test_mavros_loads_only_the_allowlist():
    path = os.path.join(REPO, "src", "survey_patrol_bringup", "config", "mavros_pluginlists.yaml")
    with open(path) as handle:
        params = yaml.safe_load(handle)["/**"]["ros__parameters"]
    assert params["plugin_denylist"] == ["*"]
    assert set(params["plugin_allowlist"]) == {"sys_status", "sys_time", "command", "imu",
                                               "local_position", "vision_pose", "setpoint_raw"}


def test_px4_params_are_set_on_every_start():
    text = open(os.path.join(REPO, "scripts", "sim.sh")).read()
    for param in ("PX4_PARAM_EKF2_GPS_CTRL=0", "PX4_PARAM_EKF2_EV_CTRL",
                  "PX4_PARAM_SIM_GZ_EN_ODOM=0"):
        assert param in text
    rcs = open(os.path.join(REPO, "src", "survey_patrol_bringup", "scripts",
                            "px4_rcS_drone.sh")).read()
    assert "param set NAV_DLL_ACT 0" in rcs


def test_venv_rules_in_setup():
    text = open(os.path.join(REPO, "scripts", "setup.sh")).read()
    assert "--system-site-packages" in text
    assert "COLCON_IGNORE" in text
    assert "sudo pip" not in text and "--break-system-packages" not in text
    for line in open(os.path.join(REPO, "requirements.txt")):
        name = line.split("#")[0].strip().lower()
        assert not name.startswith(("numpy", "opencv")), line


def test_explore_lite_is_pinned_to_a_commit():
    with open(os.path.join(REPO, "survey.repos")) as handle:
        repos = yaml.safe_load(handle)["repositories"]
    (entry,) = [v for k, v in repos.items() if "m-explore" in k]
    assert len(entry["version"]) == 40


def test_env_sh_hides_vendor_gazebo_when_gz_ws_is_used(sandbox, tmp_path):
    """With ~/gz_ws, ROS's vendor Gazebo folders must leave GZ_CONFIG_PATH: `gz` runs the newest
    sim version it finds (gz-tools2 src/gz.in), the vendor's 10.7.0 over ~/gz_ws's 10.5.0, and
    that simulator then runs with ~/gz_ws's libraries and stops (found in the first real runs)."""
    env, _ = sandbox
    vendor = "/opt/ros/lyrical/opt/gz_sim_vendor/share/gz"
    other = "/opt/other/share/gz"
    ros = tmp_path / "no_ros" / "setup.bash"
    ros.parent.mkdir()
    ros.write_text(f'export GZ_CONFIG_PATH="{vendor}:{other}"\n')
    gz_ws = tmp_path / "gz_ws" / "install"
    gz_ws.mkdir(parents=True)
    (gz_ws / "setup.bash").write_text("")
    overlay = tmp_path / "overlay_setup.bash"   # install/setup.bash sources ROS again
    overlay.write_text(f'export GZ_CONFIG_PATH="{vendor}${{GZ_CONFIG_PATH:+:$GZ_CONFIG_PATH}}"\n')
    env = dict(env, GZ_WS=str(tmp_path / "gz_ws"), SURVEY_OVERLAY_SETUP=str(overlay))
    done = run(["bash", "-c", 'source scripts/env.sh; echo "$GZ_CONFIG_PATH"'], env)
    assert done.returncode == 0, done.stderr
    assert done.stdout.strip().split(":") == [str(gz_ws / "share" / "gz"), other]


def test_env_sh_keeps_vendor_gazebo_without_gz_ws(sandbox, tmp_path):
    env, _ = sandbox
    vendor = "/opt/ros/lyrical/opt/gz_sim_vendor/share/gz"
    ros = tmp_path / "no_ros" / "setup.bash"
    ros.parent.mkdir()
    ros.write_text(f'export GZ_CONFIG_PATH="{vendor}"\n')
    done = run(["bash", "-c", 'source scripts/env.sh; echo "$GZ_CONFIG_PATH"'], env)
    assert done.stdout.strip() == vendor
