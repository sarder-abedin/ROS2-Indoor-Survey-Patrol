"""./run's shell scripts, run for real, but in a sandbox (conftest.py): temporary HOME, own tmux
socket, stub tmux/pgrep/gz. Nothing here can touch a real run."""
import os
import signal
import subprocess
import time

import pytest

from conftest import REPO, run


def test_run_dry_run_lists_the_tabs(sandbox):
    env, _ = sandbox
    done = run(["./run", "HEADLESS=1"], dict(env, DRY_RUN="1"))
    assert done.returncode == 0, done.stderr
    out = done.stdout
    assert "settings: HEADLESS=1" in out
    for tab, part in (("sim", "sim"), ("drone", "bridge_drone"), ("drone", "link_drone"),
                      ("drone", "slam_drone"), ("drone", "flight_drone"), ("drone", "survey_drone"),
                      ("rover", "bridge_rover"), ("rover", "odom_rover"),
                      ("scenario", "readiness")):
        assert f"tab {tab}: part {part}:" in out
    assert "link_rover" not in out          # the rover has no PX4 (step U)
    assert "wait_for_sim.sh" not in out.split("part sim:")[1].splitlines()[0]
    assert os.path.join(env["HOME"], "survey_logs") in out


def test_run_without_the_survey_has_no_survey_part(sandbox):
    env, _ = sandbox
    done = run(["./run", "SURVEY=0"], dict(env, DRY_RUN="1"))
    assert done.returncode == 0, done.stderr
    assert "SURVEY=0" in done.stdout and "survey_drone" not in done.stdout
    assert "part flight_drone:" in done.stdout
    assert "survey_rover" not in done.stdout
    for part in ("odom_rover", "map_rover", "drive_rover"):
        assert f"part {part}:" in done.stdout


def test_run_with_the_survey_has_no_rover_survey(sandbox):
    # step R: only the drone surveys; the rover waits on its dock for the drone's map
    env, _ = sandbox
    done = run(["./run", "SURVEY=1"], dict(env, DRY_RUN="1"))
    assert done.returncode == 0, done.stderr
    for part in ("odom_rover", "map_rover", "drive_rover", "survey_drone"):
        assert f"part {part}:" in done.stdout
    assert "survey_rover" not in done.stdout


def test_rover_sh_dry_run(sandbox):
    env, _ = sandbox
    for what, want in (("odom", "rover_odometry.launch.py"), ("drive", "rover_drive.launch.py")):
        done = run(["scripts/rover.sh", what], dict(env, DRY_RUN="1", SURVEY="1"))
        assert done.returncode == 0, done.stderr
        assert want in done.stdout and "y:=12.000" in done.stdout or what == "drive"
    done = run(["scripts/rover.sh", "map"], dict(env, DRY_RUN="1", SURVEY="1"))
    assert done.returncode == 0, done.stderr
    # step R: AMCL on the map made from the drone's data, the rover's dock left out of it
    assert "rover_localization.launch.py" in done.stdout and "rover_slam" not in done.stdout
    assert "screening.shared_map" in done.stdout and "shared/rover_map.yaml" in done.stdout
    assert "--rover-at 0.000 12.000" in done.stdout
    assert "screening.start_place" in done.stdout                # its place before AMCL
    assert text_index("screening.start_place") < text_index('echo "AMCL on $map at x')
    assert text_index("python -m screening.shared_map") < text_index("screening.start_place")
    assert run(["scripts/rover.sh", "survey"], dict(env, DRY_RUN="1")).returncode == 2


def text_index(part):
    return open(os.path.join(REPO, "scripts", "rover.sh")).read().index(part)


def test_run_refuses_a_typo_and_starts_nothing(sandbox):
    env, calls = sandbox
    done = run(["./run", "HEADLES=1"], env)
    assert done.returncode == 2
    assert "Nothing was started" in done.stderr
    assert calls.read_text() == ""


def test_run_refuses_without_setup(sandbox):
    env, calls = sandbox
    done = run(["./run"], dict(env, BUILD="0"))
    assert done.returncode == 1
    assert "./run setup" in done.stderr
    assert f"tmux -L {env['SURVEY_TMUX_SOCKET']} has-session" in calls.read_text()


def test_run_unknown_command(sandbox):
    env, _ = sandbox
    done = run(["./run", "fly"], env)
    assert done.returncode == 2 and "unknown: fly" in done.stderr


def test_stop_ends_the_run_groups_and_uses_the_test_socket(sandbox, tmp_path):
    env, calls = sandbox
    logs = tmp_path / "home" / "survey_logs"
    run_dir = logs / "20260101_000000"
    run_dir.mkdir(parents=True)
    (logs / "latest").symlink_to(run_dir)
    child = subprocess.Popen(["setsid", "sleep", "300"])
    try:
        (run_dir / "sim.pgid").write_text(f"{child.pid}\n")
        done = run(["scripts/stop.sh"], env)
        assert done.returncode == 0, done.stdout + done.stderr
        assert "Everything is stopped." in done.stdout
        assert child.wait(timeout=5) == -signal.SIGTERM
        recorded = calls.read_text()
        assert f"tmux -L {env['SURVEY_TMUX_SOCKET']} kill-server" in recorded
        assert "-L survey " not in recorded
    finally:
        if child.poll() is None:
            child.kill()


def group_alive(pgid):
    """Does a process of the group still run (zombies do not count)?"""
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            with open(f"/proc/{pid}/stat") as handle:
                fields = handle.read().rsplit(")", 1)[1].split()
        except OSError:
            continue
        if int(fields[2]) == pgid and fields[0] != "Z":
            return True
    return False


def test_group_logs_each_part_and_marks_stopped(sandbox, tmp_path):
    env, _ = sandbox
    log_dir = tmp_path / "logs"
    tab = subprocess.Popen(["scripts/group.sh", "robot", "t", str(log_dir), "a",
                            "echo started a; exit 3", "b", "sleep 300"],
                           cwd=REPO, env=env, stdout=subprocess.PIPE, text=True)
    try:
        deadline = time.monotonic() + 10
        log = log_dir / "a.log"
        while time.monotonic() < deadline and (
                not log.exists() or "STOPPED" not in log.read_text()):
            time.sleep(0.1)
        assert "started a" in log.read_text()
        assert "### STOPPED (exit 3) ###" in log.read_text()
        b_group = int((log_dir / "b.pgid").read_text())
        os.killpg(b_group, 0)                   # part b still runs, in its own group
        tab.terminate()                         # closing the tab stops its parts
        tab.wait(timeout=10)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and group_alive(b_group):
            time.sleep(0.1)
        assert not group_alive(b_group)
    finally:
        if tab.poll() is None:
            tab.kill()


def test_logs_prints_every_part(sandbox, tmp_path):
    env, _ = sandbox
    logs = tmp_path / "home" / "survey_logs"
    run_dir = logs / "r"
    run_dir.mkdir(parents=True)
    (logs / "latest").symlink_to(run_dir)
    (run_dir / "sim.log").write_text("".join(f"line {i}\n" for i in range(50)))
    (run_dir / "link_drone.log").write_text("x\n### STOPPED (exit 1) ###\n")
    done = run(["scripts/logs.sh", "5"], env)
    assert done.returncode == 0
    assert "line 49" in done.stdout and "line 44" not in done.stdout
    assert "link_drone: ### STOPPED (exit 1) ###" in done.stdout
    assert "sim: (ended with the run)" in done.stdout
    assert run(["scripts/logs.sh", "x"], env).returncode == 2


def test_logs_without_a_run(sandbox):
    env, _ = sandbox
    done = run(["scripts/logs.sh"], env)
    assert done.returncode == 1 and "No logs yet" in done.stderr


def test_setup_dry_run_prints_and_runs_nothing(sandbox):
    env, calls = sandbox
    done = run(["scripts/setup.sh"], dict(env, DRY_RUN="1", SETUP_STEPS="2"))
    if os.geteuid() == 0:
        assert done.returncode == 1 and "do not run setup as root" in done.stderr
        return
    assert done.returncode == 0, done.stdout + done.stderr
    assert "$ vcs import --input survey.repos src/vendor" in done.stdout
    assert not os.path.exists(os.path.join(REPO, "src", "vendor")) or calls.read_text() == ""


def test_sim_gives_px4_its_data_folder(sandbox):
    """With -w (and -s), PX4 needs its data folder as the last argument, or it finds no
    etc/init.d-posix/rcS and stops (found in the first real run). Only the drone has PX4; the
    rover is spawned on its dock through Gazebo's create service (step U)."""
    env, _ = sandbox
    done = run(["scripts/sim.sh"], dict(env, DRY_RUN="1"))
    assert done.returncode == 0, done.stdout + done.stderr
    lines = [ln for ln in done.stdout.splitlines() if ln.startswith("WOULD RUN:")]
    assert len(lines) == 2
    etc = os.path.join(REPO, "external", "PX4-Autopilot", "build", "px4_sitl_default", "etc")
    assert lines[0].endswith(" " + etc), lines[0]
    assert " -w " in lines[0] and " -d " in lines[0] and "px4_rcS_drone.sh" in lines[0]
    assert "PX4_SYS_AUTOSTART=4001" in lines[0]
    assert "gz service -s /world/warehouse/create" in lines[1]
    assert 'name: "ugv_rover_2"' in lines[1] and "ugv_rover/model.sdf" in lines[1]


def test_waiting_parts_give_up_when_sim_stopped(sandbox, tmp_path):
    env, _ = sandbox
    (tmp_path / "sim.log").write_text("ERROR [px4] startup failed\n### STOPPED (exit 1) ###\n")
    done = run(["scripts/wait_for_sim.sh"], dict(env, SURVEY_LOG_DIR=str(tmp_path),
                                                 WAIT_TIMEOUT_S="20"))
    assert done.returncode == 1
    assert "simulator stopped" in done.stderr


def _wait_limit_lines():
    """The line of each script that sets how long it waits for the survey (seconds)."""
    import re
    for name, var in (("rover.sh", "LIMIT"), ("mission.sh", "limit")):
        text = open(os.path.join(REPO, "scripts", name)).read()
        match = re.search(rf"^\s*{var}=.*SURVEY_TIMEOUT_MIN.*$", text, re.M)
        assert match, f"{name}: no {var}= line with SURVEY_TIMEOUT_MIN"
        yield name, var, match.group(0).strip()


@pytest.mark.parametrize("minutes, seconds", [("30.0", 3600), ("30", 3600), ("12.5", 2550)])
def test_the_survey_wait_limit_reads_the_settings_value(minutes, seconds):
    # settings.py exports SURVEY_TIMEOUT_MIN=30.0; bash's $(( )) cannot read a fraction and left
    # the limit empty ("[: : integer expected" every 5 s in the rover's tab: no time limit).
    for name, var, line in _wait_limit_lines():
        out = subprocess.run(["bash", "-c", f'set -eo pipefail; {line}; echo "${var}"'],
                             env={"PATH": "/usr/bin:/bin", "SURVEY_TIMEOUT_MIN": minutes},
                             capture_output=True, text=True)
        assert out.returncode == 0 and out.stderr == "", (name, out.stderr)
        assert out.stdout.strip() == str(seconds), (name, out.stdout)


# -- step S2: the parts by machine, and the real mode (docs/PLAN.md 0.7) ------------------------

def _parts(env, *args):
    done = run(["python3", "scripts/settings.py", "parts", *args], env)
    return done, [line.split("|") for line in done.stdout.splitlines()]


def test_every_part_has_one_machine(sandbox):
    env, _ = sandbox
    done, parts = _parts(dict(env, SURVEY="1"), "sim")
    assert done.returncode == 0, done.stderr
    where = {part: machine for _, part, machine, _ in parts}
    # Gazebo, its clock, its sensor bridges and the readiness check exist only in simulation
    for part in ("sim", "clock", "bridge_drone", "bridge_rover", "readiness"):
        assert where[part] == "sim", part
    for part in ("link_drone", "slam_drone", "flight_drone", "survey_drone"):
        assert where[part] == "drone", part
    for part in ("odom_rover", "map_rover", "drive_rover", "dispatch_rover"):
        assert where[part] == "rover", part
    assert "link_rover" not in where          # the rover has no PX4 (step U)
    assert where["mission"] == "ground"


def test_a_real_drone_runs_its_own_parts_with_its_drivers(sandbox):
    env, _ = sandbox
    done, parts = _parts(dict(env, SURVEY="1"), "real", "drone")
    assert done.returncode == 0, done.stderr
    names = [part for _, part, _, _ in parts]
    assert names == ["drivers_drone", "link_drone", "slam_drone", "flight_drone", "survey_drone"]
    assert all(machine == "drone" for _, _, machine, _ in parts)
    # nothing of Gazebo: no simulator, no clock bridge, no sensor bridge
    assert not any(cmd.split()[0] in ("sim.sh", "clock.sh", "bridge.sh") for *_, cmd in parts)


def test_a_real_rover_runs_its_own_parts_with_its_drivers(sandbox):
    env, _ = sandbox
    done, parts = _parts(dict(env, SURVEY="0"), "real", "rover")
    assert done.returncode == 0, done.stderr
    names = [part for _, part, _, _ in parts]
    assert names == ["drivers_rover", "odom_rover", "map_rover", "drive_rover", "dispatch_rover"]
    assert all(machine == "rover" for _, _, machine, _ in parts)


def test_run_real_rover_names_its_missing_drivers(sandbox):
    env, calls = sandbox
    done = run(["./run", "real", "rover"], env)
    assert done.returncode == 2, done.stdout
    for sensor in ("base", "lidar_2d", "camera"):
        assert f"rover.{sensor}.driver is not set" in done.stderr
    assert "/rover/base/cmd_vel" in done.stderr
    assert "new-session" not in calls.read_text()


def test_the_ground_pc_runs_the_discovery_server_and_the_mission(sandbox):
    env, _ = sandbox
    done, parts = _parts(env, "real", "ground")
    assert done.returncode == 0, done.stderr
    assert [p[1] for p in parts] == ["discovery", "mission"]
    # the drone and the rover find each other through the ground PC's discovery server, so it
    # runs even with no dispatch
    done, parts = _parts(dict(env, DISPATCH="0"), "real", "ground")
    assert done.returncode == 0 and [p[1] for p in parts] == ["discovery"]
    done, _ = _parts(env, "real")
    assert done.returncode == 2 and "./run real drone|rover|ground" in done.stderr


def test_run_real_checks_the_drivers_and_ports_before_it_starts(sandbox):
    env, calls = sandbox
    # hardware.yaml names no drone driver yet and this PC has no PX4 port: nothing starts
    done = run(["./run", "real", "drone"], env)
    assert done.returncode == 2, done.stdout
    assert "drone.lidar_3d.driver is not set" in done.stderr
    assert "drone.camera.driver is not set" in done.stderr
    assert "/dev/ttyTHS1 is not there" in done.stderr
    assert "Nothing was started" in done.stderr
    assert "new-session" not in calls.read_text()


def test_run_real_dry_run_lists_one_machine_on_the_computers_clock(sandbox):
    env, _ = sandbox
    done = run(["./run", "real", "drone"], dict(env, DRY_RUN="1"))
    assert done.returncode == 0, done.stderr
    assert "mode: real (drone)" in done.stdout
    assert "tab drone: part drivers_drone:" in done.stdout
    assert "wait_for_sim" not in done.stdout and "part sim:" not in done.stdout
    assert "part link_rover:" not in done.stdout


def test_the_real_link_and_drivers_come_from_hardware_yaml(sandbox, tmp_path):
    env, _ = sandbox
    hw = open(os.path.join(REPO, "hardware.yaml")).read()
    hw = hw.replace("    driver: none                            # open (H0): must publish "
                    "/drone/points",
                    "    driver: livox_ros_driver2 msg_MID360_launch.py  # test: must publish "
                    "/drone/points", 1)
    assert "livox_ros_driver2" in hw
    (tmp_path / "hw.yaml").write_text(hw)
    env = dict(env, SURVEY_HARDWARE=str(tmp_path / "hw.yaml"), DRY_RUN="1")
    done = run(["scripts/drivers.sh", "drone"], env)
    assert done.returncode == 0, done.stderr
    assert "WOULD RUN: ros2 launch livox_ros_driver2 msg_MID360_launch.py" in done.stdout
    done = run(["scripts/link.sh", "drone"], dict(env, SURVEY_MODE="real"))
    assert "fcu_url:=serial:///dev/ttyTHS1:921600" in done.stdout
    assert "tgt_system:=1" in done.stdout
    done = run(["scripts/link.sh", "drone"], env)          # simulation: PX4 SITL instance 1
    assert "fcu_url:=udp://:14541@" in done.stdout and "tgt_system:=2" in done.stdout
