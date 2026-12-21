"""log_view, weights and the local CI runner."""
import hashlib
import io
import math

import pytest

import break_place
import ci_local
import log_view
import weights


def test_log_view_robot_keeps_important_lines(tmp_path):
    (tmp_path / "link_drone.log").write_text(
        "noise 1\n[INFO] FCU: connected\n[INFO] FCU: connected\nnoise 2\n\n"
        + "".join(f"tail {i}\n" for i in range(20)) + "### STOPPED (exit 1) ###\n")
    out = io.StringIO()
    log_view.follow("robot", str(tmp_path), ["link_drone", "absent"], out=out, once=True)
    lines = out.getvalue().splitlines()
    assert lines.count("link_drone | [INFO] FCU: connected") == 1
    assert "link_drone | noise 1" not in lines
    assert lines[-1] == "link_drone | ### STOPPED (exit 1) ###"
    assert "link_drone | tail 19" in lines and "link_drone | tail 4" not in lines


def test_log_view_scenario_shows_every_line(tmp_path):
    (tmp_path / "readiness.log").write_text("a\nb\n")
    out = io.StringIO()
    log_view.follow("scenario", str(tmp_path), ["readiness"], out=out, once=True)
    assert out.getvalue() == "a\nb\n"


def test_weights_check_and_bad_lock(tmp_path):
    cache = tmp_path / "weights"
    cache.mkdir()
    (cache / "m.pt").write_bytes(b"model")
    good = hashlib.sha256(b"model").hexdigest()
    lock = tmp_path / "weights.lock"
    lock.write_text(f"# comment\nm.pt {good} https://example.invalid/m.pt\n"
                    f"n.pt {'0' * 64} https://example.invalid/n.pt\n")
    assert weights.problems(str(cache), str(lock)) == [("n.pt", "missing")]
    (cache / "n.pt").write_bytes(b"other")
    assert weights.problems(str(cache), str(lock)) == [("n.pt", "checksum differs")]
    lock.write_text("m.pt short\n")
    with pytest.raises(ValueError):
        weights.entries(str(lock))


def test_repo_weights_lock_parses():
    weights.entries()


def test_ci_reads_the_workflow_and_skips_installs():
    jobs = {j.key: j for j in ci_local.load_jobs()}
    assert set(jobs) == {"static", "tests", "ros-build"}
    assert jobs["ros-build"].needs_ros and not jobs["tests"].needs_ros
    for job in jobs.values():
        for _, command, _ in job.steps:
            assert not ci_local.INSTALL.search(command)
    assert any("pytest" in c for _, c, _ in jobs["tests"].steps)


def test_ci_localizes_colcon_and_python():
    cmd = ("source scripts/env.sh\npython -m colcon build --base-paths src\n"
           "source install/setup.bash")
    out = ci_local.localize(cmd, "/venv/python")
    assert "/venv/python -m colcon --log-base \"$CI_LOCAL_TMP/log\" build" in out
    assert '--install-base "$CI_LOCAL_TMP/install"' in out
    assert 'source "$CI_LOCAL_TMP"/install/setup.bash' in out


def test_ci_last_result():
    assert ci_local.last_result("x\n==== 12 passed in 1.0s ====\n") == "12 passed in 1.0s"


def test_break_place_measures_the_gap_between_the_robot_and_the_box():
    # step G3: the block test's verdict (no touch) comes from this gap
    body = {"length": 0.3, "width": 0.25, "width_with_props": 0.7}
    box = (1.0, 0.0, 0.0, 0.1, 0.4)                 # 0.2 m thick, across the way, 1 m ahead
    assert break_place.gap_to_box("rover", body, (0, 0, 0), box) == pytest.approx(0.75)
    turned = break_place.gap_to_box("rover", body, (0, 0, 1.5708), box)   # sideways: 0.125
    assert turned == pytest.approx(0.775, abs=1e-3)
    assert break_place.gap_to_box("drone", body, (0, 0, 0), box) == pytest.approx(0.55)
    assert break_place.gap_to_box("rover", body, (0.8, 0, 0), box) == 0.0


def test_break_place_reads_the_body_sizes_it_uses_from_hardware_yaml():
    # the block test crashed on a real run: it read the sizes from <robot>, not <robot>.body
    assert float(break_place.body_of("drone")["width_with_props"]) > 0
    assert float(break_place.body_of("rover")["length"]) > 0
    body = {**break_place.body_of("drone"), **break_place.body_of("rover")}
    assert break_place.gap_to_box("drone", body, (0, 0, 0), (5, 0, 0, 0.1, 0.4)) > 0


def test_break_place_counts_a_drone_above_the_box_as_clear():
    body = break_place.body_of("drone")
    box = (0, 0, 0, 0.1, 0.4)
    # right over the box in plan view: touching at its height, clear 1.5 m above it
    assert break_place.gap_3d("drone", body, (0, 0, 0), box, 1.0, 1.0, 0.5) == 0.0
    assert break_place.gap_3d("drone", body, (0, 0, 0), box, 2.5, 1.0, 0.5) > 0.5


def test_px4speed_reads_asked_and_flown_speed_and_the_slam_step():
    pytest.importorskip("pyulog")
    import numpy as np
    import px4speed
    us = np.array([0, 100_000, 200_000, 300_000, 400_000])          # 0.1 s apart
    data = {
        "trajectory_setpoint": {"timestamp": us, "velocity[0]": np.full(5, 0.3),
                                "velocity[1]": np.full(5, 0.4)},
        "vehicle_local_position": {"timestamp": us, "vx": np.full(5, 0.6), "vy": np.full(5, 0.8),
                                   "x": np.zeros(5), "y": np.zeros(5),
                                   "xy_reset_counter": np.zeros(5)},
        "vehicle_visual_odometry": {"timestamp": us, "timestamp_sample": us - 30_000,
                                    "position[0]": np.array([0, 0.01, 0.02, 0.52, 0.53]),
                                    "position[1]": np.zeros(5)},
        "vehicle_attitude": {"timestamp": us, "q[0]": np.ones(5), "q[1]": np.zeros(5),
                             "q[2]": np.zeros(5), "q[3]": np.zeros(5)},
    }
    table = list(px4speed.rows(data, 0.0, 0.4, 0.2, {0.0: 1.2, 1.0: 1.3}))
    assert [round(r["t"], 1) for r in table] == [0.0, 0.2, 0.4]
    assert table[0]["asked"] == pytest.approx(0.5) and table[0]["flown"] == pytest.approx(1.0)
    assert px4speed.largest(table, "ev_step")["t"] == pytest.approx(0.2)   # the 0.5 m jump
    assert table[1]["ev_step"] == pytest.approx(0.5) and table[0]["tilt"] == pytest.approx(0.0)
    assert table[0]["age"] == pytest.approx(30.0) and table[0]["true"] == pytest.approx(1.2)
    assert math.isnan(table[2]["true"]) and math.isnan(table[0]["ratio"])   # no data: NaN
