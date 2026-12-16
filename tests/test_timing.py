"""The picture timing (screening/timing.py, docs/PLAN.md part 1, step 1), on made-up runs whose
answer is known."""

import math

import pytest

from screening import timing

RTF, OFFSET = 0.8, 1000.0          # Gazebo's clock = 0.8 * this computer's + 1000
SPEED = 0.5                        # m/s along x
Z0 = 0.3                           # the drone's true height on its dock (world)


def wall_of(sim):
    return (sim - OFFSET) / RTF


def true_pose(t):
    """x, y, z (world), yaw, roll, pitch at Gazebo's time t: on the dock until 10 s (the first
    true pose is on the dock, as in a run), then flying along x at 2 m."""
    if t < 10.0:
        return (0.0, 1.0, Z0, 0.1, 0.0, 0.0)
    return (SPEED * (t - 10.0), 1.0, Z0 + 2.0, 0.1, 0.0, 0.05)


def truth_rows(start=5.0, end=40.0, rate=10.0):
    n = int((end - start) * rate)
    return [(start + i / rate,) + true_pose(start + i / rate) for i in range(n + 1)]


def picture(taken, lag_s, delay_s, slam_dy=0.0, dz=0.0, dpitch=0.0):
    """One picture_timing.csv row: taken at Gazebo's time `taken`; its SLAM pose stands for
    `lag_s` before that and is off by slam_dy in y; published `delay_s` after it was taken."""
    pose_sim = taken - lag_s
    x, y, z, yaw, roll, pitch = true_pose(pose_sim)
    tz = true_pose(taken)
    return {"wall": wall_of(taken + delay_s), "sim": taken + delay_s, "colour_sim": taken,
            "depth_sim": taken - 0.02, "pose_wall": wall_of(pose_sim), "x": x, "y": y + slam_dy,
            "yaw": yaw, "z": tz[2] - Z0 + dz, "roll": tz[4], "pitch": tz[5] + dpitch,
            "px4_wall": wall_of(taken)}


def test_the_error_splits_into_timing_and_slam():
    rows = [picture(15.0 + 2 * i, lag_s=0.3, delay_s=0.2, slam_dy=0.05) for i in range(10)]
    pictures, rtf = timing.analyse(rows, truth_rows())
    assert rtf == pytest.approx(RTF, rel=1e-6)
    assert len(pictures) == 10
    for p in pictures:
        assert p["timing_m"] == pytest.approx(SPEED * 0.3, abs=1e-6)
        assert p["slam_m"] == pytest.approx(0.05, abs=1e-6)
        assert p["total_m"] == pytest.approx(math.hypot(0.15, 0.05), abs=1e-6)
        assert p["pose_lag_s"] == pytest.approx(0.3, abs=1e-6)
        assert p["delay_s"] == pytest.approx(0.2, abs=1e-6)
        assert p["pair_gap_s"] == pytest.approx(0.02, abs=1e-6)
        assert p["height_m"] == pytest.approx(0.0, abs=1e-6)


def test_a_pose_on_time_has_no_timing_part():
    rows = [picture(15.0 + i, lag_s=0.0, delay_s=0.5) for i in range(5)]
    pictures, _ = timing.analyse(rows, truth_rows())
    assert all(p["timing_m"] < 1e-6 and p["total_m"] < 1e-6 for p in pictures)


def test_height_and_tilt_are_compared_at_the_picture():
    rows = [picture(20.0, lag_s=0.0, delay_s=0.1, dz=0.12, dpitch=math.radians(2.0))]
    (p,), _ = timing.analyse(rows, truth_rows())
    assert p["height_m"] == pytest.approx(0.12, abs=1e-6)
    assert p["tilt_deg"] == pytest.approx(2.0, abs=1e-6)


def test_a_moment_without_truth_near_it_is_not_scored():
    truth = [r for r in truth_rows() if not 19.0 < r[0] < 21.0]     # a 2 s gap
    rows = [picture(20.0, 0.0, 0.1), picture(25.0, 0.0, 0.1), picture(50.0, 0.0, 0.1)]
    pictures, _ = timing.analyse(rows, truth)
    assert [p["colour_sim"] for p in pictures] == [25.0]


def test_the_heading_is_interpolated_across_half_a_turn():
    truth = [(0.0, 0, 0, 0, math.radians(179.0), 0, 0),
             (0.4, 0, 0, 0, math.radians(-179.0), 0, 0)]
    _, _, _, yaw, _, _ = timing.truth_at(truth, 0.2)
    assert abs(abs(math.degrees(yaw)) - 180.0) < 1e-6


def test_the_report_says_the_timing_part_against_the_target():
    rows = [picture(15.0 + i, lag_s=0.4, delay_s=0.2) for i in range(5)]
    pictures, rtf = timing.analyse(rows, truth_rows())
    text = "\n".join(timing.report(pictures, rtf, len(rows)))
    assert "5 of 5 pictures scored" in text
    assert "TIMING" in text and "median 0.20 m" in text
    assert "200%" in text                          # 0.20 m against the 0.10 m median target


def test_main_reads_a_run_folder(tmp_path):
    with open(tmp_path / "drone_truth_sim.csv", "w") as f:
        f.write("sim_t,x,y,z,yaw,roll,pitch\n")
        for r in truth_rows():
            f.write(",".join(f"{v:.4f}" for v in r) + "\n")
    with open(tmp_path / "picture_timing.csv", "w") as f:
        keys = ["wall", "sim", "colour_sim", "depth_sim", "pose_wall", "x", "y", "yaw", "z",
                "roll", "pitch", "px4_wall"]
        f.write(",".join(keys) + "\n")
        for i in range(4):
            row = picture(15.0 + i, 0.2, 0.1)
            f.write(",".join(f"{row[k]:.4f}" for k in keys) + "\n")
    assert timing.main([str(tmp_path)]) == 0
    text = (tmp_path / "survey" / "timing.txt").read_text()
    assert "4 of 4 pictures scored" in text
    assert (tmp_path / "survey" / "timing_pictures.csv").exists()


def test_main_says_what_is_missing(tmp_path, capsys):
    assert timing.main([str(tmp_path)]) == 2
    assert "picture_timing.csv is missing" in capsys.readouterr().err


def test_one_clock_is_named_after_step_4():
    # since step 4 the nodes run on Gazebo's time: the "wall" columns are Gazebo's time too
    rows = [{"wall": t, "sim": t} for t in (10.0, 20.0, 30.0)]
    assert timing.one_clock(rows)
    assert not timing.one_clock([{"wall": 1.79e9 + t, "sim": t} for t in (10.0, 20.0)])
    assert "one clock" in timing.report([], 1.0, 0, True)[0]
    assert "x this computer's clock" in timing.report([], 1.0, 0, False)[0]
