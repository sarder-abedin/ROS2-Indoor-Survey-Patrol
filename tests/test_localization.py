"""Step L: the rover says sure, unsure or lost (survey_patrol/localization.py)."""

import math
import os

import numpy as np

from survey_patrol import hardware
from survey_patrol import localization as L

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RES = 0.05


BORDER = 1.0     # unknown map around the room, as a map from a survey has


def room():
    """A 10 x 6 m room (walls one cell thick, the room's corner at (0, 0)) in a map with BORDER
    around it: (OccupancyGrid data, width, height); the map's origin is (-BORDER, -BORDER)."""
    b = int(BORDER / RES)
    w, h = 200 + 2 * b, 120 + 2 * b
    grid = np.full((h, w), -1, dtype=np.int16)
    grid[b:b + 120, b:b + 200] = 0
    grid[b, b:b + 200] = grid[b + 119, b:b + 200] = 100
    grid[b:b + 120, b] = grid[b:b + 120, b + 199] = 100
    return grid.ravel().tolist(), w, h


def scan_from(x, y, yaw, beams=450):
    """A perfect scan of room() from (x, y, yaw), as LaserScan fields."""
    angles = -math.pi + 2 * math.pi * np.arange(beams) / beams
    ranges = []
    for a in angles:
        c, s = math.cos(a + yaw), math.sin(a + yaw)
        tx = (RES / 2 - x) / c if c < 0 else (10 - RES / 2 - x) / c if c else math.inf
        ty = (RES / 2 - y) / s if s < 0 else (6 - RES / 2 - y) / s if s else math.inf
        hits = [t for t in (tx, ty) if t > 0]
        ranges.append(min(hits))
    return ranges, -math.pi, 2 * math.pi / beams


def lim():
    return L.limits(hardware.load(), RES)


def share_at(true_pose, believed_pose):
    cells, w, h = room()
    near = L.near_walls(cells, w, h, RES, lim()["near_m"])
    ranges, a0, da = scan_from(*true_pose)
    points = L.scan_in_map(ranges, a0, da, 0.05, 12.0, believed_pose)
    return L.share_on_walls(points, near, (-BORDER, -BORDER), RES), len(points)


def test_the_limits_come_from_the_hardware_file():
    hw = hardware.load()
    rover = hw["rover"]
    got = L.limits(hw, RES)
    assert math.isclose(got["near_m"], 3 * rover["lidar_2d"]["noise"] + RES
                        + rover["body"]["keep_away"])
    assert got["spread_sure_m"] == rover["body"]["keep_away"]
    assert got["min_points"] == rover["lidar_2d"]["samples"] // 10


def test_a_right_pose_puts_the_scan_on_the_walls():
    share, n = share_at((3.0, 2.0, 0.3), (3.0, 2.0, 0.3))
    assert n == 450 and share > 0.95
    assert L.judge(share, n, 0.05, lim())[0] == L.SURE


def test_a_wrong_pose_puts_the_scan_beside_the_walls():
    # kidnapped: the rover was carried 1 m and turned; AMCL still believes the old pose
    share, n = share_at((4.0, 3.0, 0.8), (3.0, 2.0, 0.3))
    assert share < lim()["share_lost"]
    assert L.judge(share, n, 0.05, lim())[0] == L.LOST


def test_an_error_within_keep_away_is_sure_and_a_larger_one_is_not():
    # keep_away (0.20 m): the room Nav2 keeps beyond the footprint
    share, n = share_at((3.15, 2.15, 0.3), (3.0, 2.0, 0.3))
    assert L.judge(share, n, 0.05, lim())[0] == L.SURE
    share, n = share_at((3.5, 2.5, 0.3), (3.0, 2.0, 0.3))
    assert L.judge(share, n, 0.05, lim())[0] != L.SURE


def test_a_blocked_lidar_is_lost_and_a_wide_spread_is_unsure():
    assert L.judge(0.0, 0, 0.05, lim())[0] == L.LOST
    assert L.judge(0.9, 400, lim()["spread_sure_m"] + 0.01, lim())[0] == L.UNSURE
    assert L.judge(0.9, 400, None, lim())[0] == L.UNSURE


def test_the_spread_is_two_sigma_of_the_larger_axis():
    cov = [0.0] * 36
    cov[0], cov[7] = 0.04, 0.01            # sigma 0.2 m along x, 0.1 m along y
    assert math.isclose(L.spread_m(cov), 0.4)


def test_the_state_changes_only_when_it_holds():
    hold = L.Hold(hold_s=1.0, back_s=2.0, state=L.SURE)
    assert not hold.update(0.0, L.LOST)
    assert not hold.update(0.5, L.UNSURE)              # still worse than sure: the clock runs
    assert hold.update(1.0, L.LOST) and hold.state == L.LOST
    assert not hold.update(1.5, L.SURE)
    assert not hold.update(2.0, L.LOST)                # one bad scan starts the wait again
    assert not hold.update(2.5, L.SURE)
    assert not hold.update(4.0, L.SURE)
    assert hold.update(4.5, L.SURE) and hold.state == L.SURE


def test_the_rover_stops_while_lost_and_takes_goals_only_when_sure():
    read = lambda *p: open(os.path.join(REPO, *p)).read()      # noqa: E731
    launch = read("src", "survey_patrol_bringup", "launch", "rover_localization.launch.py")
    assert 'executable="localization_check"' in launch
    pilot = read("src", "survey_patrol", "survey_patrol", "rover_pilot.py")
    assert "if self.odometry and not self.lost:" in pilot
    dispatcher = read("src", "survey_patrol", "survey_patrol", "dispatcher.py")
    assert dispatcher.count("self.require_sure()") == 2      # each goal, each close-up
    setup = read("src", "survey_patrol", "setup.py")
    assert "localization_check = survey_patrol.localization_check:main" in setup
