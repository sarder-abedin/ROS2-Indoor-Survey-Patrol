"""Step L: the rover says sure, unsure or lost (survey_patrol/localization.py)."""

import math
import os

import numpy as np

from survey_patrol import hardware
from survey_patrol import localization as L

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RES = 0.05


BORDER = 1.0     # unknown map around the room, as a map from a survey has
ROOM = (10.0, 6.0)          # a room: walls in every direction
AISLE = (40.0, 2.4)         # an aisle much longer than the lidar's reach: walls only along it


def room(size=ROOM):
    """A room of size (x, y) m (walls one cell thick, its corner at (0, 0)) in a map with
    BORDER around it: (OccupancyGrid data, width, height); the map's origin is (-BORDER,
    -BORDER)."""
    b = int(BORDER / RES)
    cw, ch = int(round(size[0] / RES)), int(round(size[1] / RES))
    w, h = cw + 2 * b, ch + 2 * b
    grid = np.full((h, w), -1, dtype=np.int16)
    grid[b:b + ch, b:b + cw] = 0
    grid[b, b:b + cw] = grid[b + ch - 1, b:b + cw] = 100
    grid[b:b + ch, b] = grid[b:b + ch, b + cw - 1] = 100
    return grid.ravel().tolist(), w, h


def scan_from(x, y, yaw, size=ROOM, beams=450, reach=12.0):
    """A perfect scan of room(size) from (x, y, yaw), as LaserScan fields (inf past reach)."""
    angles = -math.pi + 2 * math.pi * np.arange(beams) / beams
    ranges = []
    for a in angles:
        c, s = math.cos(a + yaw), math.sin(a + yaw)
        tx = (RES / 2 - x) / c if c < 0 else (size[0] - RES / 2 - x) / c if c else math.inf
        ty = (RES / 2 - y) / s if s < 0 else (size[1] - RES / 2 - y) / s if s else math.inf
        t = min(v for v in (tx, ty) if v > 0)
        ranges.append(t if t <= reach else math.inf)
    return ranges, -math.pi, 2 * math.pi / beams


def lim():
    return L.limits(hardware.load(), RES)


def look(true_pose, believed_pose, size=ROOM, spread=0.05):
    """The state of one scan taken at true_pose, placed at believed_pose (AMCL's)."""
    cells, w, h = room(size)
    li = lim()
    near = L.near_walls(cells, w, h, RES, li["near_m"])
    tight = L.near_walls(cells, w, h, RES, li["tight_m"])
    ranges, a0, da = scan_from(*true_pose, size=size)
    points = L.scan_in_map(ranges, a0, da, 0.05, 12.0, believed_pose, li["body"])
    share = L.share_on_walls(points, near, (-BORDER, -BORDER), RES)
    pins = L.pinning(points, tight, (-BORDER, -BORDER), RES, li["tight_m"], li["keep_away_m"],
                     li["min_points"])
    turn = L.best_turn(points, believed_pose[:2], near, (-BORDER, -BORDER), RES)
    return L.judge(share, len(points), spread, pins, li, turn), share, pins


def test_the_limits_come_from_the_hardware_file():
    hw = hardware.load()
    rover = hw["rover"]
    got = L.limits(hw, RES)
    noise = 3 * rover["lidar_2d"]["noise"] + RES
    assert math.isclose(got["near_m"], noise + rover["body"]["keep_away"])
    assert math.isclose(got["tight_m"], noise + rover["limits"]["speed"]
                        / rover["lidar_2d"]["rate"])
    assert got["keep_away_m"] == rover["body"]["keep_away"]
    assert got["min_points"] == rover["lidar_2d"]["samples"] // 10


def test_in_a_room_the_scan_fixes_the_place_whatever_amcl_spread():
    (state, _), share, pins = look((3.0, 2.0, 0.3), (3.0, 2.0, 0.3), spread=1.2)
    assert share > 0.95 and all(fixed for _, fixed, _ in pins)
    assert state == L.SURE


def test_the_scan_measures_how_far_amcl_is_off():
    (state, _), _, pins = look((3.15, 2.1, 0.3), (3.0, 2.0, 0.3))
    assert state == L.SURE                                   # within keep_away (0.20 m)
    along_x = next(o for a, fixed, o in pins if a == 0.0)
    assert abs(along_x - 0.15) <= RES
    (state, why), _, _ = look((3.35, 2.0, 0.3), (3.0, 2.0, 0.3))
    assert state == L.UNSURE and "fits best" in why


def test_in_a_long_aisle_the_scan_cannot_fix_the_place_along_it():
    # seen from its middle, the aisle's ends are past the lidar's reach: AMCL's spread decides
    (state, why), share, pins = look((20.0, 1.2, 0.0), (20.0, 1.2, 0.0), size=AISLE, spread=1.2)
    assert share > 0.95
    loose = [a for a, fixed, _ in pins if not fixed]
    assert 0.0 in loose and 90.0 not in loose
    assert state == L.UNSURE and "cannot fix" in why
    (state, _), _, _ = look((20.0, 1.2, 0.0), (20.0, 1.2, 0.0), size=AISLE, spread=0.1)
    assert state == L.SURE
    # an error across the aisle is still seen
    (state, _), _, _ = look((20.0, 1.2, 0.0), (20.0, 1.5, 0.0), size=AISLE, spread=0.1)
    assert state != L.SURE


def test_a_wrong_pose_puts_the_scan_beside_the_walls():
    # kidnapped: the rover was carried 1 m and turned; AMCL still believes the old pose
    (state, _), share, _ = look((4.0, 3.0, 0.8), (3.0, 2.0, 0.3))
    assert share < lim()["share_lost"] and state == L.LOST


def test_a_rover_turned_by_hand_is_lost():
    """Run 2026-12-18: turned 90 deg while driving, AMCL kept its heading; part of the scan
    still fell on walls, so the share alone said only unsure."""
    (state, why), share, _ = look((3.0, 2.0, 0.3 + math.pi / 2), (3.0, 2.0, 0.3))
    assert state == L.LOST and "heading is wrong" in why
    # a small heading error is not called wrong by the turn test
    cells, w, h = room()
    near = L.near_walls(cells, w, h, RES, lim()["near_m"])
    ranges, a0, da = scan_from(3.0, 2.0, 0.3)
    pts = L.scan_in_map(ranges, a0, da, 0.05, 12.0, (3.0, 2.0, 0.3))
    deg, turned = L.best_turn(pts, (3.0, 2.0), near, (-BORDER, -BORDER), RES)
    assert abs(deg) >= L.TURN_MIN_DEG and turned < 1.0 - lim()["turn_margin"]


def test_a_scan_that_fits_as_well_turned_is_not_called_wrong():
    # a long aisle seen from its middle fits the same turned 180 deg: nothing is clearly better
    (state, why), _, _ = look((20.0, 1.2, 0.0), (20.0, 1.2, 0.0), size=AISLE, spread=0.1)
    assert state == L.SURE and "heading" not in why


def test_a_blocked_lidar_is_lost():
    assert L.judge(0.0, 0, 0.05, [], lim())[0] == L.LOST


def test_a_covered_lidar_is_lost_even_where_its_points_look_like_a_wall():
    """Run 20261218_101632: a box 6 cm round the lidar; AMCL, forced to update on it, moved its
    pose 0.7 m to a wall, and there the box's points were on the wall: "sure" for 55 s."""
    cells, w, h = room()
    li = lim()
    near = L.near_walls(cells, w, h, RES, li["near_m"])
    ranges, a0, da = [0.06] * 450, -math.pi, 2 * math.pi / 450
    at_wall = (0.1, 3.0, 0.0)                                # AMCL's wrong pose, by a wall
    seen = L.scan_in_map(ranges, a0, da, 0.03, 12.0, at_wall)
    assert L.share_on_walls(seen, near, (-BORDER, -BORDER), RES) == 1.0   # it looks fine
    points = L.scan_in_map(ranges, a0, da, 0.03, 12.0, at_wall, li["body"])
    assert len(points) == 0                                  # all on the rover's footprint
    state, why = L.judge(0.0, len(points), 0.05, [], li)
    assert state == L.LOST and "beyond the rover's footprint" in why


def test_the_footprint_left_out_comes_from_the_hardware_file():
    hw = hardware.load()
    mx, my, _, fx, fy = hardware.lidar_body(hw)
    assert [fx, fy] == hardware.footprint(hw)[0]
    assert hardware.lidar_min_range(hw) == round(min(fx - abs(mx), fy - abs(my)), 3) > 0
    # a point just outside the footprint is kept: a wall can be there
    pts = L.scan_in_map([fx + 0.02], 0.0, 0.0, 0.03, 12.0, (-mx, -my, 0.0), lim()["body"])
    assert len(pts) == 1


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


def test_the_rover_stops_while_lost_and_takes_close_ups_only_when_sure():
    read = lambda *p: open(os.path.join(REPO, *p)).read()      # noqa: E731
    launch = read("src", "survey_patrol_bringup", "launch", "rover_localization.launch.py")
    assert 'executable="localization_check"' in launch
    assert '"laser_min_range": hardware.lidar_min_range(' in launch     # AMCL leaves it out too
    check = read("src", "survey_patrol", "survey_patrol", "localization_check.py")
    assert "self.hold.state == L.UNSURE" in check          # AMCL is not pushed while lost
    assert 'self.lim["body"]' in check
    pilot = read("src", "survey_patrol", "survey_patrol", "rover_pilot.py")
    assert "if self.odometry and not self.lost:" in pilot
    dispatcher = read("src", "survey_patrol", "survey_patrol", "dispatcher.py")
    assert "if reached and not self.sure_here():" in dispatcher    # each close-up
    assert dispatcher.count("self.not_lost()") >= 2                # each goal, each escape
    assert 'done.done() or self.located == "lost"' in dispatcher    # lost while driving
    setup = read("src", "survey_patrol", "setup.py")
    assert "localization_check = survey_patrol.localization_check:main" in setup
