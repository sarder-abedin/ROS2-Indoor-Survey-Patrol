"""The drone's flight logic (survey_patrol/flight.py) and the scenario's map lines, without ROS.
These prove the logic does what was meant; only a real run proves that the drone flies."""
import math

import pytest
from types import SimpleNamespace

from survey_patrol import flight
from survey_patrol.flight import Agreement, Pilot, PoseHistory, body_to_local, known_area_m2, yaw_of
from survey_patrol.readiness import MapGrowth


def quat(yaw):
    return SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def test_yaw_and_body_velocity():
    assert math.isclose(yaw_of(quat(1.0)), 1.0)
    east, north = body_to_local(1.0, 0.0, math.pi / 2)     # forward while facing north
    assert math.isclose(east, 0.0, abs_tol=1e-9) and math.isclose(north, 1.0)
    east, north = body_to_local(0.0, 1.0, 0.0)             # left while facing east
    assert math.isclose(east, 0.0, abs_tol=1e-9) and math.isclose(north, 1.0)


def test_masks_keep_exactly_the_fields_used():
    used_velocity = {flight.IGNORE_PZ, flight.IGNORE_VX, flight.IGNORE_VY,
                     flight.IGNORE_YAW_RATE}
    for bit in used_velocity:
        assert not flight.MASK_VELOCITY & bit
    assert flight.MASK_VELOCITY & flight.IGNORE_YAW and flight.MASK_VELOCITY & flight.IGNORE_PX
    for bit in (flight.IGNORE_PX, flight.IGNORE_PY, flight.IGNORE_PZ, flight.IGNORE_YAW):
        assert not flight.MASK_HOLD & bit
    assert flight.MASK_HOLD & flight.IGNORE_VX and flight.MASK_HOLD & flight.IGNORE_YAW_RATE


def test_agreement_needs_closeness_for_the_hold_time():
    a = Agreement(distance_m=0.3, yaw_rad=math.radians(10), hold_s=2.0)
    a.update(0.0, (0.1, 0.0, 0.0), (0.0, 0.0, 0.05))
    assert not a.agrees(1.0)
    a.update(2.1, (0.1, 0.0, 0.0), (0.0, 0.0, 0.05))
    assert a.agrees(2.1)
    a.update(2.2, (1.0, 0.0, 0.0), (0.0, 0.0, 0.0))        # PX4 jumped away
    assert not a.agrees(5.0)
    a.update(6.0, (0.0, 0.0, math.pi - 0.01), (0.0, 0.0, -math.pi + 0.01))   # wraps: close
    assert a.since == 6.0


def test_agreement_once_agreed_allows_the_lag_of_a_turn():
    a = Agreement(distance_m=0.3, yaw_rad=math.radians(10), hold_s=2.0,
                  keep_distance_m=0.6, keep_yaw_rad=math.radians(30))
    a.update(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert not a.agrees(1.0)
    a.update(1.0, (0.0, 0.0, math.radians(12)), (0.0, 0.0, 0.0))   # not agreed yet: too far
    assert a.since is None
    a.update(2.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    a.update(4.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert a.agrees(4.0)
    a.update(4.1, (0.10, 0.0, math.radians(-86)), (0.0, 0.0, math.radians(-74)))  # a turn
    assert a.agrees(4.1)
    a.update(4.2, (0.0, 0.0, math.radians(40)), (0.0, 0.0, 0.0))   # PX4 lost it
    assert not a.agrees(4.2)
    a.update(4.3, (0.7, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert not a.agrees(10.0)


def flown_pilot(**kw):
    """A pilot that has taken off and reached its height."""
    p = Pilot(height_m=2.0, **kw)
    p.pose(1.0, 2.0, 0.0, 0.0)
    p.uses_slam(True)
    p.tick(0.0)                                  # ready, and auto take-off
    assert p.state == "taking_off"
    _sp, action = p.tick(1.0)
    assert action == "engage"
    p.px4_state(True, "OFFBOARD")
    p.pose(1.0, 2.0, 1.9, 0.0)
    p.tick(1.1)
    assert p.state == "flying"
    return p


def test_waits_for_slam_then_takes_off_once():
    p = Pilot(height_m=2.0)
    p.pose(1.0, 2.0, 0.0, 0.3)
    assert p.tick(0.0) == (None, None) and p.state == "waiting"
    ok, why = p.takeoff(0.0)
    assert not ok and "SLAM" in why
    p.uses_slam(True)
    sp, action = p.tick(0.5)
    assert p.state == "taking_off"
    assert sp == ("hold", 1.0, 2.0, 2.0, 0.3)    # streams before asking for OFFBOARD
    assert action is None
    assert p.tick(1.6)[1] == "engage"
    assert p.tick(1.7)[1] is None                # not again at once
    assert p.tick(6.7)[1] == "engage"            # again after engage_retry_s


def test_auto_takeoff_waits_for_a_pose():
    p = Pilot(height_m=2.0)
    p.uses_slam(True)
    p.tick(0.0)
    assert p.state == "ready"                    # no pose from PX4 yet: not lost, just later
    p.pose(0.0, 0.0, 0.0, 0.0)
    p.tick(0.1)
    assert p.state == "taking_off"


def test_flies_nav2_commands_and_holds_when_they_stop():
    p = flown_pilot()
    p.pose(1.0, 2.0, 2.0, math.pi / 2)
    p.command(2.0, 0.5, 0.0, 0.2)
    sp, _ = p.tick(2.1)
    assert sp[0] == "velocity"
    assert math.isclose(sp[1], 0.0, abs_tol=1e-9) and math.isclose(sp[2], 0.5)
    assert sp[3] == 2.0 and sp[4] == 0.2
    p.pose(1.0, 3.0, 2.0, math.pi / 2)
    sp, _ = p.tick(3.0)                          # command too old: hold where it is
    assert sp == ("hold", 1.0, 3.0, 2.0, math.pi / 2)


def test_land_and_px4_taking_over():
    p = flown_pilot()
    ok, _ = p.land()
    assert ok and p.state == "landing"
    assert p.tick(2.0) == (None, "land")
    assert p.tick(2.1) == (None, None)           # not every tick
    p.px4_state(True, "AUTO.LAND")
    assert p.tick(5.0) == (None, None)
    p.px4_state(False, "AUTO.LAND")
    p.tick(6.0)
    assert p.state == "landed"
    p.tick(7.0)                                  # auto take-off happens once only
    assert p.state == "landed"

    q = flown_pilot()
    q.px4_state(True, "AUTO.LOITER")             # a failsafe or a person
    assert q.tick(2.0) == (None, None)
    assert q.state == "px4_control"


def test_known_area_and_map_lines():
    assert known_area_m2([-1, 0, 100, 50, -1], 0.5) == 0.75
    g = MapGrowth(step_m2=20, every_s=15)
    assert g.update(100.0, 0.0) == "map 100 m2 known (the first map)"
    assert g.update(150.0, 5.0) is None          # too soon
    assert g.update(150.0, 16.0) == "map 150 m2 known"
    assert g.update(160.0, 40.0) is None         # grew too little


def test_holds_then_lands_when_px4_stops_following_slam():
    """Nav2's commands are in the SLAM frame: while PX4 does not follow the SLAM pose they are not
    flown (the step-3 run of 2026-12-06 flew on, blind, into an obstacle)."""
    p = flown_pilot()
    p.pose(1.0, 2.0, 2.0, 0.0)
    p.uses_slam(False)
    assert any("holding here" in line for line in p.take_lines())
    p.command(2.0, 0.5, 0.0, 0.0)
    sp, action = p.tick(2.1)
    assert sp == ("hold", 1.0, 2.0, 2.0, 0.0) and action is None
    p.uses_slam(True)                            # back within the hold time: fly again
    assert any("again" in line for line in p.take_lines())
    p.command(3.0, 0.5, 0.0, 0.0)
    assert p.tick(3.1)[0][0] == "velocity"
    p.uses_slam(False)
    p.tick(4.0)
    p.command(13.0, 0.5, 0.0, 0.0)
    assert p.tick(13.9)[0][0] == "hold"          # 9.9 s: still holding
    assert p.tick(14.0) == (None, "land") and p.state == "landing"
    assert any("landing" in line for line in p.take_lines())


def test_pose_history_gives_the_pose_at_the_slam_moment():
    h = PoseHistory(keep_s=2.0, within_s=0.1)
    assert h.at(0.0) is None
    for i in range(30):                                  # 30 a second, moving 0.5 m/s
        h.add(i / 30, (0.5 * i / 30, 0.0, 0.0))
    assert h.at(0.5)[0] == pytest.approx(0.25, abs=0.01)  # not the newest pose (0.48 m)
    assert h.at(5.0) is None                             # nothing near that moment
    h.add(4.0, (2.0, 0.0, 0.0))
    assert h.at(0.5) is None                             # older than keep_s: gone
