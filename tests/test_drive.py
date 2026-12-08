"""The rover's driving logic (survey_patrol/drive.py), without ROS.
These prove the logic does what was meant; only a real run proves that the rover drives."""
import math

import pytest

from survey_patrol import drive, flight
from survey_patrol.drive import STOP_SPEED, Driver, rover_vector, wheel_twist

R = drive.WHEEL_RADIUS_M


def wheels(left, right):
    """Joint turn rates for a left and a right wheel speed (m/s), with the r1_rover's signs."""
    return {"motor_0": left / R, "motor_1": left / R, "motor_2": -right / R,
            "motor_3": -right / R}


def test_wheel_twist_forward_and_turn():
    vx, wz = wheel_twist(wheels(0.5, 0.5))
    assert math.isclose(vx, 0.5) and math.isclose(wz, 0.0, abs_tol=1e-12)
    vx, wz = wheel_twist(wheels(-0.2, 0.2))           # left back, right forward: turn left
    assert math.isclose(vx, 0.0, abs_tol=1e-12)
    assert math.isclose(wz, 0.4 / drive.WHEEL_TRACK_M)


def test_wheel_twist_needs_all_four_finite_wheels():
    w = wheels(0.1, 0.1)
    del w["motor_3"]
    assert wheel_twist(w) is None
    assert wheel_twist({**wheels(0.1, 0.1), "motor_0": float("nan")}) is None


def test_rover_vector_points_along_the_heading():
    east, north = rover_vector(2.0, math.pi / 2)
    assert math.isclose(east, 0.0, abs_tol=1e-12) and math.isclose(north, 2.0)


def test_mask_keeps_only_the_horizontal_velocity():
    for bit in (flight.IGNORE_VX, flight.IGNORE_VY):
        assert not drive.MASK_ROVER_VELOCITY & bit
    for bit in (flight.IGNORE_PX, flight.IGNORE_PY, flight.IGNORE_PZ, flight.IGNORE_VZ,
                flight.IGNORE_YAW, flight.IGNORE_YAW_RATE):
        assert drive.MASK_ROVER_VELOCITY & bit


def ready_driver(t=0.0, yaw=0.0):
    """A driver that reached `ready`: PX4 uses the map, then is armed in OFFBOARD."""
    d = Driver()
    d.pose(yaw)
    assert d.tick(t) == (None, None)                 # no map position yet: nothing sent
    d.uses_map(True)
    setpoint, action = d.tick(t)
    assert d.state == "engaging" and action is None and setpoint is not None
    _, action = d.tick(t + 1.0)                      # setpoints flowed for 1 s: engage
    assert action == "engage"
    _, action = d.tick(t + 2.0)
    assert action is None                            # the retry waits 5 s
    d.px4_state(True, "OFFBOARD")
    d.tick(t + 2.1)
    assert d.state == "ready"
    d.take_lines()
    return d


def test_engaging_retries_every_5_s():
    d = Driver()
    d.pose(0.0)
    d.uses_map(True)
    d.tick(0.0)
    assert d.tick(1.0)[1] == "engage"
    assert d.tick(5.9)[1] is None
    assert d.tick(6.0)[1] == "engage"


def test_standing_still_is_a_tiny_vector_toward_the_kept_heading():
    d = ready_driver(yaw=1.0)
    east, north = d.tick(3.0)[0]
    assert math.isclose(math.hypot(east, north), STOP_SPEED)
    assert math.isclose(math.atan2(north, east), 1.0)
    d.pose(1.2)                                      # PX4's heading drifts: keep the first one
    east, north = d.tick(3.1)[0]
    assert math.isclose(math.atan2(north, east), 1.0)


def test_a_command_becomes_speed_and_heading_offset():
    d = ready_driver(yaw=0.0)
    d.command(3.0, 0.4, 0.5)                          # 0.5 rad/s / RO_YAW_P 5 = 0.1 rad
    east, north = d.tick(3.0)[0]
    assert d.state == "driving"
    assert math.isclose(math.hypot(east, north), 0.4)
    assert math.isclose(math.atan2(north, east), 0.1)


def test_a_large_turn_is_clamped_to_15_degrees():
    d = ready_driver(yaw=0.0)
    d.command(3.0, 0.3, -5.0)
    east, north = d.tick(3.0)[0]
    assert math.isclose(math.atan2(north, east), -math.radians(15))


def test_turning_on_the_spot_still_gives_a_heading():
    d = ready_driver(yaw=0.0)
    d.command(3.0, 0.0, 0.5)
    east, north = d.tick(3.0)[0]
    assert math.isclose(math.hypot(east, north), STOP_SPEED)
    assert math.isclose(math.atan2(north, east), 0.1)


def test_reverse_is_never_driven_and_told_once():
    d = ready_driver(yaw=0.0)
    d.command(3.0, -0.3, 0.0)
    east, north = d.tick(3.0)[0]
    assert math.hypot(east, north) <= STOP_SPEED + 1e-12
    d.command(3.05, -0.3, 0.0)
    d.tick(3.05)
    assert sum("backwards" in line for line in d.take_lines()) == 1


def test_an_old_command_stops_the_rover():
    d = ready_driver(yaw=0.0)
    d.command(3.0, 0.5, 0.0)
    d.tick(3.0)
    assert d.state == "driving"
    east, north = d.tick(3.6)[0]                     # no command for more than 0.5 s
    assert d.state == "ready"
    assert math.isclose(math.hypot(east, north), STOP_SPEED)


def test_losing_the_map_position_stops_the_rover():
    d = ready_driver(yaw=0.0)
    d.uses_map(False)
    d.command(3.0, 0.5, 0.0)
    east, north = d.tick(3.0)[0]
    assert math.isclose(math.hypot(east, north), STOP_SPEED)
    assert any("no longer follows" in line for line in d.take_lines())


def test_a_disarm_arms_again():
    d = ready_driver()
    d.px4_state(False, "OFFBOARD")
    setpoint, action = d.tick(10.0)
    assert d.state == "engaging" and setpoint is not None and action is None
    assert d.tick(11.0)[1] == "engage"


def test_another_mode_while_armed_hands_over_to_px4():
    d = ready_driver()
    d.px4_state(True, "MANUAL")
    assert d.tick(10.0) == (None, None)
    assert d.state == "px4_control"
    assert d.tick(11.0) == (None, None)               # stays quiet while armed
    d.px4_state(False, "MANUAL")
    d.tick(12.0)
    assert d.state == "engaging"


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_bad_commands_are_ignored(bad):
    d = ready_driver()
    d.command(3.0, bad, 0.0)
    d.tick(3.0)
    assert d.state == "ready"


def test_wheels_still_only_when_each_wheel_stands_still():
    from survey_patrol.drive import wheels_still
    assert wheels_still(wheels(0.0, 0.0))
    assert wheels_still(wheels(0.001, -0.002))          # 3 mm/s or less: noise
    assert not wheels_still(wheels(0.3, 0.3))
    # a turn on the spot: the mean speed is 0, but every wheel turns
    assert wheel_twist(wheels(-0.5, 0.5))[0] == 0.0 and not wheels_still(wheels(-0.5, 0.5))
    assert not wheels_still({"motor_0": 0.0})                       # a wheel missing
    assert not wheels_still({**wheels(0.0, 0.0), "motor_3": float("nan")})
