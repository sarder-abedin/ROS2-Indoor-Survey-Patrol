"""The rover's base logic (survey_patrol/drive.py), without ROS.
These prove the logic does what was meant; only a real run proves that the rover drives."""
import math

import pytest

from survey_patrol import hardware
from survey_patrol.drive import base_command, wheel_twist, wheels_still

R, TRACK = 0.04, 0.2


def wheels(left, right):
    """Joint turn rates for a left and a right wheel speed (m/s): + is forward on both sides."""
    return {"wheel_left_front": left / R, "wheel_left_rear": left / R,
            "wheel_right_front": right / R, "wheel_right_rear": right / R}


def test_wheel_twist_forward_and_turn():
    vx, wz = wheel_twist(wheels(0.5, 0.5), R, TRACK)
    assert math.isclose(vx, 0.5) and math.isclose(wz, 0.0, abs_tol=1e-12)
    vx, wz = wheel_twist(wheels(-0.2, 0.2), R, TRACK)    # left back, right forward: turn left
    assert math.isclose(vx, 0.0, abs_tol=1e-12)
    assert math.isclose(wz, 0.4 / TRACK)


def test_wheel_twist_needs_every_driven_wheel_finite():
    w = wheels(0.1, 0.1)
    del w["wheel_right_rear"]
    assert wheel_twist(w, R, TRACK) is None
    assert wheel_twist({**wheels(0.1, 0.1), "wheel_left_front": float("nan")}, R, TRACK) is None
    # the free middle wheels are not needed
    assert wheel_twist(wheels(0.1, 0.1), R, TRACK) is not None


def test_wheels_still_only_when_each_wheel_stands_still():
    assert wheels_still(wheels(0.0, 0.0))
    assert wheels_still(wheels(0.001, -0.001))          # 1 mm/s: noise
    assert not wheels_still(wheels(0.3, 0.3))
    # a turn on the spot: the mean speed is 0, but every wheel turns
    assert wheel_twist(wheels(-0.5, 0.5), R, TRACK)[0] == 0.0
    assert not wheels_still(wheels(-0.5, 0.5))
    assert not wheels_still({"wheel_left_front": 0.0})                 # a wheel missing
    assert not wheels_still({**wheels(0.0, 0.0), "wheel_right_rear": float("nan")})


def test_a_fresh_command_is_driven_within_the_limits():
    assert base_command((0.3, 0.2), 0.1, 0.5, 1.0) == (0.3, 0.2)
    assert base_command((0.9, -2.0), 0.1, 0.5, 1.0) == (0.5, -1.0)
    assert base_command((-0.9, 0.0), 0.1, 0.5, 1.0) == (-0.5, 0.0)    # the base can reverse


@pytest.mark.parametrize("command, age", [(None, None), ((0.3, 0.0), 0.6),
                                          ((float("nan"), 0.0), 0.0),
                                          ((0.3, float("inf")), 0.0)])
def test_no_old_or_bad_command_is_driven(command, age):
    # Nav2 stopped sending, or the link to it broke: the rover stands
    assert base_command(command, age, 0.5, 1.0) == (0.0, 0.0)


def test_the_models_joints_are_the_ones_the_odometry_reads():
    # the wheel names are an interface: Gazebo's model, the wheel odometry and the real driver
    from survey_patrol.drive import LEFT_JOINTS, RIGHT_JOINTS
    text = hardware.rover_sdf(hardware.load(), "${wheels}")
    for joint in LEFT_JOINTS + RIGHT_JOINTS:
        assert f'<joint name="{joint}" type="revolute">' in text
