"""The rover's base, without ROS: tested without ROS (tests/test_drive.py).
The ROS nodes wheel_odometry.py and rover_pilot.py only move messages in and out of this module.

* wheel_twist(): the driven wheels' turn rates -> the rover's speed and turn rate (wheel odometry)
* wheels_still(): whether the rover stands still (all driven wheels still)
* base_command(): Nav2's speed command -> the speeds the base drives, within the rover's limits,
  and a stop when the commands stop coming

The rover has no PX4 (step U): its base (Gazebo's DiffDrive in the simulation, the Waveshare
ESP32 board and its driver on the real rover) takes speeds on /rover/base/cmd_vel and gives the
wheels' turn rates on /rover/joint_states. The joint names are the model's
(models/ugv_rover/model.sdf.in), and the real base driver must use the same names
(hardware.yaml rover.base.driver). A positive turn rate drives forward, on both sides.
"""

import math

# the four driven wheels (the UGV Rover's middle wheels turn freely)
LEFT_JOINTS = ("wheel_left_front", "wheel_left_rear")
RIGHT_JOINTS = ("wheel_right_front", "wheel_right_rear")
# the base stops when no command came for this long: Nav2 stopped, or the link to it broke
COMMAND_TIMEOUT_S = 0.5


def wheel_twist(velocities, radius, track, left=LEFT_JOINTS, right=RIGHT_JOINTS):
    """(speed m/s forward, turn rate rad/s counter-clockwise) from the wheel joints' turn rates
    ({joint name: rad/s}), or None when a wheel is missing. The turn rate of a rover that turns by
    skidding is not exact: robot_localization takes the turn rate from the IMU."""
    try:
        vl = radius * sum(velocities[j] for j in left) / len(left)
        vr = radius * sum(velocities[j] for j in right) / len(right)
    except KeyError:
        return None
    if not all(math.isfinite(v) for v in (vl, vr)):
        return None
    return (vl + vr) / 2.0, (vr - vl) / track


# a wheel turning slower than this stands still: 0.05 rad/s is 2 mm/s at a 0.04 m tyre
STILL_RAD_S = 0.05


def wheels_still(velocities, joints=LEFT_JOINTS + RIGHT_JOINTS, still_rad_s=STILL_RAD_S):
    """True when all driven wheels stand still ({joint name: rad/s}); False when one turns or is
    missing. A skid-steered rover cannot move with its driven wheels still. In a turn on the spot
    the wheels turn in opposite directions (their mean is about 0, but each one turns), so a mean
    speed of 0 is not "still"."""
    try:
        rates = [velocities[j] for j in joints]
    except KeyError:
        return False
    return all(math.isfinite(r) and abs(r) < still_rad_s for r in rates)


def base_command(command, age_s, speed_max, turn_max, timeout_s=COMMAND_TIMEOUT_S):
    """(speed m/s, turn rate rad/s) for the base: Nav2's last command (vx, wz), cut to the
    rover's limits (hardware.yaml rover.limits); (0, 0) when there is none, when it is older than
    timeout_s, or when it is not a number."""
    if command is None or age_s is None or age_s > timeout_s:
        return 0.0, 0.0
    vx, wz = (float(v) for v in command)
    if not (math.isfinite(vx) and math.isfinite(wz)):
        return 0.0, 0.0
    return max(-speed_max, min(speed_max, vx)), max(-turn_max, min(turn_max, wz))
