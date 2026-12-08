"""The rover's driving logic (step 5), without ROS: tested without ROS (tests/test_drive.py).

The ROS nodes rover_pilot.py and wheel_odometry.py only move messages in and out of this module.

* wheel_twist(): the wheels' turn rates -> the rover's speed and turn rate (wheel odometry).
* Driver: Nav2's speed commands -> PX4 setpoints, with OFFBOARD and arming. A small state machine.

How PX4 drives the r1_rover in OFFBOARD (PX4 v1.17.0, rover_differential,
DifferentialOffboardMode.cpp): from a velocity setpoint it takes only the speed (the vector's
length, always forward) and the heading (the vector's direction). Its yaw controller then turns
the rover toward that heading at RO_YAW_P times the heading error (RoverControl::attitudeControl,
RO_YAW_P 5 in the 4009_gz_r1_rover airframe). So Nav2's (speed v, turn rate w) becomes the vector
"length v, direction heading + w / RO_YAW_P": PX4 then turns at w. A zero vector would mean "face
north" (atan2(0, 0) = 0), so a stop is a vector of length STOP_SPEED (1 mm/s) in the direction to
keep. The rover cannot drive backwards this way: Nav2 is set to never ask for it (vx_min 0).
"""

import math

from survey_patrol.flight import (IGNORE_AFX, IGNORE_AFY, IGNORE_AFZ, IGNORE_PX, IGNORE_PY,
                                  IGNORE_PZ, IGNORE_VZ, IGNORE_YAW, IGNORE_YAW_RATE)

# mavros_msgs/PositionTarget type_mask: horizontal velocity only (flight.py has the bit meanings)
MASK_ROVER_VELOCITY = (IGNORE_PX | IGNORE_PY | IGNORE_PZ | IGNORE_VZ | IGNORE_AFX | IGNORE_AFY
                       | IGNORE_AFZ | IGNORE_YAW | IGNORE_YAW_RATE)
STOP_SPEED = 0.001   # m/s: "stand still, facing this way"

# PX4's stock r1_rover (PX4-gazebo-models at PX4 v1.17.0, models/r1_rover/model.sdf): four wheels
# of radius 0.0686 m, 0.16317 m left and right of the middle. motor_0 (left front) and motor_1
# (left back) turn about +y, motor_2 (right front) and motor_3 (right back) about -y: a positive
# turn of a left joint moves the rover forward, of a right joint backward.
WHEEL_RADIUS_M = 0.0686
WHEEL_TRACK_M = 2 * 0.16317
LEFT_JOINTS = ("motor_0", "motor_1")
RIGHT_JOINTS = ("motor_2", "motor_3")


def wheel_twist(velocities, radius=WHEEL_RADIUS_M, track=WHEEL_TRACK_M,
                left=LEFT_JOINTS, right=RIGHT_JOINTS):
    """(speed m/s forward, turn rate rad/s counter-clockwise) from the wheel joints' turn rates
    ({joint name: rad/s}), or None when a wheel is missing. The turn rate of a four-wheel rover
    that turns by skidding is not exact: robot_localization takes the turn rate from the IMU."""
    try:
        vl = radius * sum(velocities[j] for j in left) / len(left)
        vr = -radius * sum(velocities[j] for j in right) / len(right)
    except KeyError:
        return None
    if not all(math.isfinite(v) for v in (vl, vr)):
        return None
    return (vl + vr) / 2.0, (vr - vl) / track


# a wheel turning slower than this stands still: 0.05 rad/s is 3.4 mm/s at the tyre
STILL_RAD_S = 0.05


def wheels_still(velocities, joints=LEFT_JOINTS + RIGHT_JOINTS, still_rad_s=STILL_RAD_S):
    """True when all four wheels stand still ({joint name: rad/s}); False when one turns or is
    missing. A skid-steered rover cannot move with all four wheels still. In a turn on the spot
    the wheels turn in opposite directions (their mean is about 0, but each one turns), so a
    mean speed of 0 is not "still"."""
    try:
        rates = [velocities[j] for j in joints]
    except KeyError:
        return False
    return all(math.isfinite(r) and abs(r) < still_rad_s for r in rates)


def rover_vector(speed, heading):
    """The local-frame (east, north) velocity PX4 drives as `speed` toward `heading`."""
    return speed * math.cos(heading), speed * math.sin(heading)


class Driver:
    """Nav2's commands to PX4 for the rover. Times are seconds (any monotonic clock).

    Feed it with pose(), px4_state(), uses_map() and command(); call tick() regularly (20 Hz).
    tick() returns (setpoint, action):
      setpoint  None (send nothing) or (east, north): the velocity vector (local frame, ENU),
                sent as mavros_msgs/PositionTarget with MASK_ROVER_VELOCITY
      action    None or "engage" (switch PX4 to OFFBOARD and arm it)
    What happens is told in lines (take_lines()).

    States: waiting (PX4 does not use the map position yet), engaging (asking PX4 for OFFBOARD
    and arming), ready (standing still, waiting for goals), driving (Nav2's commands),
    px4_control (a person or PX4 chose another mode while armed: the pilot sends nothing).
    """

    def __init__(self, yaw_gain=5.0, max_turn_rad=math.radians(15.0), command_timeout_s=0.5,
                 stream_before_engage_s=1.0, engage_retry_s=5.0):
        self.yaw_gain = float(yaw_gain)             # PX4's RO_YAW_P
        # the heading offset stays below PX4's 20 deg "turn on the spot" limit of its own
        # position mode (RD_TRANS_DRV_TRN): turns stay smooth
        self.max_turn_rad = float(max_turn_rad)
        self.command_timeout_s = float(command_timeout_s)
        self.stream_before_engage_s = float(stream_before_engage_s)
        self.engage_retry_s = float(engage_retry_s)
        self.state = "waiting"
        self._yaw = None               # PX4's heading (ENU, rad)
        self._armed, self._mode = False, ""
        self._map = False
        self._command, self._command_t = None, None
        self._keep_yaw = None          # the heading to keep while standing
        self._next_engage = None
        self._said_reverse = False
        self.lines = []

    # ------------------------------------------------------------------ inputs
    def pose(self, yaw):
        """PX4's heading (local frame, ENU, rad)."""
        self._yaw = float(yaw)

    def px4_state(self, armed, mode):
        self._armed, self._mode = bool(armed), str(mode)

    def uses_map(self, agrees):
        """Whether PX4 uses the position on the map (slam_to_px4's slam/px4_agrees)."""
        was = self._map
        self._map = bool(agrees)
        if was and not self._map and self.state in ("ready", "driving"):
            self._say("WARNING: PX4's position no longer follows the map position (AMCL): "
                      "standing still, Nav2's commands are not driven")
        elif not was and self._map and self.state in ("ready", "driving"):
            self._say("PX4 follows the map position again: driving Nav2's commands")

    def command(self, t, vx, wz):
        """Nav2's speed command: m/s forward, rad/s counter-clockwise."""
        values = (float(vx), float(wz))
        if all(math.isfinite(v) for v in values):
            self._command, self._command_t = values, float(t)

    # ------------------------------------------------------------------ the loop
    def tick(self, t):
        if self.state == "waiting":
            if not self._map or self._yaw is None:
                return None, None
            self._next_engage = t + self.stream_before_engage_s
            self._set("engaging", "PX4 uses the map position (AMCL): switching PX4 to OFFBOARD "
                                  "and arming")
        engaged = self._armed and self._mode == "OFFBOARD"
        if self.state == "px4_control":
            if not self._armed:
                self._next_engage = t + self.stream_before_engage_s
                self._set("engaging", "PX4 disarmed: arming again in OFFBOARD")
            else:
                return None, None
        if self.state in ("ready", "driving") and not engaged:
            if self._armed:
                self._set("px4_control", f"PX4 switched to {self._mode or '?'}: no more "
                                         "setpoints from the pilot")
                return None, None
            # PX4 disarmed by itself (a rover stands still a lot): arm it again
            self._next_engage = t + self.stream_before_engage_s
            self._set("engaging", "PX4 disarmed: arming again in OFFBOARD")
        action = None
        if self.state == "engaging":
            if engaged:
                self._next_engage = None
                self._set("ready", "ready: armed in OFFBOARD, waiting for goals (Nav2)")
            elif t >= self._next_engage:
                action = "engage"
                self._next_engage = t + self.engage_retry_s
        return self._setpoint(t), action

    def _setpoint(self, t):
        if self._yaw is None:
            return None
        fresh = (self.state in ("ready", "driving") and self._map and self._command is not None
                 and t - self._command_t <= self.command_timeout_s)
        if fresh:
            vx, wz = self._command
            if vx < 0.0 and not self._said_reverse:
                self._said_reverse = True
                self._say("Nav2 asked to drive backwards: the rover only turns (PX4's "
                          "OFFBOARD velocity drives forward only)")
            speed = max(vx, 0.0)
            if speed > STOP_SPEED or abs(wz) > 1e-3:
                if self.state != "driving":
                    self._set("driving", "driving (Nav2)")
                self._keep_yaw = None
                turn = max(-self.max_turn_rad, min(self.max_turn_rad, wz / self.yaw_gain))
                return rover_vector(max(speed, STOP_SPEED), self._yaw + turn)
        if self.state == "driving":
            self._set("ready", "stopped: waiting for goals (Nav2)")
        if self._keep_yaw is None:
            self._keep_yaw = self._yaw
        return rover_vector(STOP_SPEED, self._keep_yaw)

    # ------------------------------------------------------------------ story
    def _set(self, state, text):
        self.state = state
        self._say(text)

    def _say(self, text):
        self.lines.append(text)

    def take_lines(self):
        lines, self.lines = self.lines, []
        return lines
