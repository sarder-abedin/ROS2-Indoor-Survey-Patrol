"""The drone's flight logic (step 2), without ROS: tested without ROS (tests/test_flight.py).

The ROS nodes slam_to_px4.py and drone_pilot.py only move messages in and out of these classes.

* Agreement: does PX4 use the SLAM pose? PX4 publishes a local position even while it has none it
  trusts, so only "its position stays close to the one we send it" says that it really uses it.
* Pilot: take-off, Nav2's speed commands as PX4 setpoints, hold, landing. A small state machine.
"""

import math

# mavros_msgs/PositionTarget: which fields PX4 must ignore (type_mask bits, MAVROS 2.17.0
# mavros_msgs/msg/PositionTarget.msg) and the frame. MAVROS turns the ENU values into NED for
# PX4 (setpoint_raw.cpp, local_cb); PX4 v1.17.0 accepts any mix of position and velocity per axis
# in MAV_FRAME_LOCAL_NED (mavlink_receiver.cpp, handle_message_set_position_target_local_ned).
FRAME_LOCAL_NED = 1
IGNORE_PX, IGNORE_PY, IGNORE_PZ = 1, 2, 4
IGNORE_VX, IGNORE_VY, IGNORE_VZ = 8, 16, 32
IGNORE_AFX, IGNORE_AFY, IGNORE_AFZ = 64, 128, 256
IGNORE_YAW, IGNORE_YAW_RATE = 1024, 2048
_NO_ACCEL = IGNORE_AFX | IGNORE_AFY | IGNORE_AFZ
# fly: horizontal velocity + height (position z) + turn rate
MASK_VELOCITY = IGNORE_PX | IGNORE_PY | IGNORE_VZ | _NO_ACCEL | IGNORE_YAW
# hold: position x, y, z + heading
MASK_HOLD = IGNORE_VX | IGNORE_VY | IGNORE_VZ | _NO_ACCEL | IGNORE_YAW_RATE


def yaw_of(q):
    """The heading (rad, counter-clockwise from x) of a quaternion with x, y, z, w."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def roll_pitch_of(q):
    """(roll, pitch) in radians of a quaternion with x, y, z, w."""
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    sin_pitch = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    return roll, math.asin(sin_pitch)


def angle_diff(a, b):
    """a - b, wrapped into [-pi, pi)."""
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def body_to_local(vx, vy, yaw):
    """A velocity in the drone's body frame (x forward, y left) in the local frame (x, y)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx - s * vy, s * vx + c * vy


class PoseHistory:
    """PX4's poses of the last keep_s seconds, by the time they arrived: the pose at the moment
    of a SLAM pose (its stamp is when its lidar scan was taken, some tens of ms before it is
    known). Comparing the two at the same moment keeps the drone's motion out of the gap."""

    def __init__(self, keep_s=2.0, within_s=0.1):
        self.keep_s, self.within_s = keep_s, within_s
        self.poses = []                # (t, pose), oldest first

    def add(self, t, pose):
        self.poses.append((t, pose))
        while self.poses and t - self.poses[0][0] > self.keep_s:
            self.poses.pop(0)

    def at(self, t):
        """The pose nearest to t, or None if none is within within_s of it."""
        if not self.poses:
            return None
        near_t, pose = min(self.poses, key=lambda item: abs(item[0] - t))
        return pose if abs(near_t - t) <= self.within_s else None


class Agreement:
    """PX4's own position (x, y, yaw) stays within distance_m / yaw_rad of the SLAM pose for
    hold_s in a row: then PX4 uses the SLAM pose. After that, the looser keep_distance_m /
    keep_yaw_rad apply: while the vehicle turns, PX4's heading lags the one we send it by some
    degrees (the rover: 12 deg, run 20261207_105910), and that is not "PX4 lost the pose"."""

    def __init__(self, distance_m=0.3, yaw_rad=math.radians(10.0), hold_s=2.0,
                 keep_distance_m=0.6, keep_yaw_rad=math.radians(30.0)):
        self.distance_m, self.yaw_rad, self.hold_s = distance_m, yaw_rad, hold_s
        self.keep_distance_m = max(keep_distance_m, distance_m)
        self.keep_yaw_rad = max(keep_yaw_rad, yaw_rad)
        self.since = None              # since when they have been close, or None
        self.last_distance_m = math.nan
        self.last_yaw_rad = math.nan

    def update(self, t, px4, slam):
        """px4 and slam are (x, y, yaw) at time t (s)."""
        self.last_distance_m = math.hypot(px4[0] - slam[0], px4[1] - slam[1])
        self.last_yaw_rad = abs(angle_diff(px4[2], slam[2]))
        if self.agrees(t):
            dist, yaw = self.keep_distance_m, self.keep_yaw_rad
        else:
            dist, yaw = self.distance_m, self.yaw_rad
        close = self.last_distance_m <= dist and self.last_yaw_rad <= yaw
        if not close:
            self.since = None
        elif self.since is None:
            self.since = t

    def agrees(self, t):
        return self.since is not None and t - self.since >= self.hold_s


class Pilot:
    """Take-off, flight on Nav2's commands, landing. Times are seconds (any monotonic clock).

    Feed it with pose(), px4_state(), uses_slam() and command(); call tick() regularly (20 Hz).
    tick() returns (setpoint, action):
      setpoint  None (send nothing), ("hold", x, y, z, yaw) or ("velocity", vx, vy, z, yaw_rate),
                local frame, ENU; sent to PX4 as mavros_msgs/PositionTarget
      action    None, "engage" (switch PX4 to OFFBOARD and arm it) or "land" (PX4's AUTO.LAND)
    What happens is told in lines (take_lines()).

    States: waiting (PX4 does not use the SLAM pose yet), ready (on the ground), taking_off,
    flying, landing, px4_control (PX4 left OFFBOARD by itself: failsafe or a person), landed.
    """

    def __init__(self, height_m=2.0, command_timeout_s=0.5, reached_m=0.25, auto_takeoff=True,
                 stream_before_engage_s=1.0, engage_retry_s=5.0, slam_lost_land_s=10.0):
        self.height_m = float(height_m)
        self.command_timeout_s = float(command_timeout_s)
        self.reached_m = float(reached_m)
        self.auto_takeoff = bool(auto_takeoff)
        self.stream_before_engage_s = float(stream_before_engage_s)
        self.engage_retry_s = float(engage_retry_s)
        # PX4 no longer follows the SLAM pose while flying: Nav2's commands are in the SLAM frame,
        # so they are not flown (hold); still so after slam_lost_land_s: land
        self.slam_lost_land_s = float(slam_lost_land_s)
        self._slam_lost_t = None
        self.state = "waiting"
        self._pose = None              # (x, y, z, yaw)
        self._armed, self._mode = False, ""
        self._slam = False
        self._command, self._command_t = None, None
        self._hold = None              # (x, y, z, yaw) to hold, or None
        self._next_engage = None
        self._next_land = None
        self.lines = []

    # ------------------------------------------------------------------ inputs
    def pose(self, x, y, z, yaw):
        """PX4's local position and heading."""
        self._pose = (float(x), float(y), float(z), float(yaw))

    def px4_state(self, armed, mode):
        """PX4's armed state and flight mode (mavros/state)."""
        self._armed, self._mode = bool(armed), str(mode)

    def uses_slam(self, agrees):
        """Whether PX4 uses the SLAM pose (slam_to_px4's slam/px4_agrees)."""
        was = self._slam
        self._slam = bool(agrees)
        if was and not self._slam and self.state in ("taking_off", "flying"):
            self._say("WARNING: PX4's position no longer follows the SLAM pose: holding here, "
                      "Nav2's commands are not flown")
        elif not was and self._slam and self.state == "flying":
            self._say("PX4 follows the SLAM pose again: flying Nav2's commands")

    def command(self, t, vx, vy, wz):
        """Nav2's speed command (body frame: m/s forward, m/s left, rad/s counter-clockwise)."""
        values = (float(vx), float(vy), float(wz))
        if all(math.isfinite(v) for v in values):
            self._command, self._command_t = values, float(t)

    def takeoff(self, t):
        """Asked to take off: (True, text) or (False, why not)."""
        if self.state in ("taking_off", "flying"):
            return False, f"already {self.state.replace('_', ' ')}"
        if self.state not in ("ready", "landed"):
            return False, ("PX4 does not use the SLAM position yet" if self.state == "waiting"
                           else f"not now: {self.state.replace('_', ' ')}")
        if self._pose is None:
            return False, "no position from PX4 yet"
        x, y, _z, yaw = self._pose
        self._hold = (x, y, self.height_m, yaw)
        self._next_engage = t + self.stream_before_engage_s
        self._set("taking_off", f"taking off to {self.height_m:g} m")
        return True, "taking off"

    def land(self):
        """Asked to land: (True, text) or (False, why not)."""
        if self.state not in ("taking_off", "flying", "px4_control"):
            return False, f"not flying ({self.state.replace('_', ' ')})"
        self._next_land = None
        self._set("landing", "landing (PX4 AUTO.LAND)")
        return True, "landing"

    # ------------------------------------------------------------------ the loop
    def tick(self, t):
        action = None
        if self.state == "waiting":
            if self._slam:
                self._set("ready", "PX4 uses the SLAM position: ready to take off")
        if self.state in ("ready", "landed") and self.auto_takeoff and self._slam:
            if self.takeoff(t)[0]:
                self.auto_takeoff = False  # once: a landed drone stays landed
        if self.state == "landing":
            if not self._armed:
                self._set("landed", "landed (PX4 disarmed)")
            elif self._mode != "AUTO.LAND" and (self._next_land is None or t >= self._next_land):
                action = "land"            # again every 2 s until PX4 reports it
                self._next_land = t + 2.0
            return None, action
        if self.state in ("taking_off", "flying"):
            engaged = self._armed and self._mode == "OFFBOARD"
            if not engaged and self._next_engage is None:
                # it was engaged and is not any more: PX4 decided (failsafe) or a person did
                self._hold = None
                if self._armed:
                    self._set("px4_control", f"PX4 switched to {self._mode or '?'}: "
                                             "no more setpoints from the pilot")
                else:
                    self._set("landed", "PX4 disarmed")
                return None, None
            if not engaged and t >= self._next_engage:
                action = "engage"
                self._next_engage = t + self.engage_retry_s
            if engaged:
                self._next_engage = None
            if self.state == "flying" and not self._slam:
                if self._slam_lost_t is None:
                    self._slam_lost_t = t
                elif t - self._slam_lost_t >= self.slam_lost_land_s:
                    self._set("landing", f"PX4 has not followed the SLAM pose for "
                                         f"{self.slam_lost_land_s:g} s: landing (PX4 AUTO.LAND)")
                    self._next_land = t + 2.0
                    return None, "land"
            else:
                self._slam_lost_t = None
            if (self.state == "taking_off" and engaged and self._pose is not None
                    and abs(self._pose[2] - self.height_m) <= self.reached_m):
                self._set("flying", f"flying at {self.height_m:g} m: waiting for goals (Nav2)")
            return self._setpoint(t), action
        if self.state == "px4_control" and not self._armed:
            self._set("landed", "landed (PX4 disarmed)")
        return None, action

    def _setpoint(self, t):
        fresh = (self.state == "flying" and self._slam and self._command is not None
                 and t - self._command_t <= self.command_timeout_s)
        if fresh and self._pose is not None:
            vx, vy, wz = self._command
            if abs(vx) + abs(vy) + abs(wz) > 1e-3:
                self._hold = None
                east, north = body_to_local(vx, vy, self._pose[3])
                return ("velocity", east, north, self.height_m, wz)
        if self._hold is None:             # stop where the commands stopped
            if self._pose is None:
                return None
            x, y, _z, yaw = self._pose
            self._hold = (x, y, self.height_m, yaw)
        return ("hold",) + self._hold

    # ------------------------------------------------------------------ story
    def _set(self, state, text):
        self.state = state
        self._say(text)

    def _say(self, text):
        self.lines.append(text)

    def take_lines(self):
        lines, self.lines = self.lines, []
        return lines


def known_area_m2(data, resolution):
    """The area of an occupancy grid that is known (free or occupied, not -1), in m^2."""
    return sum(1 for v in data if v >= 0) * resolution * resolution
