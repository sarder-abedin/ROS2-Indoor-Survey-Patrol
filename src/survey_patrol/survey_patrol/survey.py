"""The survey's logic (step 3), without ROS, so it is tested without ROS (tests/test_survey.py).

  Survey        the mission's order: explore until explore_lite has no unmapped edge left, save
                the map, fly back to the dock, land. It only decides; survey_mission.py talks
                to explore_lite, Nav2's map_saver, Nav2 and the pilot.
  Keyframes     when the camera takes the next survey picture: after the drone moved or turned
                enough since the last one (a picture 24 times a second would fill the disk).
  camera_pose   where the camera was, in the map, from the SLAM pose and PX4's height and tilt.
  intrinsics    the pinhole camera of a Gazebo camera, from its SDF (field of view, size).
"""

import math

from survey_patrol.flight import angle_diff

# explore_lite's states (explore_lite_msgs/msg/ExploreStatus.msg, m-explore-ros2 326cf8a)
EXPLORATION_COMPLETE = "exploration_complete"
AREA_STEP_M2 = 100   # with no floor area (a real building): a line per 100 m2 mapped
# why_stopped values of a survey that did not end by itself (Survey.result)
EARLY = ("PX4 took over", "the drone lands")


class Survey:
    """The survey, one state at a time:

        exploring    explore_lite sends Nav2 to the nearest unmapped edge, again and again
        to_dock      explore_lite has none left (or time is up): Nav2 goes back to the start,
                     the dock (0, 0 in the map)
        landing      the pilot lands it
        settling     landed: the drone's flat map takes no more scans ("freeze_map"); this
                     waits settle_s, so that the published map (flat_map: each 1 s) has the
                     last scans
        saving_map   Nav2's map_saver saves the map
        done         the survey is over (the recording is closed)

    The map is saved at the end, not before the way back: then the saved map holds every
    scan of the flight. Landed, the drone's flat map must take no more scans: on the dock its
    lidar slice sees the rover and the floor (run 20261208_110328: slam_toolbox's pose then
    ran away, 51 deg and 190 m; MOLA uses the full 3D cloud, but the slice is still wrong).

    Feed it what happens (map_area, explore_status, pilot, map_saved, dock_reached) and call
    tick(t): it returns the actions to do now, by name:
        "stop_explore"  tell explore_lite to stop (time is up)
        "go_dock"       send Nav2 the dock as goal
        "land"          ask the pilot to land
        "freeze_map"    tell the drone's flat_map to take no more scans
        "save_map"      ask map_saver to save the map
        "done"          the survey is over
    take_lines() returns the story lines for the scenario tab.
    """

    def __init__(self, floor_m2, timeout_s=1800.0, report_step_pct=10, dock_tries=2,
                 landing_timeout_s=90.0, settle_s=6.0):
        self.floor_m2 = float(floor_m2)
        self.timeout_s = float(timeout_s)
        self.step = int(report_step_pct)
        self.dock_tries = int(dock_tries)
        self.landing_timeout_s = float(landing_timeout_s)
        self.landing_since = None
        self.settle_s = float(settle_s)
        self.settle_since = None
        self.state = None
        self.started = None
        self.area_m2 = 0.0
        self.said_pct = None
        self.actions = []
        self.lines = []
        self.tries = 0
        self.why_stopped = None
        self.map_file = None

    # -- what happens ------------------------------------------------------------------------
    def start(self, t):
        self.state, self.started = "exploring", t
        self.lines.append("started: exploring by itself (explore_lite picks the nearest "
                          "unmapped edge, Nav2 flies there)")

    def percent(self):
        return 100.0 * self.area_m2 / self.floor_m2 if self.floor_m2 > 0 else 0.0

    def map_area(self, area_m2):
        self.area_m2 = float(area_m2)
        if self.state != "exploring":
            return
        if self.floor_m2 <= 0:   # a real building: its floor area is not known
            done = int(self.area_m2) // AREA_STEP_M2 * AREA_STEP_M2
            if self.said_pct is None or done > self.said_pct:
                self.said_pct = done
                self.lines.append(f"{self.area_m2:.0f} m2 mapped")
            return
        pct = int(self.percent()) // self.step * self.step
        if self.said_pct is None or pct > self.said_pct:
            self.said_pct = pct
            self.lines.append(f"{pct}% of the floor mapped ({self.area_m2:.0f} m2 known)")

    def explore_status(self, status):
        if self.state == "exploring" and status == EXPLORATION_COMPLETE:
            self._stop_exploring("no unmapped edge left (explore_lite)")

    def pilot(self, state):
        """The pilot's state (drone_pilot: flying, landing, landed, px4_control, ...)."""
        if state == "landed" and self.state == "landing":
            self.lines.append("landed on the dock")
            self._settle()
        elif state in ("landed", "landing", "px4_control") and self.state in (
                "exploring", "to_dock"):
            # landed on request, or PX4 took over: keep what was mapped, then stop
            what = "PX4 took over" if state == "px4_control" else "the drone lands"
            self.lines.append(f"{what} before the survey ended: saving the map, then stopping")
            self.why_stopped = what
            self.state = "saving_map"
            self.actions.append("save_map")

    def map_saved(self, ok, where):
        if self.state != "saving_map":
            return
        self.map_file = where if ok else None
        self.lines.append(f"map saved: {where}" if ok else
                          "map NOT saved (map_saver failed: look at the drone tab)")
        self.state = "done"
        self.lines.append("the survey stopped early" if self.why_stopped in EARLY
                          else "the survey is done")
        self.actions.append("done")

    def dock_reached(self, ok):
        if self.state != "to_dock":
            return
        if not ok and self.tries < self.dock_tries:
            self.tries += 1
            self.lines.append("Nav2 did not reach the dock: trying again")
            self.actions.append("go_dock")
            return
        self.state = "landing"
        self.lines.append("over the dock: landing" if ok else
                          "Nav2 could not reach the dock: landing where the drone is")
        self.actions.append("land")

    def tick(self, t):
        if (self.state == "exploring" and self.started is not None
                and t - self.started >= self.timeout_s):
            self.actions.append("stop_explore")
            self._stop_exploring(f"time is up ({self.timeout_s / 60:.0f} min)")
        if self.state == "landing":
            if self.landing_since is None:
                self.landing_since = t
            elif t - self.landing_since >= self.landing_timeout_s:
                # PX4 never said "landed" (a drone on its side does not disarm by itself): end
                # anyway, so the map is saved and the recording is closed
                self.lines.append(f"the drone did not report 'landed' within "
                                  f"{self.landing_timeout_s:.0f} s: ending the survey anyway")
                self._settle()
        if self.state == "settling":
            if self.settle_since is None:
                self.settle_since = t
            elif t - self.settle_since >= self.settle_s:
                self.state = "saving_map"
                self.actions.append("save_map")
        actions, self.actions = self.actions, []
        return actions

    def result(self):
        """{"complete": bool, "why": text} once the survey is done. Complete: it ended by itself
        (nothing left to explore, or the time was up) and flew back to its dock. Not complete:
        the drone landed early (the pilot lands it when PX4 stops following the SLAM pose, a lost
        position) or PX4 took over: the map may be wrong after that moment, so nothing after the
        survey may use it (docs/PLAN.md 0.5b, V4)."""
        return {"complete": self.why_stopped not in EARLY, "why": self.why_stopped or "unknown"}

    def take_lines(self):
        lines, self.lines = self.lines, []
        return lines

    def _stop_exploring(self, why):
        self.state, self.tries = "to_dock", 1
        self.why_stopped = why
        share = (f", {self.percent():.0f}% of the floor (shelves, walls and places the drone "
                 "cannot reach stay unknown)" if self.floor_m2 > 0 else "")
        self.lines.append(f"exploration done: {why}; {self.area_m2:.0f} m2 known{share}")
        self.lines.append("flying back to the dock (the map is saved there, at the end)")
        self.actions.append("go_dock")

    def _settle(self):
        self.state = "settling"
        self.lines.append("the drone's flat map takes no more scans; the map is saved in "
                          f"{self.settle_s:.0f} s")
        self.actions.append("freeze_map")


class Keyframes:
    """A new survey picture is due when the drone moved `distance_m` or turned `turn_rad` since
    the last one (or at the first chance)."""

    def __init__(self, distance_m=1.0, turn_rad=math.radians(30.0)):
        self.distance_m, self.turn_rad = float(distance_m), float(turn_rad)
        self.last = None

    def due(self, x, y, yaw):
        if self.last is None:
            return True
        lx, ly, lyaw = self.last
        return (math.hypot(x - lx, y - ly) >= self.distance_m
                or abs(angle_diff(yaw, lyaw)) >= self.turn_rad)

    def taken(self, x, y, yaw):
        self.last = (x, y, yaw)


def quaternion_rpy(roll, pitch, yaw):
    """The quaternion (x, y, z, w) of roll, pitch, yaw (rotations about x, y, z; z last)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def camera_pose(x, y, yaw, z, roll, pitch, offset):
    """The camera's position and orientation in the map.

    x, y, yaw    the drone in the map (SLAM: <id>/map -> <id>/base_link)
    z            its height above the start (PX4's local position)
    roll, pitch  its tilt (PX4)
    offset       where the camera sits on the drone (x forward, y left, z up)
    Returns ((px, py, pz), (qx, qy, qz, qw)): the camera looks along the pose's x axis.
    """
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    ox, oy, oz = offset
    # R = Rz(yaw) Ry(pitch) Rx(roll), applied to the offset
    r = ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
         (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
         (-sp, cp * sr, cp * cr))
    px = x + r[0][0] * ox + r[0][1] * oy + r[0][2] * oz
    py = y + r[1][0] * ox + r[1][1] * oy + r[1][2] * oz
    pz = z + r[2][0] * ox + r[2][1] * oy + r[2][2] * oz
    return (px, py, pz), quaternion_rpy(roll, pitch, yaw)


def intrinsics(width, height, hfov_rad):
    """(fx, fy, cx, cy) of the ideal pinhole camera Gazebo renders: square pixels, the optical
    centre in the middle."""
    fx = (width / 2.0) / math.tan(hfov_rad / 2.0)
    return fx, fx, width / 2.0, height / 2.0
