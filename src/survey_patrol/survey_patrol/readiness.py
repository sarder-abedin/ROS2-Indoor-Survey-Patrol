"""The scenario tab's first story: is every part of the run up?

It only listens. It watches the drone's link to PX4 (MAVROS's mavros/state: connected) and each
sensor stream (the rover has no PX4: its base's IMU and wheels are streams), and prints one short
line per event:

    drone: link to PX4 up
    drone: 3D lidar arriving (/drone/points)
    drone: 3D lidar at 10.0 Hz
    everything is up: 7 of 7 ...

From step 5 on it tells the rover's pilot state (on the saved map: ready, driving, ...).
From step 2 on it also tells the drone's flight (its pilot's state: taking off, flying, ...) and
how its map grows ("drone: map 412 m2 known"), the test of step 2. From step 3 on it tells the
survey's story (survey_mission's /drone/survey/events: "survey: 40% of the floor mapped", ...);
the map lines then stop, the survey's own lines say it in %.

A stream's rate is measured over `rate_window_s` after its first message. When everything is up
it stops listening to the sensors (the bridge's lazy image topics then stop converting) and keeps
watching the links, saying when one is lost. What has not come after `timeout_s` is named, with
the tab to look at.

The logic (class Readiness) has no ROS in it, so it is tested without ROS (tests/test_readiness.py).
"""

import time

# (name, robot, what, topic, kind, expected Hz or None)
CHECKS = (
    # Gazebo's clock: every node runs on it since step 4 (docs/PLAN.md part 1; scripts/clock.sh)
    ("clock", "sim", "clock", "/clock", "stream", None),
    ("drone_link", "drone", "link to PX4", "/drone/mavros/state", "link", None),
    ("drone_points", "drone", "3D lidar", "/drone/points", "stream", 10.0),
    ("drone_image", "drone", "colour camera", "/drone/camera/image_raw", "stream", None),
    ("drone_depth", "drone", "depth camera", "/drone/camera/depth", "stream", None),
    ("rover_imu", "rover", "IMU", "/rover/imu/data", "stream", None),
    ("rover_wheels", "rover", "wheels", "/rover/joint_states", "stream", None),
    ("rover_scan", "rover", "2D lidar", "/rover/scan", "stream", None),
    ("rover_image", "rover", "camera", "/rover/camera/image_raw", "stream", None),
)


class Readiness:
    """Turns message arrivals into story lines. Times are seconds (any monotonic clock)."""

    def __init__(self, checks=CHECKS, start=0.0, rate_window_s=5.0, timeout_s=180.0):
        self.checks = {c[0]: c for c in checks}
        self.order = [c[0] for c in checks]
        self.start, self.window, self.timeout = start, rate_window_s, timeout_s
        self.first, self.count, self.last = {}, {}, {}
        self.rate = {}
        self.connected = {}
        self.all_up = False
        self.timeout_said = False
        self.lines = []

    def _say(self, name, text):
        robot = self.checks[name][1]
        self.lines.append(f"{robot}: {text}")

    def link(self, name, connected, t):
        """A mavros/state message: connected True/False."""
        was = self.connected.get(name)
        self.connected[name] = bool(connected)
        what = self.checks[name][2]
        if connected and not was:
            self._say(name, f"{what} up" if was is None else f"{what} back")
            self.first.setdefault(name, t)
        elif not connected and was:
            self._say(name, f"{what} LOST (look at the {self.checks[name][1]} tab)")

    def message(self, name, t):
        """A sensor message arrived."""
        if name not in self.first:
            self.first[name] = t
            self.count[name] = 0
            _, _, what, topic, _, _ = self.checks[name]
            self._say(name, f"{what} arriving ({topic})")
        if name not in self.rate and t - self.first[name] <= self.window:
            self.count[name] += 1
            self.last[name] = t

    def tick(self, t):
        """Call regularly: measures the rates, says when everything is up or too late."""
        for name in self.order:
            _, _, what, _, kind, expected = self.checks[name]
            if kind != "stream" or name not in self.first or name in self.rate:
                continue
            if t - self.first[name] < self.window:
                continue
            span = self.last[name] - self.first[name]
            hz = (self.count[name] - 1) / span if span > 0 else 0.0
            self.rate[name] = hz
            if expected and hz < 0.5 * expected:
                self._say(name, f"{what} SLOW: {hz:.1f} Hz (expected about {expected:g})")
            else:
                self._say(name, f"{what} at {hz:.1f} Hz")
        if not self.all_up and not self.waiting_for():
            self.all_up = True
            self.lines.append(f"everything is up: {len(self.order)} of {len(self.order)} "
                              "(Gazebo, the drone's PX4 and its link, both robots' sensors)")
        if (not self.all_up and not self.timeout_said and t - self.start >= self.timeout):
            self.timeout_said = True
            for name in self.waiting_for():
                robot, what, topic = self.checks[name][1:4]
                self.lines.append(f"{robot}: still no {what} after {self.timeout:.0f} s ({topic}): "
                                  f"look at the {robot} tab, or ./run logs")

    def waiting_for(self):
        """The checks not passed yet: a link not connected, a stream without its rate."""
        out = []
        for name in self.order:
            kind = self.checks[name][4]
            if kind == "link" and not self.connected.get(name):
                out.append(name)
            elif kind == "stream" and name not in self.rate:
                out.append(name)
        return out

    def take_lines(self):
        lines, self.lines = self.lines, []
        return lines


PILOT_STATES = {
    "waiting": "waiting until PX4 flies on the SLAM position",
    "ready": "PX4 flies on the SLAM position: ready to take off",
    "taking_off": "taking off",
    "flying": "flying (with SURVEY=0 it waits for a goal clicked in RViz, '2D Goal Pose')",
    "landing": "landing",
    "px4_control": "PX4 took over (failsafe?): look at the sim and drone tabs",
    "landed": "landed",
}
ROVER_STATES = {
    "waiting": "waiting for its odometry (the odom_rover part)",
    "ready": "ready on its map (goals: the dispatch, or with DISPATCH=0 clicked in RViz: "
             "./run view rover, '2D Goal Pose')",
    "driving": "driving (Nav2)",
}


class RoverStateLines:
    """The rover pilot's states as scenario-tab lines, without the flood: Nav2's controller stops
    and starts the rover many times a minute (run 20261207_112007: "ready" and "driving" every
    second next to a pump). The first "ready" (the long help line) is said at once; after it, a
    state is said only when it held for hold_s and differs from the state said last, and "ready"
    is then just "stopped". Every other state (waiting) is said at once."""

    QUIET = ("ready", "driving")

    def __init__(self, hold_s=3.0):
        self.hold_s = hold_s
        self.said = None              # the state said last
        self.ready_said = False
        self.pending = None           # (state, since)

    def _line(self, state):
        self.said = state
        if state == "ready":
            if self.ready_said:
                return "stopped (waiting for the next goal)"
            self.ready_said = True
        return ROVER_STATES.get(state, state)

    def update(self, state, t):
        """A new pilot state: a line to print now, or None."""
        if state not in self.QUIET or (state == "ready" and not self.ready_said):
            self.pending = None
            return self._line(state)
        self.pending = (state, t)
        return None

    def tick(self, t):
        """A line for a quiet state that held for hold_s, or None."""
        if self.pending is None or t - self.pending[1] < self.hold_s:
            return None
        state, self.pending = self.pending[0], None
        return None if state == self.said else self._line(state)


class MapGrowth:
    """Says how much of the map is known: at the first map, then whenever it grew by at least
    `step_m2` and `every_s` passed since the last line."""

    def __init__(self, step_m2=20.0, every_s=15.0):
        self.step_m2, self.every_s = step_m2, every_s
        self.said_m2, self.said_t = None, None

    def update(self, area_m2, t):
        """A line to print, or None."""
        if self.said_m2 is None or (area_m2 - self.said_m2 >= self.step_m2
                                    and t - self.said_t >= self.every_s):
            first = self.said_m2 is None
            self.said_m2, self.said_t = area_m2, t
            return f"map {area_m2:.0f} m2 known" + (" (the first map)" if first else "")
        return None


def main(args=None):
    import rclpy
    from mavros_msgs.msg import State
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import Image, Imu, JointState, LaserScan, PointCloud2
    from std_msgs.msg import String

    from survey_patrol.flight import known_area_m2

    latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

    from rosgraph_msgs.msg import Clock
    types = {"/drone/points": PointCloud2, "/rover/scan": LaserScan, "/clock": Clock,
             "/rover/imu/data": Imu, "/rover/joint_states": JointState}

    class ReadinessNode(Node):
        def __init__(self):
            super().__init__("readiness")
            timeout = self.declare_parameter("timeout_s", 180.0).value
            self.logic = Readiness(start=time.monotonic(), timeout_s=timeout)
            self.sensor_subs = []
            for name, _, _, topic, kind, _ in CHECKS:
                if kind == "link":
                    self.create_subscription(
                        State, topic,
                        lambda msg, n=name: self.logic.link(n, msg.connected, time.monotonic()),
                        10)
                else:
                    self.sensor_subs.append(self.create_subscription(
                        types.get(topic, Image), topic,
                        lambda _msg, n=name: self.logic.message(n, time.monotonic()),
                        qos_profile_sensor_data))
            self.growth = MapGrowth()
            self.create_subscription(String, "/drone/pilot/state", self.on_pilot, latched)
            self.rover_lines = RoverStateLines()
            self.create_subscription(String, "/rover/pilot/state", self.on_rover, latched)
            self.create_subscription(OccupancyGrid, "/drone/map", self.on_map, latched)
            self.surveying = False
            self.create_subscription(
                String, "/drone/survey/events", self.on_survey,
                QoSProfile(depth=50, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
            # the rover's survey of the floor (docs/PLAN.md option B)
            self.create_subscription(
                String, "/rover/survey/events", lambda m: self.say("rover survey: " + m.data),
                QoSProfile(depth=50, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
            self.create_timer(0.5, self.tick)
            print("checking that every part is up ...", flush=True)

        def say(self, text):
            print(time.strftime("%H:%M:%S ") + text, flush=True)

        def on_pilot(self, msg):
            self.say("drone: " + PILOT_STATES.get(msg.data, msg.data))

        def on_rover(self, msg):
            line = self.rover_lines.update(msg.data, time.monotonic())
            if line:
                self.say("rover: " + line)

        def on_survey(self, msg):
            self.surveying = True
            self.say("survey: " + msg.data)

        def on_map(self, msg):
            if self.surveying:
                return
            line = self.growth.update(known_area_m2(msg.data, msg.info.resolution),
                                      time.monotonic())
            if line:
                self.say("drone: " + line)

        def tick(self):
            self.logic.tick(time.monotonic())
            line = self.rover_lines.tick(time.monotonic())
            if line:
                self.say("rover: " + line)
            for line in self.logic.take_lines():
                print(time.strftime("%H:%M:%S ") + line, flush=True)
            if self.logic.all_up and self.sensor_subs:
                for sub in self.sensor_subs:      # stop listening: the images stop converting
                    self.destroy_subscription(sub)
                self.sensor_subs = []
                print(time.strftime("%H:%M:%S ") + "watching the links to PX4 from now on",
                      flush=True)

    rclpy.init(args=args)
    node = ReadinessNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
