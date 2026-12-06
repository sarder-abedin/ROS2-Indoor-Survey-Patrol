"""The scenario tab's first story: is every part of the run up?

It only listens. For each robot it watches the link to PX4 (MAVROS's mavros/state: connected)
and each sensor stream, and prints one short line per event:

    drone: link to PX4 up
    drone: 3D lidar arriving (/drone/points)
    drone: 3D lidar at 10.0 Hz
    everything is up: 7 of 7 ...

A stream's rate is measured over `rate_window_s` after its first message. When everything is up
it stops listening to the sensors (the bridge's lazy image topics then stop converting) and keeps
watching the links, saying when one is lost. What has not come after `timeout_s` is named, with
the tab to look at.

The logic (class Readiness) has no ROS in it, so it is tested without ROS (tests/test_readiness.py).
"""

import time

# (name, robot, what, topic, kind, expected Hz or None)
CHECKS = (
    ("drone_link", "drone", "link to PX4", "/drone/mavros/state", "link", None),
    ("drone_points", "drone", "3D lidar", "/drone/points", "stream", 10.0),
    ("drone_image", "drone", "colour camera", "/drone/camera/image_raw", "stream", None),
    ("drone_depth", "drone", "depth camera", "/drone/camera/depth", "stream", None),
    ("rover_link", "rover", "link to PX4", "/rover/mavros/state", "link", None),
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
                              "(Gazebo, both PX4s, their MAVROS links and the sensors)")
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


def main(args=None):
    import rclpy
    from mavros_msgs.msg import State
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan, PointCloud2

    types = {"/drone/points": PointCloud2, "/rover/scan": LaserScan}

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
            self.create_timer(0.5, self.tick)
            print("checking that every part is up ...", flush=True)

        def tick(self):
            self.logic.tick(time.monotonic())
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
