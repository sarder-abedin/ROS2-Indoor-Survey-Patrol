"""Says how far the rover's AMCL position is from its true position in Gazebo. Diagnosis only:
nothing drives on it (step 6, run 20261207_142359).

Why: in that run the rover's map position (rover/map -> rover/base_link) jumped by 4 to 9 m
several times in seconds (slam_to_px4: "PX4's position is 9.02 m and 163 deg from the SLAM
pose"), and Nav2 then said "Start occupied" at places where the rover could not be. The logs do
not say which position was right. Gazebo knows: this node compares.

  in   truth/poses   tf2_msgs/TFMessage  Gazebo's /world/<world>/dynamic_pose/info (ros_gz_bridge,
                     config/bridge_rover.yaml): the pose of every moving model in the world frame
       /tf           <id>/map -> <id>/base_link (AMCL + robot_localization)
  out  the log       every report_s: the error; at once (at most every warn_every_s) when it is
                     more than warn_m: a WARNING line with both positions
       <csv>         when the parameter csv is set: time, true x y yaw, AMCL x y yaw, error

Parameters: model (the rover's name in Gazebo), origin_x, origin_y, origin_yaw (where the map's
origin is in Gazebo's world: the drone's dock, where slam_toolbox started), warn_m, report_s,
warn_every_s, csv. The arithmetic (to_map, error) has no ROS in it: tests/test_dispatch.py.
"""

import math


def to_map(world_pose, origin):
    """(x, y, yaw) in Gazebo's world -> (x, y, yaw) in the map whose origin is origin
    (x, y, yaw in the world)."""
    x, y, yaw = world_pose
    ox, oy, oyaw = origin
    dx, dy = x - ox, y - oy
    c, s = math.cos(oyaw), math.sin(oyaw)
    return (c * dx + s * dy, -s * dx + c * dy, _wrap(yaw - oyaw))


def error(a, b):
    """(distance m, heading difference rad) between two (x, y, yaw) poses."""
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(_wrap(a[2] - b[2]))


def yaw_of(q):
    """The heading of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def matches(name, model):
    """Whether a pose name is the model: also scoped names, world::model in Gazebo, world/model
    after ros_gz_bridge (it turns "::" into "/")."""
    return name == model or name.endswith("::" + model) or name.endswith("/" + model)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main(args=None):
    import os
    import time

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException, TransformListener

    class TruthCheck(Node):
        def __init__(self):
            super().__init__("truth_check")
            p = self.declare_parameter
            self.model = str(p("model", "r1_rover_survey_2").value)
            self.origin = (float(p("origin_x", 0.0).value), float(p("origin_y", 0.0).value),
                           float(p("origin_yaw", 0.0).value))
            self.warn_m = float(p("warn_m", 0.5).value)
            self.report_s = float(p("report_s", 10.0).value)
            self.warn_every_s = float(p("warn_every_s", 2.0).value)
            csv = os.path.expanduser(str(p("csv", "").value))
            prefix = self.get_namespace().strip("/")
            self.map_frame, self.base_frame = f"{prefix}/map", f"{prefix}/base_link"
            self.truth, self.truth_t = None, None
            self.worst = 0.0
            self.last_report = self.last_warn = time.monotonic()
            self.started = time.monotonic()
            self.said_no_truth = False
            self.messages, self.names = 0, set()
            self.out = open(csv, "a", buffering=1) if csv else None
            if self.out is not None and self.out.tell() == 0:
                self.out.write("t,true_x,true_y,true_yaw,amcl_x,amcl_y,amcl_yaw,error_m,"
                               "error_deg\n")
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.create_subscription(TFMessage, "truth/poses", self.on_truth,
                                     qos_profile_sensor_data)
            self.create_timer(0.5, self.check)
            self.get_logger().info(
                f"comparing {self.map_frame} -> {self.base_frame} with Gazebo's pose of "
                f"{self.model} (diagnosis only; map origin in the world: "
                f"{self.origin[0]:.2f}, {self.origin[1]:.2f}, "
                f"{math.degrees(self.origin[2]):.0f} deg)")

        def on_truth(self, msg):
            self.messages += 1
            if len(self.names) < 40:
                self.names.update(tf.child_frame_id for tf in msg.transforms)
            for tf in msg.transforms:
                if matches(tf.child_frame_id, self.model):
                    t, r = tf.transform.translation, tf.transform.rotation
                    self.truth = to_map((t.x, t.y, yaw_of((r.x, r.y, r.z, r.w))), self.origin)
                    self.truth_t = time.monotonic()
                    return

        def check(self):
            now = time.monotonic()
            if self.truth is None or now - self.truth_t > 2.0:
                if not self.said_no_truth and now - self.started > 30.0:
                    self.said_no_truth = True
                    names = ", ".join(sorted(self.names)[:40]) or "none"
                    self.get_logger().warning(
                        f"no pose of {self.model} from Gazebo on truth/poses in 30 s (the "
                        f"bridge_rover part): no comparison. {self.messages} messages arrived; "
                        f"names in them: {names}")
                return
            try:
                tf = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            except TransformException:
                return
            t, r = tf.transform.translation, tf.transform.rotation
            amcl = (t.x, t.y, yaw_of((r.x, r.y, r.z, r.w)))
            metres, rad = error(self.truth, amcl)
            self.worst = max(self.worst, metres)
            if self.out is not None:
                self.out.write(f"{time.time():.2f},{self.truth[0]:.3f},{self.truth[1]:.3f},"
                               f"{self.truth[2]:.3f},{amcl[0]:.3f},{amcl[1]:.3f},"
                               f"{amcl[2]:.3f},{metres:.3f},{math.degrees(rad):.1f}\n")
            if metres > self.warn_m and now - self.last_warn >= self.warn_every_s:
                self.last_warn = now
                self.get_logger().warning(
                    f"AMCL is {metres:.2f} m and {math.degrees(rad):.0f} deg from the true "
                    f"position: true ({self.truth[0]:.2f}, {self.truth[1]:.2f}) "
                    f"{math.degrees(self.truth[2]):.0f} deg, AMCL ({amcl[0]:.2f}, {amcl[1]:.2f}) "
                    f"{math.degrees(amcl[2]):.0f} deg")
            if now - self.last_report >= self.report_s:
                self.last_report = now
                self.get_logger().info(
                    f"AMCL error {metres:.2f} m, {math.degrees(rad):.0f} deg (worst "
                    f"{self.worst:.2f} m); true ({self.truth[0]:.2f}, {self.truth[1]:.2f})")

    rclpy.init(args=args)
    node = TruthCheck()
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
