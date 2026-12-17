"""Says how far the rover's AMCL position is from its true position in Gazebo. Diagnosis only:
nothing drives on it (step 6, run 20261207_142359).

Why: in that run the rover's map position (rover/map -> rover/base_link) jumped by 4 to 9 m
several times in seconds (slam_to_px4: "PX4's position is 9.02 m and 163 deg from the SLAM
pose"), and Nav2 then said "Start occupied" at places where the rover could not be. The logs do
not say which position was right. Gazebo knows: this node compares.

  in   truth/pose    geometry_msgs/PoseStamped  the rover model's pose in Gazebo's world (its
                     PosePublisher, models/ugv_rover/model.sdf.in; ros_gz_bridge,
                     config/bridge_rover.yaml)
       /tf           <id>/map -> <id>/base_link (AMCL + robot_localization)
       wheel/odometry nav_msgs/Odometry  the speed the wheels give (wheel_odometry)
       scan/odometry  nav_msgs/Odometry  the speed the lidar gives (scan_odometry)
  out  the log       every report_s: the error; at once (at most every warn_every_s) when it is
                     more than warn_m: a WARNING line with both positions
       <csv>         when the parameter csv is set: time, true x y yaw, AMCL x y yaw, error,
                     true speed (from Gazebo's poses), wheel speed, lidar speed. Run
                     20261207_151635: in the last turn to the dock the rover moved 1.39 m, the
                     map position 0.36 m; the heading was right. The speeds show which sensor
                     misses the motion.
       <stamped_csv> when the parameter stamped_csv is set: every true pose as Gazebo sent it,
                     with Gazebo's time (sim_t; the CSV above has this computer's time) and the
                     height and tilt: sim_t, x, y, z (world, m), yaw, roll, pitch (rad); x, y, yaw
                     in the map frame. For the picture timing (screening/timing.py, docs/PLAN.md
                     part 1, step 1): a picture carries Gazebo's time.

The drone has one too (docs/PLAN.md phase 0, source SLAM): its CSV has the same columns (amcl_*
is then the SLAM pose; the speeds of the wheels and the lidar stay nan).

Parameters: model (the robot's name in Gazebo, for the log), source (AMCL or SLAM, for the
log), origin_x, origin_y, origin_yaw (where
the map's origin is in Gazebo's world: the drone's dock, where slam_toolbox started), warn_m,
report_s, warn_every_s, csv, stamped_csv. The arithmetic (to_map, error, yaw_of) has no ROS in it:
tests/test_dispatch.py.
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


def roll_pitch_of(q):
    """(roll, pitch) of a quaternion (x, y, z, w), in rad."""
    x, y, z, w = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, pitch


def yaw_of(q):
    """The heading of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main(args=None):
    import os
    import time

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    class TruthCheck(Node):
        def __init__(self):
            super().__init__("truth_check")
            p = self.declare_parameter
            self.model = str(p("model", "ugv_rover_2").value)
            # what the map position comes from, for the log: AMCL (rover) or SLAM (drone)
            self.source = str(p("source", "AMCL").value)
            self.origin = (float(p("origin_x", 0.0).value), float(p("origin_y", 0.0).value),
                           float(p("origin_yaw", 0.0).value))
            self.warn_m = float(p("warn_m", 0.5).value)
            self.report_s = float(p("report_s", 10.0).value)
            self.warn_every_s = float(p("warn_every_s", 2.0).value)
            csv = os.path.expanduser(str(p("csv", "").value))
            prefix = self.get_namespace().strip("/")
            # the pose checked: map_frame -> base_frame (default: the robot's map and base_link;
            # the drone's MOLA shadow, step 5a: drone/mola_map -> drone/mola_base_link)
            self.map_frame = str(p("map_frame", "").value) or f"{prefix}/map"
            self.base_frame = str(p("base_frame", "").value) or f"{prefix}/base_link"
            self.truth, self.truth_t = None, None
            self.worst = 0.0
            self.last_report = self.last_warn = time.monotonic()
            self.started = time.monotonic()
            self.said_no_truth = False
            self.messages = 0
            self.wheel_speed = math.nan
            self.scan_speed = math.nan
            self.last_true = None          # (monotonic time, x, y) at the last check
            self.true_speed = math.nan
            self.out = open(csv, "a", buffering=1) if csv else None
            stamped = os.path.expanduser(str(p("stamped_csv", "").value))
            self.stamped = open(stamped, "a", buffering=1) if stamped else None
            if self.stamped is not None and self.stamped.tell() == 0:
                self.stamped.write("sim_t,x,y,z,yaw,roll,pitch\n")
            if self.out is not None and self.out.tell() == 0:
                self.out.write("t,true_x,true_y,true_yaw,amcl_x,amcl_y,amcl_yaw,error_m,"
                               "error_deg,true_speed,wheel_speed,scan_speed\n")
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.create_subscription(PoseStamped, "truth/pose", self.on_truth,
                                     qos_profile_sensor_data)
            self.create_subscription(Odometry, "wheel/odometry", self.on_wheels,
                                     qos_profile_sensor_data)
            self.create_subscription(Odometry, "scan/odometry", self.on_scan,
                                     qos_profile_sensor_data)
            # step L: what the robot says of its place, scored here against the truth
            self.located = None
            self.sure_but_off = 0.0        # seconds "sure" while more than warn_m off
            self.create_subscription(
                String, "localization/state", self.on_located,
                QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
            self.create_timer(0.5, self.check)
            self.get_logger().info(
                f"comparing {self.map_frame} -> {self.base_frame} with Gazebo's pose of "
                f"{self.model} ({self.source}; diagnosis only; map origin in the world: "
                f"{self.origin[0]:.2f}, {self.origin[1]:.2f}, "
                f"{math.degrees(self.origin[2]):.0f} deg)")

        def on_truth(self, msg):
            self.messages += 1
            t, r = msg.pose.position, msg.pose.orientation
            q = (r.x, r.y, r.z, r.w)
            self.truth = to_map((t.x, t.y, yaw_of(q)), self.origin)
            self.truth_t = time.monotonic()
            if self.stamped is not None:
                roll, pitch = roll_pitch_of(q)
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                self.stamped.write(f"{stamp:.3f},{self.truth[0]:.4f},{self.truth[1]:.4f},"
                                   f"{t.z:.4f},{self.truth[2]:.5f},{roll:.5f},{pitch:.5f}\n")

        def on_located(self, msg):
            self.located = msg.data

        def on_wheels(self, msg):
            self.wheel_speed = msg.twist.twist.linear.x

        def on_scan(self, msg):
            self.scan_speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

        def check(self):
            now = time.monotonic()
            if self.truth is None or now - self.truth_t > 2.0:
                if not self.said_no_truth and now - self.started > 30.0:
                    self.said_no_truth = True
                    self.get_logger().warning(
                        f"no pose of {self.model} from Gazebo on truth/pose in 30 s (the "
                        f"bridge part, Gazebo's PosePublisher): no comparison "
                        f"({self.messages} messages arrived)")
                return
            try:
                tf = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            except TransformException:
                return
            if self.last_true is not None and now > self.last_true[0]:
                self.true_speed = math.hypot(self.truth[0] - self.last_true[1],
                                             self.truth[1] - self.last_true[2]) / (
                                                 now - self.last_true[0])
            self.last_true = (now, self.truth[0], self.truth[1])
            t, r = tf.transform.translation, tf.transform.rotation
            amcl = (t.x, t.y, yaw_of((r.x, r.y, r.z, r.w)))
            metres, rad = error(self.truth, amcl)
            self.worst = max(self.worst, metres)
            if self.located == "sure" and metres > self.warn_m:
                self.sure_but_off += 0.5           # the timer's period
            if self.out is not None:
                # the node's clock: Gazebo's time since step 4, as every stamp in the run
                t_now = self.get_clock().now().nanoseconds * 1e-9
                self.out.write(f"{t_now:.2f},{self.truth[0]:.3f},{self.truth[1]:.3f},"
                               f"{self.truth[2]:.3f},{amcl[0]:.3f},{amcl[1]:.3f},"
                               f"{amcl[2]:.3f},{metres:.3f},{math.degrees(rad):.1f},"
                               f"{self.true_speed:.3f},{self.wheel_speed:.3f},"
                               f"{self.scan_speed:.3f}\n")
            if metres > self.warn_m and now - self.last_warn >= self.warn_every_s:
                self.last_warn = now
                self.get_logger().warning(
                    f"{self.source} is {metres:.2f} m and {math.degrees(rad):.0f} deg from the "
                    f"true position: true ({self.truth[0]:.2f}, {self.truth[1]:.2f}) "
                    f"{math.degrees(self.truth[2]):.0f} deg, {self.source} "
                    f"({amcl[0]:.2f}, {amcl[1]:.2f}) "
                    f"{math.degrees(amcl[2]):.0f} deg; speed true {self.true_speed:.2f} m/s, "
                    f"wheels {self.wheel_speed:.2f} m/s, lidar {self.scan_speed:.2f} m/s")
            if now - self.last_report >= self.report_s:
                self.last_report = now
                self.get_logger().info(
                    f"{self.source} error {metres:.2f} m, {math.degrees(rad):.0f} deg (worst "
                    f"{self.worst:.2f} m); true ({self.truth[0]:.2f}, {self.truth[1]:.2f})"
                    + ("" if self.located is None else
                       f"; it says {self.located} (sure while more than {self.warn_m:g} m off: "
                       f"{self.sure_but_off:.1f} s)"))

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
