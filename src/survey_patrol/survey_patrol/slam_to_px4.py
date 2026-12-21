"""Sends the drone's SLAM pose to PX4 as "external vision", and says when PX4 uses it (step 2).

  in   /tf                         <id>/mola_map -> <id>/mola_base_link: MOLA's own pose, once
                                   per lidar scan, stamped when the scan was taken
       mavros/local_position/pose  geometry_msgs/PoseStamped  PX4's own position
  out  mavros/vision_pose/pose     geometry_msgs/PoseStamped  MOLA's pose on the floor (x, y,
                                   heading) in <id>/map, once per new MOLA pose, with MOLA's
                                   stamp. MAVROS's vision_pose plugin sends it to PX4
                                   (VISION_POSITION_ESTIMATE); PX4's EKF fuses its horizontal
                                   position and heading at that moment (EKF2_EV_CTRL 9,
                                   scripts/sim.sh)
       slam/px4_agrees             std_msgs/Bool, twice a second: PX4's position has stayed close
                                   to the SLAM pose for agree_hold_s. PX4 publishes a position
                                   even while it has none it trusts: only this says that it
                                   really flies on the SLAM pose. The pilot takes off only then,
                                   and holds (then lands) when it turns false.
                                   Once it agrees, it stays so until PX4 is keep_distance_m or
                                   keep_yaw_deg away. keep_distance_m is the drone's position
                                   margin (hardware.yaml drone.body.position_margin): Nav2 keeps
                                   that much room for an error of the position, so PX4 may not
                                   fly further than that from the SLAM pose.

Why MOLA's own pose and not <id>/map -> <id>/base_link (docs/PLAN.md 0.5b, V1): between two
MOLA poses, <id>/odom -> <id>/base_link moves with PX4's own velocity (robot_localization). Sent
30 times a second, two samples of three told PX4 its own motion back. In run 20261221_133258 PX4's
speed estimate fell behind the true speed in a turn (0.4 against 0.9 m/s); the samples followed
PX4, its position slid 0.45 m from MOLA's, and the drone hit a rack. MOLA's pose alone is a
measurement PX4 does not make itself.

The gap is measured at MOLA's moment (PX4's pose when the scan was taken, flight.PoseHistory),
so the drone's motion in the time MOLA needs does not count as a gap.

Why not MAVROS's own TF listener (vision_pose tf/listen): it is switched on by a parameter whose
name differs from px4_config.yaml's (tf.listen), and it waits up to 3 s inside a timer. A plain
lookup here is easier to see in the log.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from survey_patrol.flight import Agreement, PoseHistory, yaw_of
from survey_patrol.silent_topic import SilentTopic


class SlamToPx4(Node):
    def __init__(self):
        super().__init__("slam_to_px4")
        prefix = self.get_namespace().strip("/")
        p = self.declare_parameter
        self.map_frame = p("map_frame", f"{prefix}/map").value
        self.mola_map = p("mola_map_frame", f"{prefix}/mola_map").value
        self.mola_base = p("mola_base_frame", f"{prefix}/mola_base_link").value
        rate = float(p("rate_hz", 30.0).value)      # how often to look for a new MOLA pose
        self.agreement = Agreement(float(p("agree_distance_m", 0.3).value),
                                   math.radians(float(p("agree_yaw_deg", 10.0).value)),
                                   float(p("agree_hold_s", 2.0).value),
                                   float(p("keep_distance_m", 0.1).value),
                                   math.radians(float(p("keep_yaw_deg", 30.0).value)))
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.vision = self.create_publisher(PoseStamped, "mavros/vision_pose/pose", 10)
        self.agree_pub = self.create_publisher(Bool, "slam/px4_agrees", 10)
        self.prefix = prefix
        self.px4_sub = self.create_subscription(PoseStamped, "mavros/local_position/pose",
                                                self.on_px4, qos_profile_sensor_data)
        self.px4_silence = SilentTopic(time.monotonic())
        self.create_timer(2.0, self.watch_px4)
        self.create_timer(1.0 / max(1.0, rate), self.send)
        self.create_timer(0.5, self.publish_agreement)
        self.create_timer(10.0, self.report)
        self.slam = None               # the last SLAM pose (x, y, yaw)
        self.last_stamp = None
        self.sent = 0
        self.px4_seen = None
        self.px4_pose = None           # PX4's pose at the last SLAM pose's moment (x, y, yaw)
        self.px4_history = PoseHistory()
        self.said = None
        self.get_logger().info(f"waiting for the SLAM pose ({self.mola_map} -> "
                               f"{self.mola_base}) ...")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self):
        try:
            tf = self.buffer.lookup_transform(self.mola_map, self.mola_base, Time())
        except TransformException:
            return
        stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
        if stamp == self.last_stamp:
            return                     # no new MOLA pose
        if self.last_stamp is None:
            self.get_logger().info("MOLA's pose arrived: sending it to PX4")
        self.last_stamp = stamp
        msg = PoseStamped()
        msg.header.stamp = tf.header.stamp
        msg.header.frame_id = self.map_frame   # <id>/map is MOLA's map on the floor (mola_frames)
        tr, rot = tf.transform.translation, tf.transform.rotation
        yaw = yaw_of(rot)
        msg.pose.position.x, msg.pose.position.y = tr.x, tr.y
        msg.pose.position.z = 0.0      # not fused: height comes from the barometer
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.vision.publish(msg)
        self.slam = (tr.x, tr.y, yaw)
        self.sent += 1
        px4 = self.px4_history.at(Time.from_msg(tf.header.stamp).nanoseconds * 1e-9)
        if px4 is not None:
            self.px4_pose = px4
            self.agreement.update(self.now(), px4, self.slam)

    def on_px4(self, msg):
        self.px4_silence.got()
        self.px4_seen = self.now()
        p = msg.pose
        self.px4_history.add(self.px4_seen, (p.position.x, p.position.y, yaw_of(p.orientation)))

    def publish_agreement(self):
        t = self.now()
        fresh = self.px4_seen is not None and t - self.px4_seen < 1.0
        agrees = fresh and self.slam is not None and self.agreement.agrees(t)
        self.agree_pub.publish(Bool(data=bool(agrees)))
        state = "agree" if agrees else ("differ" if fresh and self.slam is not None else None)
        if state == self.said or (state == "differ" and self.agreement.since is not None):
            return
        if state == "agree":
            self.get_logger().info("PX4 uses the SLAM position (its own stays close to it)")
        elif state == "differ":
            self.get_logger().warning(
                f"PX4's position is {self.agreement.last_distance_m:.2f} m and "
                f"{math.degrees(self.agreement.last_yaw_rad):.0f} deg from the SLAM pose: PX4 "
                "does not use it (yet). " + self.both())
        self.said = state

    def both(self):
        """Both poses, so a log shows which one moved."""
        if self.px4_pose is None or self.slam is None:
            return ""
        px, py, pyaw = self.px4_pose
        sx, sy, syaw = self.slam
        return (f"PX4 ({px:.2f}, {py:.2f}) {math.degrees(pyaw):.0f} deg, "
                f"SLAM ({sx:.2f}, {sy:.2f}) {math.degrees(syaw):.0f} deg")

    def watch_px4(self):
        topic = f"/{self.prefix}/mavros/local_position/pose"
        if not self.px4_silence.check(time.monotonic(), self.count_publishers(topic)):
            return
        self.get_logger().error(
            f"{topic} has a publisher, but no message reached this node in "
            f"{time.monotonic() - self.px4_silence.start:.0f} s (a ROS 2 startup race, run "
            "20261216_134751): making the subscription again. If this repeats: ./run stop, "
            "then ./run")
        self.destroy_subscription(self.px4_sub)
        self.px4_sub = self.create_subscription(PoseStamped, "mavros/local_position/pose",
                                                self.on_px4, qos_profile_sensor_data)

    def report(self):
        if self.slam is None:
            self.get_logger().info(f"still no SLAM pose ({self.mola_map} -> {self.mola_base}):"
                                   " is the SLAM running? (the slam_drone part: MOLA)")
            return
        x, y, yaw = self.slam
        self.get_logger().info(f"SLAM pose ({x:.2f}, {y:.2f}) m, {math.degrees(yaw):.0f} deg; "
                               f"{self.sent} sent to PX4 in 10 s")
        self.sent = 0


def main(args=None):
    rclpy.init(args=args)
    node = SlamToPx4()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
