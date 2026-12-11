"""pose_recorder: writes a method's poses to TUM files, for the offline comparison (docs/PLAN.md
part 1, step 3; screening/compare.py scores them).

  in   odom                   nav_msgs/Odometry: the method's odometry (RTAB-Map: icp_odom)
       /tf                    map_frame -> base_frame: the pose with the loop closures, as the
                              drone would fly on it
       map_path               nav_msgs/Path: the method's optimized path (RTAB-Map: mapPath)
  out  <out_dir>/odom.tum     one line per odometry message: t x y z qx qy qz qw (TUM format, the
                              time is the message's Gazebo time)
       <out_dir>/map.tum      the map frame's pose at the same moments (when /tf has it)
       <out_dir>/final.tum    the last optimized path received (written again on each new one)

Each line is written and flushed at once, so a stopped replay keeps what it had.
"""
import os

import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def tum_line(t, p, q):
    return "%.6f %.4f %.4f %.4f %.6f %.6f %.6f %.6f\n" % (t, p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class PoseRecorder(Node):
    def __init__(self):
        super().__init__("pose_recorder")
        self.out = os.path.expanduser(self.declare_parameter("out_dir", ".").value)
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        os.makedirs(self.out, exist_ok=True)
        self.odom_file = open(os.path.join(self.out, "odom.tum"), "w")
        self.map_file = open(os.path.join(self.out, "map.tum"), "w")
        self.counts = {"odom": 0, "map": 0, "paths": 0}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        any_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, "odom", self.on_odom, any_qos)
        self.create_subscription(Path, "map_path", self.on_path, 10)
        self.create_timer(30.0, self.report)

    def on_odom(self, msg):
        t = stamp_s(msg.header.stamp)
        pose = msg.pose.pose
        self.odom_file.write(tum_line(t, pose.position, pose.orientation))
        self.odom_file.flush()
        self.counts["odom"] += 1
        try:
            tf = self.buffer.lookup_transform(self.map_frame, self.base_frame,
                                              Time.from_msg(msg.header.stamp),
                                              timeout=Duration(seconds=0.05))
        except TransformException:
            return
        self.map_file.write(tum_line(t, tf.transform.translation, tf.transform.rotation))
        self.map_file.flush()
        self.counts["map"] += 1

    def on_path(self, msg):
        self.counts["paths"] += 1
        lines = [tum_line(stamp_s(p.header.stamp), p.pose.position, p.pose.orientation)
                 for p in msg.poses]
        tmp = os.path.join(self.out, "final.tum.tmp")
        with open(tmp, "w") as handle:
            handle.writelines(lines)
        os.replace(tmp, os.path.join(self.out, "final.tum"))

    def report(self):
        self.get_logger().info("poses so far: %(odom)d odometry, %(map)d map, "
                               "%(paths)d optimized paths" % self.counts)


def main(args=None):
    rclpy.init(args=args)
    node = PoseRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.report()
        node.odom_file.close()
        node.map_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
