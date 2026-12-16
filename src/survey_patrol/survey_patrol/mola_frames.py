"""Puts MOLA's pose into the drone's frames (docs/PLAN.md part 1, step 5a).

  in   /tf   <id>/mola_map -> <id>/mola_base_link   MOLA's lidar odometry: the drone's pose in 3D,
                                                    from the lidar and the IMU only
             <id>/odom -> <id>/base_link            robot_localization (PX4's velocities)
  out  /tf   <id>/map -> <id>/odom                  so that <id>/map -> <id>/base_link is MOLA's
                                                    pose on the floor: x, y and heading

What everything else uses stays as it was: drone/map -> drone/odom -> drone/base_link, with
drone/base_link level and on the floor (the slice, Nav2, slam_to_px4, the survey). Only the
source of drone/map -> drone/odom changes: MOLA in place of slam_toolbox. MOLA's height and tilt
are not put in: drone/base_link is a level frame on the floor (drone_frames adds PX4's height and
tilt below the lidar).

MOLA's map starts where MOLA's first pose was: the drone on its dock, heading as it stands. That
is where slam_toolbox's map started too, so drone/map keeps its meaning.

The transform is stamped future_s ahead, as slam_toolbox did (transform_timeout 0.2 s): a lookup
of drone/map -> drone/base_link at the newest odometry must not need a transform from the future.
Before MOLA's first pose nothing is published: then no node gets a map position that no method
gave (slam_to_px4 sends nothing, the pilot does not take off).
"""

import math


def pose2d_of(transform):
    """(x, y, yaw) of a geometry_msgs Transform (its height and tilt left out)."""
    t, q = transform.translation, transform.rotation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return t.x, t.y, yaw


def compose(a, b):
    """a then b, 2D poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def map_to_odom(map_to_base, odom_to_base):
    """The transform map -> odom that makes map -> odom -> base equal map_to_base."""
    return compose(map_to_base, inverse(odom_to_base))


def main(args=None):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

    class MolaFrames(Node):
        def __init__(self):
            super().__init__("mola_frames")
            prefix = self.get_namespace().strip("/")
            p = self.declare_parameter
            self.mola_map = str(p("mola_map_frame", f"{prefix}/mola_map").value)
            self.mola_base = str(p("mola_base_frame", f"{prefix}/mola_base_link").value)
            self.map = str(p("map_frame", f"{prefix}/map").value)
            self.odom = str(p("odom_frame", f"{prefix}/odom").value)
            self.base = str(p("base_frame", f"{prefix}/base_link").value)
            self.future = Duration(seconds=float(p("future_s", 0.2).value))
            self.stale_s = float(p("stale_s", 1.0).value)
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.broadcaster = TransformBroadcaster(self)
            self.correction = None      # map -> odom (x, y, yaw), from the newest MOLA pose
            self.mola_stamp = None
            self.mola_pose = None
            self.create_timer(1.0 / float(p("rate_hz", 20.0).value), self.tick)
            self.create_timer(10.0, self.report)
            self.get_logger().info(f"waiting for MOLA's pose ({self.mola_map} -> "
                                   f"{self.mola_base}) ...")

        def tick(self):
            try:
                mola = self.buffer.lookup_transform(self.mola_map, self.mola_base, Time())
            except TransformException:
                mola = None
            if mola is not None and (self.mola_stamp is None
                                     or Time.from_msg(mola.header.stamp) > self.mola_stamp):
                stamp = Time.from_msg(mola.header.stamp)
                try:    # the odometry at MOLA's moment; not there yet: the next tick again
                    odom = self.buffer.lookup_transform(self.odom, self.base, stamp)
                except TransformException:
                    odom = None
                if odom is not None:
                    if self.correction is None:
                        self.get_logger().info("MOLA's pose arrived: drone/map -> drone/odom "
                                               "is published from now on")
                    self.mola_pose = pose2d_of(mola.transform)
                    self.correction = map_to_odom(self.mola_pose, pose2d_of(odom.transform))
                    self.mola_stamp = stamp
            if self.correction is None:
                return
            x, y, yaw = self.correction
            msg = TransformStamped()
            msg.header.stamp = (self.get_clock().now() + self.future).to_msg()
            msg.header.frame_id = self.map
            msg.child_frame_id = self.odom
            msg.transform.translation.x, msg.transform.translation.y = x, y
            msg.transform.rotation.z = math.sin(yaw / 2)
            msg.transform.rotation.w = math.cos(yaw / 2)
            self.broadcaster.sendTransform(msg)

        def report(self):
            if self.mola_stamp is None:
                self.get_logger().info("still no MOLA pose: is MOLA running? (the slam_drone "
                                       "part's log: mola-cli)")
                return
            age = (self.get_clock().now() - self.mola_stamp).nanoseconds * 1e-9
            x, y, yaw = self.mola_pose
            text = f"MOLA pose ({x:.2f}, {y:.2f}) m, {math.degrees(yaw):.0f} deg"
            if age > self.stale_s:
                self.get_logger().warn(f"{text}: {age:.1f} s old, MOLA gives no new pose")
            else:
                self.get_logger().info(text)

    rclpy.init(args=args)
    node = MolaFrames()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
