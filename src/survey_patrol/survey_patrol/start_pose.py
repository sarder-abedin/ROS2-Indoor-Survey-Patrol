"""The rover's anchor at its dock (docs/PLAN.md, section 3): its map frame is the drone's only if
its SLAM map starts where the rover truly is.

    ros2 run survey_patrol start_pose --ros-args -r __ns:=/rover -p x:=0.0 -p y:=12.0 -p yaw:=0.0
    ros2 run survey_patrol start_pose --ros-args -r __ns:=/rover -p mode:=check ...

Why: slam_toolbox puts its map where the odometry is at its first scan. Run 20261208_100357: the
rover stood on its dock from the start of the simulation, its odometry crept 0.52 m in that time
(the lidar odometry's noise), and its whole SLAM map lay 0.52 m off the drone's for the run.

  mode set    (before SLAM starts) sets robot_localization's pose to the dock: the service
              set_pose (robot_localization/srv/SetPose, frame <id>/odom, stamped now), then
              waits until odometry/filtered is within tol_m of it. Exit 0 when it is; 1 when it
              is not after `tries` tries.
  mode check  (after SLAM starts) waits for <id>/map -> <id>/base_link and says how far it is
              from the dock. More than tol_m: a warning (the rover's map does not start on its
              dock). Exit 0 either way: a diagnosis, it stops nothing.
"""

import math
import sys
import time


def pose_error(a, b):
    """(metres, degrees) between two (x, y, yaw) poses."""
    turn = math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))
    return math.hypot(a[0] - b[0], a[1] - b[1]), math.degrees(abs(turn))


def yaw_of(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def main(args=None):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.time import Time
    from robot_localization.srv import SetPose
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init(args=args)
    node = Node("start_pose")
    p = node.declare_parameter
    dock = (float(p("x", 0.0).value), float(p("y", 0.0).value), float(p("yaw", 0.0).value))
    mode = str(p("mode", "set").value)
    tol_m = float(p("tol_m", 0.05).value)
    tries = int(p("tries", 3).value)
    wait_s = float(p("wait_s", 120.0).value)
    prefix = node.get_namespace().strip("/")
    log = node.get_logger()
    text = f"the dock ({dock[0]:.2f}, {dock[1]:.2f}) m, {math.degrees(dock[2]):.0f} deg"

    def spin_until(test, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if test():
                return True
        return False

    code = 0
    if mode == "set":
        odom = {}
        node.create_subscription(Odometry, "odometry/filtered",
                                 lambda m: odom.update(pose=m.pose.pose), 10)
        client = node.create_client(SetPose, "set_pose")
        code = 1
        for attempt in range(1, tries + 1):
            if not client.wait_for_service(timeout_sec=10.0):
                log.warning(f"try {attempt}: robot_localization's set_pose service is not there")
                continue
            request = SetPose.Request()
            request.pose.header.stamp = node.get_clock().now().to_msg()
            request.pose.header.frame_id = f"{prefix}/odom"
            pose = request.pose.pose.pose
            pose.position.x, pose.position.y = dock[0], dock[1]
            pose.orientation.z, pose.orientation.w = math.sin(dock[2] / 2), math.cos(dock[2] / 2)
            cov = [0.0] * 36
            cov[0] = cov[7] = cov[35] = 1e-6
            request.pose.pose.covariance = cov
            future = client.call_async(request)
            spin_until(future.done, 5.0)
            odom.clear()

            def there():
                if "pose" not in odom:
                    return False
                q = odom["pose"].orientation
                here = (odom["pose"].position.x, odom["pose"].position.y,
                        yaw_of((q.x, q.y, q.z, q.w)))
                metres, degrees = pose_error(here, dock)
                return metres <= tol_m and degrees <= 1.0
            if spin_until(there, 5.0):
                log.info(f"the odometry starts at {text}")
                code = 0
                break
            log.warning(f"try {attempt}: the odometry is not at {text} after set_pose")
    else:
        buffer = Buffer()
        TransformListener(buffer, node)
        found = {}

        def mapped():
            try:
                tf = buffer.lookup_transform(f"{prefix}/map", f"{prefix}/base_link", Time())
            except TransformException:
                return False
            t, r = tf.transform.translation, tf.transform.rotation
            found["pose"] = (t.x, t.y, yaw_of((r.x, r.y, r.z, r.w)))
            return True
        if not spin_until(mapped, wait_s):
            log.warning(f"no {prefix}/map -> {prefix}/base_link in {wait_s:.0f} s: the anchor "
                        "is not checked")
        else:
            metres, degrees = pose_error(found["pose"], dock)
            line = (f"the rover's map starts {metres:.3f} m and {degrees:.1f} deg from {text}")
            if metres <= tol_m and degrees <= 1.0:
                log.info(line)
            else:
                log.warning(line + f": more than {tol_m:g} m. Its map is not the drone's frame")
    node.destroy_node()
    rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
