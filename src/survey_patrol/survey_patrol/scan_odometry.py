"""The rover's lidar odometry: how far it moved between two lidar scans (scan matching, ICP).

Why: the rover turns by skidding, and its wheels do not measure that. Run 20261207_154321: a
turn on the spot of 175 deg (Nav2's spin) moved the rover 3.1 m in Gazebo, while the wheels'
mean speed was about 0.07 m/s (left -7 rad/s, right 9 rad/s). Before that, at 15:45:05, the rover
moved 2.2 m in a turn while the wheels gave 0.000 m/s; the map position (AMCL) then stayed
behind and was lost (7 to 9 m off). The lidar sees the walls move, slip or not.

  in   scan               sensor_msgs/LaserScan  the 2D lidar (frame rover/lidar_link)
  out  scan/odometry      nav_msgs/Odometry  twist only (vx, vy, turn rate in <id>/base_link);
                          robot_localization fuses vx and vy (config/ekf_rover.yaml)

Each scan is matched against the one before (point-to-line ICP). A match with too few points
that agree (min_inliers), or one faster than the rover can move (hardware.yaml rover.limits), is
not published: the EKF then uses the wheels, and the next match starts from no motion.

Which beams: beams about BEAM_SPACING_DEG apart (beam_step), from the lidar's own angle between
beams. A fixed "every 3rd beam" was right for the old lidar (0.25 deg) and wrong for the UGV
Rover's (0.8 deg): beams 2.4 deg apart lie up to 0.4 m apart on a rack 10 m away, the wall
directions from their neighbours were wrong, and in run 20261217_125137 a third of the matches
were off by more than 0.3 m/s (up to 2.4 m/s; every beam: none of 868).
The arithmetic (scan_points, normals, match, beam_step, plausible) has no ROS in it:
tests/test_dispatch.py.
"""

import math

import numpy as np


BEAM_SPACING_DEG = 0.75     # the beam spacing the matcher was tested with (0.25 deg x 3)
# a match may show up to 1.5 x the rover's top speed and turn rate (slip in a skid turn), + 0.1
SPEED_MARGIN = 1.5


def beam_step(increment_rad, spacing_deg=BEAM_SPACING_DEG):
    """Every how many beams to use, so that the beams used are about spacing_deg apart."""
    if not increment_rad or not math.isfinite(increment_rad):
        return 1
    return max(1, round(math.radians(spacing_deg) / abs(increment_rad)))


def plausible(motion, dt, max_speed, max_turn, margin=SPEED_MARGIN):
    """True when a match's motion (x, y, yaw in dt seconds) is one the rover can make: not
    faster than margin x its top speed (m/s, + 0.1) and turn rate (rad/s, + 0.1)."""
    x, y, th = motion
    return (math.hypot(x, y) / dt <= margin * max_speed + 0.1
            and abs(th) / dt <= margin * max_turn + 0.1)


def scan_points(ranges, angle_min, increment, lidar_x=0.1, step=3, range_min=0.15,
                range_max=12.0):
    """The scan's hits as an (N, 2) array in the rover's frame (base_link; the lidar is lidar_x m
    ahead of its centre). Every step-th beam; no hit, NaN and hits outside the range are left
    out."""
    r = np.asarray(ranges, dtype=float)[::step]
    a = angle_min + increment * step * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r, a = r[ok], a[ok]
    return np.column_stack((lidar_x + r * np.cos(a), r * np.sin(a)))


def _transform(points, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return points @ np.array([[c, s], [-s, c]]) + (x, y)


def normals(points, max_gap=0.3):
    """The wall direction at each point of a scan (in beam order): the unit normal of the line
    through its two neighbours, or NaN where a neighbour is missing or farther than max_gap."""
    n = np.full(points.shape, np.nan)
    if len(points) < 3:
        return n
    tangent = points[2:] - points[:-2]
    gap = np.maximum(np.linalg.norm(points[2:] - points[1:-1], axis=1),
                     np.linalg.norm(points[1:-1] - points[:-2], axis=1))
    length = np.linalg.norm(tangent, axis=1)
    ok = (gap < max_gap) & (length > 1e-6)
    n[1:-1][ok] = np.column_stack((-tangent[ok, 1], tangent[ok, 0])) / length[ok, None]
    return n


def match(prev, cur, guess=(0.0, 0.0, 0.0), iterations=20, max_d=0.5, inlier_d=0.05):
    """The rover's motion between two scans: (x, y, yaw) of where it is now, in the frame where it
    was (the pose that puts cur's points on prev's walls), and the share of cur's points within
    inlier_d of prev's walls after the match. Point-to-line ICP: a point may slide along a wall,
    so points sampled at other places on the same wall still match. None when fewer than 10
    points pair up or the walls do not fix the motion (a single straight wall)."""
    if len(prev) < 10 or len(cur) < 10:
        return None
    wall = normals(prev)
    has = np.isfinite(wall[:, 0])
    if has.sum() < 10:
        return None
    prev, wall = prev[has], wall[has]
    pose = np.array(guess, dtype=float)
    d = max_d
    for _ in range(iterations):
        moved = _transform(cur, pose)
        d2 = ((moved[:, None, :] - prev[None, :, :]) ** 2).sum(axis=2)
        nearest = d2.argmin(axis=1)
        close = d2[np.arange(len(cur)), nearest] < d * d
        if close.sum() < 10:
            return None
        m, b, nv = moved[close], prev[nearest[close]], wall[nearest[close]]
        r = ((m - b) * nv).sum(axis=1)
        j = np.column_stack((nv[:, 0], nv[:, 1], nv[:, 1] * m[:, 0] - nv[:, 0] * m[:, 1]))
        h = j.T @ j
        if np.linalg.cond(h) > 1e6:
            return None
        step = np.linalg.solve(h, -j.T @ r)
        c, s = math.cos(step[2]), math.sin(step[2])
        pose = np.array([c * pose[0] - s * pose[1] + step[0],
                         s * pose[0] + c * pose[1] + step[1], pose[2] + step[2]])
        d = max(4.0 * inlier_d, d * 0.7)
        if np.abs(step).sum() < 1e-6:
            break
    moved = _transform(cur, pose)
    d2 = ((moved[:, None, :] - prev[None, :, :]) ** 2).sum(axis=2)
    nearest = d2.argmin(axis=1)
    off = np.abs(((moved - prev[nearest]) * wall[nearest]).sum(axis=1))
    return (float(pose[0]), float(pose[1]), float(pose[2])), float((off < inlier_d).mean())


def main(args=None):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class ScanOdometry(Node):
        def __init__(self):
            super().__init__("scan_odometry")
            prefix = self.get_namespace().strip("/")
            p = self.declare_parameter
            self.odom_frame = str(p("odom_frame", f"{prefix}/odom").value)
            self.base_frame = str(p("base_frame", f"{prefix}/base_link").value)
            self.lidar_x = float(p("lidar_x", 0.1).value)
            self.max_speed = float(p("max_speed", 0.5).value)       # m/s, hardware.yaml
            self.max_turn = float(p("max_turn", 0.8).value)         # rad/s, hardware.yaml
            self.min_inliers = float(p("min_inliers", 0.6).value)
            self.speed_variance = float(p("speed_variance", 0.0025).value)
            self.prev, self.prev_t = None, None
            self.velocity = (0.0, 0.0, 0.0)
            self.rejected = 0
            self.pub = self.create_publisher(Odometry, "scan/odometry", 10)
            self.create_subscription(LaserScan, "scan", self.on_scan,
                                     qos_profile_sensor_data)

        def on_scan(self, msg):
            points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, self.lidar_x,
                                 beam_step(msg.angle_increment), max(msg.range_min, 0.15),
                                 msg.range_max)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            prev, prev_t = self.prev, self.prev_t
            self.prev, self.prev_t = points, t
            if prev is None or not 0.02 < t - prev_t < 0.5:
                return
            dt = t - prev_t
            guess = tuple(v * dt for v in self.velocity)
            found = match(prev, points, guess)
            if (found is None or found[1] < self.min_inliers
                    or not plausible(found[0], dt, self.max_speed, self.max_turn)):
                self.rejected += 1
                self.velocity = (0.0, 0.0, 0.0)     # the next match starts from no motion
                if self.rejected in (1, 10, 100) or self.rejected % 1000 == 0:
                    if found is None:
                        share = "no match"
                    elif found[1] < self.min_inliers:
                        share = f"{found[1]:.0%} of points agree"
                    else:
                        share = (f"{math.hypot(*found[0][:2]) / dt:.1f} m/s: faster than the "
                                 "rover can move")
                    self.get_logger().warning(
                        f"scan match rejected ({share}; {self.rejected} so far): the wheels "
                        "alone give the speed")
                return
            (x, y, th), _ = found
            # the motion is in the frame of the earlier pose; at 10 Hz the turn in between is
            # small, so the speed in base_link is the motion / dt
            self.velocity = (x / dt, y / dt, th / dt)
            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.odom_frame
            out.child_frame_id = self.base_frame
            out.twist.twist.linear.x, out.twist.twist.linear.y = self.velocity[0], self.velocity[1]
            out.twist.twist.angular.z = self.velocity[2]
            cov = [0.0] * 36
            cov[0] = cov[7] = self.speed_variance
            cov[35] = 0.01
            for i in (14, 21, 28):
                cov[i] = 1e3               # not measured
            out.twist.covariance = cov
            self.pub.publish(out)

    rclpy.init(args=args)
    node = ScanOdometry()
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
