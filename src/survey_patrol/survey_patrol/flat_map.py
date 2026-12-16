"""The drone's flat map for Nav2 and explore_lite (docs/PLAN.md part 1, step 5a).

  in   scan          sensor_msgs/LaserScan  the level slice of the 3D lidar at the flying height
                                            (pointcloud_to_laserscan, frame drone/base_link)
       /tf           <id>/map -> the scan's frame: MOLA's pose (mola_frames)
  out  map           nav_msgs/OccupancyGrid  the map, every publish_s (transient local, as a
                                            map server's): -1 unknown, 0 free, 100 occupied
       flat_map/freeze  std_srvs/Trigger    take no more scans (the survey, once landed: the
                                            scans near the floor would mark the dock's
                                            surroundings as walls)

An occupancy grid in log-odds, the standard method (Thrun, Burgard, Fox, Probabilistic
Robotics, ch. 9): each beam lowers the odds of the cells it passes through and raises the odds
of the cell it ends in. The pose of each scan is MOLA's: this node does no scan matching, so it
cannot move the drone's position (slam_toolbox's jumps, design gaps B1 and C5, came from its
scan matching on the slice). The map grows as the drone flies.

The numbers and why:
  resolution_m 0.05      as Nav2's costmaps for the drone (config/nav2_drone.yaml) and the map
                         slam_toolbox made before
  hit 0.7, miss 0.4      the probabilities of one hit and one pass, and the clamps 0.12 / 0.97:
  clamp 0.12 .. 0.97     OctoMap's defaults (octomap_server), which are the standard ones; a
                         cell needs a few passes to turn free again after a hit
  free_range_m 15        the free space a beam marks: further, one beam's angle (0.7 deg) spreads
                         wider than a cell; the hit is still marked up to the lidar's range
  scan_every 2           every second scan (5 a second at the lidar's 10): enough at the drone's
                         0.5 m/s, half the processor time
"""

import array
import math

import numpy as np


def logodds(p):
    return math.log(p / (1.0 - p))


class FlatMap:
    """A growing log-odds grid. Pure numpy: the tests use it without ROS."""

    def __init__(self, resolution=0.05, hit=0.7, miss=0.4, clamp=(0.12, 0.97),
                 free_range=15.0, margin=5.0):
        self.res = resolution
        self.l_hit, self.l_miss = logodds(hit), logodds(miss)
        self.l_min, self.l_max = logodds(clamp[0]), logodds(clamp[1])
        self.free_range = free_range
        self.margin = margin
        self.origin = None                 # (x, y) of cell (0, 0)'s corner
        self.grid = np.zeros((0, 0), dtype=np.float32)    # log-odds, rows = y
        self.seen = np.zeros((0, 0), dtype=bool)
        self.version = 0

    def _fit(self, xs, ys):
        """Grow the grid so that the points fit, with margin to spare."""
        lo_x, hi_x = float(np.min(xs)), float(np.max(xs))
        lo_y, hi_y = float(np.min(ys)), float(np.max(ys))
        if self.origin is None:
            self.origin = (math.floor((lo_x - self.margin) / self.res) * self.res,
                           math.floor((lo_y - self.margin) / self.res) * self.res)
            w = int(math.ceil((hi_x + self.margin - self.origin[0]) / self.res))
            h = int(math.ceil((hi_y + self.margin - self.origin[1]) / self.res))
            self.grid = np.zeros((h, w), dtype=np.float32)
            self.seen = np.zeros((h, w), dtype=bool)
            return
        h, w = self.grid.shape
        ox, oy = self.origin
        add_left = max(0, int(math.ceil((ox - lo_x) / self.res)))
        add_down = max(0, int(math.ceil((oy - lo_y) / self.res)))
        add_right = max(0, int(math.ceil((hi_x - (ox + w * self.res)) / self.res)) + 1)
        add_up = max(0, int(math.ceil((hi_y - (oy + h * self.res)) / self.res)) + 1)
        if not (add_left or add_down or add_right or add_up):
            return
        pad = int(self.margin / self.res)     # grow in steps, not one cell at a time
        add_left, add_down = (a + pad if a else 0 for a in (add_left, add_down))
        add_right, add_up = (a + pad if a else 0 for a in (add_right, add_up))
        self.grid = np.pad(self.grid, ((add_down, add_up), (add_left, add_right)))
        self.seen = np.pad(self.seen, ((add_down, add_up), (add_left, add_right)))
        self.origin = (ox - add_left * self.res, oy - add_down * self.res)

    def _cells(self, xs, ys):
        cols = np.floor((xs - self.origin[0]) / self.res).astype(np.int64)
        rows = np.floor((ys - self.origin[1]) / self.res).astype(np.int64)
        return rows * self.grid.shape[1] + cols

    def add_scan(self, pose, angles, ranges, range_min, range_max):
        """One scan from pose (x, y, yaw) in the map: angles and ranges of its beams."""
        x, y, yaw = pose
        angles = np.asarray(angles, dtype=np.float64)
        ranges = np.asarray(ranges, dtype=np.float64)
        # no return (inf, use_inf) is free space up to free_range; NaN is no measurement
        valid = ~np.isnan(ranges) & (ranges >= range_min)
        hit = valid & np.isfinite(ranges) & (ranges < range_max)
        a = angles[valid] + yaw
        r = np.minimum(ranges[valid], self.free_range)
        if a.size == 0:
            return
        # the free part of each beam: samples every half cell, up to half a cell before its end
        step = self.res * 0.5
        t = np.arange(0.0, self.free_range, step)
        use = t[None, :] < (r[:, None] - self.res * 0.5)
        fx = (x + np.cos(a)[:, None] * t[None, :])[use]
        fy = (y + np.sin(a)[:, None] * t[None, :])[use]
        ah = angles[hit] + yaw
        hx = x + np.cos(ah) * ranges[hit]
        hy = y + np.sin(ah) * ranges[hit]
        ends_x = np.concatenate([fx, hx, [x]])
        ends_y = np.concatenate([fy, hy, [y]])
        self._fit(ends_x, ends_y)
        flat = self.grid.reshape(-1)
        seen = self.seen.reshape(-1)
        hits = np.unique(self._cells(hx, hy))
        free = np.setdiff1d(np.unique(self._cells(fx, fy)), hits, assume_unique=True)
        flat[free] = np.maximum(flat[free] + self.l_miss, self.l_min)
        flat[hits] = np.minimum(flat[hits] + self.l_hit, self.l_max)
        seen[free] = True
        seen[hits] = True
        self.version += 1

    def occupancy(self):
        """int8 rows (y) x cols: -1 unknown, 0 free, 100 occupied (nav_msgs/OccupancyGrid)."""
        out = np.full(self.grid.shape, -1, dtype=np.int8)
        out[self.seen & (self.grid <= 0.0)] = 0
        out[self.seen & (self.grid > 0.0)] = 100
        return out

    def known_m2(self):
        return float(np.count_nonzero(self.seen)) * self.res * self.res


def main(args=None):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformException, TransformListener

    from survey_patrol.mola_frames import pose2d_of

    class FlatMapNode(Node):
        def __init__(self):
            super().__init__("flat_map")
            prefix = self.get_namespace().strip("/")
            p = self.declare_parameter
            self.map_frame = str(p("map_frame", f"{prefix}/map").value)
            self.flat = FlatMap(resolution=float(p("resolution_m", 0.05).value),
                                free_range=float(p("free_range_m", 15.0).value))
            self.scan_every = max(1, int(p("scan_every", 2).value))
            self.frozen = False
            self.count = 0
            self.used = 0
            self.dropped = 0
            self.waiting = []        # scans whose pose is not in the TF yet
            self.published = -1
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.pub = self.create_publisher(OccupancyGrid, "map", latched)
            self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
            self.create_service(Trigger, "flat_map/freeze", self.on_freeze)
            self.create_timer(0.05, self.drain)
            self.create_timer(float(p("publish_s", 1.0).value), self.publish)
            self.create_timer(30.0, self.report)

        def on_scan(self, msg):
            self.count += 1
            if self.frozen or self.count % self.scan_every:
                return
            self.waiting.append(msg)

        def drain(self):
            now = self.get_clock().now()
            keep = []
            for msg in self.waiting:
                stamp = Time.from_msg(msg.header.stamp)
                try:
                    tf = self.buffer.lookup_transform(self.map_frame, msg.header.frame_id, stamp)
                except TransformException:
                    if now - stamp < Duration(seconds=1.0):
                        keep.append(msg)       # its pose may still come; older: dropped
                    else:
                        self.dropped += 1
                    continue
                n = len(msg.ranges)
                angles = msg.angle_min + msg.angle_increment * np.arange(n)
                self.flat.add_scan(pose2d_of(tf.transform), angles, msg.ranges,
                                   msg.range_min, msg.range_max)
                self.used += 1
            self.waiting = keep

        def publish(self):
            if self.flat.origin is None or self.published == self.flat.version:
                return
            grid = self.flat.occupancy()
            msg = OccupancyGrid()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.map_frame
            msg.info.resolution = self.flat.res
            msg.info.height, msg.info.width = grid.shape
            msg.info.origin.position.x, msg.info.origin.position.y = self.flat.origin
            msg.info.origin.orientation.w = 1.0
            msg.data = array.array("b", grid.tobytes())    # fast for a big grid
            self.pub.publish(msg)
            self.published = self.flat.version

        def on_freeze(self, _request, response):
            self.frozen = True
            self.waiting = []
            response.success = True
            response.message = "the flat map takes no more scans"
            self.get_logger().info(response.message)
            return response

        def report(self):
            self.get_logger().info(f"{self.used} scans in the map ({self.count} received, "
                                   f"{self.dropped} dropped: no pose at their moment), "
                                   f"{self.flat.known_m2():.0f} m2 known"
                                   + (" (frozen)" if self.frozen else ""))

    rclpy.init(args=args)
    node = FlatMapNode()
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
