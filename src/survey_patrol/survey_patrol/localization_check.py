"""Says whether the rover knows where it is (step L): sure, unsure or lost. Runs on the rover,
next to AMCL (launch/rover_localization.launch.py). The rules: survey_patrol/localization.py.

  in   scan                  sensor_msgs/LaserScan  the rover's lidar
       map                   nav_msgs/OccupancyGrid  the rover's map (map_server, latched)
       amcl_pose             geometry_msgs/PoseWithCovarianceStamped  AMCL's spread
       /tf                   map -> the lidar, at the scan's time (AMCL, the EKF, the mount)
  out  localization/state    std_msgs/String (latched)  sure, unsure, lost. rover_pilot stops the
                             rover while lost; the dispatcher takes a close-up only when sure
  calls
       request_nomotion_update  std_srvs/Empty  AMCL's: once a second while unsure. AMCL
                             updates only after the rover moved (update_min_d); a rover standing
                             unsure would wait for nothing. Not while lost: the scan does not
                             fit the map then, and AMCL forced to use it moves to a wrong place
                             (run 20261218_101632: a box over the lidar, AMCL moved 0.7 m and the
                             points on the box looked like a wall). A lost rover becomes sure
                             again when its scan fits the map at AMCL's pose (the cover is
                             taken off), else a person must check it

Each change of state is one log line with its reason; every 10 s a line with the share of the
lidar's points on the walls, how often the scan fixed the place in every direction, and AMCL's
spread, to check the limits on a run.
"""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from survey_patrol import hardware
from survey_patrol import localization as L

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
REPORT_S = 10.0
PENDING = 5            # scans kept while their transform is awaited
WAIT_TF_S = 0.5        # ... for at most this long


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LocalizationCheck(Node):
    def __init__(self):
        super().__init__("localization_check")
        self.hw = hardware.load()
        self.ns = self.get_namespace().strip("/")
        self.map_frame = f"{self.ns}/map"
        self.near, self.tight, self.origin, self.res, self.lim = None, None, None, None, None
        self.spread = None
        self.hold = None
        self.last_scan_s = None
        self.pending = []           # scans whose transform has not arrived yet
        self.shares, self.spreads, self.fixed = [], [], []
        self.reason = "waiting for the map and the first scan"
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(String, "localization/state", LATCHED)
        self.create_subscription(OccupancyGrid, "map", self.on_map, LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_amcl, LATCHED)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)
        self.create_timer(REPORT_S, self.report)
        self.nomotion = self.create_client(Empty, "request_nomotion_update")
        self.create_timer(1.0, self.ask_amcl)
        self.pub.publish(String(data=L.UNSURE))
        self.get_logger().info("localization: unsure (waiting for the map and the first scan)")

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        i = msg.info
        self.res = i.resolution
        self.origin = (i.origin.position.x, i.origin.position.y)
        self.lim = L.limits(self.hw, self.res)
        self.near = L.near_walls(msg.data, i.width, i.height, self.res, self.lim["near_m"])
        self.tight = L.near_walls(msg.data, i.width, i.height, self.res, self.lim["tight_m"])
        self.hold = L.Hold(self.lim["hold_s"], self.lim["back_s"])
        self.get_logger().info(
            f"localization: limits from hardware.yaml: a point is on a wall within "
            f"{self.lim['near_m']:.2f} m; sure from {self.lim['share_sure']:.0%} of the points "
            f"on walls and the place known within {self.lim['keep_away_m']:.2f} m (by the scan, "
            f"sliding it at {self.lim['tight_m']:.2f} m; or by AMCL's spread along a direction "
            f"the scan cannot fix); lost below "
            f"{self.lim['share_lost']:.0%}, under {self.lim['min_points']} points, or no scan "
            f"for {self.lim['scan_timeout_s']:g} s; points inside the rover's footprint "
            f"({2 * self.lim['body'][3]:.2f} x {2 * self.lim['body'][4]:.2f} m) left out; lost "
            f"when the scan turned {L.TURN_MIN_DEG} deg or more fits {self.lim['turn_margin']:.0%} "
            f"better (AMCL's heading wrong)")

    def on_amcl(self, msg):
        self.spread = L.spread_m(msg.pose.covariance)

    def on_scan(self, msg):
        if self.near is not None:
            self.pending = self.pending[-(PENDING - 1):] + [msg]
            self.place_pending()

    def place_pending(self):
        """Each waiting scan placed at the lidar's pose when it was taken (a pose of later
        blurs the scan in a turn); the odometry's transform comes a little after the scan."""
        left = []
        for msg in self.pending:
            stamp = Time.from_msg(msg.header.stamp)
            try:
                tf = self.tf.lookup_transform(self.map_frame, msg.header.frame_id, stamp,
                                              timeout=Duration(seconds=0.0))
            except TransformException:
                if (self.get_clock().now() - stamp).nanoseconds * 1e-9 < WAIT_TF_S:
                    left.append(msg)
                continue
            self.place(msg, tf)
        self.pending = left

    def place(self, msg, tf):
        t, q = tf.transform.translation, tf.transform.rotation
        points = L.scan_in_map(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                               msg.range_max, (t.x, t.y, yaw_of(q)), self.lim["body"])
        share = L.share_on_walls(points, self.near, self.origin, self.res)
        pins = L.pinning(points, self.tight, self.origin, self.res, self.lim["tight_m"],
                         self.lim["keep_away_m"], self.lim["min_points"])
        self.shares.append(share)
        self.fixed.append(all(fixed for _, fixed, _ in pins))
        if self.spread is not None:
            self.spreads.append(self.spread)
        self.last_scan_s = self.now_s()
        turn = L.best_turn(points, (t.x, t.y), self.near, self.origin, self.res)
        state, self.reason = L.judge(share, len(points), self.spread, pins, self.lim, turn)
        self.update(state)

    def tick(self):
        if self.pending:
            self.place_pending()
        if self.hold is None or self.last_scan_s is None:
            return
        quiet = self.now_s() - self.last_scan_s
        if quiet > self.lim["scan_timeout_s"]:
            self.reason = f"no lidar scan placed on the map for {quiet:.1f} s"
            self.update(L.LOST)

    def ask_amcl(self):
        unsure = self.hold is not None and self.hold.state == L.UNSURE
        if unsure and self.nomotion.service_is_ready():
            self.nomotion.call_async(Empty.Request())

    def update(self, state):
        before = self.hold.state
        if self.hold.update(self.now_s(), state):
            line = f"localization: {before} -> {self.hold.state}: {self.reason}"
            if self.hold.state == L.SURE:
                self.get_logger().info(line)
            else:
                self.get_logger().warning(line)
            self.pub.publish(String(data=self.hold.state))

    def report(self):
        if self.hold is None:
            return
        if self.shares:
            s = sorted(self.shares)
            spread = (f"AMCL's spread max {max(self.spreads):.2f} m" if self.spreads
                      else "no spread from AMCL yet")
            self.get_logger().info(
                f"localization: {self.hold.state}; {len(s)} scans in {REPORT_S:g} s, points on "
                f"walls median {s[len(s) // 2]:.0%}, lowest {s[0]:.0%}; the place fixed by the "
                f"scan in every direction in {sum(self.fixed) / len(self.fixed):.0%} of them; "
                f"{spread}")
        else:
            self.get_logger().info(f"localization: {self.hold.state}; no scan placed on the "
                                   f"map in {REPORT_S:g} s ({self.reason})")
        self.shares, self.spreads, self.fixed = [], [], []


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
