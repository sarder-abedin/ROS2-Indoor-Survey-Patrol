"""The survey's 3D lidar keyframes (docs/PLAN.md, phase 0 and 1): while the drone flies, once each
`period_s`, the 3D lidar cloud in the map frame, thinned to one point per `voxel_m` cube, and the
lidar's pose. rosbag2 records them (launch/drone_survey.launch.py); the shared map
(screening/shared_map.py) builds its voxels from them after the survey.

  in   slam/points          sensor_msgs/PointCloud2  the 3D lidar in <id>/lidar3d_link, stamped
                            now (drone_frames)
       pilot/state          clouds only while "flying"
       /tf                  <id>/map -> <id>/lidar3d_link at the cloud's stamp
  out  survey/cloud         sensor_msgs/PointCloud2  x, y, z (float32) in <id>/map
       survey/cloud_origin  geometry_msgs/PoseStamped  the lidar's pose in <id>/map; the same
                            stamp as its cloud

Why not record the raw cloud: 512 x 32 points 10 times a second is about 5 MB/s. Thinned, once a
second, a 10-minute survey is about 50 MB.
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def rotation_matrix(q):
    """The 3 x 3 rotation (rows) of the unit quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def thin(points, np, origin, voxel_m=0.1, min_range_m=0.6, max_range_m=25.0):
    """The points (N x 3, map frame) without the drone's own body (nearer than min_range_m to the
    lidar at `origin`), without far ones, one per voxel_m cube (the first of each)."""
    if len(points) == 0:
        return points
    d = np.linalg.norm(points - np.asarray(origin), axis=1)
    points = points[(d >= min_range_m) & (d <= max_range_m)]
    if len(points) == 0:
        return points
    keys = np.floor(points / voxel_m).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(first)]


class SurveyCloud(Node):
    def __init__(self):
        super().__init__("survey_cloud")
        prefix = self.get_namespace().strip("/")
        p = self.declare_parameter
        self.map_frame = p("map_frame", f"{prefix}/map").value
        self.period_s = float(p("period_s", 1.0).value)
        self.voxel_m = float(p("voxel_m", 0.1).value)
        import numpy
        from sensor_msgs_py import point_cloud2
        self.np, self.pc2 = numpy, point_cloud2
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub_cloud = self.create_publisher(PointCloud2, "survey/cloud", 10)
        self.pub_origin = self.create_publisher(PoseStamped, "survey/cloud_origin", 10)
        self.create_subscription(PointCloud2, "slam/points", self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(String, "pilot/state", self.on_pilot, LATCHED)
        self.max_wait_s = float(p("max_wait_s", 0.5).value)
        self.flying = False
        self.last = None
        self.pending = None             # (received at, cloud) waiting for its TF
        self.sent = self.sent_30s = self.dropped = self.dropped_30s = 0
        self.create_timer(0.02, self.keyframe)
        self.create_timer(30.0, self.report)

    def on_pilot(self, msg):
        self.flying = msg.data == "flying"

    def on_cloud(self, msg):
        """Keep the newest cloud while flying, once each period_s; keyframe() sends it when the
        TF at its stamp is there."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self.flying or (self.last is not None and now - self.last < self.period_s):
            return
        if self.pending is None:
            self.pending = (now, msg)

    def keyframe(self):
        """Send the waiting cloud once the TF at its stamp has arrived. The cloud is stamped
        "now" (drone_frames), so the TF at that time arrives some ms LATER: a lookup at once
        fails ("extrapolation into the future"), and a lookup with a timeout in a callback waits
        for nothing (this executor is the one that receives the TF). Run 20261208_100357
        recorded no keyframe for that reason. A cloud without its TF after max_wait_s is
        dropped and counted."""
        if self.pending is None:
            return
        got, msg = self.pending
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = Time.from_msg(msg.header.stamp)
        if not self.buffer.can_transform(self.map_frame, msg.header.frame_id, stamp):
            if now - got > self.max_wait_s:
                self.pending = None
                self.dropped += 1
                self.dropped_30s += 1
            return
        self.pending = None
        try:
            tf = self.buffer.lookup_transform(self.map_frame, msg.header.frame_id, stamp)
        except TransformException:
            self.dropped += 1
            self.dropped_30s += 1
            return
        np = self.np
        local = self.pc2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
        local = np.asarray(local, dtype=np.float64).reshape(-1, 3)
        t, r = tf.transform.translation, tf.transform.rotation
        origin = (t.x, t.y, t.z)
        rot = np.array(rotation_matrix((r.x, r.y, r.z, r.w)))
        points = thin(local @ rot.T + np.array(origin), np, origin, self.voxel_m)
        self.last = got
        out = self.pc2.create_cloud_xyz32(
            Header(stamp=msg.header.stamp, frame_id=self.map_frame), points.tolist())
        pose = PoseStamped()
        pose.header = out.header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = origin
        pose.pose.orientation = r
        self.pub_origin.publish(pose)
        self.pub_cloud.publish(out)
        self.sent += 1
        self.sent_30s += 1

    def report(self):
        """Every 30 s while flying: the keyframes sent, and the clouds dropped (never silent)."""
        if self.sent_30s or self.dropped_30s:
            text = (f"{self.sent_30s} lidar keyframes in 30 s, {self.sent} in all; "
                    f"{self.dropped_30s} dropped (no {self.map_frame} TF at the cloud's stamp "
                    f"within {self.max_wait_s:g} s), {self.dropped} in all")
            if self.sent_30s:
                self.get_logger().info(text)
            else:
                self.get_logger().warning(text)
        elif self.flying:
            self.get_logger().warning("flying, but no lidar cloud on slam/points in 30 s")
        self.sent_30s = self.dropped_30s = 0


def main(args=None):
    rclpy.init(args=args)
    node = SurveyCloud()
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():      # the launch's SIGINT: see survey_camera.main
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
