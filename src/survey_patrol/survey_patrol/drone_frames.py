"""Puts the drone's 3D lidar into the transform tree, so pointcloud_to_laserscan can cut a level
slice out of it (step 2).

  in   points                      sensor_msgs/PointCloud2  the 3D lidar (ros_gz_bridge)
       mavros/local_position/pose  geometry_msgs/PoseStamped  PX4's height and tilt
  out  /tf                         <id>/base_link -> <id>/lidar3d_link: the lidar's height above
                                   the start and the drone's roll and pitch
       slam/points                 the same cloud, stamped now, in <id>/lidar3d_link

Why: <id>/base_link (robot_localization, two_d_mode) is level and at the start's height: x, y and
heading only. The lidar tilts with the drone. With this transform, pointcloud_to_laserscan
(target_frame <id>/base_link, min_height/max_height) keeps only the points at the flying height,
whatever the tilt: a 2D lidar on a tilting drone put the floor into the map in
ROS2-Gazebo-Simulation.

Why the new stamp: Gazebo stamps its clouds with simulation time; MAVROS, robot_localization and
slam_toolbox use the computer's clock. The cloud gets the time it arrived, and the transform the
same time, so a lookup never waits. (The simulation runs at about real time.)

Glue only: the slice is pointcloud_to_laserscan's, the map slam_toolbox's.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster

from survey_patrol.flight import roll_pitch_of


def _quaternion(roll, pitch):
    """The quaternion (x, y, z, w) of a roll then a pitch, no yaw."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return sr * cp, cr * sp, -sr * sp, cr * cp


class DroneFrames(Node):
    def __init__(self):
        super().__init__("drone_frames")
        prefix = self.get_namespace().strip("/")
        self.base = self.declare_parameter("base_frame", f"{prefix}/base_link").value
        self.lidar = self.declare_parameter("lidar_frame", f"{prefix}/lidar3d_link").value
        # where the lidar sits on the drone (models/x500_survey: lidar3d_link 0.30 m above
        # base_link)
        self.offset = list(self.declare_parameter("lidar_xyz", [0.0, 0.0, 0.30]).value)
        self.tf = TransformBroadcaster(self)
        self.pose = None
        self.clouds = 0
        self.pub = self.create_publisher(PointCloud2, "slam/points", qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "mavros/local_position/pose", self.on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "points", self.on_cloud, qos_profile_sensor_data)
        self.create_timer(30.0, self.report)
        self.get_logger().info(f"waiting for PX4's pose and the lidar ({self.base} -> "
                               f"{self.lidar})")

    def on_pose(self, msg):
        if self.pose is None:
            self.get_logger().info("PX4's pose arrived: the lidar is in the transform tree")
        self.pose = msg.pose

    def on_cloud(self, msg):
        if self.pose is None:
            return
        stamp = self.get_clock().now().to_msg()
        roll, pitch = roll_pitch_of(self.pose.orientation)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.base
        t.child_frame_id = self.lidar
        t.transform.translation.x = float(self.offset[0])
        t.transform.translation.y = float(self.offset[1])
        t.transform.translation.z = float(self.pose.position.z) + float(self.offset[2])
        q = t.transform.rotation
        q.x, q.y, q.z, q.w = _quaternion(roll, pitch)
        self.tf.sendTransform(t)
        msg.header.stamp = stamp
        msg.header.frame_id = self.lidar
        self.pub.publish(msg)
        self.clouds += 1

    def report(self):
        if self.pose is not None:
            self.get_logger().info(f"{self.clouds} lidar clouds passed on in 30 s; height "
                                   f"{self.pose.position.z:.2f} m above the start")
        self.clouds = 0


def main(args=None):
    rclpy.init(args=args)
    node = DroneFrames()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
