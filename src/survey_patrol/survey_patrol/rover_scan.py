"""The rover's 2D lidar, made usable for AMCL and Nav2 (step 5).

  in   scan               sensor_msgs/LaserScan  the 2D lidar (ros_gz_bridge,
                          config/bridge_rover.yaml)
  out  localization/scan  the same scan, with its own stamp, in <id>/lidar_link

Why: the lidar is PX4's lidar_2d_v2 model, included as it is (models/r1_rover_survey/model.sdf),
so Gazebo names its frame itself (<model>/link/lidar_2d_v2). AMCL and Nav2 use the frame
<id>/lidar_link (a fixed transform from <id>/base_link, launch/rover_localization.launch.py).
The stamp is kept: it is the moment Gazebo took the scan, and since step 4 (docs/PLAN.md part 1)
every node uses Gazebo's time (survey_patrol/sim_clock.py). Before, the scan got the time it
arrived, because the nodes used the computer's clock.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class RoverScan(Node):
    def __init__(self):
        super().__init__("rover_scan")
        prefix = self.get_namespace().strip("/")
        self.frame = self.declare_parameter("frame_id", f"{prefix}/lidar_link").value
        self.pub = self.create_publisher(LaserScan, "localization/scan", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        msg.header.frame_id = self.frame
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RoverScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
