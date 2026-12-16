"""imu_without_truth: the drone's IMU with Gazebo's true orientation removed.

  in   imu/gz    sensor_msgs/Imu from the bridge (config/bridge_drone.yaml). Gazebo fills its
                 orientation with the TRUE orientation: a real IMU gives no such value.
  out  imu/raw   the same message with no orientation: all zero and orientation_covariance[0] =
                 -1, ROS's sign for "this IMU gives no orientation" (sensor_msgs/Imu). Gyro,
                 accelerometer and the Gazebo time stamp stay as they are.

For the 3D method (MOLA, docs/PLAN.md part 1, step 5) and the raw recording (step 3): they must get
what a real drone would give them, so no method can use the truth by accident.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def without_truth(msg):
    """The message with its orientation marked unknown (changes msg and gives it back)."""
    msg.orientation.x = msg.orientation.y = msg.orientation.z = msg.orientation.w = 0.0
    cov = [0.0] * 9
    cov[0] = -1.0
    msg.orientation_covariance = cov
    return msg


class ImuWithoutTruth(Node):
    def __init__(self):
        super().__init__("imu_without_truth")
        self.count = 0
        self.pub = self.create_publisher(Imu, "imu/raw", qos_profile_sensor_data)
        self.create_subscription(Imu, "imu/gz", self.on_imu, qos_profile_sensor_data)
        self.create_timer(30.0, self.report)

    def on_imu(self, msg):
        if not self.context.ok():
            return    # shutting down: a callback after Ctrl-C must not publish (it raised)
        self.count += 1
        self.pub.publish(without_truth(msg))

    def report(self):
        self.get_logger().info(f"{self.count} IMU messages passed on (no orientation) so far")


def main(args=None):
    rclpy.init(args=args)
    node = ImuWithoutTruth()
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
