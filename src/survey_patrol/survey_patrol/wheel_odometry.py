"""The rover's wheel odometry (step 5): the wheels' turn rates -> its speed, for robot_localization.

  in   joint_states       sensor_msgs/JointState  the four wheel joints (Gazebo's
                          JointStatePublisher of the stock r1_rover, bridged by bridge_rover)
  out  wheel/odometry     nav_msgs/Odometry  twist only (forward speed and turn rate, in
                          <id>/base_link); no pose. robot_localization fuses the forward speed,
                          and the turn rate from the IMU (config/ekf_rover.yaml)

The wheel turn rates are what a real rover's wheel encoders give: no position of the simulator is
read. The arithmetic is drive.wheel_twist (tested without ROS).
"""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from survey_patrol.drive import wheel_twist

# the speed's spread for robot_localization: wheels slip a little on concrete
# at most the lidar odometry's rate (the 2D lidar, 30 Hz): with more messages, the wheels
# outvote the lidar in the EKF (run 20261208_091036)
MAX_RATE_HZ = 30.0
SPEED_VARIANCE = 0.01      # (m/s)^2
TURN_VARIANCE = 0.1        # (rad/s)^2: skid steering, not trusted (the IMU gives the turn rate)


class WheelOdometry(Node):
    def __init__(self):
        super().__init__("wheel_odometry")
        prefix = self.get_namespace().strip("/")
        self.odom_frame = self.declare_parameter("odom_frame", f"{prefix}/odom").value
        self.base_frame = self.declare_parameter("base_frame", f"{prefix}/base_link").value
        rate = float(self.declare_parameter("max_rate", MAX_RATE_HZ).value)
        self.min_period_ns = int(1e9 / rate) if rate > 0 else 0
        self.last_ns = None
        self.pub = self.create_publisher(Odometry, "wheel/odometry", 10)
        self.create_subscription(JointState, "joint_states", self.on_joints,
                                 qos_profile_sensor_data)
        self.warned = False

    def on_joints(self, msg):
        twist = wheel_twist(dict(zip(msg.name, msg.velocity)))
        if twist is None:
            if not self.warned:
                self.warned = True
                self.get_logger().warning(f"no turn rates of the four wheels in joint_states "
                                          f"(names: {list(msg.name)}, {len(msg.velocity)} "
                                          "velocities): no wheel odometry")
            return
        now = self.get_clock().now()
        if self.last_ns is not None and now.nanoseconds - self.last_ns < self.min_period_ns:
            return
        self.last_ns = now.nanoseconds
        out = Odometry()
        out.header.stamp = now.to_msg()
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        out.twist.twist.linear.x, out.twist.twist.angular.z = twist
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = SPEED_VARIANCE, SPEED_VARIANCE, TURN_VARIANCE
        for i in (14, 21, 28):
            cov[i] = 1e3               # not measured
        out.twist.covariance = cov
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
