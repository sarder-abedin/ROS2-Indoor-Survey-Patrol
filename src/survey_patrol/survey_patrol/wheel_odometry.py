"""The rover's wheel odometry (step 5): the wheels' turn rates -> its speed, for robot_localization.

  in   joint_states       sensor_msgs/JointState  the four driven wheels' turn rates (Gazebo's
                          JointStatePublisher, config/bridge_rover.yaml; on the real rover the
                          base driver)
  out  wheel/odometry     nav_msgs/Odometry  twist only (forward speed and turn rate, in
                          <id>/base_link); no pose. robot_localization fuses the forward speed,
                          and the turn rate from the IMU (config/ekf_rover.yaml)
       wheel/still        nav_msgs/Odometry  only while the driven wheels stand still: speed 0
                          and turn rate 0, with a small variance (a zero-velocity update). The
                          EKF then holds the pose. Run 20261208_100357: the rover stood on its
                          dock, the wheels said 0 m/s, the lidar odometry 0.01 to 0.02 m/s (its
                          noise); the EKF took the mean and the pose crept 0.52 m before the
                          rover's SLAM started, so its whole map lay 0.52 m off. It is a topic
                          of its own: the wheels' 2-sigma rejection (odom0) would drop it.

The wheel turn rates are what a real rover's wheel encoders give: no position of the simulator is
read. The wheels' radius and separation are hardware.yaml's (rover.base). The arithmetic is
drive.wheel_twist (tested without ROS).
"""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState

from survey_patrol import hardware
from survey_patrol.drive import wheel_twist, wheels_still

# the speed's spread for robot_localization: wheels slip a little on concrete.
# The wheel odometry sends at most as often as the lidar odometry (the 2D lidar's rate,
# hardware.yaml rover.lidar_2d.rate): with more messages, the wheels outvote the lidar in the EKF
# (run 20261208_091036).
SPEED_VARIANCE = 0.01      # (m/s)^2
TURN_VARIANCE = 0.1        # (rad/s)^2: skid steering, not trusted (the IMU gives the turn rate)
STILL_VARIANCE = 1e-6      # (m/s)^2 and (rad/s)^2: four still wheels: the rover does not move


class WheelOdometry(Node):
    def __init__(self):
        super().__init__("wheel_odometry")
        prefix = self.get_namespace().strip("/")
        self.odom_frame = self.declare_parameter("odom_frame", f"{prefix}/odom").value
        self.base_frame = self.declare_parameter("base_frame", f"{prefix}/base_link").value
        rover = hardware.load()["rover"]
        rate = float(rover["lidar_2d"]["rate"])
        self.min_period_ns = int(1e9 / rate)
        base = rover["base"]
        self.radius = float(base["wheel_radius"])
        self.track = float(base["wheel_separation"])
        self.last_ns = None
        self.pub = self.create_publisher(Odometry, "wheel/odometry", 10)
        self.pub_still = self.create_publisher(Odometry, "wheel/still", 10)
        self.create_subscription(JointState, "joint_states", self.on_joints,
                                 qos_profile_sensor_data)
        self.warned = False

    def on_joints(self, msg):
        rates = dict(zip(msg.name, msg.velocity))
        twist = wheel_twist(rates, self.radius, self.track)
        if twist is None:
            if not self.warned:
                self.warned = True
                self.get_logger().warning(f"no turn rates of the driven wheels in joint_states "
                                          f"(names: {list(msg.name)}, {len(msg.velocity)} "
                                          "velocities): no wheel odometry")
            return
        # the joint states' own stamp: when Gazebo measured the wheels (one clock, step 4)
        now = Time.from_msg(msg.header.stamp)
        if now.nanoseconds == 0:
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
        if wheels_still(rates):
            still = Odometry()
            still.header, still.child_frame_id = out.header, out.child_frame_id
            cov = [0.0] * 36
            cov[0] = cov[7] = cov[35] = STILL_VARIANCE
            for i in (14, 21, 28):
                cov[i] = 1e3
            still.twist.covariance = cov
            self.pub_still.publish(still)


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
