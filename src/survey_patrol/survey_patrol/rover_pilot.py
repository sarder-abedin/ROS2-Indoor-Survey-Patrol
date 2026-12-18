"""The rover's pilot (step U): Nav2's speed commands to the rover's base. The rover has no PX4.
The rule is drive.base_command; this node only moves messages.

  in   cmd_vel               geometry_msgs/TwistStamped  Nav2 (controller and recoveries),
                             through the emergency stop (Nav2's collision monitor, step G3)
       odometry/filtered     nav_msgs/Odometry  robot_localization: the rover knows where it is
       localization/state    std_msgs/String  localization_check (step L): while "lost" the
                             rover stands still, whatever Nav2 commands
  out  base/cmd_vel          geometry_msgs/Twist, 20 times a second: the command within the
                             rover's limits (hardware.yaml rover.limits), 0 when Nav2's commands
                             stop for 0.5 s. Gazebo's DiffDrive takes it in the simulation
                             (config/bridge_rover.yaml), the base driver on the real rover
       pilot/state           std_msgs/String  waiting (no odometry yet), ready, driving, lost
                             (the scenario tab shows it; rover.sh and the dispatcher wait for it)

It is the one place every speed of the rover passes. The emergency stop is just before it: the
collision monitor in the Nav2 container (survey_patrol/nav2_container.py).
"""

import math

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import String

from survey_patrol import hardware
from survey_patrol.drive import base_command

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
RATE_HZ = 20.0


class RoverPilot(Node):
    def __init__(self):
        super().__init__("rover_pilot")
        limits = hardware.load()["rover"]["limits"]
        self.speed_max = float(limits["speed"])
        self.turn_max = math.radians(float(limits["yaw_rate"]))
        self.command, self.command_ns = None, None
        self.odometry = False
        self.state = None
        self.base = self.create_publisher(Twist, "base/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "pilot/state", LATCHED)
        self.create_subscription(TwistStamped, "cmd_vel", self.on_cmd, 10)
        self.odom_sub = self.create_subscription(Odometry, "odometry/filtered", self.on_odom, 10)
        self.lost = False
        self.create_subscription(String, "localization/state", self.on_localization, LATCHED)
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.set_state("waiting", "pilot: waiting for the rover's odometry "
                                  "(/rover/odometry/filtered, the odom_rover part)")

    def on_cmd(self, msg):
        self.command = (msg.twist.linear.x, msg.twist.angular.z)
        self.command_ns = self.get_clock().now().nanoseconds

    def on_localization(self, msg):
        self.lost = msg.data == "lost"

    def on_odom(self, _msg):
        self.odometry = True
        self.destroy_subscription(self.odom_sub)

    def tick(self):
        age = None
        if self.command_ns is not None:
            age = (self.get_clock().now().nanoseconds - self.command_ns) / 1e9
        vx, wz = base_command(self.command, age, self.speed_max, self.turn_max)
        out = Twist()
        # nothing moves before the rover has its odometry, nor while it is lost (step L)
        if self.odometry and not self.lost:
            out.linear.x, out.angular.z = vx, wz
        self.base.publish(out)
        if not self.odometry:
            return
        if self.lost:
            self.set_state("lost", "stopped: the rover is lost (localization_check): it stands "
                                   "still until its position fits the map again")
        elif self.state == "lost":
            self.set_state("ready", "the rover knows its place again: Nav2's commands are driven")
        elif vx or wz:
            self.set_state("driving", "driving (Nav2)")
        elif self.state == "driving":
            self.set_state("ready", "stopped: waiting for goals (Nav2)")
        elif self.state == "waiting":
            self.set_state("ready", f"ready: the odometry is there; Nav2's commands are driven "
                                    f"(at most {self.speed_max:g} m/s, "
                                    f"{math.degrees(self.turn_max):g} deg/s)")

    def set_state(self, state, line):
        if state == self.state:
            return
        self.state = state
        self.get_logger().info(line)
        self.state_pub.publish(String(data=state))


def main(args=None):
    rclpy.init(args=args)
    node = RoverPilot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
