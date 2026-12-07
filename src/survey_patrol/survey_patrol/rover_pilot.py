"""The rover's pilot (step 5): Nav2's speed commands to PX4, with OFFBOARD and arming.
The logic is drive.Driver; this node only moves messages.

  in   cmd_vel                       geometry_msgs/TwistStamped  Nav2's controller (MPPI,
                                     diff-drive; Nav2 1.5.3 publishes it stamped)
       slam/px4_agrees               std_msgs/Bool  slam_to_px4: PX4 uses the map position (AMCL)
       mavros/state                  mavros_msgs/State  armed, mode
       mavros/local_position/pose    geometry_msgs/PoseStamped  PX4's heading
  out  mavros/setpoint_raw/local     mavros_msgs/PositionTarget, 20 times a second once PX4 uses
                                     the map position: a horizontal velocity (drive.py says how
                                     PX4 drives it). PX4 stays in OFFBOARD only while setpoints
                                     keep coming (COM_OF_LOSS_T 1 s)
       pilot/state                   std_msgs/String  waiting, engaging, ready, driving,
                                     px4_control (the scenario tab shows it)
  services (called)  mavros/set_mode, mavros/cmd/arming

yaw_gain: PX4's RO_YAW_P (5 in the 4009_gz_r1_rover airframe).
"""

import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String

from survey_patrol.drive import MASK_ROVER_VELOCITY, Driver
from survey_patrol.flight import FRAME_LOCAL_NED, yaw_of

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class RoverPilot(Node):
    def __init__(self):
        super().__init__("rover_pilot")
        p = self.declare_parameter
        self.driver = Driver(yaw_gain=float(p("yaw_gain", 5.0).value),
                             command_timeout_s=float(p("command_timeout_s", 0.5).value))
        self.setpoints = self.create_publisher(PositionTarget, "mavros/setpoint_raw/local", 10)
        self.state_pub = self.create_publisher(String, "pilot/state", LATCHED)
        self.mode_client = self.create_client(SetMode, "mavros/set_mode")
        self.arm_client = self.create_client(CommandBool, "mavros/cmd/arming")
        self.create_subscription(TwistStamped, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(Bool, "slam/px4_agrees",
                                 lambda m: self.driver.uses_map(m.data), 10)
        self.create_subscription(State, "mavros/state",
                                 lambda m: self.driver.px4_state(m.armed, m.mode), 10)
        self.create_subscription(PoseStamped, "mavros/local_position/pose",
                                 lambda m: self.driver.pose(yaw_of(m.pose.orientation)),
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)
        self.published_state = None
        self.get_logger().info("pilot: waiting until PX4 uses the map position (AMCL); then "
                               "OFFBOARD and arming")

    def on_cmd(self, msg):
        self.driver.command(time.monotonic(), msg.twist.linear.x, msg.twist.angular.z)

    def tick(self):
        setpoint, action = self.driver.tick(time.monotonic())
        if setpoint is not None:
            msg = PositionTarget()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.coordinate_frame = FRAME_LOCAL_NED
            msg.type_mask = MASK_ROVER_VELOCITY
            msg.velocity.x, msg.velocity.y = setpoint
            self.setpoints.publish(msg)
        if action == "engage":
            self.engage()
        for line in self.driver.take_lines():
            self.get_logger().info(line)
        if self.driver.state != self.published_state:
            self.published_state = self.driver.state
            self.state_pub.publish(String(data=self.driver.state))

    def engage(self):
        """OFFBOARD, then arm. Setpoints are already flowing (PX4 refuses OFFBOARD without)."""
        def armed(future):
            answer = future.result()
            if answer is None or not answer.success:
                self.get_logger().warning("PX4 refused to arm (the reason is in the sim tab); "
                                          "trying again in 5 s")

        def mode_set(future):
            answer = future.result()
            if answer is None or not answer.mode_sent:
                self.get_logger().warning("PX4 did not take OFFBOARD; trying again in 5 s")
                return
            self.call(self.arm_client, CommandBool.Request(value=True), "arming", armed)

        self.call(self.mode_client, SetMode.Request(custom_mode="OFFBOARD"), "OFFBOARD", mode_set)

    def call(self, client, request, what, done):
        if not client.service_is_ready():
            self.get_logger().warning(f"{what}: MAVROS's service {client.srv_name} is not there "
                                      "(is the link_rover part running?)")
            return
        client.call_async(request).add_done_callback(done)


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
