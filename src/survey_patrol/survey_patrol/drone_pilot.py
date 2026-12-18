"""The drone's pilot (step 2): take-off, Nav2's speed commands to PX4 at a fixed height, landing.
The logic is flight.Pilot; this node only moves messages.

  in   cmd_vel                       geometry_msgs/TwistStamped  Nav2's controller, through the
                                     emergency stop (Nav2's collision monitor, step G3; Nav2
                                     1.5.3 publishes it stamped: enable_stamped_cmd_vel is true
                                     by default, nav2_util/twist_publisher.hpp)
       slam/px4_agrees               std_msgs/Bool  slam_to_px4: PX4 flies on the SLAM pose
       mavros/state                  mavros_msgs/State  armed, mode
       mavros/local_position/pose    geometry_msgs/PoseStamped  PX4's position and heading
  out  mavros/setpoint_raw/local     mavros_msgs/PositionTarget, 20 times a second while it flies:
                                     "hold here" or "this velocity at this height". PX4 stays in
                                     OFFBOARD only while setpoints keep coming (COM_OF_LOSS_T 1 s)
       pilot/state                   std_msgs/String  waiting, ready, taking_off, flying, landing,
                                     px4_control, landed (the scenario tab shows it)
  services
       takeoff, land                 std_srvs/Trigger  e.g. ros2 service call /drone/land
                                     std_srvs/srv/Trigger
       (called) mavros/set_mode, mavros/cmd/arming

auto_takeoff (true): take off once, as soon as PX4 flies on the SLAM pose. height_m: the flying
height above the start (2.0; pointcloud_to_laserscan's slice is taken there too).
"""

import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from survey_patrol.flight import (FRAME_LOCAL_NED, MASK_HOLD, MASK_VELOCITY, Pilot, yaw_of)

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class DronePilot(Node):
    def __init__(self):
        super().__init__("drone_pilot")
        p = self.declare_parameter
        self.pilot = Pilot(height_m=float(p("height_m", 2.0).value),
                           command_timeout_s=float(p("command_timeout_s", 0.5).value),
                           auto_takeoff=bool(p("auto_takeoff", True).value))
        self.setpoints = self.create_publisher(PositionTarget, "mavros/setpoint_raw/local", 10)
        self.state_pub = self.create_publisher(String, "pilot/state", LATCHED)
        self.mode_client = self.create_client(SetMode, "mavros/set_mode")
        self.arm_client = self.create_client(CommandBool, "mavros/cmd/arming")
        self.create_subscription(TwistStamped, "cmd_vel", self.on_cmd, 10)
        self.create_subscription(Bool, "slam/px4_agrees",
                                 lambda m: self.pilot.uses_slam(m.data), 10)
        self.create_subscription(State, "mavros/state",
                                 lambda m: self.pilot.px4_state(m.armed, m.mode), 10)
        self.create_subscription(PoseStamped, "mavros/local_position/pose", self.on_pose,
                                 qos_profile_sensor_data)
        self.create_service(Trigger, "takeoff", self.on_takeoff)
        self.create_service(Trigger, "land", self.on_land)
        self.create_timer(0.05, self.tick)
        self.published_state = None
        self.get_logger().info(f"pilot: waiting until PX4 flies on the SLAM position; then "
                               f"take-off to {self.pilot.height_m:g} m"
                               + ("" if self.pilot.auto_takeoff else " (on request)"))

    @staticmethod
    def now():
        return time.monotonic()

    def on_cmd(self, msg):
        tw = msg.twist
        self.pilot.command(self.now(), tw.linear.x, tw.linear.y, tw.angular.z)

    def on_pose(self, msg):
        p = msg.pose
        self.pilot.pose(p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))

    def on_takeoff(self, _request, response):
        response.success, response.message = self.pilot.takeoff(self.now())
        return response

    def on_land(self, _request, response):
        response.success, response.message = self.pilot.land()
        return response

    def tick(self):
        setpoint, action = self.pilot.tick(self.now())
        if setpoint is not None:
            self.setpoints.publish(self.position_target(setpoint))
        if action == "engage":
            self.engage()
        elif action == "land":
            self.call(self.mode_client, SetMode.Request(custom_mode="AUTO.LAND"), "AUTO.LAND")
        for line in self.pilot.take_lines():
            self.get_logger().info(line)
        if self.pilot.state != self.published_state:
            self.published_state = self.pilot.state
            self.state_pub.publish(String(data=self.pilot.state))

    def position_target(self, setpoint):
        msg = PositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.coordinate_frame = FRAME_LOCAL_NED
        if setpoint[0] == "hold":
            _, x, y, z, yaw = setpoint
            msg.type_mask = MASK_HOLD
            msg.position.x, msg.position.y, msg.position.z = x, y, z
            msg.yaw = yaw
        else:
            _, vx, vy, z, yaw_rate = setpoint
            msg.type_mask = MASK_VELOCITY
            msg.velocity.x, msg.velocity.y = vx, vy
            msg.position.z = z
            msg.yaw_rate = yaw_rate
        return msg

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

    def call(self, client, request, what, done=None):
        if not client.service_is_ready():
            self.get_logger().warning(f"{what}: MAVROS's service {client.srv_name} is not there "
                                      "(is the link_drone part running?)")
            return
        future = client.call_async(request)
        if done is not None:
            future.add_done_callback(done)


def main(args=None):
    rclpy.init(args=args)
    node = DronePilot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
