"""The survey's mission sequencer (step 3). The order is survey.Survey's; this node only talks:

  in   explore/status        explore_lite_msgs/ExploreStatus  explore_lite: "exploration_complete"
                             when no unmapped edge is left (or every one failed)
       pilot/state           std_msgs/String  drone_pilot: flying, landing, landed, ...
       map                   nav_msgs/OccupancyGrid  the drone's flat map (flat_map): how much is
                             known
       survey/camera_pose    one per survey picture (survey_camera): counted
  out  survey/events         std_msgs/String  the story, one line per event (the scenario tab)
       explore/resume        std_msgs/Bool  false: explore_lite stops (time is up)
  calls
       map_saver/save_map    nav2_msgs/SaveMap  Nav2's map_saver: <out_dir>/map.yaml + map.pgm
  writes <out_dir>/result.yaml at the end: complete (true/false) and why it ended
       navigate_to_pose      nav2_msgs/NavigateToPose  back to the dock: (0, 0) in the map, where
                             the robot started (its map starts at the robot)
       land                  std_srvs/Trigger  the pilot lands the drone
       flat_map/freeze       std_srvs/Trigger  landed (the drone): the flat map takes no more
                             scans; on the dock the lidar slice sees the floor and the rover

When the survey is over this node ends; launch/drone_survey.launch.py then stops the survey's
other parts, and rosbag2 closes the recording.

Parameters: out_dir (where the map goes), floor_m2 (the floor area for the "% mapped" lines),
timeout_min (the longest exploration), dock_x, dock_y, dock_yaw (the dock in the map; the drone's
is the map's origin). The rover makes no survey of its own (step R, docs/PLAN.md 0.5).
"""

import math
import os
import time

import yaml

import rclpy
from action_msgs.msg import GoalStatus
from explore_lite_msgs.msg import ExploreStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import SaveMap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from survey_patrol.flight import known_area_m2
from survey_patrol.survey import Survey


def latched(depth=1):
    return QoSProfile(depth=depth, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class SurveyMission(Node):
    def __init__(self):
        super().__init__("survey_mission")
        p = self.declare_parameter
        self.out_dir = os.path.expanduser(str(p("out_dir", "~/survey_logs/latest/survey").value))
        self.map_frame = str(p("map_frame", f"{self.get_namespace().strip('/')}/map").value)
        self.dock = tuple(float(p(k, 0.0).value) for k in ("dock_x", "dock_y", "dock_yaw"))
        self.survey = Survey(float(p("floor_m2", 1200.0).value),
                             timeout_s=60.0 * float(p("timeout_min", 30.0).value))
        os.makedirs(self.out_dir, exist_ok=True)
        self.events = self.create_publisher(String, "survey/events", latched(50))
        self.resume = self.create_publisher(Bool, "explore/resume", 10)
        self.create_subscription(ExploreStatus, "explore/status", self.on_explore, latched(10))
        self.create_subscription(String, "pilot/state",
                                 lambda m: self.survey.pilot(m.data), latched())
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched())
        self.create_subscription(PoseStamped, "survey/camera_pose", self.on_picture, 10)
        self.saver = self.create_client(SaveMap, "map_saver/save_map")
        self.lander = self.create_client(Trigger, "land")
        self.map_freeze = self.create_client(Trigger, "flat_map/freeze")
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.pictures = 0
        self.finished = False
        self.survey.start(time.monotonic())
        self.create_timer(0.5, self.tick)

    def on_explore(self, msg):
        self.get_logger().info(f"explore_lite: {msg.status}")
        self.survey.explore_status(msg.status)

    def on_map(self, msg):
        self.survey.map_area(known_area_m2(msg.data, msg.info.resolution))

    def on_picture(self, _msg):
        self.pictures += 1

    def tick(self):
        for action in self.survey.tick(time.monotonic()):
            getattr(self, "do_" + action)()
        for line in self.survey.take_lines():
            if self.survey.state == "done" and "done" in line:
                line += f" ({self.pictures} pictures recorded)"
            self.say(line)

    def say(self, line):
        self.get_logger().info("survey: " + line)
        self.events.publish(String(data=line))

    # -- the actions -------------------------------------------------------------------------
    def do_stop_explore(self):
        self.resume.publish(Bool(data=False))

    def do_save_map(self):
        where = os.path.join(self.out_dir, "map")
        if not self.saver.wait_for_service(timeout_sec=5.0):
            self.survey.map_saved(False, where)
            return
        request = SaveMap.Request(map_topic="map", map_url=where, image_format="pgm",
                                  map_mode="trinary")   # thresholds 0: map_saver's defaults
        future = self.saver.call_async(request)
        future.add_done_callback(lambda f: self.survey.map_saved(
            f.result() is not None and f.result().result, where + ".yaml"))

    def do_go_dock(self):
        if not self.nav.wait_for_server(timeout_sec=5.0):
            self.survey.dock_reached(False)
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.pose.position.x, goal.pose.pose.position.y = self.dock[:2]
        goal.pose.pose.orientation.z = math.sin(self.dock[2] / 2)   # facing as at the start
        goal.pose.pose.orientation.w = math.cos(self.dock[2] / 2)
        sent = self.nav.send_goal_async(goal)

        def accepted(future):
            handle = future.result()
            if handle is None or not handle.accepted:
                self.survey.dock_reached(False)
                return
            handle.get_result_async().add_done_callback(
                lambda f: self.survey.dock_reached(
                    f.result() is not None and f.result().status == GoalStatus.STATUS_SUCCEEDED))

        sent.add_done_callback(accepted)

    def do_freeze_map(self):
        if not self.map_freeze.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("flat_map's freeze service is not there: the flat map keeps "
                                    "taking scans on the dock (the slam_drone part)")
            return
        future = self.map_freeze.call_async(Trigger.Request())
        future.add_done_callback(lambda f: self.get_logger().info(
            "the flat map takes no more scans" if f.result() is not None and f.result().success
            else "flat_map did NOT confirm the freeze"))

    def do_land(self):
        if not self.lander.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("the pilot's land service is not there (flight_drone part)")
            return
        self.lander.call_async(Trigger.Request())

    def do_done(self):
        # how the survey ended, for the parts after it (rover.sh map, mission.sh): they use the
        # survey only when it is complete (docs/PLAN.md 0.5b, V4)
        with open(os.path.join(self.out_dir, "result.yaml"), "w") as handle:
            yaml.safe_dump(self.survey.result(), handle)
        self.finished = True


def main(args=None):
    rclpy.init(args=args)
    node = SurveyMission()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)
        # the last lines out, then end: the launch file stops the survey's other parts
        end = time.monotonic() + 2.0
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
