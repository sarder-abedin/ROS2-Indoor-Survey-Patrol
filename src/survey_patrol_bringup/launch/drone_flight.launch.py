"""The drone's flight (step 2): the `flight_drone` part of the drone tab.

    ros2 launch survey_patrol_bringup drone_flight.launch.py height_m:=2.0

* drone_pilot (survey_patrol)  takes off when PX4 flies on the SLAM position, sends Nav2's
                               speed commands to PX4 at the fixed height, lands on request
* Nav2, what its default navigate_to_pose behaviour tree needs:
    planner_server             plans on /drone/map (slam_toolbox) plus the slice /drone/scan
    controller_server          MPPI, holonomic (omni): /drone/cmd_vel_nav
    behavior_server            the recoveries the tree calls (spin, back up, wait)
    bt_navigator               /drone/navigate_to_pose, and /drone/goal_pose (RViz's
                               "2D Goal Pose" in ./run view)
    collision_monitor          the emergency stop (step G3): Nav2's speeds go to cmd_vel_nav,
                               it passes a safe speed on cmd_vel (hardware.collision_monitor)
    lifecycle_manager          configures and activates the four and the monitor, as
                               nav2_bringup does
  all in one process (survey_patrol/nav2_container.py says why)

Settings: config/nav2_drone.yaml. Unlike nav2_bringup's navigation_launch.py, /tf is not
remapped: both robots share /tf, with their frames prefixed (lesson 6). scripts/drone.sh starts
this only after the odometry exists (lesson 6).
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from survey_patrol import hardware, nav2_container, sim_clock

NS = "drone"


def nav2_file(share):
    """config/nav2_drone.yaml with the drone's size and speed limits from hardware.yaml, written
    to a file of its own (the logs folder, else the temporary folder)."""
    with open(os.path.join(share, "config", "nav2_drone.yaml")) as handle:
        text = hardware.nav2_params(handle.read(), hardware.load(), NS)
    folder = os.environ.get("SURVEY_LOG_DIR") or tempfile.gettempdir()
    out = os.path.join(folder, "nav2_drone.yaml")
    with open(out, "w") as handle:
        handle.write(text)
    return out


def _nodes(context):
    height = float(context.launch_configurations["height_m"])
    auto_takeoff = context.launch_configurations["auto_takeoff"].lower() in ("1", "true")
    share = get_package_share_directory("survey_patrol_bringup")
    # $(find-pkg-share ...) in the file (bt_navigator's behaviour trees) needs substitution
    params = ParameterFile(nav2_file(share), allow_substs=True)
    common = dict(sim_clock.PARAMS)
    monitor = hardware.collision_monitor(hardware.load(), NS)   # the emergency stop (G3)
    nodes = [nav2_container.container(NS, params, common, monitor)]
    # finishes Nav2's bringup if the lifecycle manager gave up (survey_patrol/nav2_watch.py)
    nodes.append(Node(package="survey_patrol", executable="nav2_watch", namespace=NS,
                      output="screen"))
    nodes.append(Node(
        package="survey_patrol", executable="drone_pilot", namespace=NS, output="screen",
        parameters=[{"height_m": height, "auto_takeoff": auto_takeoff}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        sim_clock.launch_action(),  # every node on Gazebo's time (step 4)
        DeclareLaunchArgument("height_m", default_value="2.0",
                              description="the flying height above the start (m)"),
        DeclareLaunchArgument("auto_takeoff", default_value="true",
                              description="take off once PX4 flies on the SLAM position"),
        OpaqueFunction(function=_nodes),
    ])
