"""The drone's flight (step 2): the `flight_drone` part of the drone tab.

    ros2 launch survey_patrol_bringup drone_flight.launch.py height_m:=2.0

* drone_pilot (survey_patrol)  takes off when PX4 flies on the SLAM position, sends Nav2's
                               speed commands to PX4 at the fixed height, lands on request
* Nav2, what its default navigate_to_pose behaviour tree needs:
    planner_server             plans on /drone/map (slam_toolbox) plus the slice /drone/scan
    controller_server          MPPI, holonomic (omni): /drone/cmd_vel
    behavior_server            the recoveries the tree calls (spin, back up, wait)
    bt_navigator               /drone/navigate_to_pose, and /drone/goal_pose (RViz's
                               "2D Goal Pose" in ./run view)
    lifecycle_manager          configures and activates the four, as nav2_bringup does

Settings: config/nav2_drone.yaml. Unlike nav2_bringup's navigation_launch.py, /tf is not
remapped: both robots share /tf, with their frames prefixed (lesson 6). scripts/drone.sh starts
this only after the odometry exists (lesson 6).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile

NS = "drone"
# The Nav2 servers, in the order the lifecycle manager brings them up (navigation_launch.py's
# order, without the servers the default tree does not use).
NAV2_NODES = [
    ("nav2_controller", "controller_server"),
    ("nav2_planner", "planner_server"),
    ("nav2_behaviors", "behavior_server"),
    ("nav2_bt_navigator", "bt_navigator"),
]


def _nodes(context):
    height = float(context.launch_configurations["height_m"])
    auto_takeoff = context.launch_configurations["auto_takeoff"].lower() in ("1", "true")
    share = get_package_share_directory("survey_patrol_bringup")
    # $(find-pkg-share ...) in the file (bt_navigator's behaviour trees) needs substitution
    params = ParameterFile(os.path.join(share, "config", "nav2_drone.yaml"), allow_substs=True)
    common = {"use_sim_time": False}
    nodes = [Node(package=package, executable=name, name=name, namespace=NS, output="screen",
                  parameters=[params, common])
             for package, name in NAV2_NODES]
    nodes.append(Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_navigation", namespace=NS, output="screen",
        # bond_timeout 0: no bond. With one, the manager aborts the whole bringup when a busy
        # computer answers late (ROS2-Gazebo-Simulation: controller_server "unable to be reached
        # after 4.00s by bond"). Nav2 1.5.3, nav2_lifecycle_manager/src/lifecycle_manager.cpp.
        parameters=[common, {"autostart": True, "bond_timeout": 0.0,
                             "node_names": [name for _, name in NAV2_NODES]}]))
    # finishes Nav2's bringup if the lifecycle manager gave up (survey_patrol/nav2_watch.py)
    nodes.append(Node(package="survey_patrol", executable="nav2_watch", namespace=NS,
                      output="screen"))
    nodes.append(Node(
        package="survey_patrol", executable="drone_pilot", namespace=NS, output="screen",
        parameters=[{"height_m": height, "auto_takeoff": auto_takeoff}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("height_m", default_value="2.0",
                              description="the flying height above the start (m)"),
        DeclareLaunchArgument("auto_takeoff", default_value="true",
                              description="take off once PX4 flies on the SLAM position"),
        OpaqueFunction(function=_nodes),
    ])
