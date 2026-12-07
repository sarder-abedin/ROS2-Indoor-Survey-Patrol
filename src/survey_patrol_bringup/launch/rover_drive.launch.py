"""The rover's driving (step 5): the `drive_rover` part of the rover tab.

    ros2 launch survey_patrol_bringup rover_drive.launch.py

* rover_pilot (survey_patrol)  OFFBOARD and arming once PX4 uses the map position, then Nav2's
                               speed commands to PX4 (survey_patrol/drive.py says how)
* Nav2, what its default navigate_to_pose behaviour tree needs (as drone_flight.launch.py):
    planner_server             plans on the saved map (/rover/map) plus /rover/localization/scan
    controller_server          MPPI, diff-drive: /rover/cmd_vel
    behavior_server            the recoveries the tree calls
    bt_navigator               /rover/navigate_to_pose, and /rover/goal_pose (RViz's
                               "2D Goal Pose" in ./run view rover)
    lifecycle_manager          configures and activates the four

Settings: config/nav2_rover.yaml. /tf is not remapped (lesson 6). scripts/rover.sh starts this
only after the rover's odometry exists (lesson 6).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile

NS = "rover"
NAV2_NODES = [
    ("nav2_controller", "controller_server"),
    ("nav2_planner", "planner_server"),
    ("nav2_behaviors", "behavior_server"),
    ("nav2_bt_navigator", "bt_navigator"),
]


def generate_launch_description():
    share = get_package_share_directory("survey_patrol_bringup")
    params = ParameterFile(os.path.join(share, "config", "nav2_rover.yaml"), allow_substs=True)
    common = {"use_sim_time": False}
    nodes = [Node(package=package, executable=name, name=name, namespace=NS, output="screen",
                  parameters=[params, common])
             for package, name in NAV2_NODES]
    nodes.append(Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_navigation", namespace=NS, output="screen",
        parameters=[common, {"autostart": True, "bond_timeout": 0.0,
                             "node_names": [name for _, name in NAV2_NODES]}]))
    # finishes Nav2's bringup if the lifecycle manager gave up (survey_patrol/nav2_watch.py)
    nodes.append(Node(package="survey_patrol", executable="nav2_watch", namespace=NS,
                      output="screen"))
    nodes.append(Node(package="survey_patrol", executable="rover_pilot", namespace=NS,
                      output="screen"))
    return LaunchDescription(nodes)
