"""The rover's driving (step 5): the `drive_rover` part of the rover tab.

    ros2 launch survey_patrol_bringup rover_drive.launch.py

* rover_pilot (survey_patrol)  Nav2's speed commands to the rover's base (/rover/base/cmd_vel),
                               within its limits, stopped when Nav2 stops (rover_pilot.py)
* Nav2, what its default navigate_to_pose behaviour tree needs (as drone_flight.launch.py):
    planner_server             plans on the saved map (/rover/map) plus /rover/scan
    controller_server          MPPI, diff-drive: /rover/cmd_vel_nav
    behavior_server            the recoveries the tree calls
    bt_navigator               /rover/navigate_to_pose, and /rover/goal_pose (RViz's
                               "2D Goal Pose" in ./run view rover)
    collision_monitor          the emergency stop (step G3): Nav2's speeds go to cmd_vel_nav,
                               it passes a safe speed on cmd_vel (hardware.collision_monitor)
    lifecycle_manager          configures and activates the four and the monitor
  all in one process (survey_patrol/nav2_container.py says why)

Settings: config/nav2_rover.yaml, with the rover's footprint and speed limits from hardware.yaml
(hardware.nav2_params). /tf is not remapped (lesson 6). scripts/rover.sh starts this only after
the rover's odometry exists (lesson 6).
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from survey_patrol import hardware, nav2_container, sim_clock

NS = "rover"


def nav2_file(share):
    """config/nav2_rover.yaml with the rover's footprint and speed limits from hardware.yaml,
    written to a file of its own (the logs folder, else the temporary folder)."""
    with open(os.path.join(share, "config", "nav2_rover.yaml")) as handle:
        text = hardware.nav2_params(handle.read(), hardware.load(), NS)
    folder = os.environ.get("SURVEY_LOG_DIR") or tempfile.gettempdir()
    out = os.path.join(folder, "nav2_rover.yaml")
    with open(out, "w") as handle:
        handle.write(text)
    return out


def generate_launch_description():
    share = get_package_share_directory("survey_patrol_bringup")
    # $(find-pkg-share ...) in the file (bt_navigator's behaviour trees) needs substitution
    params = ParameterFile(nav2_file(share), allow_substs=True)
    common = dict(sim_clock.PARAMS)
    monitor = hardware.collision_monitor(hardware.load(), NS)   # the emergency stop (G3)
    nodes = [nav2_container.container(NS, params, common, monitor)]
    # finishes Nav2's bringup if the lifecycle manager gave up (survey_patrol/nav2_watch.py)
    nodes.append(Node(package="survey_patrol", executable="nav2_watch", namespace=NS,
                      output="screen"))
    nodes.append(Node(package="survey_patrol", executable="rover_pilot", namespace=NS,
                      output="screen"))
    return LaunchDescription([sim_clock.launch_action()] + nodes)  # Gazebo's time (step 4)
