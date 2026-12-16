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
  all five in one process (survey_patrol/nav2_container.py says why)

Settings: config/nav2_rover.yaml. /tf is not remapped (lesson 6). scripts/rover.sh starts this
only after the rover's odometry exists (lesson 6).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from survey_patrol import nav2_container, sim_clock

NS = "rover"


def generate_launch_description():
    share = get_package_share_directory("survey_patrol_bringup")
    params = ParameterFile(os.path.join(share, "config", "nav2_rover.yaml"), allow_substs=True)
    common = dict(sim_clock.PARAMS)
    nodes = [nav2_container.container(NS, params, common)]
    # finishes Nav2's bringup if the lifecycle manager gave up (survey_patrol/nav2_watch.py)
    nodes.append(Node(package="survey_patrol", executable="nav2_watch", namespace=NS,
                      output="screen"))
    nodes.append(Node(package="survey_patrol", executable="rover_pilot", namespace=NS,
                      output="screen"))
    return LaunchDescription([sim_clock.launch_action()] + nodes)  # Gazebo's time (step 4)
