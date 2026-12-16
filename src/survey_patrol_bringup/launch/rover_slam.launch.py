"""The rover's SLAM during the survey (docs/PLAN.md option B): part of the `map_rover` part of the
rover tab (scripts/rover.sh map). It runs until the shared map is built; then rover.sh stops it
and starts AMCL on the shared map (rover_localization.launch.py).

    ros2 launch survey_patrol_bringup rover_slam.launch.py

* slam_toolbox (online async, config/slam_rover.yaml)  the map /rover/map and rover/map ->
                         rover/odom from /rover/localization/scan. Its map starts at the
                         odometry's pose, which starts at the rover's dock in the drone's frame
                         (rover_odometry.launch.py): rover/map is the drone's map frame.
* slam_activate          configures and activates slam_toolbox, and keeps asking until it is
                         active (scripts/slam_activate.sh, as for the drone)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import LifecycleNode
from survey_patrol import sim_clock

NS = "rover"


def generate_launch_description():
    share = get_package_share_directory("survey_patrol_bringup")
    return LaunchDescription([
        sim_clock.launch_action(),  # every node on Gazebo's time (step 4)
        LifecycleNode(package="slam_toolbox", executable="async_slam_toolbox_node",
                      name="slam_toolbox", namespace=NS, output="screen",
                      parameters=[os.path.join(share, "config", "slam_rover.yaml")]),
        ExecuteProcess(cmd=["bash", os.path.join(share, "scripts", "slam_activate.sh"), NS],
                       name="slam_activate", output="screen"),
    ])
