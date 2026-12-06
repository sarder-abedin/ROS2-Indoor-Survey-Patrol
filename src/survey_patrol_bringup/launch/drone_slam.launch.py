"""The drone's map and position without GPS (step 2): the `slam_drone` part of the drone tab.

    ros2 launch survey_patrol_bringup drone_slam.launch.py height_m:=2.0

The chain, all in the namespace /drone, every frame starting with drone/:

  /drone/points (3D lidar, Gazebo)
    -> drone_frames (survey_patrol)        stamps it now; drone/base_link -> drone/lidar3d_link
                                           from PX4's height and tilt
    -> pointcloud_to_laserscan             a level slice at the flying height: /drone/scan
    -> slam_toolbox (online async)         the map /drone/map and drone/map -> drone/odom
  /drone/mavros/local_position/odom (PX4's velocity and turn rate)
    -> robot_localization (ekf_node)       drone/odom -> drone/base_link, /drone/odometry/filtered
  drone/map -> drone/base_link
    -> slam_to_px4 (survey_patrol)         /drone/mavros/vision_pose/pose: PX4 fuses it
                                           (EKF2_EV_CTRL 9); /drone/slam/px4_agrees

slam_toolbox is a lifecycle node: scripts/slam_activate.sh configures and activates it and keeps
asking until it is active (a lost request left a drone without a map in ROS2-Gazebo-Simulation).
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import LifecycleNode, Node

NS = "drone"
# The slice: from SLICE_BELOW_M under the flying height to SLICE_ABOVE_M over it. Its lower part
# covers the drone's own body (about 0.3 m under its centre) and a margin: anything in this band
# is an obstacle at the flying height.
SLICE_BELOW_M = 0.5
SLICE_ABOVE_M = 0.3


def slice_params(height_m):
    """pointcloud_to_laserscan's parameters for a slice at height_m above the start."""
    return {
        "target_frame": f"{NS}/base_link",   # level (two_d_mode): the tilt is removed
        "transform_tolerance": 0.05,
        "min_height": height_m - SLICE_BELOW_M,
        "max_height": height_m + SLICE_ABOVE_M,
        "angle_min": -math.pi,
        "angle_max": math.pi,
        "angle_increment": 2.0 * math.pi / 512,   # the lidar's 512 points a turn
        "scan_time": 0.1,                         # 10 Hz
        "range_min": 0.3,
        "range_max": 30.0,
        "use_inf": True,
        "use_sim_time": False,
    }


def _nodes(context):
    height = float(context.launch_configurations["height_m"])
    share = get_package_share_directory("survey_patrol_bringup")
    config = os.path.join(share, "config")
    return [
        Node(package="survey_patrol", executable="drone_frames", namespace=NS, output="screen"),
        Node(package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node",
             name="pointcloud_to_laserscan", namespace=NS, output="screen",
             parameters=[slice_params(height)],
             remappings=[("cloud_in", "slam/points")]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             namespace=NS, output="screen",
             parameters=[os.path.join(config, "ekf_drone.yaml")]),
        LifecycleNode(package="slam_toolbox", executable="async_slam_toolbox_node",
                      name="slam_toolbox", namespace=NS, output="screen",
                      parameters=[os.path.join(config, "slam_drone.yaml")]),
        ExecuteProcess(cmd=["bash", os.path.join(share, "scripts", "slam_activate.sh"), NS],
                       name="slam_activate", output="screen"),
        Node(package="survey_patrol", executable="slam_to_px4", namespace=NS, output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("height_m", default_value="2.0",
                              description="the flying height above the start (m): the slice"),
        OpaqueFunction(function=_nodes),
    ])
