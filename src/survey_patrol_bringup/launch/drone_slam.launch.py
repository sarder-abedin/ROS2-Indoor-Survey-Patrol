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
  /drone/truth/pose (Gazebo) + the TF
    -> truth_check (survey_patrol)         diagnosis only (docs/PLAN.md phase 0): the SLAM
                                           pose's error against Gazebo's, in truth_csv

MOLA in shadow (docs/PLAN.md part 1, step 5a): it runs beside slam_toolbox and controls nothing.
  /drone/imu/gz (Gazebo's IMU)
    -> imu_without_truth (survey_patrol)   /drone/imu/raw: Gazebo's true orientation removed
  /drone/points + /drone/imu/raw
    -> MOLA lidar odometry                 drone/mola_map -> drone/mola_base_link, its own tree:
       (mola_lidar_odometry's launch)      the lidar and IMU poses are fixed numbers, not read
                                           from the TF (that has PX4's tilt in it, so PX4's
                                           estimate would reach MOLA: the circle B3)
    -> truth_check_mola (survey_patrol)    MOLA's error against Gazebo's, in mola_truth_csv

slam_toolbox is a lifecycle node: scripts/slam_activate.sh configures and activates it and keeps
asking until it is active (a lost request left a drone without a map in ROS2-Gazebo-Simulation).
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import LifecycleNode, Node
from survey_patrol import sim_clock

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
        "use_sim_time": sim_clock.USE_SIM_TIME,
    }


# MOLA (step 5a). The frames: its own tree, apart from slam_toolbox's, while it is in shadow.
MOLA_MAP_FRAME = f"{NS}/mola_map"
MOLA_BASE_FRAME = f"{NS}/mola_base_link"
# The lidar's mount above base_link (models/x500_survey/model.sdf, lidar3d_link: 0 0 0.30) and the
# IMU at base_link's origin (base_link's imu_sensor): fixed, as in ./run compare (step 3).
LIDAR_Z_M = 0.30


def mola_args():
    """The arguments of mola_lidar_odometry's ros2-lidar-odometry.launch.py (3.7, Lyrical).

    Its pipeline and state estimator stay the defaults: lidar3d-default.yaml, no smoother; the
    ones scored in step 3. No GUI, no RViz, no local map topic (it costs processor time)."""
    return {
        "lidar_topic_name": f"/{NS}/points",
        "imu_topic_name": f"/{NS}/imu/raw",
        "ignore_lidar_pose_from_tf": "true",
        "ignore_imu_pose_from_tf": "true",
        "mola_tf_base_link": MOLA_BASE_FRAME,
        "mola_lo_reference_frame": MOLA_MAP_FRAME,
        "mola_state_estimator_reference_frame": MOLA_MAP_FRAME,
        "publish_localization_following_rep105": "False",   # mola_map -> mola_base_link
        "publish_local_map": "False",
        "use_rviz": "False",
        "use_mola_gui": "False",
        "use_sim_time": "True" if sim_clock.USE_SIM_TIME else "False",
    }


def mola_actions(share_of=get_package_share_directory):
    """MOLA's launch, with the lidar's fixed mount height (its pipeline reads LIDAR_POSE_Z)."""
    launch = os.path.join(share_of("mola_lidar_odometry"), "ros2-launchs",
                          "ros2-lidar-odometry.launch.py")
    return [SetEnvironmentVariable("LIDAR_POSE_Z", str(LIDAR_Z_M)),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(launch),
                                     launch_arguments=mola_args().items())]


def truth_origin(text):
    """truth_check's map origin from "x,y,z,roll,pitch,yaw" (settings.py vehicle drone pose)."""
    x, y, _, _, _, yaw = (float(v) for v in text.split(","))
    return {"origin_x": x, "origin_y": y, "origin_yaw": yaw}


def _nodes(context):
    cfg = context.launch_configurations
    height = float(cfg["height_m"])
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
        Node(package="survey_patrol", executable="truth_check", namespace=NS, output="screen",
             parameters=[{"model": cfg["truth_model"], "csv": cfg["truth_csv"], "source": "SLAM",
                          "stamped_csv": cfg["truth_stamped_csv"],
                          "warn_m": 0.3, **truth_origin(cfg["truth_origin"])}]),
        Node(package="survey_patrol", executable="imu_without_truth", namespace=NS,
             output="screen"),
        *mola_actions(),
        Node(package="survey_patrol", executable="truth_check", name="truth_check_mola",
             namespace=NS, output="screen",
             parameters=[{"model": cfg["truth_model"], "csv": cfg["mola_truth_csv"],
                          "source": "MOLA", "map_frame": MOLA_MAP_FRAME,
                          "base_frame": MOLA_BASE_FRAME,
                          "warn_m": 0.3, **truth_origin(cfg["truth_origin"])}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        sim_clock.launch_action(),  # every node on Gazebo's time (step 4)
        DeclareLaunchArgument("height_m", default_value="2.0",
                              description="the flying height above the start (m): the slice"),
        DeclareLaunchArgument("truth_model", default_value="x500_survey_1",
                              description="the drone's model name in Gazebo (truth_check)"),
        DeclareLaunchArgument("truth_origin", default_value="3,10,0,0,0,0",
                              description="the map's origin in Gazebo's world (truth_check)"),
        DeclareLaunchArgument("truth_csv", default_value="",
                              description="truth_check's CSV file; empty: none"),
        DeclareLaunchArgument("mola_truth_csv", default_value="",
                              description="MOLA's error against Gazebo's pose (step 5a); "
                                          "empty: none"),
        DeclareLaunchArgument("truth_stamped_csv", default_value="",
                              description="every true pose with Gazebo's time (truth_check, "
                                          "the picture timing); empty: none"),
        OpaqueFunction(function=_nodes),
    ])
