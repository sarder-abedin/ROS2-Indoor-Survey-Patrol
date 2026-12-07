"""The rover's position on the saved map (step 5): the `loc_rover` part of the rover tab.

    ros2 launch survey_patrol_bringup rover_localization.launch.py \
        map:=~/survey_logs/<run>/survey/map.yaml x:=0.0 y:=12.0 yaw:=0.0

The chain, all in the namespace /rover, every frame starting with rover/:

  /rover/joint_states (the wheels' turn rates, Gazebo)
    -> wheel_odometry (survey_patrol)      /rover/wheel/odometry: forward speed
  /rover/localization/scan (see below)
    -> scan_odometry (survey_patrol)       /rover/scan/odometry: forward and sideways speed by
                                           scan matching (the wheels miss the slip in turns)
  /rover/mavros/imu/data (PX4's IMU)       the turn rate
    -> robot_localization (ekf_node)       rover/odom -> rover/base_link, /rover/odometry/filtered
  the saved map (the drone's survey)
    -> map_server                          /rover/map, frame rover/map
  /rover/scan (the 2D lidar, Gazebo's frame and simulation time)
    -> rover_scan (survey_patrol)          /rover/localization/scan: stamped now, rover/lidar_link
  /rover/localization/scan + the map
    -> AMCL                                rover/map -> rover/odom; it starts at x, y, yaw (the
                                           rover's dock in the map's frame)
  rover/map -> rover/base_link
    -> slam_to_px4 (survey_patrol)         /rover/mavros/vision_pose/pose: PX4 fuses it
                                           (EKF2_EV_CTRL 9); /rover/slam/px4_agrees
  static transforms                        rover/base_link -> rover/lidar_link, rover/camera_link
                                           (models/r1_rover_survey/model.sdf)
  /rover/truth/pose (Gazebo) + the TF
    -> truth_check (survey_patrol)         diagnosis only: AMCL's error against Gazebo's true
                                           pose, in the log and in truth_csv

map_server and AMCL are lifecycle nodes: their lifecycle manager configures and activates them
(bond_timeout 0, as in drone_flight.launch.py).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

NS = "rover"
# Where the sensors sit on the rover (models/r1_rover_survey/model.sdf): x y z in metres
SENSORS = {"lidar_link": (0.1, 0.0, 0.26), "camera_link": (0.12, 0.0, 0.6)}


def localization_params(map_yaml, x, y, yaw):
    """What the launch arguments change in config/nav2_rover.yaml."""
    return [{"yaml_filename": map_yaml},
            {"initial_pose.x": x, "initial_pose.y": y, "initial_pose.yaw": yaw}]


def truth_origin(text):
    """truth_check's map origin from "x,y,z,roll,pitch,yaw" (settings.py vehicle drone pose:
    the drone's dock, where its map starts)."""
    x, y, _, _, _, yaw = (float(v) for v in text.split(","))
    return {"origin_x": x, "origin_y": y, "origin_yaw": yaw}


def _nodes(context):
    cfg = context.launch_configurations
    map_yaml = os.path.expanduser(cfg["map"])
    x, y, yaw = (float(cfg[k]) for k in ("x", "y", "yaw"))
    config = os.path.join(get_package_share_directory("survey_patrol_bringup"), "config")
    nav2 = os.path.join(config, "nav2_rover.yaml")
    map_params, pose_params = localization_params(map_yaml, x, y, yaw)
    common = {"use_sim_time": False}
    nodes = [Node(package="tf2_ros", executable="static_transform_publisher",
                  name=f"{link}_frame", namespace=NS, output="screen",
                  arguments=["--x", str(px), "--y", str(py), "--z", str(pz),
                             "--frame-id", f"{NS}/base_link", "--child-frame-id", f"{NS}/{link}"])
             for link, (px, py, pz) in SENSORS.items()]
    nodes += [
        Node(package="survey_patrol", executable="wheel_odometry", namespace=NS, output="screen"),
        Node(package="survey_patrol", executable="rover_scan", namespace=NS, output="screen"),
        Node(package="survey_patrol", executable="scan_odometry", namespace=NS, output="screen",
             parameters=[{"lidar_x": SENSORS["lidar_link"][0]}]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             namespace=NS, output="screen", parameters=[os.path.join(config, "ekf_rover.yaml")]),
        Node(package="nav2_map_server", executable="map_server", name="map_server", namespace=NS,
             output="screen", parameters=[nav2, map_params, common]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", namespace=NS, output="screen",
             parameters=[nav2, pose_params, common]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", namespace=NS, output="screen",
             parameters=[common, {"autostart": True, "bond_timeout": 0.0,
                                  "node_names": ["map_server", "amcl"]}]),
        Node(package="survey_patrol", executable="slam_to_px4", namespace=NS, output="screen"),
        Node(package="survey_patrol", executable="truth_check", namespace=NS, output="screen",
             parameters=[{"model": cfg["truth_model"], "csv": cfg["truth_csv"],
                          **truth_origin(cfg["truth_origin"])}]),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map", description="the saved map's yaml (a survey's map.yaml)"),
        DeclareLaunchArgument("x", default_value="0.0", description="the start in the map, m"),
        DeclareLaunchArgument("y", default_value="0.0", description="the start in the map, m"),
        DeclareLaunchArgument("yaw", default_value="0.0", description="the start heading, rad"),
        DeclareLaunchArgument("truth_model", default_value="r1_rover_survey_2",
                              description="the rover's model name in Gazebo (truth_check)"),
        DeclareLaunchArgument("truth_origin", default_value="3,10,0,0,0,0",
                              description="the map's origin in Gazebo's world (truth_check)"),
        DeclareLaunchArgument("truth_csv", default_value="",
                              description="truth_check's CSV file; empty: none"),
        OpaqueFunction(function=_nodes),
    ])
