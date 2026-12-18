"""The rover's position on a saved map (steps 5 and 6): the `loc_rover` part of the rover tab.
The odometry is rover_odometry.launch.py (the `odom_rover` part).

    ros2 launch survey_patrol_bringup rover_localization.launch.py \
        map:=~/survey_logs/<run>/survey/shared/rover_map.yaml x:=0.0 y:=12.0 yaw:=0.0

  the saved map: the shared map's rover layer (survey/shared/rover_map.yaml, docs/PLAN.md), or
  for an older survey the drone's map (survey/map.yaml)
    -> map_server                          /rover/map, frame rover/map
  /rover/scan + the map
    -> AMCL                                rover/map -> rover/odom; it starts at x, y, yaw (the
                                           rover's pose in the map: its dock, or where its survey
                                           ended)

map_server and AMCL are lifecycle nodes: their lifecycle manager configures and activates them
(bond_timeout 0, as in drone_flight.launch.py).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from survey_patrol import hardware, sim_clock

NS = "rover"


def localization_params(map_yaml, x, y, yaw):
    """What the launch arguments change in config/nav2_rover.yaml."""
    return [{"yaml_filename": map_yaml},
            {"initial_pose.x": x, "initial_pose.y": y, "initial_pose.yaw": yaw}]


def _nodes(context):
    cfg = context.launch_configurations
    map_yaml = os.path.expanduser(cfg["map"])
    x, y, yaw = (float(cfg[k]) for k in ("x", "y", "yaw"))
    config = os.path.join(get_package_share_directory("survey_patrol_bringup"), "config")
    nav2 = os.path.join(config, "nav2_rover.yaml")
    map_params, pose_params = localization_params(map_yaml, x, y, yaw)
    common = dict(sim_clock.PARAMS)
    return [
        Node(package="nav2_map_server", executable="map_server", name="map_server", namespace=NS,
             output="screen", parameters=[nav2, map_params, common]),
        # laser_min_range: AMCL leaves out what is on the rover (hardware.lidar_min_range)
        Node(package="nav2_amcl", executable="amcl", name="amcl", namespace=NS, output="screen",
             parameters=[nav2, pose_params, common,
                         {"laser_min_range": hardware.lidar_min_range(hardware.load())}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", namespace=NS, output="screen",
             parameters=[common, {"autostart": True, "bond_timeout": 0.0,
                                  "node_names": ["map_server", "amcl"]}]),
        # step L: sure, unsure or lost, from the scan on the map and AMCL's spread
        Node(package="survey_patrol", executable="localization_check",
             name="localization_check", namespace=NS, output="screen", parameters=[common]),
    ]


def generate_launch_description():
    return LaunchDescription([
        sim_clock.launch_action(),  # every node on Gazebo's time (step 4)
        DeclareLaunchArgument("map", description="the saved map's yaml"),
        DeclareLaunchArgument("x", default_value="0.0", description="the start in the map, m"),
        DeclareLaunchArgument("y", default_value="0.0", description="the start in the map, m"),
        DeclareLaunchArgument("yaw", default_value="0.0", description="the start heading, rad"),
        OpaqueFunction(function=_nodes),
    ])
