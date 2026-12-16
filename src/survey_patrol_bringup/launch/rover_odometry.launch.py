"""The rover's odometry (steps 5 and 6): the `odom_rover` part of the rover tab. It runs the
whole run; the map frame comes from the rover's survey (slam_toolbox, rover_survey.launch.py) or
from AMCL on the shared map (rover_localization.launch.py).

    ros2 launch survey_patrol_bringup rover_odometry.launch.py x:=0.0 y:=12.0 yaw:=0.0

The chain, all in the namespace /rover, every frame starting with rover/:

  /rover/joint_states (the wheels' turn rates, Gazebo)
    -> wheel_odometry (survey_patrol)      /rover/wheel/odometry: forward speed
  /rover/scan (the 2D lidar, Gazebo's frame and simulation time)
    -> rover_scan (survey_patrol)          /rover/localization/scan: stamped now, rover/lidar_link
  /rover/localization/scan
    -> scan_odometry (survey_patrol)       /rover/scan/odometry: forward and sideways speed by
                                           scan matching (the wheels miss the slip in turns)
  /rover/mavros/imu/data (PX4's IMU)       the turn rate
    -> robot_localization (ekf_node)       rover/odom -> rover/base_link, /rover/odometry/filtered.
                                           It starts at x, y, yaw: the rover's dock in the drone's
                                           map frame (initial_state). slam_toolbox starts its map
                                           at that pose, so the rover's survey map is in the
                                           drone's frame (docs/PLAN.md, section 3).
  rover/map -> rover/base_link
    -> slam_to_px4 (survey_patrol)         /rover/mavros/vision_pose/pose: PX4 fuses it
                                           (EKF2_EV_CTRL 9); /rover/slam/px4_agrees
  static transforms                        rover/base_link -> rover/lidar_link, rover/camera_link
                                           (models/r1_rover_survey/model.sdf)
  static transform drone/map -> rover/map  identity: both maps start at the drone's dock, so
                                           they are one frame (docs/PLAN.md, section 3). Only
                                           for one view of both robots (./run view); no node
                                           of the rover reads it. If the rover is drawn off its
                                           place on the drone's map, the frames do not agree.
  /rover/truth/pose (Gazebo) + the TF
    -> truth_check (survey_patrol)         diagnosis only: the map position's error against
                                           Gazebo's true pose, in the log and in truth_csv
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from survey_patrol import sim_clock

NS = "rover"
# Where the sensors sit on the rover (models/r1_rover_survey/model.sdf): x y z in metres
SENSORS = {"lidar_link": (0.1, 0.0, 0.26), "camera_link": (0.12, 0.0, 0.6)}


def initial_state(x, y, yaw):
    """robot_localization's initial_state (15 values: x y z, roll pitch yaw, their speeds and
    accelerations) for a start at (x, y, yaw)."""
    state = [0.0] * 15
    state[0], state[1], state[5] = float(x), float(y), float(yaw)
    return state


def truth_origin(text):
    """truth_check's map origin from "x,y,z,roll,pitch,yaw" (settings.py vehicle drone pose:
    the drone's dock, where its map starts)."""
    x, y, _, _, _, yaw = (float(v) for v in text.split(","))
    return {"origin_x": x, "origin_y": y, "origin_yaw": yaw}


def _nodes(context):
    cfg = context.launch_configurations
    x, y, yaw = (float(cfg[k]) for k in ("x", "y", "yaw"))
    config = os.path.join(get_package_share_directory("survey_patrol_bringup"), "config")
    nodes = [Node(package="tf2_ros", executable="static_transform_publisher",
                  name=f"{link}_frame", namespace=NS, output="screen",
                  arguments=["--x", str(px), "--y", str(py), "--z", str(pz),
                             "--frame-id", f"{NS}/base_link", "--child-frame-id", f"{NS}/{link}"])
             for link, (px, py, pz) in SENSORS.items()]
    # the drone's map frame is the rover's map frame: one view of both robots
    nodes.append(Node(package="tf2_ros", executable="static_transform_publisher",
                      name="shared_map_frame", namespace=NS, output="screen",
                      arguments=["--frame-id", "drone/map", "--child-frame-id", f"{NS}/map"]))
    nodes += [
        Node(package="survey_patrol", executable="wheel_odometry", namespace=NS, output="screen"),
        Node(package="survey_patrol", executable="rover_scan", namespace=NS, output="screen"),
        Node(package="survey_patrol", executable="scan_odometry", namespace=NS, output="screen",
             parameters=[{"lidar_x": SENSORS["lidar_link"][0]}]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             namespace=NS, output="screen",
             parameters=[os.path.join(config, "ekf_rover.yaml"),
                         {"initial_state": initial_state(x, y, yaw)}]),
        Node(package="survey_patrol", executable="slam_to_px4", namespace=NS, output="screen"),
    ]
    if sim_clock.SIM:   # the score against Gazebo's true pose: simulation only
        nodes.append(Node(package="survey_patrol", executable="truth_check", namespace=NS,
                          output="screen",
                          parameters=[{"model": cfg["truth_model"], "csv": cfg["truth_csv"],
                                       **truth_origin(cfg["truth_origin"])}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        sim_clock.launch_action(),  # every node on Gazebo's time (step 4)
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
