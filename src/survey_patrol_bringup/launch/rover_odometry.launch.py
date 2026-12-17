"""The rover's odometry (steps 5 and 6): the `odom_rover` part of the rover tab. It runs the
whole run; the map frame comes from the rover's survey (slam_toolbox, rover_survey.launch.py) or
from AMCL on the shared map (rover_localization.launch.py).

    ros2 launch survey_patrol_bringup rover_odometry.launch.py x:=0.0 y:=12.0 yaw:=0.0

The chain, all in the namespace /rover, every frame starting with rover/. The rover has no PX4
(step U): its base (Gazebo's DiffDrive, or the real base driver) gives the wheels and the IMU.

  /rover/joint_states (the driven wheels' turn rates)
    -> wheel_odometry (survey_patrol)      /rover/wheel/odometry: forward speed
  /rover/scan (the 2D lidar, frame rover/lidar_link)
    -> scan_odometry (survey_patrol)       /rover/scan/odometry: forward and sideways speed by
                                           scan matching (the wheels miss the slip in turns)
  /rover/imu/data (the base's IMU)         the turn rate
    -> robot_localization (ekf_node)       rover/odom -> rover/base_link, /rover/odometry/filtered.
                                           It starts at x, y, yaw: the rover's dock in the drone's
                                           map frame (initial_state). slam_toolbox starts its map
                                           at that pose, so the rover's survey map is in the
                                           drone's frame (docs/PLAN.md, section 3).
  static transforms                        rover/base_link -> rover/lidar_link, rover/pan_link
                                           (hardware.yaml rover.lidar_2d.mount, pan_tilt.mount)
  static transform drone/map -> rover/map  identity: both maps start at the drone's dock, so
                                           they are one frame (docs/PLAN.md, section 3). Only
                                           for one view of both robots (./run view); no node
                                           of the rover reads it. If the rover is drawn off its
                                           place on the drone's map, the frames do not agree.
  /rover/truth/pose (Gazebo) + the TF
    -> truth_check (survey_patrol)         simulation only, diagnosis: the map position's error
                                           against Gazebo's true pose, in the log and in truth_csv
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from survey_patrol import hardware, sim_clock

NS = "rover"
# the rover's sensors with a frame of their own, and where hardware.yaml says they sit
# (the camera moves on the pan-tilt: only the pan-tilt's base is fixed. Nothing reads the
# camera's frame now; the dispatcher aims from hardware.yaml's numbers)
SENSORS = {"lidar_link": "rover.lidar_2d", "pan_link": "rover.pan_tilt"}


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


def sensor_frame(hw, link, where):
    """The static transform rover/base_link -> rover/<link> at the sensor's mount."""
    (x, y, z), (roll, pitch, yaw) = hardware.mount(hw, where)
    args = []
    for name, value in (("x", x), ("y", y), ("z", z), ("roll", roll), ("pitch", pitch),
                        ("yaw", yaw)):
        args += [f"--{name}", f"{value:.6g}"]
    return Node(package="tf2_ros", executable="static_transform_publisher",
                name=f"{link}_frame", namespace=NS, output="screen",
                arguments=args + ["--frame-id", f"{NS}/base_link",
                                  "--child-frame-id", f"{NS}/{link}"])


def _nodes(context):
    cfg = context.launch_configurations
    x, y, yaw = (float(cfg[k]) for k in ("x", "y", "yaw"))
    config = os.path.join(get_package_share_directory("survey_patrol_bringup"), "config")
    hw = hardware.load()
    nodes = [sensor_frame(hw, link, where) for link, where in SENSORS.items()]
    # the drone's map frame is the rover's map frame: one view of both robots
    nodes.append(Node(package="tf2_ros", executable="static_transform_publisher",
                      name="shared_map_frame", namespace=NS, output="screen",
                      arguments=["--frame-id", "drone/map", "--child-frame-id", f"{NS}/map"]))
    nodes += [
        Node(package="survey_patrol", executable="wheel_odometry", namespace=NS, output="screen"),
        Node(package="survey_patrol", executable="scan_odometry", namespace=NS, output="screen",
             parameters=[{"lidar_x": hardware.mount(hw, "rover.lidar_2d")[0][0],
                          "max_speed": float(hw["rover"]["limits"]["speed"]),
                          "max_turn": math.radians(float(hw["rover"]["limits"]["yaw_rate"]))}]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             namespace=NS, output="screen",
             parameters=[os.path.join(config, "ekf_rover.yaml"),
                         {"initial_state": initial_state(x, y, yaw)}]),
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
        DeclareLaunchArgument("truth_model", default_value="ugv_rover_2",
                              description="the rover's model name in Gazebo (truth_check)"),
        DeclareLaunchArgument("truth_origin", default_value="3,10,0,0,0,0",
                              description="the map's origin in Gazebo's world (truth_check)"),
        DeclareLaunchArgument("truth_csv", default_value="",
                              description="truth_check's CSV file; empty: none"),
        OpaqueFunction(function=_nodes),
    ])
