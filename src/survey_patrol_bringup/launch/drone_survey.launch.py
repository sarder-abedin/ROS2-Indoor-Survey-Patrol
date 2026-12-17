"""The drone's survey (step 3): the `survey_drone` part of the drone tab, started once it flies.

    ros2 launch survey_patrol_bringup drone_survey.launch.py out_dir:=~/survey_logs/latest/survey

* explore_lite (m-explore-ros2, built from source)  frontier exploration: sends Nav2
                         (/drone/navigate_to_pose) to the nearest edge between known and unknown
                         space on Nav2's global costmap, until none is left
* map_saver (Nav2) + its lifecycle manager          saves the map when asked
* survey_camera (survey_patrol)                     a colour + depth picture each metre, with the
                                                    camera's pose: /drone/survey/...
* survey_cloud (survey_patrol)                     the 3D lidar once a second, thinned, in the
                                                    map, with its origin: /drone/survey/cloud
                                                    (for the shared map, docs/PLAN.md)
* rosbag2 (ros2 bag record)                         records those into <out_dir>/bag (MCAP)
* with record_raw:=true only:
  rosbag2, a second recording                       the raw sensors into <out_dir>/raw (MCAP,
                                                    zstd): raw_topics()
* survey_mission (survey_patrol)                    the order: explore, save the map, back to the
                                                    dock, land. When it ends, this launch ends,
                                                    and rosbag2 closes the recording.

Frames and topics as in the flight (launch/drone_flight.launch.py): namespace /drone, frames
drone/..., /tf not remapped.
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from survey_patrol import hardware, sim_clock

NS = "drone"
# What rosbag2 records: everything survey_camera gives per picture, the story and the lidar
# keyframes. Since step 5a the drone's pose is MOLA's lidar odometry, which has no loop closure:
# no pose is corrected later, so there is no pose graph to record (slam_toolbox's new_node_event
# and pose_graph are gone; screening/shared_map.py keeps each keyframe where it was taken).
RECORDED = ["survey/image", "survey/depth", "survey/camera_pose", "survey/camera_info",
            "survey/depth_info", "survey/events", "survey/cloud", "survey/cloud_origin"]


def explore_params():
    """explore_lite's parameters: its sample config/params.yaml (m-explore-ros2 326cf8a), with the
    drone's frame, Nav2's global costmap (unknown space kept: track_unknown_space) instead of the
    raw map, and no return to the start (survey_mission flies back itself, then lands)."""
    return {
        "robot_base_frame": f"{NS}/base_link",
        "costmap_topic": "global_costmap/costmap",
        "costmap_updates_topic": "global_costmap/costmap_updates",
        "visualize": True,                    # /drone/explore/frontiers (RViz)
        "planner_frequency": 0.15,            # the sample's: a new goal every ~7 s; each new
                                              # goal restarts Nav2's path (0.5 was jerky)
        "progress_timeout": 30.0,             # no progress for 30 s: that edge is given up
        "potential_scale": 3.0,
        "orientation_scale": 0.0,
        "gain_scale": 1.0,
        "transform_tolerance": 0.3,
        "min_frontier_size": 0.75,
        "return_to_init": False,
        "use_sim_time": sim_clock.USE_SIM_TIME,
    }


def floor_m2(world_yaml):
    """The warehouse's floor area inside its outer walls (worlds/warehouse.yaml `size`). Used only
    for the "% mapped" lines. In a real building it is not known: 0, and the lines give m2 only."""
    if not sim_clock.SIM:
        return 0.0
    with open(world_yaml) as handle:
        x, y = yaml.safe_load(handle)["size"]
    return float(x) * float(y)


def warehouse_yaml(context, share):
    """The chosen warehouse's description: the launch argument, or worlds/warehouse.yaml."""
    given = context.launch_configurations.get("warehouse_yaml", "")
    return given or os.path.join(share, "worlds", "warehouse.yaml")


# The raw recording (record_raw:=true): what MOLA needs, as the sensors gave it: the lidar cloud
# in drone/lidar3d_link and the IMU. In simulation also Gazebo's clock (the replay plays it as
# /clock) and the true pose (for the score only; no method reads it); the IMU is then the one
# without Gazebo's true orientation. About 5 MB/s before compression (an estimate: 16384 points
# of about 32 bytes, 10 a second).
RAW_RECORDED = ["points", "imu/raw", "clock", "truth/pose"]


def sim_time_flag():
    """rosbag2's record time: Gazebo's in simulation (step 4), the computer's on a real robot."""
    return ["--use-sim-time"] if sim_clock.SIM else []


def raw_topics():
    if sim_clock.SIM:
        return [f"/{NS}/{t}" for t in RAW_RECORDED]
    return [f"/{NS}/points", hardware.load()[NS]["imu"]["real_topic"]]


def raw_bag_command(out_dir):
    # zstd_fast: rosbag2_storage_mcap's preset that compresses each chunk (zstd, fast level)
    return (["ros2", "bag", "record", "-o", os.path.join(out_dir, "raw"), "-s", "mcap"]
            + sim_time_flag() + ["--storage-preset-profile", "zstd_fast", "--topics"]
            + raw_topics())


def is_true(text):
    return str(text).strip().lower() in ("1", "true", "yes")


def bag_command(out_dir):
    # in simulation each message's record time is Gazebo's too, as its stamp (step 4)
    return (["ros2", "bag", "record", "-o", os.path.join(out_dir, "bag"), "-s", "mcap"]
            + sim_time_flag() + ["--topics"] + [f"/{NS}/{t}" for t in RECORDED])


def camera_params(hw):
    """survey_camera's camera, from hardware.yaml."""
    cam = hw[NS]["camera"]
    return {"camera_xyz": hardware.camera_lens(hw, NS),
            "colour_width": cam["width"], "colour_height": cam["height"],
            "colour_hfov": math.radians(cam["horizontal_fov"]),
            "depth_width": cam["depth_width"], "depth_height": cam["depth_height"],
            "depth_hfov": math.radians(cam["depth_horizontal_fov"])}


def _nodes(context):
    out_dir = os.path.expanduser(context.launch_configurations["out_dir"])
    timeout = float(context.launch_configurations["timeout_min"])
    share = get_package_share_directory("survey_patrol_bringup")
    common = dict(sim_clock.PARAMS)
    mission = Node(package="survey_patrol", executable="survey_mission", namespace=NS,
                   output="screen",
                   parameters=[common, {"out_dir": out_dir, "timeout_min": timeout,
                                        "floor_m2": floor_m2(warehouse_yaml(context, share))}])
    raw = []
    if is_true(context.launch_configurations["record_raw"]):
        # in simulation /drone/imu/raw comes from the slam_drone part (imu_without_truth)
        raw = [ExecuteProcess(cmd=raw_bag_command(out_dir), name="raw_bag", output="screen")]
    return [
        Node(package="explore_lite", executable="explore", name="explore_node", namespace=NS,
             output="screen", parameters=[explore_params()]),
        Node(package="nav2_map_server", executable="map_saver_server", name="map_saver",
             namespace=NS, output="screen",
             parameters=[common, {"save_map_timeout": 5.0}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_survey", namespace=NS, output="screen",
             parameters=[common, {"autostart": True, "bond_timeout": 0.0,
                                  "node_names": ["map_saver"]}]),
        Node(package="survey_patrol", executable="survey_camera", namespace=NS, output="screen",
             parameters=[common, camera_params(hardware.load()),
                         {"timing_csv": context.launch_configurations["timing_csv"]}]),
        Node(package="survey_patrol", executable="survey_cloud", namespace=NS, output="screen",
             parameters=[common]),
        ExecuteProcess(cmd=bag_command(out_dir), name="survey_bag", output="screen"),
    ] + raw + [
        mission,
        # the mission ended: stop everything here (rosbag2 then closes the recording)
        RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[
            EmitEvent(event=Shutdown(reason="the survey is over"))])),
    ]


def generate_launch_description():
    return LaunchDescription([
        sim_clock.launch_action(),  # every node on Gazebo's time (step 4)
        DeclareLaunchArgument("out_dir", default_value="~/survey_logs/latest/survey",
                              description="where the map and the recording go"),
        DeclareLaunchArgument("timeout_min", default_value="30",
                              description="the longest exploration (minutes)"),
        DeclareLaunchArgument("warehouse_yaml", default_value="",
                              description="the warehouse's description (scripts/settings.py "
                                          "warehouse source); empty: worlds/warehouse.yaml"),
        DeclareLaunchArgument("timing_csv", default_value="",
                              description="each picture's times (survey_camera, the picture "
                                          "timing); empty: none"),
        DeclareLaunchArgument("record_raw", default_value="false",
                              description="true: also record the raw sensors into <out_dir>/raw "
                                          "(docs/PLAN.md part 1, step 3)"),
        OpaqueFunction(function=_nodes),
    ])
