"""The rover's survey (docs/PLAN.md option B): the `survey_rover` part of the rover tab. While the
drone maps the upper levels, the rover maps the floor level with its 2D lidar (hardware.yaml
rover.lidar_2d). scripts/rover.sh starts it once the rover's pilot is ready; the rover's SLAM
runs in the `map_rover` part (rover_slam.launch.py).

    ros2 launch survey_patrol_bringup rover_survey.launch.py \
        out_dir:=~/survey_logs/latest/survey/rover x:=0.0 y:=12.0 yaw:=0.0

* explore_lite           sends the rover's Nav2 to the nearest unmapped edge, until none is left
* map_saver + its lifecycle manager    saves the rover's map: <out_dir>/map.yaml
* survey_mission (lands false)         explore, save the map, back to the dock (x, y, yaw); it
                         writes the rover's track (<out_dir>/track.csv: where it drove is free
                         floor) and its end pose (<out_dir>/end_pose.yaml: where AMCL starts).
                         During the survey the rover's planner may plan into unknown space
                         (explore_lite's goals lie on its edge); after it, not.

When survey_mission ends, this launch ends. The rover stands on its dock, on its SLAM map, until
the shared map is built; then the `map_rover` part switches to AMCL on it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from survey_patrol import sim_clock

NS = "rover"


def _nodes(context):
    cfg = context.launch_configurations
    out_dir = os.path.expanduser(cfg["out_dir"])
    x, y, yaw = (float(cfg[k]) for k in ("x", "y", "yaw"))
    share = get_package_share_directory("survey_patrol_bringup")
    common = dict(sim_clock.PARAMS)
    explore = dict(_drone_explore(share), robot_base_frame=f"{NS}/base_link")
    mission = Node(package="survey_patrol", executable="survey_mission", namespace=NS,
                   output="screen",
                   parameters=[common, {
                       "out_dir": out_dir, "timeout_min": float(cfg["timeout_min"]),
                       "floor_m2": _floor_m2(context, share), "lands": False,
                       "dock_x": x, "dock_y": y, "dock_yaw": yaw,
                       "track_csv": os.path.join(out_dir, "track.csv"),
                       "end_pose_file": os.path.join(out_dir, "end_pose.yaml"),
                       "unknown_planner": "planner_server"}])
    return [
        Node(package="explore_lite", executable="explore", name="explore_node", namespace=NS,
             output="screen", parameters=[explore]),
        Node(package="nav2_map_server", executable="map_saver_server", name="map_saver",
             namespace=NS, output="screen", parameters=[common, {"save_map_timeout": 5.0}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_survey", namespace=NS, output="screen",
             parameters=[common, {"autostart": True, "bond_timeout": 0.0,
                                  "node_names": ["map_saver"]}]),
        mission,
        RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[
            EmitEvent(event=Shutdown(reason="the rover's survey is over"))])),
    ]


def _load(share, name):
    """A launch file of this package as a module (its helper functions)."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(name, os.path.join(share, "launch", name))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _drone_explore(share):
    """explore_lite's parameters: the drone's (drone_survey.launch.py); the caller sets the
    rover's frame."""
    return _load(share, "drone_survey.launch.py").explore_params()


def _floor_m2(context, share):
    survey = _load(share, "drone_survey.launch.py")
    return survey.floor_m2(survey.warehouse_yaml(context, share))


def generate_launch_description():
    return LaunchDescription([
        sim_clock.launch_action(),  # every node on Gazebo's time (step 4)
        DeclareLaunchArgument("out_dir", default_value="~/survey_logs/latest/survey/rover",
                              description="where the rover's map, track and end pose go"),
        DeclareLaunchArgument("warehouse_yaml", default_value="",
                              description="the warehouse's description (scripts/settings.py "
                                          "warehouse source); empty: worlds/warehouse.yaml"),
        DeclareLaunchArgument("timeout_min", default_value="30",
                              description="the longest exploration (minutes)"),
        DeclareLaunchArgument("x", default_value="0.0", description="the dock in the map, m"),
        DeclareLaunchArgument("y", default_value="0.0", description="the dock in the map, m"),
        DeclareLaunchArgument("yaw", default_value="0.0", description="the dock heading, rad"),
        OpaqueFunction(function=_nodes),
    ])
