"""One robot's link to its PX4: MAVROS under the robot's namespace, with only the plugins the
project uses (config/mavros_pluginlists.yaml).

    ros2 launch survey_patrol_bringup vehicle_link.launch.py \
        namespace:=drone fcu_url:=udp://:14541@ tgt_system:=2

Copied from ROS2-Gazebo-Simulation (px4_vehicle_bridge/launch/vehicle_bridge.launch.py), MAVROS
part only. MAVROS's node.launch, not its px4.launch: px4.launch fixes its own plugin list, which
loads almost every plugin. The arguments are node.launch's (MAVROS 2.17.0); the rest is what
px4.launch passes. The namespace is given to node.launch only (wrapping it in a PushRosNamespace
as well gave /drone/drone/mavros/... in ROS2-Gazebo-Simulation).

tgt_system matters: PX4 SITL instance N is MAVLink system 1 + N. With the wrong one PX4 ignores
arming and mode commands while heartbeats still flow, so the link looks healthy.

The settings are MAVROS's own px4_config.yaml with the frames of the robot (step 2): every frame
starts with the robot's id, so two robots never share one (lesson 6):
  local_position  frame_id <id>/map, tf.child_frame_id <id>/base_link (the child frame of
                  mavros/local_position/odom, which robot_localization reads)
  imu             frame_id <id>/base_link
MAVROS's TF output stays off (tf.send false in px4_config.yaml): robot_localization and
slam_toolbox own the transforms.
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from survey_patrol import sim_clock


def robot_config(px4_config_path, robot_id):
    """MAVROS's px4_config.yaml with the robot's frames; returns the text."""
    with open(px4_config_path) as f:
        config = yaml.safe_load(f)
    frames = {
        "/**/local_position": {"frame_id": f"{robot_id}/map",
                               "tf.child_frame_id": f"{robot_id}/base_link"},
        "/**/imu": {"frame_id": f"{robot_id}/base_link"},
    }
    # every MAVROS node on Gazebo's time (docs/PLAN.md part 1, step 4)
    frames["/**"] = dict(sim_clock.PARAMS)
    for node, values in frames.items():
        config.setdefault(node, {}).setdefault("ros__parameters", {}).update(values)
    return yaml.safe_dump(config, sort_keys=False)


def _mavros(context):
    robot_id = context.launch_configurations["namespace"]
    mavros_share = get_package_share_directory("mavros")
    out = tempfile.NamedTemporaryFile("w", prefix=f"mavros_{robot_id}_", suffix=".yaml",
                                      delete=False)
    with out:
        out.write(robot_config(os.path.join(mavros_share, "launch", "px4_config.yaml"),
                               robot_id))
    return [IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(mavros_share, "launch", "node.launch")),
        launch_arguments={
            "fcu_url": LaunchConfiguration("fcu_url"),
            "gcs_url": "",
            "namespace": robot_id,
            "tgt_system": LaunchConfiguration("tgt_system"),
            "tgt_component": "1",
            "pluginlists_yaml": LaunchConfiguration("pluginlists_yaml"),
            "config_yaml": out.name,
            "log_output": "screen",
            "fcu_protocol": "v2.0",
            "respawn_mavros": "false",
        }.items(),
    )]


def generate_launch_description():
    ours = get_package_share_directory("survey_patrol_bringup")
    args = [
        DeclareLaunchArgument("namespace", description="the robot's id: drone or rover"),
        DeclareLaunchArgument("fcu_url", description="udp://:<14540 + PX4 instance>@"),
        DeclareLaunchArgument("tgt_system", description="PX4's MAVLink system: 1 + PX4 instance"),
        DeclareLaunchArgument(
            "pluginlists_yaml",
            default_value=os.path.join(ours, "config", "mavros_pluginlists.yaml"),
            description="the MAVROS plugins to load"),
    ]
    # MAVROS on Gazebo's time (step 4): it turns PX4's times into ROS times
    return LaunchDescription(args + [sim_clock.launch_action(), OpaqueFunction(function=_mavros)])
