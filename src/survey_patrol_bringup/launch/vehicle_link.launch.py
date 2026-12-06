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
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    mavros_share = get_package_share_directory("mavros")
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
    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(mavros_share, "launch", "node.launch")),
        launch_arguments={
            "fcu_url": LaunchConfiguration("fcu_url"),
            "gcs_url": "",
            "namespace": LaunchConfiguration("namespace"),
            "tgt_system": LaunchConfiguration("tgt_system"),
            "tgt_component": "1",
            "pluginlists_yaml": LaunchConfiguration("pluginlists_yaml"),
            "config_yaml": os.path.join(mavros_share, "launch", "px4_config.yaml"),
            "log_output": "screen",
            "fcu_protocol": "v2.0",
            "respawn_mavros": "false",
        }.items(),
    )
    return LaunchDescription(args + [mavros])
