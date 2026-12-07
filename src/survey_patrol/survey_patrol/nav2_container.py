"""One robot's Nav2 servers in one process (a component container), for both launch files.

Why (run 20261207_113929): as separate processes, the rover's bt_navigator did not find the
behavior_server's "wait" action server in 60 s, although the server had been active all that
time, and the bringup was aborted. In run 20261207_113327 it was follow_path, twice. Each process
is its own DDS participant: the servers find each other over UDP, among about 35 busy processes.
In one container they share one participant, so bt_navigator finds them inside the process. It
is also how nav2_bringup starts Nav2 (use_composition, the default): one container, the servers
loaded into it, and the lifecycle manager with them.

The container also gets the parameter file itself, as nav2_bringup does: the costmaps
(local_costmap, global_costmap) are nodes that the servers make, and they read their parameters
from the container's arguments.

  --isolated --executor-type single-threaded   each server on its own executor (nav2_bringup's
                                               choice for Lyrical: component_container_isolated
                                               became these flags)
"""

# The Nav2 servers, in the order the lifecycle manager brings them up (navigation_launch.py's
# order, without the servers the default tree does not use): (package, plugin, name).
SERVERS = [
    ("nav2_controller", "nav2_controller::ControllerServer", "controller_server"),
    ("nav2_planner", "nav2_planner::PlannerServer", "planner_server"),
    ("nav2_behaviors", "behavior_server::BehaviorServer", "behavior_server"),
    ("nav2_bt_navigator", "nav2_bt_navigator::BtNavigator", "bt_navigator"),
]
CONTAINER_ARGS = ["--isolated", "--executor-type", "single-threaded"]


def container(namespace, params, common):
    """The launch action: a component container named nav2_container in `namespace` with the
    four servers and lifecycle_manager_navigation in it. params: the ParameterFile."""
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.descriptions import ComposableNode

    nodes = [ComposableNode(package=package, plugin=plugin, name=name, namespace=namespace,
                            parameters=[params, common])
             for package, plugin, name in SERVERS]
    nodes.append(ComposableNode(
        package="nav2_lifecycle_manager", plugin="nav2_lifecycle_manager::LifecycleManager",
        name="lifecycle_manager_navigation", namespace=namespace,
        # bond_timeout 0: no bond. With one, the manager aborts the whole bringup when a busy
        # computer answers late (ROS2-Gazebo-Simulation: controller_server "unable to be reached
        # after 4.00s by bond"). Nav2 1.5.3, nav2_lifecycle_manager/src/lifecycle_manager.cpp.
        parameters=[common, {"autostart": True, "bond_timeout": 0.0,
                             "node_names": [name for _, _, name in SERVERS]}]))
    return ComposableNodeContainer(
        name="nav2_container", namespace=namespace, package="rclcpp_components",
        executable="component_container", arguments=CONTAINER_ARGS,
        parameters=[params, common], composable_node_descriptions=nodes, output="screen")
