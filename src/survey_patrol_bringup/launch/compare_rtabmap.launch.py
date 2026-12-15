"""RTAB-Map on a raw recording, for the offline comparison (docs/PLAN.md part 1, step 3).
./run compare starts it, plays the recording (its Gazebo clock as /clock) and scores the poses.

    ros2 launch survey_patrol_bringup compare_rtabmap.launch.py out_dir:=<folder>

Nodes and parameters are those of RTAB-Map's own 3D lidar example, rtabmap_examples
launch/lidar3d.launch.py (branch lyrical-devel, read for this step), with:
  * imu_topic set: the example then adds imu_to_tf, which makes the gravity-levelled guess frame
    <base>_stabilized from the IMU's orientation, and icp_odometry waits for the IMU;
  * deskewing off: Gazebo's gpu_lidar takes each turn at one moment, so there is no skew to remove;
  * no rtabmap_viz (no window), the database in <out_dir>, not ~/.ros.
The IMU's orientation must be estimated from its gyro and accelerometer: the recorded IMU has none
(imu_without_truth removed Gazebo's true one). imu_filter_madgwick does that here, without a
magnetometer (use_mag false), as the example's notes say for an IMU without orientation.

* static_transform_publisher    drone/base_link -> drone/lidar3d_link, 0.30 m up: the lidar's fixed
                                mount (models/x500_survey lidar3d_link)
* imu_filter_madgwick           /drone/imu/raw -> /drone/imu/data (with orientation)
* imu_to_tf (rtabmap_util)      drone/base_link_stabilized, from that orientation
* icp_odometry (rtabmap_odom)   the lidar odometry: icp_odom
* rtabmap (rtabmap_slam)        the graph and its loop closures: map frame new_map, mapGraph,
                                info
* pose_recorder (survey_patrol) writes odom.tum, map.tum and final.tum into out_dir
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

BASE = "drone/base_link"
LIDAR = "drone/lidar3d_link"
LIDAR_XYZ = ("0", "0", "0.30")
LIDAR_TOPIC = "/drone/points"
IMU_RAW = "/drone/imu/raw"
IMU = "/drone/imu/data"
VOXEL_M = 0.1   # the example's default voxel_size
MAP_FRAME = "new_map"


def shared(voxel):
    """The example's shared_parameters (frame and ICP), with use_sim_time on."""
    return {
        "use_sim_time": True,
        "frame_id": BASE,
        "qos": 1,
        "approx_sync": False,
        "wait_for_transform": 0.2,
        "Icp/PointToPlane": "true",
        "Icp/Iterations": "10",
        "Icp/VoxelSize": str(voxel),
        "Icp/Epsilon": "0.001",
        "Icp/PointToPlaneK": "20",
        "Icp/PointToPlaneRadius": "0",
        "Icp/MaxTranslation": "3",
        "Icp/MaxCorrespondenceDistance": str(voxel * 10.0),   # the example's rule of thumb
        "Icp/Strategy": "1",
        "Icp/OutlierRatio": "0.7",
    }


def odometry(voxel):
    """The example's icp_odometry_parameters, with the IMU's guess frame and no deskewing."""
    return {
        "expected_update_rate": 15.0,
        "deskewing": False,
        "odom_frame_id": "icp_odom",
        "guess_frame_id": BASE + "_stabilized",
        "deskewing_slerp": True,
        "wait_imu_to_init": True,
        "Odom/ScanKeyFrameThr": "0.4",
        "OdomF2M/ScanSubtractRadius": str(voxel),
        "OdomF2M/ScanMaxSize": "15000",
        "OdomF2M/BundleAdjustment": "false",
        "Icp/CorrespondenceRatio": "0.01",
    }


def mapping(out_dir):
    """The example's rtabmap_parameters, with the database in out_dir."""
    return {
        "subscribe_depth": False,
        "subscribe_rgb": False,
        "subscribe_odom_info": True,
        "subscribe_scan_cloud": True,
        "map_frame_id": MAP_FRAME,
        "odom_sensor_sync": True,
        "database_path": os.path.join(out_dir, "rtabmap.db"),
        "RGBD/ProximityMaxGraphDepth": "0",
        "RGBD/ProximityPathMaxNeighbors": "1",
        "RGBD/AngularUpdate": "0.05",
        "RGBD/LinearUpdate": "0.05",
        "RGBD/CreateOccupancyGrid": "false",
        "Mem/NotLinkedNodesKept": "false",
        "Mem/STMSize": "30",
        "Reg/Strategy": "1",
        "Icp/CorrespondenceRatio": "0.2",   # the example's min_loop_closure_overlap default
    }


def _nodes(context):
    out_dir = os.path.expanduser(context.launch_configurations["out_dir"])
    os.makedirs(out_dir, exist_ok=True)
    sim = {"use_sim_time": True}
    remap = [("odom", "icp_odom"), ("imu", IMU), ("scan_cloud", LIDAR_TOPIC)]
    return [
        Node(package="tf2_ros", executable="static_transform_publisher", output="screen",
             parameters=[sim],
             arguments=["--x", LIDAR_XYZ[0], "--y", LIDAR_XYZ[1], "--z", LIDAR_XYZ[2],
                        "--frame-id", BASE, "--child-frame-id", LIDAR]),
        Node(package="imu_filter_madgwick", executable="imu_filter_madgwick_node",
             output="screen",
             parameters=[sim, {"use_mag": False, "publish_tf": False, "world_frame": "enu"}],
             remappings=[("imu/data_raw", IMU_RAW), ("imu/data", IMU)]),
        Node(package="rtabmap_util", executable="imu_to_tf", output="screen",
             parameters=[sim, {"fixed_frame_id": BASE + "_stabilized", "base_frame_id": BASE,
                               "wait_for_transform_duration": 0.001}],
             remappings=[("imu/data", IMU)]),
        Node(package="rtabmap_odom", executable="icp_odometry", output="screen",
             parameters=[shared(VOXEL_M), odometry(VOXEL_M)], remappings=remap),
        Node(package="rtabmap_slam", executable="rtabmap", output="screen",
             parameters=[shared(VOXEL_M), mapping(out_dir)], remappings=remap,
             arguments=["-d"]),   # a new database each time
        Node(package="survey_patrol", executable="pose_recorder", output="screen",
             parameters=[sim, {"out_dir": out_dir, "map_frame": MAP_FRAME, "base_frame": BASE}],
             remappings=[("odom", "icp_odom"), ("map_graph", "mapGraph")]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("out_dir", description="where the poses and the database go"),
        OpaqueFunction(function=_nodes),
    ])
