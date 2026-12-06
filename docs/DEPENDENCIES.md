# Dependencies

What `./run setup` installs, where it comes from, and why. `./run doctor` checks all of it.

## The rules

1. Every algorithm comes from a standard package. The project's own code is glue only.
2. Never `pip install` into the system Python. Never `sudo pip`.
3. Python libraries go into the project's venv `.venv`. It is made with
   `--system-site-packages`, so it also sees ROS's Python packages (rclpy, cv_bridge, ...).
4. Never pip-install numpy, OpenCV or anything else ROS is built against. They come from apt.
   Setup pins numpy to the system's version (a pip constraints file) and stops if pip put its
   own copy of numpy or OpenCV into the venv.
5. Heavy machine learning (PyTorch, YOLO) stays out of the ROS nodes. It runs as separate
   tools that read and write files.
6. Model weights are downloaded once into `weights/` (git-ignored) and checked by SHA-256
   (`weights.lock`). A run never downloads anything.
7. `scripts/env.sh` is the one environment. Every tab, `./run shell`, `./run ci` and the build
   source it.

## Order of the setup steps

| Step | What | From |
|---|---|---|
| 1 | ROS 2 Lyrical, build tools, PX4's build packages, OpenCV development files, tmux | apt (`packages.ros.org`, Ubuntu) |
| 2 | ROS packages that Lyrical does not release (explore_lite) | `survey.repos`, pinned commit, with `vcs import` |
| 3 | Every ROS package our `package.xml` files name, and MAVROS's GeographicLib data | `rosdep install` (apt) |
| 4 | PX4 v1.17.0, built for simulation | git submodule, `make px4_sitl_default` |
| 5 | The venv `.venv` and the Python libraries | `requirements.txt`, `requirements-dev.txt` |
| 6 | Model weights | `weights.lock` |
| 7 | The workspace | `python -m colcon build` with the venv active |

Step 2 comes before step 3 on purpose. rosdep reads the `package.xml` files of `src/`, and
explore_lite's are only there after the import.

## ROS 2 packages (apt, Lyrical)

Checked in `ros/rosdistro` (`lyrical/distribution.yaml`) on 2026-12-06:

| Package | Version | Used for |
|---|---|---|
| mavros, mavros_msgs, mavros_extras | 2.17.0 | The link between ROS 2 and each PX4 (mavros_extras: `vision_pose`, step 2) |
| ros_gz (ros_gz_bridge, ros_gz_sim) | 3.0.12 | Gazebo sensor topics into ROS 2 |
| slam_toolbox | 2.10.0 | The drone's map and position (step 2) |
| Nav2 (nav2_controller, nav2_planner, nav2_behaviors, nav2_bt_navigator, nav2_lifecycle_manager, nav2_mppi_controller, nav2_navfn_planner, nav2_costmap_2d) | 1.5.3 | The drone's flight (step 2); AMCL and Nav2 for the rover (step 5) |
| pointcloud_to_laserscan | 2.1.1 | The 3D lidar as a level 2D slice for SLAM (step 2) |
| robot_localization | 3.11.0 | The drone's odometry from PX4's velocity (step 2); the rover's (step 5) |
| nav2_map_server | 1.5.3 | Saves the drone's map at the end of the survey (step 3) |
| rosbag2 (ros2bag, rosbag2_storage_mcap) | 0.33.4 | Records the survey's pictures (step 3) |
| python3-opencv, python3-numpy (apt) | | The survey pictures as JPEG (step 3) |
| vision_opencv, rviz2 | | Images, viewing |

**explore_lite is not released for Lyrical.** Setup builds it from source:
`robo-friends/m-explore-ros2`, commit `326cf8a0b487c34246bb8f3326afbcd69576dc60` (BSD licence).
Only `explore/` and `explore_lite_msgs/` are built; `map_merge/` gets a `COLCON_IGNORE`.
Not yet confirmed: that this commit builds on Lyrical. The first `./run setup` shows it. If it
needs a patch, the patch comes with step 3.

## Gazebo Jetty

Gazebo Jetty comes with ROS 2 Lyrical's vendor packages (`gz_sim_vendor` 0.4.8 = gz-sim 10.7.0).
Nothing extra is installed. If Gazebo was built from source in `~/gz_ws`, `env.sh` uses that one
instead. PX4 is then built against the same Gazebo; `./run doctor` checks that they match.

## PX4 v1.17.0

A git submodule in `external/PX4-Autopilot` (commit `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`).
`external/COLCON_IGNORE` keeps colcon out of it.

PX4's build needs **empy older than 4**. Ubuntu 26.04 and ROS use empy 4.2. So PX4 gets its own
venv, `.venv-px4`, made from `requirements-px4.txt`. That venv does not see the system's
packages, and it is used only for PX4's build. A build of v1.17.0 with Python 3.14 and empy 3.3.4
was tested.

Setup does not run PX4's `Tools/setup/ubuntu.sh`: it pip-installs with
`--break-system-packages`. Setup installs the same apt packages itself.

## Python libraries (.venv)

| Library | Version | Licence | Used for |
|---|---|---|---|
| ortools | 9.15.6755 | Apache-2.0 | The rover's visit order (step 6) |
| pytest | 9.2.0 | MIT | Tests (requirements-dev.txt) |
| flake8 | 7.5.0 | MIT | Lint (requirements-dev.txt) |

ortools 9.15.6755 has wheels for Python 3.14 and needs numpy 2.0.2 or newer. Ubuntu 26.04's numpy
is 2.3.5, so pip leaves it alone.

`requirements-ci.txt` holds only what `./run ci` needs without ROS: PyYAML, pytest, flake8.

## Step 4: the detector (not installed yet)

The plan is **ultralytics** (YOLO), version pinned when step 4 is made.

**Licence: ultralytics is AGPL-3.0.** If you share a program that uses it (also as a network
service), you must share its source under the AGPL too. For a private simulation project this is
usually fine, but it is your decision. Setup will not install it before you agree.

If you do not want AGPL code, the alternative is a detector with a permissive licence, for
example torchvision's Faster R-CNN or RetinaNet (BSD-3-Clause). It is slower to train and less
accurate on small objects, but it needs no other change to the plan.

PyTorch comes as the CPU-only wheel from PyTorch's own index, into `.venv` only. It is large, and no ROS node
imports it.

## Not verified yet

These could not be tested in the environment the project was written in (no access to the ROS
apt repositories there). The first `./run setup` and `./run` on Ubuntu 26.04 will show them:

- that the explore_lite commit builds on Lyrical;
- the exact apt package names on Ubuntu 26.04 for PX4's build packages;
- the Gazebo topic names of the sensors in a real run (they come from the model files and PX4's
  models, read but not yet run);
- that PX4's build finds the vendor Gazebo (`gz-transport` without a version number in PX4's
  CMake, and the vendor package provides it).
