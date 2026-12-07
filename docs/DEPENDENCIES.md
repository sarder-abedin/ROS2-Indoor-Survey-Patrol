# Dependencies

What `./run setup` installs, where it comes from, and why. `./run doctor` checks all of it.

## The rules

1. Every algorithm comes from a standard package. The project's own code is glue only.
2. Never `pip install` into the system Python. Never `sudo pip`. The venv's packages are
   installed by uv (your decision, step 4): a pinned uv in `.tools/uv`, never system-wide.
3. Python libraries go into the project's venv `.venv`. It is made with
   `--system-site-packages`, so it also sees ROS's Python packages (rclpy, cv_bridge, ...).
4. Never install numpy, OpenCV or anything else ROS is built against into the venv. They come
   from apt. uv does not count the system's packages as installed (unlike pip), so
   `requirements-exclude.txt` keeps numpy, OpenCV and setuptools out (`uv pip install
   --excludes`). Setup stops if a copy of numpy or OpenCV still lands in the venv.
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
| 5 | uv, the venv `.venv` and the Python libraries | uv's GitHub release (pinned, checksum); `requirements.txt`, `requirements-dev.txt` with uv |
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
| Nav2 (nav2_controller, nav2_planner, nav2_behaviors, nav2_bt_navigator, nav2_lifecycle_manager, nav2_mppi_controller, nav2_smac_planner, nav2_costmap_2d) | 1.5.3 | The drone's flight (step 2); AMCL and Nav2 for the rover (step 5) |
| pointcloud_to_laserscan | 2.1.1 | The 3D lidar as a level 2D slice for SLAM (step 2) |
| robot_localization | 3.11.0 | The drone's odometry from PX4's velocity (step 2); the rover's (step 5) |
| nav2_map_server | 1.5.3 | Saves the drone's map at the end of the survey (step 3); serves it to the rover (step 5) |
| nav2_amcl | 1.5.3 | The rover's position on the saved map (step 5) |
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

Installed by uv 0.13.13 (MIT or Apache-2.0). Ubuntu 26.04 has no uv package, so setup downloads
the release archive from GitHub into `.tools/uv/` and checks its SHA-256 (the release's own
`.sha256` files, pinned in `scripts/setup.sh` for x86_64 and aarch64).

`requirements.txt` and `requirements-dev.txt` pin every package with `==`, also the packages the
libraries need: the whole set was resolved with uv for Python 3.14 on Linux (x86_64 and aarch64
give the same set).

| Library | Version | Licence | Used for |
|---|---|---|---|
| ultralytics | 8.4.228 | AGPL-3.0 | YOLO: training and detection (step 4) |
| torch | 2.15.0 (CPU or CUDA build); 2.14.1 (ROCm build, `requirements-rocm.txt`) | BSD-3-Clause | ultralytics' engine |
| torchvision | 0.29.2; 0.29.1 (ROCm build) | BSD-3-Clause | ultralytics' image operations |
| ortools | 9.15.6755 | Apache-2.0 | The rover's visit order (step 6) |
| pytest | 9.2.0 | MIT | Tests (requirements-dev.txt) |
| flake8 | 7.5.0 | MIT | Lint (requirements-dev.txt) |

From the system, never from the venv: numpy, OpenCV (cv2), PyYAML, setuptools, rclpy,
rosbag2_py.

`requirements-ci.txt` holds only what `./run ci` needs without ROS: PyYAML, pytest, flake8.

## Step 4: the detector

**Licence.** ultralytics and its model weights are AGPL-3.0. Your decision: accepted, the
project is open source. If you share a program that uses it (also as a network service), its
source must be shared under the AGPL too.

**Where it runs.** Only in the screening tools (`screening/`, `./run dataset`, `./run train`,
`./run screen`), plain Python in `.venv`. No ROS node imports it.

**PyTorch: which build.** Setup step 5 runs `uv pip install --torch-backend <build>`. The build
is `TORCH_BACKEND`; default `auto`, and after that the build chosen last time
(`.venv/torch-backend`).

- `auto`: an AMD GPU (setup finds it through `rocm_agent_enumerator`, or from the kernel when
  ROCm is not installed): the ROCm build `rocm7.2`. Else uv looks for a GPU: NVIDIA, the CUDA
  build for the driver; no GPU, the CPU build.
- `cpu`, `rocm7.2`, `rocm7.1`, `cu130`, ...: that build.
- **A ROCm build pins torch 2.14.1 and torchvision 0.29.1** (`requirements-rocm.txt`, given to uv
  with `--overrides`). PyTorch's ROCm index has no torch 2.15.0 for Python 3.14 (checked on
  2026-12-07: rocm7.2 has 2.12.0 to 2.14.1; rocm7.1 up to 2.13.0; rocm6.4, 7.0, 7.3, 7.4, 7.5
  none). PyTorch's ROCm build brings its own ROCm libraries: the PC needs only the `amdgpu`
  kernel driver (`/dev/kfd`), not ROCm itself.
- **The failsafe:** when the chosen GPU build cannot be installed (for example PyTorch has no
  build of the pinned version for that ROCm), setup says so and installs the CPU build.
- Change it: `TORCH_BACKEND=rocm7.1 SETUP_STEPS=5 ./run setup` (setup then replaces torch and
  torchvision). Back to the GPU after a fallback: `TORCH_BACKEND=auto SETUP_STEPS=5 ./run setup`.
- Sizes: the CPU build, about 300 MB in all (an estimate). A GPU build is several GB (the CUDA
  torch wheel alone is 514 MB, and the venv grows by about 5 GB with NVIDIA's libraries; the
  ROCm build is of the same order). download.pytorch.org could not be reached where this was
  written, so the CPU and ROCm sizes are estimates.

**Training on the GPU, the CPU as failsafe.** `./run train` and `./run screen` choose the device
(`--device auto`, the default):

1. PyTorch must see a GPU (AMD GPUs with ROCm count as `cuda` devices in PyTorch), and a small
   test on it (a matrix product) must pass. Else they use the CPU and say why.
2. If training on the GPU fails later (memory, a missing kernel), `./run train` starts again on
   the CPU, from the base weights. `./run screen` does the same.
3. `--device cpu` forces the CPU.

`./run doctor` says which device training will use. On an AMD GPU, when it says the CPU:
- your user must be in the groups `render` and `video`: `sudo usermod -aG render,video $USER`,
  then log out and in again;
- `rocminfo` must list the GPU;
- a GPU that ROCm does not support officially (for example some Radeon RX 6000 cards) may work
  with `HSA_OVERRIDE_GFX_VERSION` (10.3.0 for RDNA2, 11.0.0 for RDNA3), set before `./run train`.
  This is AMD's own workaround, not tested here.

**Model weights** (`weights.lock`, downloaded by setup step 6 into `weights/`):

| File | Size | From |
|---|---|---|
| `yolo26n.pt` | 5.5 MB | YOLO26 nano (COCO), Ultralytics' assets release v8.4.0 |
| `Ultralytics/Arial.ttf` | 0.8 MB | Ultralytics' assets release v0.0.0 |

The font: ultralytics looks for it in its settings folder before training and downloads it
when it is missing. The tools set `YOLO_CONFIG_DIR=weights`, so it finds it there. They also
set `YOLO_OFFLINE=1` (no usage events) and `YOLO_AUTOINSTALL=false` (ultralytics never installs
packages by itself). Training uses `plots=False` and `amp=False`: both would otherwise make
ultralytics download files.

**Your data** (git-ignored, in `data/`): `data/dataset/` (the training pictures, about 200 MB for
1000), `data/train/` (ultralytics' training files), `data/detector.pt` (the trained model).

## Not verified yet

Step 4 (written where Gazebo, ROS and PyTorch's own index were not available):

- (now verified on a real PC: the CPU build of torch 2.15.0, and the ROCm build torch 2.14.1 +
  torchvision 0.29.1 (rocm7.2) on a Radeon RX 9060 XT (gfx1200), without ROCm installed:
  setup, doctor, and training on the GPU all worked);
- that Gazebo Jetty's bounding-box camera saves the pictures and boxes as gz-sensors' source
  says (`images/image_N.png`, `boxes/boxes_N.csv`), and gives ONE box for an asset made of
  several parts (pumps). Look at `data/dataset/preview/` after `./run dataset`;
- that `gz service ... set_pose` moves the dataset camera (a model without gravity).

These could not be tested in the environment the project was written in (no access to the ROS
apt repositories there). The first `./run setup` and `./run` on Ubuntu 26.04 will show them:

- that the explore_lite commit builds on Lyrical;
- the exact apt package names on Ubuntu 26.04 for PX4's build packages;
- the Gazebo topic names of the sensors in a real run (they come from the model files and PX4's
  models, read but not yet run);
- that PX4's build finds the vendor Gazebo (`gz-transport` without a version number in PX4's
  CMake, and the vendor package provides it).
