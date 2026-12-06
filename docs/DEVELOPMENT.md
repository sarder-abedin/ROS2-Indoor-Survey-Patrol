# Development

How the project is built, and where it is now. This file is kept up to date as the project
progresses. The README has only the description and how to run it.

Last updated: 2026-12-06 (step 1 merged, waiting for your test).

Contents: [Steps](#steps), [The robots](#the-robots), [What is real](#what-is-real),
[Folders](#folders), then one section for each step.

## Steps

The project is built in six steps, one pull request each. Each step is tested by you in a real
run. The next step starts only after the previous pull request is merged.

This file is updated at the start and at the end of each step, and each time something in a
step changes. For each step it says:

- **What:** what the step adds.
- **Why:** what the step is for in the scenario.
- **How:** how it works, in short.
- **Which:** the packages and tools it uses.
- **Where:** the files it adds or changes.
- **Test:** what you run, and what you should see.
- **Status:** where the step is now, with a dated log of changes.

Status values: *planned*, *in progress*, *in review* (pull request open), *merged, waiting for
your test*, *done* (your real run passed).

## Overview

| Step | What | Status |
|---|---|---|
| 1 | Skeleton: setup, doctor, warehouse, both robots, sensors, MAVROS links, local CI | merged, waiting for your test |
| 2 | Drone: SLAM position into PX4, take-off and landing, Nav2 at a fixed height | planned |
| 3 | Survey: exploration, recording, map saved, landing | planned |
| 4 | Screening: dataset from Gazebo, YOLO training, asset list with map positions | planned |
| 5 | Rover: AMCL on the saved map, robot_localization, Nav2 | planned |
| 6 | Dispatch: OR-Tools visit order, close-ups, HTML report, the whole scenario | planned |

## The robots

| Robot | Body | Sensors | Dock |
|---|---|---|---|
| drone | PX4 x500 | OAK-D Lite camera (colour and depth), 32-beam 3D lidar, optical flow, rangefinder | D1 |
| rover | PX4 r1_rover | 2D lidar, camera on a mast | D4 |

Neither has GPS. The docks are set in `scenario.yaml`.

## What is real

Gazebo has no heat, leak or gauge needle. So **one table decides the faults**: the `faults` list
in `scenario.yaml`. It says which assets the screening reports as suspect, and what the close-up
then shows (confirmed or cleared).

Everything else is real processing on simulated sensors: the map (SLAM), the exploration, the
detection of assets, the position of each asset on the map, the rover's localization and
navigation, and its visit order.

The true positions of the assets (`maps/warehouse_assets.yaml`) are used only to label the
training pictures and to score the detector. Nothing that runs during a survey reads them.

Unit tests with stand-ins show that the code does what was meant. Only a real run shows that the
robots move.

## Folders

| Folder | Holds |
|---|---|
| `scripts/` | What `./run` calls. `env.sh` is the one environment every part sources. |
| `src/survey_patrol/` | The project's ROS nodes (Python). Glue only: the algorithms are standard packages. |
| `src/survey_patrol_bringup/` | The world, the robot models, launch files, configs. |
| `src/vendor/` | ROS packages built from source, imported by `./run setup` (git-ignored). |
| `external/PX4-Autopilot/` | PX4 v1.17.0 (git submodule). |
| `config/` | The Fast DDS profile (ROS 2 discovery on this computer only). |
| `tests/` | Unit tests. No ROS, no simulator, never a real run. |
| `tools/` | The CI (`ci.yml`, `ci_local.py`, `smoke.py`). |
| `docs/` | This file, and `DEPENDENCIES.md` (what is installed, from where, and why). |

---

## Step 1: Skeleton

**What.** The base of the project:
- the `./run` command with all its subcommands;
- setup and doctor;
- the warehouse world;
- both robots on their docks, with their sensors and their MAVROS links;
- the ROS 2 discovery profile;
- the local CI.

**Why.** Every later step needs a simulation that starts with one command, and an install that
can be checked. This step proves that the simulation, PX4, MAVROS and the sensor topics work
together before any robot moves.

**How.**
- `./run setup` installs everything in 7 steps. It stops at the first failure and says why.
  Running it again is safe.
- `./run doctor` checks the install, changes nothing, and names the fix for each problem.
- `./run` builds the workspace, then opens tmux tabs: sim, drone, rover, scenario. Each part
  writes its full output to `~/survey_logs/<date_time>/<part>.log`.
- `scripts/sim.sh` starts Gazebo and one PX4 for each robot. It sets the no-GPS parameters on
  every start.
- `ros_gz_bridge` moves the sensor topics from Gazebo to ROS 2. MAVROS connects each PX4 to
  ROS 2 and loads only the plugins in the allowlist.
- The readiness node, in the scenario tab, says when every link and every sensor is up.

**Which.**
- ROS 2 Lyrical, Gazebo Jetty (ROS's vendor packages, or `~/gz_ws`), PX4 v1.17.0 (submodule).
- MAVROS 2.17.0, ros_gz_bridge, tmux.
- Python: `.venv` (ortools, pytest, flake8) and `.venv-px4` (PX4's build needs empy older than 4).
- explore_lite from source, pinned in `survey.repos`. It is imported now and used in step 3.

**Where.**

| Path | Holds |
|---|---|
| `run` | The command. |
| `scripts/` | `env.sh` (the one environment), `setup.sh`, `doctor.sh`, `session.sh`, `sim.sh`, `bridge.sh`, `link.sh`, `stop.sh`, `logs.sh`, `settings.py`, `weights.py` |
| `scenario.yaml` | The settings. |
| `config/fastdds_localhost.xml` | ROS 2 discovery on this computer only. |
| `src/survey_patrol_bringup/` | The world (`make_warehouse.py`, `worlds/`, `maps/`), the models `x500_survey` and `r1_rover_survey`, the bridge and MAVROS configs, `vehicle_link.launch.py` |
| `src/survey_patrol/` | `readiness.py` |
| `tools/` | `ci.yml`, `ci_local.py`, `smoke.py` |
| `tests/` | 45 unit tests |
| `docs/DEPENDENCIES.md` | What is installed, from where, and why. |

**Test.**
1. `./run setup`
2. `./run doctor`: all green.
3. `./run`: Gazebo shows the drone on dock D1 and the rover on dock D4. The scenario tab says
   "everything is up: 7 of 7".
4. In `./run shell`: `ros2 topic hz /drone/points` (about 10 Hz), `/drone/camera/image_raw` and
   `/drone/camera/depth` arrive.

**Status.** Merged, waiting for your test.

Not verified yet. The first real setup and run will show these:
- that the pinned explore_lite commit builds on Lyrical;
- the apt package names on Ubuntu 26.04;
- the Gazebo topic names of the sensors;
- that PX4's build finds the vendor Gazebo.

Log:
- 2026-12-06: built; `./run ci static tests` passed (45 tests). Pull request #1 merged.
- 2026-12-06: decided to keep `./run setup` separate from `./run`. (`./run` already builds the
  workspace. `./run setup && ./run` does both on a fresh clone.)
- 2026-12-06: decided not to share packages between venvs with uv now. Ask again in step 4
  (PyTorch is large).
- 2026-12-06: README made short (description and how to run). The steps, the robots, what is
  real and the folders moved to this file.

---

## Step 2: Drone flight without GPS

**What.** The drone knows where it is from its lidar, takes off, flies to a goal at a fixed
height, and lands.

**Why.** Indoors there is no GPS. The drone must get its position from its own sensors before it
can explore.

**How (plan).**
- `pointcloud_to_laserscan` cuts a level 2D scan out of the 3D lidar cloud. TF removes the tilt.
- `slam_toolbox` (online async) makes the map and the drone's position from that scan.
- MAVROS sends that position to PX4's EKF as external vision.
- Nav2 (holonomic MPPI) plans at a fixed height. MAVROS sends its speeds to PX4.
- Take-off and landing use MAVROS's arming and mode services.

**Which.** pointcloud_to_laserscan, slam_toolbox, Nav2, MAVROS (more plugins in the allowlist,
each with its reason), tf2.

**Where.** To be filled in when the step starts.

**Test.** A goal clicked in RViz is flown to, and the map grows.

**Status.** Planned. Starts after your step-1 test passes.

---

## Step 3: Survey

**What.** The drone explores the whole warehouse by itself, records it, saves the map and lands.

**Why.** Nobody has a map of the building. The survey makes the map and the pictures that the
screening uses.

**How (plan).**
- `explore_lite` sends Nav2 to the next unmapped frontier until none is left.
- `rosbag2` records the colour and depth images and the drone's pose for each frame.
- Nav2's `map_saver` saves the map. The drone flies back to its dock and lands.

**Which.** explore_lite (built from source, pinned), rosbag2, Nav2 map_saver.

**Where.** To be filled in when the step starts.

**Test.** The drone maps the whole warehouse by itself.

**Status.** Planned.

---

## Step 4: Screening

**What.** A YOLO detector finds the assets in the recorded pictures. Each asset gets a position on
the map.

**Why.** The station must know which assets exist and where they are, to choose which ones the
rover visits.

**How (plan).**
- A dataset tool takes pictures in Gazebo and labels them from the known object poses.
- The library trains the detector.
- For each detection, the depth image, the camera intrinsics and TF give a position on the map.
  Duplicates of the same object are merged.
- The fault table in `scenario.yaml` says which assets are suspect.
- Precision and recall against the true positions are printed.

**Which.** Planned: ultralytics (YOLO) and PyTorch (CPU), in `.venv` only, never in a ROS node.

**Open decision.** ultralytics is AGPL-3.0. The alternative is torchvision (BSD-3-Clause). See
`docs/DEPENDENCIES.md`. Nothing is installed until you decide. Also decide then if venvs share
packages through uv.

**Where.** To be filled in when the step starts.

**Test.** The asset list matches the warehouse (precision and recall printed).

**Status.** Planned.

---

## Step 5: Rover on the saved map

**What.** The rover finds its position on the saved map and drives to a goal.

**Why.** The rover must reach the suspect assets on the map that the drone made.

**How (plan).**
- `robot_localization` (EKF) fuses the wheels and the IMU.
- Nav2 AMCL places the rover on the saved map.
- Nav2 (diff-drive MPPI) plans. MAVROS sends the speeds to PX4.

**Which.** Nav2 (AMCL, MPPI, map_server), robot_localization, MAVROS.

**Where.** To be filled in when the step starts.

**Test.** A goal clicked in RViz is driven to.

**Status.** Planned.

---

## Step 6: Dispatch and report

**What.** The rover visits the suspect assets in the shortest order and takes close-ups. One HTML
report shows the result. `./run` does the whole scenario without help.

**Why.** This is the end of the scenario: a check of each suspect, and a report a person can read.

**How (plan).**
- Nav2 `ComputePathToPose` gives the path length between each pair of points.
- The OR-Tools routing solver finds the order.
- At each asset the rover takes a close-up. The fault table gives the result: confirmed or
  cleared.
- The report shows the map, each asset with its picture and position, and each close-up with
  its result.
- The scenario tab tells the story, one line per event.

**Which.** OR-Tools 9.15.6755, Nav2.

**Where.** To be filled in when the step starts.

**Test.** `./run` does the whole scenario unattended.

**Status.** Planned.
