# Development

How the project is built, and where it is now. This file is kept up to date as the project
progresses. The README has only the description and how to run it.

Last updated: 2026-12-06 (step 1: Gazebo mix of two installs; first fix wrong; corrected; run again next).

Contents: [Handoff](#handoff), [Steps](#steps), [The robots](#the-robots),
[What is real](#what-is-real), [Folders](#folders), then one section for each step.

## Handoff

The state of the work, for whoever continues it. Updated at the start and end of each step, and
each time something changes.

### The goals

- One command, `./run`, runs the whole indoor survey patrol in simulation:
  1. The drone explores an unknown warehouse without GPS and records it.
  2. YOLO finds the assets in the pictures and puts them on the map.
  3. The rover drives to the suspect assets in the shortest order and takes close-ups.
  4. One HTML report shows the result.
- Every algorithm is a standard package. The project's own code is glue only.
- Only the fault table in `scenario.yaml` is made up. Everything else is real processing.
- Six steps, one pull request each. Each step is tested in a real run before the next starts.
- Every change is pushed to a branch and opened as a pull request at once; you merge it.

### Current state

- Step 1 (skeleton) is merged (PR #1). First real test on Ubuntu 26.04: `./run doctor` showed
  10 problems, all from one cause, a `.venv` made without `--system-site-packages` (see the
  table below). Setup and doctor now catch it (PR #4). After a new `.venv`,
  **`./run doctor` is all green**. First `./run`: PX4 stopped at once ("cannot open
  etc/init.d-posix/rcS"), so Gazebo never started. Fixed (PR #5). Second `./run`: PX4 starts
  and sets its parameters, but Gazebo stops at once: the vendor's simulator ran with
  `~/gz_ws`'s libraries. The first fix (PR #6) was wrong; the third run showed the same error.
  Corrected (see the table below); the next run shows if the world and both robots come up.
- Confirmed by the real test: Ubuntu 26.04, tmux, ROS 2 Lyrical, rosdep (every dependency of
  `src/` installed), explore_lite at the pinned commit, GeographicLib data, Gazebo Jetty 10.7.0
  (from `~/gz_ws`), PX4 v1.17.0 built with its Gazebo bridge and optical-flow plugin, OpenCV,
  `.venv-px4` with empy 3, the discovery profile.
- `docs/DEVELOPMENT.md` and the short README are merged (PR #2).
- `./run ci static tests` passes: lint, smoke checks, 45 unit tests. The `ros-build` job is
  skipped where ROS is not installed.
- Not verified yet. The first real setup and run will show these:
  - the Gazebo topic names of the sensors (the first `./run` shows them).
  - Now confirmed: the pinned explore_lite commit builds on Lyrical, unchanged.
  - The vendor-Gazebo build of PX4 is not tested: your computer uses `~/gz_ws`, which works.

### Files involved

Step 1 files are listed in [Step 1: Where](#step-1-skeleton). The most important:

- `run`, `scripts/session.sh`: the command and the tabs.
- `scripts/setup.sh`, `scripts/doctor.sh`, `scripts/env.sh`: install, check, environment.
- `scripts/sim.sh`, `src/survey_patrol_bringup/scripts/px4_rcS_drone.sh`: Gazebo and PX4.
- `scenario.yaml`, `scripts/settings.py`: the settings.
- `src/survey_patrol_bringup/`: world, models, bridge and MAVROS configs.
- `src/survey_patrol/survey_patrol/readiness.py`: says when everything is up.

### What changed

Newest first:

- 2026-12-06: `scripts/env.sh` takes ROS's vendor Gazebo folders out of `GZ_CONFIG_PATH` when
  `~/gz_ws` is used, so `gz` sees only `~/gz_ws`'s simulator. Doctor checks that no other
  Gazebo's `sim*.yaml` is on the path. (Replaces the PR #6 change, which did not work.)
- 2026-12-06: `scripts/env.sh` moves `~/gz_ws`'s Gazebo config folder to the front of
  `GZ_CONFIG_PATH` each time, so `gz sim` starts `~/gz_ws`'s simulator, not the vendor's.
  `./run doctor` checks that `gz` and the simulator it starts are from the same Gazebo.
- 2026-12-06: `scripts/sim.sh` gives PX4 its data folder (`build/px4_sitl_default/etc`) as the
  last argument. The sim tab stops waiting when PX4 has stopped, and the other tabs stop waiting
  when the sim part has stopped, instead of waiting 3 and 15 minutes.
- 2026-12-06: your `./run doctor` is all green: the venv sees ROS's numpy and cv2, and the
  workspace (survey_patrol, survey_patrol_bringup, explore_lite) is built.
- 2026-12-06: `./run setup` stops when `.venv` exists but was not made by setup, and names the
  fix. `./run doctor` says when the rclpy, numpy and cv2 problems come from a wrong `.venv`,
  and checks the repo files with the system's Python, so an active venv cannot fail them.
- 2026-12-06: added this Handoff section.
- 2026-12-06: README made short. Steps, robots, what is real and folders moved here (PR #2).
- 2026-12-06: step 1 merged (PR #1).

### What failed and why. Dead ends ruled out.

| Tried | Result | Why | What is done instead |
|---|---|---|---|
| Build PX4 with the system's Python packages | Not possible | PX4 v1.17.0 needs empy older than 4. Ubuntu 26.04 and ROS use empy 4.2. | A separate venv, `.venv-px4`, only for PX4's build. A build with empy 3.3.4 and Python 3.14 was tested. |
| PX4's `Tools/setup/ubuntu.sh` | Not used | It pip-installs with `--break-system-packages` into the system Python. | `./run setup` installs the same apt packages itself. |
| `PX4_PARAM_NAV_DLL_ACT=0` | Does not work | PX4's rcS applies `PX4_PARAM_*` before the airframe file. The x500 airframe then sets 2. | `px4_rcS_drone.sh` runs PX4's rcS, then sets the parameter. |
| explore_lite from apt | Not available | It is not released for Lyrical. | Built from source, pinned in `survey.repos`. `map_merge` is skipped. |
| rosdep before the source import | Wrong order | rosdep reads `package.xml` files that are only there after the import. | Setup imports first (step 2), then runs rosdep (step 3). |
| Verify the Lyrical build in the development container | Blocked | Docker Hub gave 429. The ROS apt hosts and the image mirror are blocked there. | Unverified items are listed above. The first real setup shows them. |
| `./run stop` matching `survey_patrol/` | Too wide | It could match an editor with a file of the project open. | It matches `lib/survey_patrol/` (installed nodes only). |
| Setup's ERR trap | Did not fire inside functions | Bash needs `set -E` for that. | `set -Eeo pipefail`. |
| Commit the missing `external/PX4-Autopilot` folder | Ruled out | It would delete the PX4 submodule from the repo. | The empty folder is kept where PX4 is not checked out. |
| Put `~/gz_ws`'s Gazebo config folder FIRST on `GZ_CONFIG_PATH` (PR #6) | Same error in the third run. | Wrong reasoning: of two configs with the same command and version, `gz` keeps the LAST one, not the first (gz-tools2 `src/gz.in`, `commands[key].update`; checked by running that code on two test folders). | With `~/gz_ws`, ROS's vendor Gazebo folders are removed from `GZ_CONFIG_PATH`. Doctor checks that no other `sim*.yaml` is on the path. |
| `~/gz_ws`'s Gazebo config folder added to `GZ_CONFIG_PATH` only when missing | Gazebo stopped at start: "symbol lookup error ... gz-sim-main: undefined symbol ... gz::transport", then "Version mismatch". | `gz sim` runs the simulator named by the first `sim*.yaml` on `GZ_CONFIG_PATH`. The workspace overlay sources ROS again, which puts the vendor's folder first again. The vendor's `gz-sim-main` then loaded `~/gz_ws`'s libraries. Doctor did not see it: `gz sim --versions` worked. | `env.sh` moves `~/gz_ws`'s folder to the front every time. Doctor checks which simulator `gz sim` starts. A test shows the old fault and the fix. |
| Start PX4 with `-w rootfs/N` (and `-s` for the drone) but no data folder | PX4 stopped: "cannot open etc/init.d-posix/rcS", return value 512. Gazebo never started. | PX4 fills in its data folder and working folder by itself only when none of `-s`, `-w` and the data folder is given. With `-w`, it looks for `etc/` in the empty working folder. | The data folder `build/px4_sitl_default/etc` is passed as the last argument; PX4 links `rootfs/N/etc` to it. The rover had the same fault, hidden because it starts second. |
| A `.venv` made by hand or copied (no `--system-site-packages`) | `./run doctor`: 10 problems (rclpy, cv2 missing; pip's numpy; workspace not built; the YAML checks failed) | The venv cannot see ROS's Python. Setup kept an existing `.venv` as it was. The doctor ran the YAML checks with the active venv's Python, which had no PyYAML. | Setup now stops and says: remove `.venv`, run setup again. Doctor points to the one cause. |
| Make `./run` also run setup | Ruled out (your decision) | Setup asks for sudo and takes long; `./run` already builds. | `./run setup && ./run` on a fresh clone. |
| Share packages between venvs with uv | Not now (your decision) | The venvs are small now. | Ask again in step 4 (PyTorch). |

### Next step

1. Done: `.venv` made again, `./run doctor` all green.
2. Done: first `./run`; PX4's start fixed (PR #5).
3. Done: second and third `./run`; the Gazebo mix found, the first fix wrong, corrected.
4. Next: `./run stop`, `git pull`, `./run doctor`, `./run`, and check the drone's topics.
5. If something fails: `./run logs` or the doctor output. The broken part is fixed first.
6. When it passes: step 1 is marked done, and step 2 starts (drone flight without GPS).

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
| 1 | Skeleton: setup, doctor, warehouse, both robots, sensors, MAVROS links, local CI | in test: PX4 starts; Gazebo mix fixed; run again next |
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
- 2026-12-06: Handoff section added at the top of this file.
- 2026-12-06: first real test. Doctor: 10 problems from one cause, a `.venv` not made by setup.
  Setup now refuses such a `.venv`; doctor names the cause.
- 2026-12-06: `.venv` made again by setup; `./run doctor` all green. explore_lite builds on
  Lyrical.
- 2026-12-06: first `./run`: PX4 stopped (no data folder given with `-w`). Fixed in
  `scripts/sim.sh`; waiting parts now give up when the simulator has stopped.
- 2026-12-06: second `./run`: PX4 starts; Gazebo stopped (the vendor's simulator with
  `~/gz_ws`'s libraries). Fixed in `scripts/env.sh`; doctor checks it.
- 2026-12-06: third `./run`: the same Gazebo error. The PR #6 fix was wrong (`gz` keeps the last
  config, not the first). Corrected: the vendor Gazebo folders are taken out of the path.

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
