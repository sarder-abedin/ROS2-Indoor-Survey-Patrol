# ROS2-Indoor-Survey-Patrol

An indoor survey patrol in simulation, started with one command.

A drone explores a warehouse it does not know, without GPS, and records what it sees. A detector
(YOLO) finds the assets in the pictures and puts them on the map. A rover then drives on that
map to the suspicious assets, in the shortest order, and takes close-ups. At the end, one HTML
report shows the map, the assets and the result of each close-up.

Platform: Ubuntu 26.04, ROS 2 Lyrical, Gazebo Jetty, PX4 v1.17.0, MAVROS.

## What is real and what is not

Gazebo has no heat, no oil leak and no gauge needle. So **one table decides the faults**: the
`faults` list in `scenario.yaml`. It says which assets the screening reports as suspect, and what
the close-up then shows (confirmed or cleared).

Everything else is real processing on simulated sensors:

- the map (SLAM on the drone's lidar),
- the exploration (frontier search),
- the detection of assets in the pictures (a YOLO model trained on pictures of this warehouse),
- the position of each asset on the map,
- the rover's localization on the saved map (AMCL), its navigation (Nav2) and its visit order
  (OR-Tools).

The true positions of the assets (`maps/warehouse_assets.yaml`) are used only to label the
training pictures and to score the detector. Nothing that runs during a survey reads them.

## The robots

| Robot | Body | Sensors |
|---|---|---|
| drone | PX4 x500 | OAK-D Lite camera (colour and depth), 32-beam 3D lidar, optical flow, rangefinder |
| rover | PX4 r1_rover | 2D lidar, camera on a mast |

Both start on docks in the warehouse. Neither has GPS.

## Commands

| Command | What it does |
|---|---|
| `./run` | Starts the whole patrol in one window with tabs: sim, drone, rover, scenario. |
| `./run NAME=value` | The same, with a setting of `scenario.yaml` changed for this run, e.g. `./run HEADLESS=1`. |
| `./run stop` | Stops everything and checks that nothing is left. |
| `./run logs [N]` | The last N lines (default 30) of every part, in one piece to paste into a chat. |
| `./run view` | RViz on the running survey. |
| `./run shell` | A terminal with ROS 2 and the workspace loaded. |
| `./run setup` | Installs everything. Safe to run again. Stops at the first failure and says why. |
| `./run doctor` | Checks the install. Changes nothing. Names the fix for each problem. |
| `./run ci [jobs]` | The local CI: lint, smoke checks, unit tests, the ROS build. |

Each part writes its whole output to `~/survey_logs/<date_time>/<part>.log`.
`~/survey_logs/latest` is the last run. A tab shows only the important lines.

In the window: click a tab at the bottom, or press Ctrl+B and then its number. Ctrl+B and then d
leaves the run in the background; `./run` shows it again.

## Settings

All settings are in `scenario.yaml`: the window on or off, Gazebo's log detail, the dock of each
robot, the fault table and the random seeds. A top-level setting can be changed for one run with
`NAME=value` in capitals. A typo is refused, and nothing starts.

## Steps

The project is built in six steps, one pull request each. Each step is tested in a real run
before the next one starts. **`docs/STEPS.md`** has, for each step: what, why, how, which
packages, where the files are, the test, and the current status.

| Step | What |
|---|---|
| 1 | Skeleton: setup, doctor, the warehouse, both robots on their docks, sensors and MAVROS links, local CI |
| 2 | Drone: SLAM position into PX4, take-off and landing, Nav2 at a fixed height |
| 3 | Survey: exploration, recording, map saved, landing |
| 4 | Screening: dataset from Gazebo, YOLO training, asset list with map positions |
| 5 | Rover: AMCL on the saved map, robot_localization, Nav2 |
| 6 | Dispatch: OR-Tools visit order, close-ups, HTML report, the whole scenario |

## Test of step 1

On a fresh clone:

1. `git clone --recurse-submodules https://github.com/sarder-abedin/ROS2-Indoor-Survey-Patrol.git`
2. `cd ROS2-Indoor-Survey-Patrol`
3. `./run setup`
4. `./run doctor` (all green)
5. `./run`

Then you see the warehouse in Gazebo with the drone on dock D1 and the rover on dock D4. The
scenario tab says "everything is up: 7 of 7". In a second terminal:

6. `./run shell`
7. `ros2 topic hz /drone/points` (about 10 Hz)
8. `ros2 topic hz /drone/camera/image_raw`
9. `ros2 topic hz /drone/camera/depth`
10. `exit`
11. `./run stop`

If something does not come up: `./run logs` and paste the output.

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
| `docs/` | `STEPS.md`: each step and its status. `DEPENDENCIES.md`: what is installed, from where, and why. |
