# Development

How the project is built, and where it is now. This file is kept up to date as the project
progresses. The README has only the description and how to run it.

Last updated: 2026-12-17 (step U: the UGV Rover in simulation, in test).

**Progress: 4 of 6 steps done. 2 steps left (5, 6).** The count changes only when your
real run of a step passes.

Contents: [Handoff](#handoff), [Steps](#steps), [Architecture](#architecture),
[The robots](#the-robots), [What is real](#what-is-real), [Folders](#folders), then one section
for each step.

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

- **Step 6: the shared map (option B of [PLAN.md](PLAN.md)) is built, not yet run.** Your run
  20261208_091036 showed two faults that tuning does not fix: the drone's map is a slice at 2 m
  (the rover bumps into low objects it does not have), and assets were placed off by 1 to 3 m
  (from SLAM's pose when the picture was taken, or from the depth). Now, with SURVEY=1:
  - The drone and the rover survey at the same time. The rover explores the floor with its own
    SLAM (explore_lite) in the drone's map frame and ends on its dock.
  - The drone records a 3D keyframe cloud each second, and Gazebo's true pose (truth_check).
  - After both surveys, `python -m screening.shared_map` corrects each drone keyframe against the
    drone's final map, builds voxels (0.1 m, seen in 2 or more keyframes), and makes the rover's
    map: low objects (0.1 to 0.7 m above the floor) plus the rover's own map
    (`survey/shared/rover_map.yaml`). The rover then switches from SLAM to AMCL on it.
  - The screening corrects each camera pose, leaves out detections behind a wall ("hidden"), and
    keeps an asset only if it was seen from places at least 1 m apart. Some assets can be lost;
    that is accepted (PLAN.md).
  - Not proven: see PLAN.md, section 8. The next run shows each point in `shared.txt`,
    `./run mapcheck`, `views.csv` and `drone_truth.csv` ([DEBUGGING.md section 12](DEBUGGING.md#12-the-shared-map-docsplanmd)).
- **Step 6 is built (PRs #27, #28), in test.** After the survey, the screening, the rover's
  dispatch to every suspect (OR-Tools order, close-ups) and the HTML report run by themselves.
  Your run 20261207_112007 (`./run SURVEY=0`): Nav2 came up, OR-Tools planned
  gauge_2 -> pump_1 -> motor_1 -> panel_2 -> dock (109 m), gauge_2 was confirmed, pump_1 was
  reached only at the second try (the first place was too close to Pump 2). A follow-up pull
  request gives each asset 3 places to try and stops the flood of rover lines. See
  [Step 6](#step-6-dispatch-and-report).
  Run 20261207_113327 stopped before the dispatch: ROS 2 processes did not find each other
  (UDP packets lost in full socket buffers). A follow-up gives Fast DDS 4 MiB buffers.
  Run 20261207_113929 with them: the rover armed in 1.2 s, the drone flew; the rover's
  bt_navigator still did not find "wait" in 60 s. A follow-up runs each robot's Nav2 in one
  process.
  Run 20261207_114622 with both (PRs #31, #32): the rover armed in 1.2 s, Nav2 was active at
  once, the rover drove 82 s to gauge_2 and took the close-up (confirmed). Then Nav2 refused every
  goal at once with "Start occupied" (the cell under the rover marked as an obstacle): 3 assets
  not checked, the rover did not go back to its dock. A follow-up frees the rover: it clears the
  costmaps, then turns round and drives 0.5 m away, and tries the same goal again.
  Run 20261207_142359 with it (PR #33): the rover was freed at gauge_2 and pump_1 was cleared
  (2 of 4 checked). Then the rover's map position (AMCL) jumped by 4 to 9 m several times;
  motor_1, panel_2 and the drive home failed. A follow-up compares AMCL with Gazebo's true
  position (truth_check, diagnosis only) so that the next run shows which position is wrong.
  Runs 20261207_143733 and _145040 with it (PRs #34, #35): truth_check got no pose (Gazebo's
  `dynamic_pose/info` has no names), and the 180 deg turn was refused next to the panels
  ("Collision Ahead"). A follow-up takes the pose from the rover model's PosePublisher and turns
  the rover to the most open side its lidar sees.
- **Step 5 is done.** Your third real run on 2026-12-07 (run 20261207_105910) passed (PRs #24,
  #25): the rover found its position on the saved map (AMCL), and drove to goals clicked in RViz
  ("Reached the goal!", "Goal succeeded"). Two defects seen in that run are fixed in a follow-up
  pull request: the rover stopped for some seconds in turns, and `./run stop` did not look for
  Nav2 and AMCL. See [Step 5: Status](#step-5-rover-on-the-saved-map).
- **Step 3 is done.** Your fourth real run on 2026-12-06 passed (PRs #11, #12, #13, #14):
  - The drone explored by itself for 9 minutes: 1032 m2 known, 86 % of the floor (the rest is
    inside racks, walls and machines).
  - explore_lite found no unmapped edge left; the map was saved (`survey/map.yaml`).
  - Nav2 flew it back to the dock; it landed there and PX4 disarmed.
  - 211 pictures recorded; the recording closed.
- **Step 4 is done.** Your real run on 2026-12-07 passed (PRs #16 to #21), on the survey
  recording of step 3 (211 pictures):
  - Training on your GPU (Radeon RX 9060 XT, ROCm): validation precision 0.99, recall 0.94.
  - `./run screen` (3 s on the GPU): 22 assets found, the warehouse has 18. Precision 0.82
    (4 false: 2 compressors, 1 panel, 1 gauge, each with 2 or 3 views), recall 1.00 (18 of 18).
    Every found real asset is within 0.53 m of its true box. All 4 faults of the fault table
    were matched to a found asset (pump, motor, panel, gauge).
  - Known weakness: the false assets have few views (2 or 3), but so does one real one (W3,
    3 views), so a higher `--min-views` would lose it. The rover visits only suspects (step 6),
    and none of the false assets is a suspect.
- The faults your step-4 runs found, all fixed:
  1. `./run dataset` started Gazebo, but Gazebo saved no picture: it renders a camera only while
     a program subscribes to it. Fixed (PR #17): the tool subscribes to the camera's topic.
  2. Then 310 pictures were saved, and the tool stopped at picture 311: Gazebo made the move,
     but its reply was lost ("Host unreachable" in gazebo.log). Fixed (PR #18): a lost reply no
     longer stops it, and a Gazebo that saves no new picture is started again.
  3. `./run train` used the CPU: PyTorch is the CPU build (`2.15.0+cpu`). Fixed (PR #19): setup
     and doctor find the AMD GPU (also without ROCm installed) and warn.
  4. `TORCH_BACKEND=rocm7.2` found no torch 2.15.0: PyTorch's ROCm index stops at 2.14.1 for
     Python 3.14. Fixed (PR #20): a ROCm build pins torch 2.14.1 (`requirements-rocm.txt`).
     Then training ran on your GPU: precision 0.99, recall 0.94, mAP50 0.96.
  5. `./run screen` stopped when it wrote `assets.yaml` (numpy numbers). Fixed (PR #21): plain
     Python numbers.
- Step 4 as built: Your decisions: ultralytics
  (AGPL-3.0 is fine, the project is open source), and uv installs the venv's packages.
  - `./run dataset`, `./run train`, `./run screen`: see [Step 4](#step-4-screening).
  - Tested here: training on a small made-up dataset (2 epochs, about 3 s per batch of 16
    pictures on 4 CPU cores), detection to map points, merging, the asset list and the score
    on made-up pictures. Not tested here: Gazebo's dataset world, and a real survey recording
    (no Gazebo, ROS or PyTorch CPU index here). See DEPENDENCIES.md, "Not verified yet".
- `./run ci static tests`: lint and 107 unit tests pass (132 with step 5).
- **Step 2 is done.** Your real run on 2026-12-06 passed:
  - PX4 flew on the SLAM position ("PX4 uses the SLAM position"), about 29 poses a second.
  - The drone armed in OFFBOARD and took off by itself to 2.0 m.
  - A goal clicked in RViz ("2D Goal Pose") was flown to. Nav2 planned a path.
  - The map grew from 5 m2 to 70 m2 known, with the walls marked.
- Seen in that run, expected, nothing to fix:
  - While the drone hovers in one place, the map does not grow. slam_toolbox adds a scan only
    after the drone moves 0.5 m or turns 0.5 rad (`minimum_travel_distance`,
    `minimum_travel_heading`). Its first scan is taken on the dock, below the slice, so the
    first map is small (5 m2).
  - The planner's "frame drone/map does not exist" lines for about 25 s at the start: Nav2
    waits until slam_toolbox is active.
  - MAVROS `CMD: Unexpected command 176`: the answer to the mode change. `TM: Time jump
    detected`: MAVROS resets its time sync with PX4 now and then.
- `./run ci static tests`: lint and 64 unit tests pass. The ROS build job needs ROS, so it runs
  only on your computer.
- **Step 1 is done.** Your real run on 2026-12-06 passed:
  - Gazebo shows the warehouse, the drone on dock D1 and the rover on dock D4.
  - The scenario tab says "everything is up: 7 of 7".
  - `/drone/points` at 10.0 Hz; drone colour camera about 13 Hz, depth about 29 Hz; rover 2D
    lidar about 29 Hz, rover camera about 4 Hz.
  - Both MAVROS links connected (drone system 2, rover system 3).
- It took five fixes after the merge (PR #4 to #7, see the table below): a hand-made `.venv`,
  PX4's data folder, and Gazebo choosing ROS's simulator over `~/gz_ws`'s.
- Harmless messages in the logs, nothing to fix:
  - `gz_frame_id ... not defined in SDF`: PX4's models use an element that `~/gz_ws`'s SDF
    version does not know; it is copied and ignored.
  - MAVROS `VER: ... request timeout` and PX4 `Ignore command 512`: MAVROS asks for the version
    before the link is fully up; it gets the answer a moment later.
  - The rover's `Preflight Fail: ekf2 missing data`: no GPS and no position source yet. Step 5
    gives the rover its position.

### Files involved

Step 5 (all listed in [Step 5: Where](#step-5-rover-on-the-saved-map)):

- `src/survey_patrol/survey_patrol/`: `drive.py` (the logic), `rover_pilot.py`,
  `wheel_odometry.py`, `rover_scan.py`; `readiness.py` (the rover's line).
- `src/survey_patrol_bringup/launch/`: `rover_localization.launch.py`, `rover_drive.launch.py`.
- `src/survey_patrol_bringup/config/`: `ekf_rover.yaml`, `nav2_rover.yaml`; `rviz/rover.rviz`.
- `scripts/rover.sh`, `scripts/session.sh`, `scripts/settings.py`, `scripts/view.sh`, `run`,
  `scenario.yaml` (`rover_map`).

Step 4 (all listed in [Step 4: Where](#step-4-screening)):

- `screening/`: `assets.py` (the pure logic), `dataset.py`, `train.py`, `screen.py`,
  `common.py`.
- `src/survey_patrol_bringup/scripts/make_warehouse.py` (writes `worlds/warehouse_dataset.sdf`).
- `requirements.txt`, `requirements-dev.txt`, `requirements-exclude.txt`, `weights.lock`.
- `scripts/setup.sh` (uv), `scripts/doctor.sh`, `scripts/weights.py`, `run`.

Step 3 (all listed in [Step 3: Where](#step-3-survey)):

- `src/survey_patrol/survey_patrol/`: `survey.py` (the logic), `survey_mission.py`,
  `survey_camera.py`; `readiness.py` (the survey's lines).
- `src/survey_patrol_bringup/launch/drone_survey.launch.py`; `rviz/survey.rviz`.
- `scripts/drone.sh`, `scripts/session.sh`, `scripts/settings.py`, `scenario.yaml` (`survey`,
  `survey_timeout_min`).

Step 2 (all listed in [Step 2: Where](#step-2-drone-flight-without-gps)):

- `src/survey_patrol/survey_patrol/`: `flight.py` (the logic), `drone_frames.py`,
  `slam_to_px4.py`, `drone_pilot.py`; `readiness.py` (the flight and map lines).
- `src/survey_patrol_bringup/launch/`: `drone_slam.launch.py`, `drone_flight.launch.py`,
  `vehicle_link.launch.py` (MAVROS frames).
- `src/survey_patrol_bringup/config/`: `slam_drone.yaml`, `ekf_drone.yaml`, `nav2_drone.yaml`,
  `mavros_pluginlists.yaml`.
- `scripts/drone.sh`, `scripts/session.sh`, `scenario.yaml` (`flight_height_m`).

Step 1 files are listed in [Step 1: Where](#step-1-skeleton). The most important:

- `run`, `scripts/session.sh`: the command and the tabs.
- `scripts/setup.sh`, `scripts/doctor.sh`, `scripts/env.sh`: install, check, environment.
- `scripts/sim.sh`, `src/survey_patrol_bringup/scripts/px4_rcS_drone.sh`: Gazebo and PX4.
- `scenario.yaml`, `scripts/settings.py`: the settings.
- `src/survey_patrol_bringup/`: world, models, bridge and MAVROS configs.
- `src/survey_patrol/survey_patrol/readiness.py`: says when everything is up.

### What changed
- 2026-12-21, step V1 fix (PLAN 0.5b), built, not yet run: the PX4 log showed that PX4 used
  every SLAM sample, but the samples carried PX4's own motion: slam_to_px4 sent
  drone/map -> drone/base_link, which moves with PX4's velocity between MOLA poses. Now it sends
  MOLA's own pose (drone/mola_map -> drone/mola_base_link) once per MOLA pose, with the scan's
  time, and compares it with PX4's pose at that moment (flight.PoseHistory). The pilot holds
  when the two are more than the position margin apart (hardware.yaml
  drone.body.position_margin, 0.10 m; it was 0.6 m), and lands after 10 s. `tools/px4speed.py`
  has PX4's estimator columns and the true speed (`--truth`).
- 2026-12-21, step V (PLAN 0.5b), V4 and V1 built, not yet run: in run 20261221_133258 the
  drone touched rack RD in a fast turn (0.97 m/s, its position 0.15 m off), lost its position
  and landed; the mission still made a map, screened it and wrote a report on it.
  V4: `survey_mission` writes `survey/result.yaml` (`complete`, `why`). A survey that did not
  end by itself (the drone landed early, or PX4 took over) is not used: the mission tab says
  "mission: STOPPED: the survey did not end by itself (...)", and the rover's map part says
  "The rover has no map: ...". The check is `settings.py survey_result`, used by
  `mission.sh` (simulation and real) and `rover.sh`.
  V1: `tools/px4speed.py` reads the drone's PX4 log: the speed asked, the speed flown, the
  steps of the SLAM position given to PX4, PX4's resets. It tells why the drone flew faster
  than Nav2 can ask. V2 (the margin from measured errors) and V3 (slower where the error
  grows) wait for its numbers.
- 2026-12-21, step D (deployment parts), built, not run on real machines (it needs H0):
  `./run real ground|drone|rover` now works across three machines. ROS 2 finds the other
  machines through a Fast DDS discovery server on the ground PC (part `discovery`,
  `scripts/network.sh server`); `env.sh` sets its address only with SURVEY_MODE=real, so the
  simulation stays on one PC. Before a real start, `network.sh check` tests the ground PC's
  address, the clock (chrony, at most 0.05 s off) and, on the ground PC, ssh to both robots.
  The ground PC is the hub for files (`scripts/transfer.sh`, rsync over ssh, copies renamed
  when whole, tried 4 times): `mission.sh` pulls the drone's survey, builds the shared map
  there, pushes it and the asset list to the rover, and pulls the rover's log and result;
  `rover.sh map` waits for the pushed map. A real building is `sites/<name>/site.yaml`
  (classes, docks, inspection requests; `site:` in scenario.yaml); its close-ups are "to review"
  (a person judges), the screening gives no score, the report says so. `./run setup
  ground|drone|rover` installs only that machine's parts (robots: `requirements-robot.txt`,
  no YOLO or PyTorch), plus chrony and ssh from `hardware.yaml` (setup step 8). `./run setup`
  with no name is unchanged. New: `docs/DEPLOYMENT.md`, `tests/test_deployment.py`.
- 2026-12-18, step G3 (emergency stop), built, the run test is open: Nav2's collision monitor on
  both robots, between Nav2 and the pilot (Nav2 -> `cmd_vel_nav` -> monitor -> `cmd_vel` ->
  pilot). It reads the lidar directly, not the map or the position. One zone, all from
  `hardware.yaml`: the body + 3 x the lidar's noise, action "approach" (the speed is cut as the
  robot nears an object, to 0 at the zone; moving away stays free), look-ahead = speed /
  braking (new `limits.braking`), the robot's own points left out, a stop after 0.5 s with no
  scan. The drone reads its 3D lidar between its lowest and highest part. The zone must lie
  inside Nav2's hard limit (`hardware.py` checks it), so the drone's `position_margin` is now
  0.10 m. Test tool: `tools/break_place.py block rover|drone`.
- 2026-12-18, step L passed on gen1: the turned rover was lost 1.8 s after the turn ("the scan
  fits 79% turned +90 deg and 17% at AMCL's heading"), and the dispatch stopped at once.
- 2026-12-18, step L, the turn test: the rover turned 90 deg by hand at another place had 40 %
  of its points on walls, so it was only unsure and drove on 28 s while AMCL was 2 to 7.6 m and
  90 deg off. The check now also turns the scan round the lidar: when it fits clearly better
  turned, AMCL's heading is wrong and the rover is lost. Checked on the true layouts (gen1 to
  gen3, 2259 poses): no right pose called lost; 30 to 90 deg turns all lost.
- 2026-12-18, step L: the covered lidar now passes (lost after 1.4 s, all 30 s, sure 2.5 s after,
  AMCL 0.00 m off). The rover turned 90 deg by hand while driving: lost and stood still, but
  the dispatcher waited for Nav2's goal (no "a person must check it", Nav2 kept trying). The
  dispatcher now cancels the goal as soon as the rover is lost and stops the dispatch.
- 2026-12-18, step L, forced failures: `tools/break_place.py`. First tries with walls 0.7 m
  round the rover gave "unsure", not "lost": the walls stood next to racks or a column, so
  about 30 % of the points were within 0.28 m of the map's walls. That is the right answer for
  unknown things round the rover, but not a covered lidar. `cover` now puts a box a few cm round
  the lidar itself, once the rover stands still (run 20261218_101632: box at 10:16:57 on the
  dock; lost at 10:16:59; at 10:17:02 "rover: lost ... the dispatch stops, the rover stands
  still"). But at 10:17:03 the state was "sure" again with the box still on: `truth_check` said
  AMCL 0.70 m and 6 deg off, "sure while more than 0.5 m off: 55.5 s". Cause: while lost the
  check asked AMCL to update; AMCL fitted the box's points (6 cm away) to a wall and moved there,
  and at that pose the points were on the wall. Run 20261218_102451 (box on before the dispatch
  started) stayed lost for all 30 s: 450 of 450 beams under 0.2 m. Fixed in general: points
  inside the rover's footprint are left out by the check and by AMCL (`laser_min_range`, from
  hardware.yaml); AMCL is asked to update only while unsure, not while lost.
- 2026-12-17, step L, first run on gen1 (20261217_141841): the dispatch stopped at pump_2,
  although the rover stood 0.014 m from its true place. The rule needed AMCL's spread within
  0.20 m; after a 28 m aisle it was 1.2 m and took 70 s standing still to shrink. AMCL's spread
  is its own estimate, not a measurement. Now the scan decides where it can: it is slid along 8
  directions, and where walls cross a direction the place is fixed along it (and the offset of
  AMCL's pose measured); AMCL's spread decides only along a direction the scan cannot fix (the
  middle of a long aisle). An unsure rover drives on (no close-up); a lost one stops. Checked on
  the true layouts with `tools/where_sure.py`: the scan alone fixes the place on 69 to 76 % of
  the floor in gen1 to gen3; at pump_2's viewing place it is sure at once.
- 2026-12-17, step R passed on gen1 (SURVEY=1): the rover map lies on the true warehouse (94% of
  its wall cells within 0.10 m), AMCL 0.05 m off at the end. Step L, the rover (docs/PLAN.md
  0.5, "As built (step L)"): `localization_check` says sure, unsure or lost from the share of
  each scan on the map's walls and AMCL's spread; `rover_pilot` stops the rover while lost, the
  dispatcher drives and takes close-ups only when sure. Found on the way: AMCL updates only
  after the rover moves, so a rover stopped because it is lost could never recover; the check
  now asks AMCL to update without motion while not sure. Not yet seen in Gazebo.
- 2026-12-17, step P passed on gen1: after the aim fix, the close-ups of panel_1, motor_1 and
  gauge_3 all have the asset in the centre. Step R (docs/PLAN.md 0.5, "As built"): the rover
  makes no map of its own. With SURVEY=1 it waits on its dock; when the drone's survey is saved,
  the map_rover part builds the rover map from the drone's voxels at 0.1 to 0.7 m
  (`shared_map --rover-at`: the rover itself on its dock is left out), start_place finds its
  place, and AMCL starts. Removed: the survey_rover part, rover_slam and rover_survey launch
  files, slam_rover.yaml, start_pose, slam_activate.sh and the slam_toolbox dependency. A gap
  found on the way: the 0.1 m voxels marked on the 0.05 m grid left holes between them in the
  walls; each voxel is now marked at its size. Not yet seen in Gazebo.
- 2026-12-17, step P, first run on gen1: the wide-angle camera, the pan-tilt controllers and
  the tilt's sign work, and the angles match the asset places. But the dispatcher aimed from
  the goal, and Nav2 stops up to 0.25 m and 0.25 rad away: gauge_3 was off the centre. Now it
  aims from the rover's real pose (map -> base_link); `dispatch.yaml` records it (`stood`).
  motor_1 was not reached in that run (the narrow passage; open, being looked at).
- 2026-12-17, step U passed on gen1 (run 20261217_125753): AMCL 0.04 to 0.27 m off (worst
  0.48 m), panel_1 cleared, motor_1 and gauge_3 confirmed, back on the dock. Step P: the rover's
  camera is now the real one, a 175 deg wide-angle camera on a pan-tilt (the user). The model
  has `pan` and `tilt` joints with position controllers; the dispatcher aims the camera at each
  asset and, as the pan turns all the way round, arrives with the heading its path comes in
  with (no turn on the spot in narrow aisles such as motor_1's). The pan-tilt is the rover's
  fourth real driver (`./run real rover` lists 4). Not yet seen in Gazebo: the wide-angle
  picture, the controllers' topics, the tilt's sign.
- 2026-12-17, step U, first runs (20261217_122302, _125137): the rover drove as commanded, but
  AMCL was 12 to 17 m off within a minute and every Nav2 goal failed ("Start occupied"). The
  probe on the live scans showed the cause: the lidar odometry used every 3rd beam, which suited
  the old lidar (0.25 deg) and not the D500 (0.8 deg): 139 of 868 matches were off by more than
  0.3 m/s, with every beam none. Now it picks beams about 0.75 deg apart for any lidar, and drops
  a match faster than 1.5 x the rover's limits in `hardware.yaml`.
- 2026-12-17, step U (docs/PLAN.md, "U as built"): the simulated rover is now the Waveshare UGV
  Rover, with no PX4 and no MAVROS. Its Gazebo model `ugv_rover` is made from `hardware.yaml`
  (body, 6 wheels with the 4 at the corners driven, 2D lidar, IMU, camera), like the drone's.
  `rover_pilot` limits Nav2's speeds to `hardware.yaml` and sends them on `/rover/base/cmd_vel`;
  it sends zero when no command came for 0.5 s. The base gives back `/rover/joint_states` and
  `/rover/imu/data`. In the simulation the bridge does this; on the real rover the base driver
  must (`hardware.yaml`, `rover.base.driver`: open in step H0). `rover_scan` is removed; all
  nodes read `/rover/scan`. Nav2's footprint is the rover's real body (a rectangle) plus
  `position_margin`. `./run real rover` now checks the rover's three drivers and starts the
  rover's parts. The sizes in `hardware.yaml` are guesses until you measure the rover.
- 2026-12-16, step S2 (split by machine, docs/PLAN.md 0.7 and 0.9): one table now says which
  machine each part runs on (`settings.py parts`). `./run real drone` and `./run real ground`
  start only that machine's parts, with the sensor drivers of `hardware.yaml` in place of the
  Gazebo bridge, on the computer's clock; they check the drivers and the PX4 port first and
  start nothing if one is missing. `./run real rover` refuses until step U (the UGV Rover has no
  PX4). The mission is split: the ground PC screens and hands the asset list to the rover
  (`dispatch/assets.yaml`); the rover's new `dispatch_rover` part drives and hands back
  `dispatch/dispatch.yaml`; the ground PC writes the report. The scenario tab still shows the
  dispatch lines. No config file sets use_sim_time now: the mode (`SURVEY_MODE`) decides.
  Also seen in run 20261216_160430: the rover's own SLAM was 1.94 m wrong in an aisle during
  its survey (gap P10, fixed by step R), so step W is tested with `SURVEY=0` on a good map.
- 2026-12-16, step W, second part: in run 20261216_154343 the rover visited two of three assets
  and ended with no crash, but stopped next to a wall end on its way back ("Controller patience
  exceeded"): its 0.5 m footprint overlapped the wall by one map cell while its 0.4 m body was
  clear, so the path follower and the backup refused every move, and the dispatcher only
  handled "Start occupied". Now after any failed goal the dispatcher moves the rover out with
  `dispatch.escape_move`: a short, slow move checked against the real body and the lidar, with
  Nav2's own checks off for that move only.
- 2026-12-16, step W (docs/PLAN.md 0.4, P12): in run 20261216_152127 the rover stood still
  for the whole dispatch and never went back to its dock. Its position was right (0.05 m); its
  body was clear of rack RE, but Nav2's 0.3 m circle touched the rack (cost 253), so the planner
  ("Start occupied") and the drive away ("Collision Ahead") refused every way out. Now Nav2's
  hard limit is the body and 0.05 m: the rover's footprint (a 0.5 m square), the drone's prop
  circle (hardware.yaml position_margin). The room beyond is the inflation cost only (rover
  0.55 m; drone keep_away, inflation 0.8 m as before). MPPI checks the rover's footprint. The
  simulated racks now collide part by part, as the sensors see them, not as one box 0.1 m
  larger than the loads.
- 2026-12-16: the dispatcher ended with a segmentation fault (exit 245) after writing its
  report: it destroyed its node while its spin thread could still be inside the executor. It now
  waits for that thread first. Not yet run on ROS here (no rclpy in the test container).
- 2026-12-16: steps S1 and C passed in gen1 (run 20261216_152127): the drone surveyed on the
  model built from `hardware.yaml`, 110 pictures, 0.01 m median and 0.03 m 95 % at the
  pictures, `./run mapcheck` GOOD (96 % of the walls within 0.10 m). `./run mapcheck` with no
  map now takes the newest run's map in whatever warehouse it ran (it looked only in
  scenario.yaml's warehouse, so after `./run WAREHOUSE=gen1` it found nothing).
- 2026-12-16: step C (remove unused code). Gone: `./run compare` with `screening/compare.py`,
  `compare_rtabmap.launch.py`, the `pose_recorder` node and their tests (the comparison chose
  MOLA in step 3; nothing in the survey uses it); the RTAB-Map, IMU-filter and offline-MOLA
  dependencies; the start and stop guards for the comparison's programs; `tools/px4why.py` and
  `tools/near_solid.py` (one-off diagnosis of run 20261216_104334); `screening/assets.pinhole`
  (the same as `survey_patrol/survey.intrinsics`). `./run RECORD_RAW=1` stays: step S2 replays
  its recording into the drone's software without Gazebo.
- 2026-12-16: step S1 (docs/PLAN.md 0.9): `hardware.yaml` is read. `survey_patrol/hardware.py`
  checks it; `./run` builds the drone's Gazebo model from it (`models/x500_survey/model.sdf.in`;
  `model.sdf` is now made, not stored) and prints the values still a guess. The drone's launch
  files take the lidar mount, rate, beams and range, the camera, and Nav2's size and speeds from
  it. The values are today's, so a run should behave as before. Checklist: `docs/CHECKLIST.md`.
- 2026-12-16: the goal is now real robots in real buildings (docs/PLAN.md part 0). The plan
  lists the gaps between today's design and real hardware (P1 to P11: sim-only parts in the
  robot launch, one computer, mounts from the Gazebo model, no battery, no flight safety
  limits, a changing world, no truth, a detector trained on Gazebo pictures, the rover's SLAM
  in aisles, no hardware list), four new rules, and new steps S, N, B, F, H0 and X1 to X5. Step R
  is rewritten: the rover finds its place with AMCL on the drone's map, and stops taking goals
  when it is unsure. New check tool: `tools/aisle_check.py` (simulation only: can the rover's
  lidar fix its place along an aisle on a given map). PLAN.md 0.7: the real system has three
  computers (ground PC, drone, rover); each program has one home, and only small topics and
  files cross the Wi-Fi. PLAN.md 0.8: the hardware: the rover is a Waveshare UGV Rover (no
  PX4: ESP32 speed control, Raspberry Pi, D500 lidar), the drone a Holybro X500 V2. New step U:
  the UGV Rover in simulation, driven on cmd_vel, before step R. PLAN.md 0.9: one hardware
  file, `hardware.yaml` (a draft; not read by the code yet), for the simulation and the real
  robots; step S1 connects it.
- 2026-12-16: step 5a's first full run (20261216_140256, gen1) passed: the drone surveyed on
  MOLA's position, landed and saved its map; 0.02 m median and 0.04 m 95 % at the pictures,
  mapcheck GOOD. The run before it sat on the dock (a ROS 2 startup race: drone_frames and
  slam_to_px4 matched to MAVROS but got nothing). New: `survey_patrol/silent_topic.py`; both
  nodes now log an error after 10 s of silence from a topic that has a publisher, and make the
  subscription again. scripts/drone.sh's wait for the map names flat_map, no longer
  slam_toolbox.
- 2026-12-16: step 5a of docs/PLAN.md part 1: MOLA gives the drone its position, and
  slam_toolbox no longer runs on the drone (the rover keeps it). The slam_drone part starts
  imu_without_truth (always now), MOLA's lidar odometry (mola_lidar_odometry's
  ros2-lidar-odometry.launch.py: no GUI, fixed sensor mounts, frames drone/mola_map ->
  drone/mola_base_link), `mola_frames` (publishes drone/map -> drone/odom so that drone/map ->
  drone/base_link is MOLA's x, y and heading) and `flat_map` (the drone's 2D map /drone/map: a
  log-odds grid of the level slice at MOLA's pose; no scan matching). The survey stops the flat
  map once landed (`flat_map/freeze`, in place of slam_toolbox's pause). config/slam_drone.yaml
  is deleted; the recording no longer has slam_toolbox's pose graph (MOLA has no loop closure).
  A shadow mode (MOLA only watching, `./run shadow`) was built first and dropped before merge:
  it controlled nothing. truth_check takes the frames it compares (map_frame, base_frame).
  imu_without_truth no longer crashes at Ctrl-C ("publisher's context is invalid").
- 2026-12-16: step 4's first run (20261216_104334, gen1): the one clock works (PX4 gets every
  SLAM pose 21 to 29 ms after its moment, on both robots). The drone struck two racks (146 s and
  152 s Gazebo time) after slam_toolbox's heading went 11 deg wrong and its position 0.8 m
  sideways: the known 2D-slice weakness (B1, C5), fixed by steps 5, L and G1. Two diagnosis aids:
  `tools/px4why.py` (PX4's log: its heading against the SLAM heading, the pose's age at PX4,
  EKF2's test ratios, resets, failsafes; run with `.venv-px4/bin/python`) and
  `tools/near_solid.py` (Gazebo's true pose, tilt and gap to the nearest true solid). Details:
  docs/PLAN.md step 4.
- 2026-12-16: step 4 of docs/PLAN.md part 1, one clock: every node runs on Gazebo's time. A new
  part `clock` (scripts/clock.sh) brings Gazebo's clock to /clock; every launch file sets
  use_sim_time (survey_patrol/sim_clock.py); the configs, MAVROS, the two `ros2 run` commands and
  both recordings follow. rover_scan, drone_frames and wheel_odometry keep the sensors' own
  stamps; truth_check's and survey_mission's files use the node's clock. readiness waits for
  /clock; `./run timing` says "one clock". tests/test_clock.py guards it. Not yet run.
- 2026-12-16: docs/PLAN.md part 1: the system must work in any building and from any starting
  point (the user's rule). New design gaps H1 .. H5 (one building type; fixed docks and a given
  rover start; no "lost" check; the rover's 2D-only position; settings with no stated reason),
  two new rules (6: no setting from a map or a start; 7: a robot that is not sure says so), and
  four new steps after step 5: L (know when lost), R (the rover finds its place from any start),
  2b (building families and random starts), K (every setting has a reason). New targets: Lost,
  Any start, Any building. Step 10 now uses the held-back maps of every family. MOLA is the
  method for step 5.
- 2026-12-16: step 3's second result (gen2, run 20261216_100740, with lidar noise) is in
  docs/PLAN.md. The recording had 3.2 cm of range noise. Today's 2D SLAM jumped about 4.4 m in
  that flight (one rack row: two aisles look the same in a flat cut); on the same recording MOLA
  and RTAB-Map had no jump and errors of 1 to 4 cm (median 0.01 m). Proposal: MOLA for step 5
  (every target met, 0.56 cores; RTAB-Map 1.89 cores and 3.4 of 10 scans a second). The user
  decides.
- 2026-12-16: the rover's tab printed `rover.sh: line 133: [: : integer expected` every 5 s while
  it waited for the surveys. Cause: settings.py exports `SURVEY_TIMEOUT_MIN=30.0`; bash's `$(( ))`
  cannot read a fraction, so the time limit was empty and the wait had no limit. mission.sh cut
  the fraction off (12.5 min became 12). Both now compute it with awk. A test runs each script's
  line with 30.0, 30 and 12.5.
- 2026-12-16: `./run compare` no longer warns "invalid value encountered in subtract" while it
  measures the lidar noise (beams out of range are left out before the subtraction).
- 2026-12-16: `./run compare` stops RTAB-Map's nodes always, also after Ctrl+C or an error, and
  `./run stop` stops what a comparison left. `./run` refuses to start while such programs are
  alive. Found in run 20261216_090311 (gen2): the drone took off and hovered, while the rover
  surveyed. Every drone program warned TF_OLD_DATA for drone/base_link 250 times a second (the
  IMU's rate) from the moment exploration started, and the drone's bridge saw a RELIABLE
  subscriber on /drone/points (only RTAB-Map asks for that). So nodes of an earlier comparison
  were most likely still alive: the launch runs in its own process group, Ctrl+C did not reach
  it, and `./run stop` did not know RTAB-Map's program names. A left-over imu_to_tf, fed by the
  live /drone/imu/raw (RECORD_RAW=1), gave drone/base_link a second parent. Not yet confirmed on
  the user's computer (`pgrep`).
- 2026-12-15: docs/PLAN.md part 1 has design gap G, obstacle avoidance. Today both robots avoid
  only what their 2D obstacle layer sees in one height band (the drone 1.5 to 2.3 m above its
  start, set from the barometer height; the rover at its lidar's height), and neither has an
  emergency stop. Steps G1 to G4 come after step 5: measure how close the robots come to solids
  (G1), 3D avoidance for the drone (G2), Nav2's collision monitor on both robots (G3), and the
  rover seeing above its lidar (G4). New targets in 1.4: no collision, no near miss under 0.2 m,
  the emergency stop always stops in time. Plan only; nothing built.
- 2026-12-15: the drone's 3D lidar has range noise: Gaussian, 3 cm (1 sigma), the Ouster OS1 Rev7
  datasheet's worst precision (its best is 0.5 cm; Gazebo takes one value for all distances, so
  the worst one, which errs on the hard side). The value comes from the datasheet as quoted by web
  search; the PDF was not reachable from the build machine to check. Until now every range was
  exact, so the step 3 results were a best case. `./run compare` measures the noise in each
  recording (the first 20 scans, on the dock): a noise-free recording gives 0 cm. Recordings made
  before this change stay noise-free. The rangefinder (PX4's height) and the rover's lidar have
  no noise yet.
- 2026-12-15: `./run compare` replays RTAB-Map in its own ROS domain (42; `SURVEY_COMPARE_DOMAIN`
  changes it). In runs 20261215_094443 and 20261215_120116 (gen1) the simulation still ran during
  the replay, in the same domain with the same names: RTAB-Map saw the live drone's transforms
  (millions of TF_OLD_DATA warnings) and the live bridge's cloud ("offering incompatible QoS"), and
  in gen1 it gave no pose at all. The first RTAB-Map result is not trustworthy (docs/PLAN.md).
  MOLA reads the file and was not affected. Also seen: RTAB-Map from apt has no libpointmatcher,
  so `Icp/Strategy 1` falls back to 0.
- 2026-12-15: first result of step 3 (run 20261215_094443, in docs/PLAN.md): MOLA 0.01 m median,
  0.02 m 95 %, 0.58 cores; RTAB-Map with loop closures 0.03 m, 0.14 m, but 2.36 cores and only
  2.7 of 10 scans a second. Both far better than today's 2D SLAM. The simulated lidar has no noise,
  so these are lower bounds. Two scoring faults fixed: RTAB-Map's optimized path (mapPath) gives
  every pose the same time, so each node now takes its time from RTAB-Map's `info` by node id
  (pose_recorder, mapGraph); "% of the recording" was measured against the whole run's truth and
  is replaced by poses a second (the lidar gives 10).
- 2026-12-15: `./run compare` fixed after its first real run (20261215_094443). MOLA's CLI 3.7.0
  requires `--state-estimator-param-file`; it stopped at once, and the replay did not notice (the
  exit code was not read). Now it gets the file MOLA's own docs use with this pipeline
  (`state-estimation-simple.yaml`), a method that fails or writes no poses is reported as FAILED,
  and an old result is removed before a replay, so it is never scored as a new one. The raw
  recording itself worked: 603 s, 1.0 GB, the lidar at 10 a second, the IMU at 246 a second (the
  IMU topic name is now checked). RTAB-Map gave no pose: rosbag2 replays each topic with the QoS
  it was recorded with (the bridge's best effort), and RTAB-Map's example subscribes reliable
  (`qos: 1`), which gets nothing from a best-effort publisher (rtabmap_odom icp_odometry.cpp:
  `reliability(qos())`). Its IMU queue overflowed ("Dropping imu data!"). The replay now publishes
  the sensors reliable (a QoS override file), which serves both kinds of subscriber, and no longer
  replays the true pose. An empty result now says "no poses", not "no true pose". The TF_OLD_DATA
  warnings in the same log are not explained yet: the next replay shows if they remain.
- 2026-12-11: step 1 result in docs/PLAN.md (run 20261211_094222): the picture timing adds only
  0.02 m (median), 0.06 m (95 %); SLAM's live pose is the large error (0.26 m, 1.06 m); PX4's
  barometer height was 0.79 m off (the floor 0.55 m too high in the drone's 3D data). Step 6 moves
  to the end. Step 3 is built: `./run RECORD_RAW=1` records the raw sensors (`survey/raw`: 3D lidar,
  the IMU without Gazebo's true orientation, Gazebo's clock and true pose); `./run compare RUN`
  replays them through MOLA (`mola-lidar-odometry-cli`) and RTAB-Map (`compare_rtabmap.launch.py`,
  RTAB-Map's own 3D lidar example with the IMU) and scores each against the truth
  (`survey/compare.txt`). New nodes: `imu_without_truth`, `pose_recorder`. New dependencies:
  rtabmap_odom, rtabmap_slam, rtabmap_util, imu_filter_madgwick, mola_lidar_odometry,
  mola_input_rosbag2 (rosdep installs them in `./run setup`). Tested without ROS only.
- 2026-12-11: more than one warehouse (docs/PLAN.md part 1, step 2). `make_layouts.py` makes
  gen1 .. gen5 from seeds, each checked (no overlaps; the rover reaches every dock and floor
  asset; the drone reaches every asset within 4 m at 1.5 to 2.5 m; all 7 classes). gen4 and gen5
  are held back: they start only with `final_test: true`. `scenario.yaml warehouse` chooses one
  (`./run WAREHOUSE=gen1`): the Gazebo world (PX4 takes it from the warehouse's folder; every
  world is called "warehouse", so no topic changes), the docks, the true assets, the fault table
  (moved from scenario.yaml into the warehouse's file: it names places in one building) and the
  floor area follow it. A run writes `warehouse.txt`; `mapcheck`, `screen`, `shared` and
  `rover_map: latest` use the run's own warehouse. Racks may run along x, pipes along y, docks
  face any heading. A generated warehouse's world files are written before a start (not kept in
  git). Tested without Gazebo only.
- 2026-12-11: a design review replaces the run-by-run fixes (docs/PLAN.md part 1). The fixes of
  PRs #41 to #50 were each chosen from one run's truth on one warehouse; the faults came from the
  design: the drone's 2D slice SLAM (B1), its barometer height (B2), its position going in a
  circle through PX4 (B3), the picture's pose taken at arrival, not at the picture's moment (B4),
  and the asset error not split into its parts (E1), a detector trained on one warehouse (E2).
  The plan has 10 steps with targets, more than one warehouse, and truth only for scoring.
  Step 1 is built: survey_camera writes each picture's times (`picture_timing.csv`: Gazebo's time
  on the colour and depth pictures, the time of the SLAM pose it got, PX4's message time);
  truth_check writes Gazebo's true pose with Gazebo's time (`drone_truth_sim.csv`); the bridge
  gives Gazebo's clock on `/drone/clock` (no node uses it as its clock yet); `./run timing`
  splits each picture's pose error into timing and SLAM, with height and tilt. Tested on made-up
  runs only.
- 2026-12-08: the rover's data is checked against the drone's map before it is used. Check 1:
  `./run shared` compares the rover's map with the drone's walls at the rover's height in 10 m
  squares and leaves out the rover's walls, free floor and track in a square that fails
  (`shared.txt` lists them). Check 2: at the switch from SLAM to AMCL, `screening/start_place.py`
  finds the rover's place on the shared map with one lidar scan (within 3 m and 15 deg of
  SLAM's last pose), and AMCL starts there (`start_place.log`). Why: run 20261208_152130 (PR #49
  in it): the drone's keyframes and map are good (`GOOD`; the error left is the drone's map frame
  about 0.12 m from Gazebo's, at every speed). The rover's SLAM jumped 2.2 m in one scan at
  15:31:36 in the aisle between racks RB and RC and kept the error; its map got walls again 1 to
  2 m off (`mapcheck` on the rover's own map: BENT, rows north of the building), the shared map
  took them, and AMCL started 2.1 m off and stayed so for the whole dispatch. To prove: check 1
  with `./run shared` on that run; check 2 on the next run.
- 2026-12-08: the keyframes and the pictures move as the drone's SLAM moved its own poses. The
  recording now has slam_toolbox's `new_node_event` (each node's pose when added) and
  `pose_graph` (all nodes as corrected, after each loop closure); `./run shared` gives each node
  the motion from its first to its last pose, and a keyframe or a picture takes the motion of
  the last node before it (`corrections.csv`: `t,tx,ty,th,node`). The scan match of each
  keyframe against the final map (PRs #46 to #48) is removed. The drone's survey now ends: back
  on the dock, land, SLAM takes no more scans (`pause_new_measurements`), 6 s, save the map. The
  rover saves its map on its dock (it does not pause). Why: `./run shared` on run 20261208_110328
  after PR #48: SLAM's error at the keyframes 0.32 / 1.56 / 2.64 m (median, 95 %, largest),
  after the matches 0.25 / 1.02 / 2.64 m; 427 of 440 matches were used, but their corrections
  (median 0.12 m) were much smaller than the errors. SLAM had found these corrections itself
  (its final map is within 0.02 m median); the match tried to find them again, alone. To prove
  on the next run (a run from before has no SLAM poses).
- 2026-12-08: the keyframe corrections turn about the drone's position, their limits (2 m,
  15 deg) are on how far the drone's position moves, and each match also starts from the last
  used correction. Run 20261208_110328 with the corrected truth line: SLAM's error at the
  keyframes median 0.32 m, 95 % 1.56 m, largest 2.64 m; after the corrections median 0.29 m,
  95 % 1.28 m (8 made worse). `drone_truth.csv`: the first 3.5 min of the flight within 0.36 m;
  then 0.5 to 1.6 m and up to 13 deg off; after the landing a steady 0.78 m while the heading
  drifted to 51 deg; 1 h later the drone's SLAM ran away (12 m, then 190 m) while it stood on
  its dock. The drone's final map is good (`./run mapcheck`: median 0.02 m, 62 % within 0.10 m;
  up to 0.29 m locally), so the poses at picture time were wrong, not the map. Why the
  corrections did little: a motion turns about the map's origin, so 30 to 40 m from it a turn
  of a few degrees is metres of (tx, ty), and the 2 m limit on (tx, ty) dropped those matches
  (the largest used correction was exactly 2.00 m); and a match from no correction does not
  reach an error of 1.6 m (the pairs are at most 1 m apart).
- 2026-12-08: the shared map's truth check measures SLAM's error from the same row of
  `drone_truth.csv` (true pose minus SLAM pose, same moment). `./run shared` on run
  20261208_110328 with each keyframe's own floor: the floors spread from -0.11 to +0.31 m
  (PX4's height drift, 0.42 m); the shared map went from 153 to 62 m2 occupied and `./run
  mapcheck` from median 0.86 m to 0.06 m (60 % within 0.10 m; 77 % after the best fit). Still
  BENT: up to 0.22 m off in x 30 to 40 (P2_3 and the conveyor are listed as missing there,
  within 0.15 m). The first truth line (keyframe vs true position) gave median 0.35 m, 95 %
  1.54 m, but compared the keyframe with a truth row up to 0.25 s away, so the drone's motion
  counted as error: not trusted.
- 2026-12-08: the shared map measures each drone keyframe's height above its own floor, and
  `./run shared [RUN]` builds a run's shared map again from its recording. Run 20261208_110328
  (`./run SURVEY=1`, with PRs #44 and #45): the anchor works (the rover's map started 0.011 m
  from its dock; during its survey the rover was 0.03 to 0.21 m off, before 0.41 to 0.53 m); 440
  drone keyframes were recorded, 411 matched the drone's final map (corrections median 0.21 m,
  largest 2.00 m); the rover's map and the drone's voxels agree (median 0.04 m, 84 % within
  0.10 m). But the shared map had 153 m2 occupied (28 m2 without the drone's voxels) and
  `./run mapcheck` on it: BENT, median 0.86 m from the true solids. The floor was found at
  z +0.09 m, where about -0.2 m is expected: PX4's height (the barometer, EKF2_HGT_REF 0) drifts,
  and a keyframe whose height is 0.2 m too high puts its floor into the rover's band
  (0.1 to 0.7 m). Now the band is measured from each keyframe's own floor, and `shared.txt` says
  how far the keyframes' floors spread, and (in simulation) how far each keyframe's pose was from
  Gazebo's truth before and after its correction. After the switch to AMCL the rover was again
  0.30 to 0.44 m off, its heading up to 8.5 deg (PLAN.md order step 3 removes the switch).
- 2026-12-08: the rover's anchor (docs/PLAN.md, section 3 and step 1 of the order). Run
  20261208_100357's `rover_truth.csv`: on its dock, before it moved, the rover's map pose was
  (0.313, 11.583) instead of (0, 12): 0.52 m, and it crept on at about 7 mm/s. The wheels said
  0 m/s, the lidar odometry 0.01 to 0.02 m/s (noise); the EKF took the mean. slam_toolbox then
  started its map on that pose, so the rover's map frame was 0.52 m off the drone's for the
  whole run (0.41 to 0.53 m during the survey; 0.67 to 0.82 m under AMCL after). Now:
  `wheel_odometry` sends `wheel/still` while all four wheels stand still (speed and turn rate 0,
  variance 1e-6; the EKF's odom2, with no rejection); the `map_rover` part sets the odometry to
  the dock (`start_pose`, robot_localization's `set_pose`) right before SLAM starts, then checks
  SLAM's first pose against the dock. The same run also showed: the drone's SLAM pose was within
  0.04 to 0.38 m during the whole flight, and 0.92 m off only after the landing.
- 2026-12-08: `survey_cloud` waits for the TF at its cloud's stamp, and says in
  `survey_drone.log` how many clouds it sent and dropped every 30 s. Run 20261208_100357
  (`./run SURVEY=1`): both surveys ran at once and both robots went back to their docks (the
  drone 87 % of the floor, the rover 85 %), but the recording had no drone keyframe, so the
  shared map was the rover's SLAM map only. Cause: the cloud is stamped "now", so the TF at that
  time comes some ms later; the lookup at once failed every time, and failed silently. Also seen
  in that run (not fixed here, to measure first): the drone's SLAM pose was 0.92 m and 5 deg off
  when it landed (`drone_truth.csv`); the rover's SLAM map is 0.37 m off as a whole (`./run
  mapcheck`: its shape is good, 87 % within 0.10 m after the best fit); AMCL on it was 0.75 m off
  (`odom_rover.log`), about 0.55 m more than the map there.
- 2026-12-08: `./run view` (the drone's RViz) shows the rover too: its frames, its lidar (green)
  and its map (tick "rover map"). It never did: the rover's frames (rover/map ...) had no link to
  drone/map. A fixed identity transform drone/map -> rover/map now joins them; it is true because
  both maps start at the drone's dock (PLAN.md, section 3). No rover node reads it.
- 2026-12-08: the shared map (docs/PLAN.md, option B). New: `survey_cloud` node (drone
  keyframes), the drone's truth_check, `screening/shared.py` and `screening/shared_map.py` (ICP
  correction, voxels, rover layer), the rover's survey (`rover_slam`, `rover_survey`; Smac's
  `allow_unknown` true only during the survey), the rover parts odom_rover / map_rover /
  drive_rover / survey_rover (`loc_rover` is gone), the screening's pose correction, line-of-sight
  check and 1 m baseline (`survey/views.csv`), `./run mapcheck` against the true solids at the
  rover's height. SURVEY=0 works as before (AMCL on the saved map).
- 2026-12-08: the EKF drops a wheel speed more than 2 standard deviations from its own speed
  (odom0_twist_rejection_threshold 2), and the wheel odometry sends at most 30 Hz (the lidar's
  rate). Run 20261208_091036 (with alpha4 0.2 and beam skipping): on the way to gauge_4, at map
  (24.6, -3.2), the wheels said 0.00 m/s while the rover truly moved 0.25 m/s (the lidar:
  0.22 m/s). AMCL fell behind along the rover's path, to 1.15 m (y right, x behind), and stayed
  0.6 to 1.1 m off for 30 s. No AMCL jumps of the earlier kind were seen in that part. Not
  proven: the joint_states rate (if it is above 30 Hz, the wheels had more votes than the lidar).
- 2026-12-08: AMCL: alpha4 back to 0.2, and beam skipping on (do_beamskip). Run
  20261208_085615 (with the lidar odometry): no scan match was rejected and the lidar speed
  followed the true speed, but AMCL lost the rover (16.7 m and 85 deg off at the end). The
  start of the error, at 08:59:05 just after the close-up of pump_1: the rover stood 0.4 m east
  of Pump 2 (map x 27 to 28.6, y 11 to 11.8). In 5 s it truly moved 0.5 m; its map position
  moved 2.2 m west and turned 22 deg, in jumps of 0.4 to 0.8 m and 8 to 9 deg in one update.
  The odometry gave small speeds then: the jumps came from AMCL's lidar match. The map is the
  drone's slice at 1.5 to 2.3 m; Pump 2 is 1.0 m high, so it is not in the map, but the rover's
  lidar at 0.26 m sees it. Beam skipping leaves out beams that do not fit the map. alpha4 0.8
  (PR #38) spread the particles in turns; all three runs with it lost the rover, the run before
  it did not. Not proven which of the two changes matters; the next run shows if the jumps stop.
- 2026-12-08: `docs/DEBUGGING.md` says for each command how to read its output (example
  outputs from the real runs, what is good and what is bad).
- 2026-12-08: `docs/DEBUGGING.md`: every debug command used on the real runs (logs, truth_check
  and its CSV, odometry, PX4 and MAVROS, Nav2, Gazebo, the drone, discovery, the map), what each
  tells, and when to run it.
- 2026-12-07: lidar odometry for the rover (your decision; the spec said wheels + IMU). The new
  node scan_odometry matches each lidar scan with the one before (point-to-line ICP, every
  third beam) and publishes the speed on `/rover/scan/odometry`; robot_localization fuses its
  forward and sideways speed (odom1, variance 0.0025, the wheels 0.01). A match with fewer than
  60 % of the points on a wall, or with walls that do not fix the motion (one corridor), is not
  published: then the wheels count. truth_check also writes the lidar speed. Why: run
  20261207_154321 and a test in it: Nav2's spin turned the rover 175 deg on the spot and moved
  it 3.1 m in Gazebo, while the wheels turned at -7 rad/s (left) and 9 rad/s (right), a mean
  of 0.07 m/s. In the run, at 15:45:05, the rover moved 2.2 m in a turn while the wheels gave
  0.000 m/s; AMCL then stayed behind and lost the rover (7 to 9 m, 80 to 90 deg off).
- 2026-12-07: AMCL's alpha4 (translation noise from rotation) 0.2 -> 0.8, and truth_check writes
  the true speed (from Gazebo's poses) and the wheel speed into `rover_truth.csv` and its
  warnings. Run 20261207_151635: in the last turn to the dock (heading 88 -> 16 deg) the rover
  moved 1.39 m, the map position 0.36 m; the heading was right (IMU). The rover stopped 1.3 m
  from the dock while Nav2 said "back on its dock". On straight drives the map position moved
  as far as the rover (2.36 m against 2.27 m in 5 s). Not proven: that the wheels turn slower
  than the rover moves in turns. The two speeds in the CSV show it.
- 2026-12-07: the truth bridge reads `/r1_rover_survey_2/pose`. Run 20261207_150548:
  truth_check got 0 messages. `gz topic -i` showed the PosePublisher on `/r1_rover_survey_2/pose`
  and nobody on `/model/r1_rover_survey_2/pose` (the name in gz-sim's source code). One message
  from the right topic: the rover at world (35.77, 21.98), so map (32.77, 11.98), 139 deg.
- 2026-12-07: truth_check reads the rover's true pose from Gazebo's PosePublisher system, now in
  the rover's model.sdf (`/model/r1_rover_survey_2/pose`, bridged lazily to `/rover/truth/pose`,
  10 Hz). Runs 20261207_143733 and _145040: `dynamic_pose/info` carried 1348 messages but no
  names, so nothing was compared. The dispatcher's second unstick step reads one lidar scan,
  turns to the direction with the most free room (sectors of +-25 deg) and drives up to 0.5 m.
  When no hit is within 0.28 m of the rover's centre, the turn skips Nav2's collision check (a
  turn on the spot then touches nothing). Before: a turn of 180 deg, which Nav2 refused with
  "Collision Ahead" next to the panels (nearest hits 0.316 m at 26 to 36 deg).
- 2026-12-07: truth_check also accepts `world/model` (ros_gz_bridge turns Gazebo's `::` into
  `/`), and when no pose of the rover arrives it says how many messages came and which names
  were in them. Run 20261207_143733: the bridge published /rover/truth/poses (1 publisher,
  1 subscriber), but truth_check found no pose named r1_rover_survey_2. Result of that run:
  2 confirmed, 1 cleared, 1 not checked; at the end the rover stood at map (36.80, 11.85) and
  Nav2's spin and drive_on_heading stopped at once: "Collision Ahead" (the local costmap: the
  rover's own lidar only). The lidar's shortest ranges there were 0.246 m (range_min 0.1).
- 2026-12-07: truth_check (diagnosis only, the loc_rover part): every 0.5 s it compares the
  rover's map position (AMCL + robot_localization) with Gazebo's true pose of the rover
  (/world/warehouse/dynamic_pose/info, bridged lazily to /rover/truth/poses), in the map's frame
  (origin: the drone's dock D1). It logs the error every 10 s, a WARNING when it is over 0.5 m,
  and writes every comparison to `<run>/rover_truth.csv`. Nothing drives on it. Why: run
  20261207_142359 (see the Step 6 run log): the map position jumped by 4 to 9 m in seconds,
  and the logs cannot say which position was right.
- 2026-12-07: the dispatcher frees a rover that Nav2 says stands in an obstacle ("Start
  occupied", error 205). Nav2's default tree does no recovery for this error (only for "no valid
  path", "timeout" and unknown errors), so each goal failed in 0.1 s. Run 20261207_114622: after
  the close-up of gauge_2 at map (23.94, -3.79), all 9 tries to the next 3 assets and the drive
  home failed this way. Now: clear both costmaps and try again; if still blocked, turn round
  (Nav2's spin) and drive 0.5 m forward (drive_on_heading; the rover cannot reverse) and try
  again. The scenario tab tells the global costmap's cost under the rover before and after the
  clear: that tells whether the mark came from the lidar (it goes away) or from the saved map
  (AMCL places the rover in a wall).
- 2026-12-07: each robot's Nav2 servers and lifecycle manager run in one process (a component
  container, `survey_patrol/nav2_container.py`), as nav2_bringup does. Run 20261207_113929 (with
  the 4 MiB buffers): the rover armed in 1.2 s and only 523 UDP packets were lost, but the
  rover's bt_navigator again did not find an action server of the behavior_server ("wait") in
  60 s, and nav2_watch's activation waited 60 s too. In one process the servers find each other
  without UDP.
- 2026-12-07: ROS 2 asks for 4 MiB UDP socket buffers (Fast DDS, `config/fastdds_localhost.xml`;
  before: the Linux default, 208 KiB). `./run doctor` checks that `net.core.rmem_max` and
  `wmem_max` allow it. Run 20261207_113327: the rover's pilot did not see MAVROS's `set_mode`
  service for more than 2 minutes and bt_navigator did not see follow_path in 60 s (two times),
  while a new `ros2 service list` saw both services. `nstat` showed 230 million UDP packets
  dropped for a full receive buffer since the computer started.
- 2026-12-07: both robots' bt_navigator wait up to 60 s (before 10 s) at their activation for
  each Nav2 action server (`wait_for_service_timeout`). Run 20261207_112914: the rover's
  bt_navigator again did not find follow_path in 10 s, although the controller had been active
  for 12 s, and the bringup was aborted (nav2_watch repairs that after 90 s; now it should not
  happen at all).
- 2026-12-07: step 6 follow-up (run 20261207_112007): the viewing places keep 0.7 m of free floor
  (before 0.45 m); each asset gets up to 3 places at least 1 m apart, and when Nav2 cannot get the
  rover to one, the next is tried (before: the same place again); 300 s per try (before 600 s).
  The scenario tab says the rover's "ready" / "driving" only when it held for 3 s, and later stops
  as "stopped".
- 2026-12-07: step 6 built (pull request open): screening, dispatch and report in `./run`.
  `./run` refuses to start while old nodes are alive in /drone or /rover (your `ps` showed a
  second rover Nav2 and ROS2-Gazebo-Simulation's slam_bridge_node sending the drone a second
  pose). The drone's Nav2 waits for its map. See [Step 6](#step-6-dispatch-and-report).
- 2026-12-07: step 5 passed in your run 20261207_105910. Follow-up: once PX4 follows the map
  position, the check "PX4 follows it" allows 0.6 m and 30 deg (before: 0.3 m and 10 deg, which
  stay for the first agreement). `./run stop` also stops every node in /drone or /rover.
- 2026-12-07: step 5 built (pull request open): the rover on the saved map. See
  [Step 5](#step-5-rover-on-the-saved-map).
- 2026-12-07: a full survey on the step-4 code: 88 % of the floor in 9 minutes, map saved,
  158 pictures. By SLAM it landed 0.14 m from the dock, but in Gazebo you saw it beside the
  dock: `gz model -p` gave (3.82, 11.32), 1.56 m from D1's centre (3, 10); heading -5.3 deg,
  as SLAM said. The rover was exactly on D4. New: `./run mapcheck` (scripts/map_check.py)
  measures a saved map against the true warehouse (shifted, or bent and where), so the drift is
  measured before the rover drives on the map.
- 2026-12-07: `./run mapcheck` on your newest map (run 20261207_102521): 17104 wall cells; the
  best fit is only 0.13 m and 0.3 deg off; after it, 86 % of cells within 0.1 m. One local
  error: the north-east (warehouse y 20..30, x 20..40) lies about 0.4 m too far east. The map
  is good enough for the rover. The tool said "SHIFTED" for this; it now says GOOD when the
  best fit is under 0.25 m and 1 deg, and names the squares with a local error. The scenario tab's "flying (without the survey,
  SURVEY=0 ...)" line was shown with the survey on too; it now says "with SURVEY=0 it waits for
  a goal".

Newest first:

- 2026-12-07: added `docs/TRAINING.md`: the training process, PyTorch on the GPU (ROCm pin,
  what the PC needs) and a debugging table with every fault of the step-4 runs.
- 2026-12-07: step 4 done. Your real run passed: precision 0.82, recall 1.00 (22 found, 18
  real, all found). 4 of 6 steps done.
- 2026-12-07: step-4 fix 5: `./run screen` stopped when it wrote `assets.yaml`:
  "cannot represent an object", np.float64. rclpy gives `CameraInfo.k` as a numpy array, so the
  positions were numpy numbers, which `yaml.safe_dump` cannot write. `k_of` and the asset list
  now give plain Python floats.
- 2026-12-07: on your PC: the ROCm build installed (torch 2.14.1+rocm7.2); doctor: GPU 0, AMD
  Radeon RX 9060 XT (ROCm 7.2). `./run dataset` made 1000 pictures. `./run train` on the GPU:
  validation precision 0.99, recall 0.94, mAP50 0.96.
- 2026-12-07: step-4 fix 4: `TORCH_BACKEND=rocm7.2` failed: PyTorch's ROCm index has no torch
  2.15.0 for Python 3.14 (your listing: rocm7.2 has up to 2.14.1, the others less or none).
  A ROCm build now uses `requirements-rocm.txt` (torch 2.14.1, torchvision 0.29.1, given to uv
  with `--overrides`); the other pins resolve with it. `auto` on a PC with an AMD GPU now picks
  rocm7.2 itself (uv's own `auto` needs ROCm installed). The warnings no longer say "ROCm lists".
- 2026-12-07: step-4 fix 3: `./run train` ran on the CPU on your PC with an AMD GPU: the
  installed PyTorch is `2.15.0+cpu`, and doctor called that "ok". Now setup and doctor warn when
  ROCm lists a GPU but PyTorch is the CPU build, and name the fix (`TORCH_BACKEND=rocm7.2 ...`).
  Setup keeps the asked build in `.venv/torch-backend`, not the CPU failsafe, so the next setup
  tries the GPU build again. Your GPU: Radeon RX 9060 XT (Navi 44, gfx1200). Setup and doctor find an AMD GPU
  also without ROCm installed (from the kernel: `/sys/class/kfd`), because uv's `auto` finds it
  only through ROCm's `rocm_agent_enumerator`; PyTorch's ROCm build needs only the kernel driver.
- 2026-12-07: step-4 fix 2: `./run dataset` stopped at picture 311 of 1000. gazebo.log:
  "RecvSrvRequest() error sending response: Host unreachable": Gazebo got the move and made it,
  but the asking `gz service` had stopped waiting, so the tool saw no reply. Now a lost reply
  does not stop the capture (the picture and its boxes are from one frame, so the labels are
  right). If no new picture comes in 15 s, the tool starts Gazebo again (at most 5 times) and
  takes the same picture again. The end of the run says how many replies were lost.
- 2026-12-07: step-4 fix 1: `./run dataset` saved no picture in your first run (Gazebo ran, no
  `gz_raw/images`). gz-sim's Sensors system renders a camera only while something subscribes to
  it, and saving pictures does not count. The tool now subscribes to the camera's topic
  (`gz topic -e -t /dataset/boxes`) while it runs.
- 2026-12-06: added [Architecture](#architecture): a diagram of every part, where it runs and
  what flows between them (`docs/architecture.svg`), and a table of every algorithm.
- 2026-12-06: step 4 started and built (pull request open). Your decisions: ultralytics, and uv.
  Setup downloads a pinned uv and installs the venv's packages with it (PyTorch: GPU build when there is a GPU, else CPU);
  setup step 6 downloads YOLO26n's weights and ultralytics' font. New commands `./run dataset`
  (pictures from Gazebo, labelled by Gazebo's bounding-box camera), `./run train` (YOLO) and
  `./run screen` (the survey's pictures -> `survey/assets.yaml`, with precision and recall).
  Then: training on your AMD GPU (ROCm), with the CPU as failsafe.
- 2026-12-06: step 3 started and built (pull request open). Once the drone flies, explore_lite
  explores by itself; a picture pair is recorded each metre (rosbag2); at the end Nav2's
  map_saver saves the map, and the drone flies back to its dock and lands. The scenario tab tells
  the survey ("40% of the floor mapped", ...). `./run SURVEY=0` keeps step 2's clicked goals.
- 2026-12-06: step 2 done: your real run passed. The drone took off by itself, flew to a
  clicked goal, and the map grew from 5 to 70 m2.
- 2026-12-06: step 2 started and built (PR #9). The drone gets its position from
  its 3D lidar (slam_toolbox), sends it to PX4, takes off by itself and flies Nav2's path at
  `flight_height_m` (2.0 m). The scenario tab says what the drone does and how big the map is.
  `./run setup` step 3 installs the new ROS packages (Nav2, slam_toolbox, ...).
- 2026-12-06: step 1 done: your fourth `./run` passed (7 of 7, `/drone/points` at 10 Hz).
  The Gazebo cause corrected: `gz` runs the newest version, and ROS's (10.7.0) is newer than
  `~/gz_ws`'s (10.5.0).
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
- 2026-12-06: `./run ci` failed on your computer only (lint and 1 test), passed here. Lint: ROS's
  apt flake8 plugins (quotes, ...) are seen by `.venv`; setup.cfg now selects flake8's own
  checks only (E, W, F, C90) with its default ignore list. Test: the test sandbox sourced the
  real built `install/setup.bash`; it now gets a missing one. Both shown failing, then passing.
- 2026-12-06: step-3 fix 2: Smac 2D planner instead of NavFn (new package nav2_smac_planner:
  `./run setup` installs it); spin recovery at most 0.4 rad/s; slam_to_px4 logs both poses
  when they differ.
- 2026-12-06: step-3 fix after the crash: the pilot flies Nav2's commands only while PX4 follows
  the SLAM pose (else it holds; after 10 s it lands); Nav2's speed limits lowered (vx 0.5, vy 0.3,
  wz 0.6); explore_lite planner_frequency 0.15; the survey ends 90 s after "land" even if PX4
  never reports "landed", so rosbag2 closes the recording.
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
| Put `~/gz_ws`'s Gazebo config folder FIRST on `GZ_CONFIG_PATH` (PR #6) | Same error in the third run. | Wrong reasoning: the order does not decide. `gz` reads every config and runs the NEWEST version (gz-tools2 `src/gz.in`, `version_index = 0` after sorting newest first). ROS's vendor Gazebo is 10.7.0, `~/gz_ws` is 10.5.0, so the vendor's always won. (PR #7 first named "the last one wins"; that holds only for equal versions. Both were wrong guesses; the fourth run showed `~/gz_ws` is 10.5.0.) | With `~/gz_ws`, ROS's vendor Gazebo folders are removed from `GZ_CONFIG_PATH` (PR #7). Then only `~/gz_ws`'s simulator is seen. The fourth run passed. |
| `~/gz_ws`'s Gazebo config folder added to `GZ_CONFIG_PATH` only when missing | Gazebo stopped at start: "symbol lookup error ... gz-sim-main: undefined symbol ... gz::transport", then "Version mismatch". | `gz sim` runs the simulator named by the first `sim*.yaml` on `GZ_CONFIG_PATH`. The workspace overlay sources ROS again, which puts the vendor's folder first again. The vendor's `gz-sim-main` then loaded `~/gz_ws`'s libraries. Doctor did not see it: `gz sim --versions` worked. | `env.sh` moves `~/gz_ws`'s folder to the front every time. Doctor checks which simulator `gz sim` starts. A test shows the old fault and the fix. |
| Start PX4 with `-w rootfs/N` (and `-s` for the drone) but no data folder | PX4 stopped: "cannot open etc/init.d-posix/rcS", return value 512. Gazebo never started. | PX4 fills in its data folder and working folder by itself only when none of `-s`, `-w` and the data folder is given. With `-w`, it looks for `etc/` in the empty working folder. | The data folder `build/px4_sitl_default/etc` is passed as the last argument; PX4 links `rootfs/N/etc` to it. The rover had the same fault, hidden because it starts second. |
| A `.venv` made by hand or copied (no `--system-site-packages`) | `./run doctor`: 10 problems (rclpy, cv2 missing; pip's numpy; workspace not built; the YAML checks failed) | The venv cannot see ROS's Python. Setup kept an existing `.venv` as it was. The doctor ran the YAML checks with the active venv's Python, which had no PyYAML. | Setup now stops and says: remove `.venv`, run setup again. Doctor points to the one cause. |
| Make `./run` also run setup | Ruled out (your decision) | Setup asks for sudo and takes long; `./run` already builds. | `./run setup && ./run` on a fresh clone. |
| Share packages between venvs with uv | Not now (your decision) | The venvs are small now. | Step 4: uv installs `.venv`'s packages (your decision). `.venv-px4` stays with pip. |
| uv with a constraints file for numpy (as pip had) | Would install a second numpy | uv does not count the system's packages (`--system-site-packages`) as installed: a constraint pins the version, but uv still installs it. | `requirements-exclude.txt` with `uv pip install --excludes`; setup checks no numpy or OpenCV is in the venv. |
| A Gazebo camera that only saves pictures (`<save>`), with no subscriber | Gazebo ran, saved nothing; `./run dataset` waited | gz-sim's Sensors system skips a rendering sensor without connections (`HasConnections`), and the bounding-box camera counts only its publishers. Gazebo's own example works because its window subscribes. | The dataset tool subscribes to the camera's topic while it runs. |
| Each camera move waits for the reply of a `gz service` call (3 s) | stopped at picture 311 of 1000 | The reply was lost although Gazebo made the move ("RecvSrvRequest() error sending response: Host unreachable": the asking program had stopped waiting). | A lost reply is not a failure: the picture and its boxes come from one frame. Only "no new picture in 15 s" counts, and then Gazebo is started again. |
| `TORCH_BACKEND=auto` on a PC with an AMD GPU | PyTorch `2.15.0+cpu`, training on the CPU; doctor said "ok" | Not known yet: uv's `auto` did not pick ROCm, or the ROCm build failed and setup used the CPU failsafe and kept "cpu" as the choice. | Setup and doctor warn when ROCm lists a GPU and PyTorch is CPU only; setup keeps the asked build. Install the ROCm build by name. |
| One torch pin (2.15.0) for every build | `TORCH_BACKEND=rocm7.2`: "there is no version of torch==2.15.0" | PyTorch's ROCm index has no 2.15.0 for Python 3.14; its newest ROCm build is 2.14.1+rocm7.2. | `requirements-rocm.txt` overrides torch and torchvision for a ROCm build. |
| Numbers from ROS messages straight into `yaml.safe_dump` | `./run screen`: "cannot represent an object", np.float64 | rclpy gives array fields (`CameraInfo.k`) as numpy arrays; numpy numbers spread into every position. | `float()` where message numbers enter (`k_of`) and in the asset list. |
| Train with ultralytics' defaults | Downloads files during training | `check_det_dataset` downloads Arial.ttf; plots need it; AMP's check on a GPU downloads yolo26n.pt. | The font comes with the weights (setup step 6); `plots=False`, `amp=False`; `YOLO_OFFLINE=1`. |
| `./run ci` on a ROS computer | Lint: Q000 "double quotes found"; test: `test_env_sh_keeps_vendor_gazebo_without_gz_ws` got every vendor Gazebo path | ROS's apt flake8 plugins load in `.venv`; the test sourced the real `install/setup.bash`. Here neither exists, so it passed here. | flake8 `select = E,W,F,C90`; the sandbox gets a missing overlay. |
| NavFn as the drone's planner (third step-3 run) | Toward explore_lite's goals it failed again and again: "Path extraction exhausted", "Failed to create a plan from potential when a legal potential was found". The drone stood near (5, 0.2) for 3 minutes; the recoveries spun it. | NavFn follows the gradient of its potential; it fails where the potential gives no way down (goals in unknown space). Seen in every step-3 run. | Smac 2D (A* on the cells). Not proven yet. |
| AMCL on the drone's 2 m map slice (step 6, run 20261207_142359) | The rover's map position jumped by 4 to 9 m in seconds, five times (slam_to_px4: "PX4's position is 9.02 m and 163 deg from the SLAM pose"); it flipped between (25.4, 10.5) and (30.1, 11.8) while the rover drove 0.5 m. Nav2 then said "Start occupied" (cost 253, once 254) at places the rover could not be; motor_1, panel_2 and the drive home failed. | Not proven. The robot_localization odometry uses only the wheels and the IMU, so the jumps come from AMCL: its particles were in two places at once. Possible causes: the map is a slice at 2 m and the rover's lidar is at 0.26 m (machines and pallets only in the lidar), and the rover pushed against Pump 2 (the wheels turn, the rover does not move). | truth_check measures AMCL's error against Gazebo in the next run; the fix follows from that. |
| Gazebo's `/world/<w>/dynamic_pose/info` as the rover's true pose (step 6, runs 20261207_143733, _145040) | truth_check compared nothing: "1348 messages arrived; names in them: none" | That topic gives entity ids only, no names; the rover cannot be found in it. | The PosePublisher system in the rover's model.sdf: `/<name>/pose` carries the rover's pose alone. To prove on the next run. |
| Wheel and lidar speeds fused with fixed variances only (step 6, run 20261208_091036) | AMCL up to 1.15 m behind the rover near gauge_4 | The wheels said 0.00 m/s while the rover moved 0.25 m/s; the EKF took a mean of the wheels and the lidar (0.22 m/s), so the odometry fell short. | The EKF drops wheel speeds far from its own (2 sigma); the wheels send at most 30 Hz. To prove on the next run. |
| AMCL with alpha4 0.8 next to objects missing from the map (step 6, runs 20261207_153237, _154321, 20261208_085615) | AMCL jumped 0.4 to 0.8 m and 8 to 9 deg in one update next to Pump 2, and lost the rover | The map is the drone's slice at 1.5 to 2.3 m; the pumps (1.0 m), the conveyor, its motor, the pallets and the desk are not in it, but the rover's lidar (0.26 m) sees them. The wide particle spread in turns let AMCL take a wrong match. | alpha4 0.2, beam skipping on. If the jumps go on: a rover map with the low objects (a slice of the drone's 3D lidar near the floor). |
| Wheels + IMU as the rover's odometry (step 6, runs 20261207_153237, _154321) | AMCL lost the rover by 7 to 9 m; 3 of 4 assets not checked | The rover turns by skidding: a turn on the spot of 175 deg moved it 3.1 m while the wheels' mean speed was 0.07 m/s. The IMU gives the heading right, but nothing measured the slide. | Lidar odometry (scan_odometry) fused with the wheels and the IMU. To prove on the next run. |
| AMCL alpha4 0.2 (step 6, run 20261207_151635) | In the last turn to the dock the map position lost about 1 m; the rover stopped 1.3 m from the dock | The wheel odometry gave about a quarter of the motion in that turn (cause not proven); with little translation noise from rotation, no particle was where the rover was. | alpha4 0.8, and both speeds in the CSV. To prove on the next run. |
| Bridge `/model/<name>/pose` for the PosePublisher (step 6, run 20261207_150548) | 0 messages | gz-sim's source code names that topic, but the user's Gazebo 10.5 publishes on `/<name>/pose` (`gz topic -i`). The cause of the difference is not known. | The bridge reads `/<name>/pose`, as seen in the real run. |
| Turn round (180 deg) to free the rover (step 6, runs 20261207_143733, _145040) | Next to the panels: "Collision Ahead", the turn and the drive away stopped at once (status 6) | Nav2's spin checks the local costmap (the rover's lidar only); the nearest hits were 0.316 m away on the front left, inside the 0.3 m robot radius plus the turn. | Turn to the most open side the lidar sees; skip the collision check only when nothing is within 0.28 m of the centre. To prove on the next run. |
| Nav2's default tree on "Start occupied" (step 6, run 20261207_114622) | After the close-up of gauge_2 every goal failed in 0.1 s: "GridBasedplugin failed to plan from (23.94, -3.79) ... Start occupied"; 3 assets not checked, not back on the dock | The cell under the rover was an obstacle in the global costmap. Not proven which layer (a lidar mark, or the saved map with AMCL off by some cm). Nav2's WouldAPlannerRecoveryHelp does no recovery for error 205. | The dispatcher clears the costmaps, then turns round and drives 0.5 m away, and tries again. To prove on the next run. |
| Each Nav2 server in its own process (with 4 MiB buffers) | Run 20261207_113929: the rover's bt_navigator: "wait" action server not available after 60 s; bringup aborted; nav2_watch's activation waited again | Not proven why the drone's bt_navigator found its servers at once and the rover's did not. Each process finds the others over UDP, among about 35 processes. | One component container per robot for the servers and the lifecycle manager (nav2_bringup's use_composition). To prove on the next run. |
| The Linux default UDP socket buffers (208 KiB) with Fast DDS on UDP only | Run 20261207_113327: the rover never armed (pilot: "MAVROS's service mavros/set_mode is not there", 2+ min); bt_navigator: follow_path not found in 60 s, two times; the drone's slam_toolbox "Node not found" | Images and point clouds go through the same UDP sockets; full buffers drop packets (`nstat` UdpRcvbufErrors 230 million). Lost discovery packets: processes miss each other for minutes. A longer wait (60 s) did not help. | 4 MiB send and receive buffers in the Fast DDS profile; doctor checks the Linux limits. To prove on the next run. |
| bt_navigator's `wait_for_service_timeout` 10000 ms | Rover bringup aborted twice (runs 20261207_111409, _112914): "follow_path action server not available after waiting for 10.00s" | Discovery between the Nav2 servers is slow while all parts start at once; the controller had been active 12 s. | 60000 ms; nav2_watch stays as the second line. |
| Viewing places with 0.45 m of free floor on the saved map, one retry to the same place (step 6, run 20261207_112007) | The rover stood 2.5 min next to Pump 2: "Failed to make progress" | The place was free on the drone's map, but in Nav2's inflated zone around the pump that the rover's lidar saw. The same place again can fail the same way. | 0.7 m of free floor; up to 3 places at least 1 m apart, tried in turn. |
| The rover's map started on its odometry pose only (`initial_state`), run 20261208_100357 | The rover's map frame 0.52 m off the drone's from the first second; AMCL after the survey 0.67 to 0.82 m off | The odometry crept 0.52 m while the rover waited on its dock: the EKF took the mean of the wheels (0 m/s) and the lidar odometry's noise (0.01 to 0.02 m/s). In SURVEY=0 runs AMCL took this out, so it was not seen. | A zero-velocity update while the wheels stand still, and the odometry set to the dock right before SLAM starts, then checked. To prove on the next run. |
| `survey_cloud`'s TF lookup at the cloud's stamp, at once (run 20261208_100357) | No keyframe in the recording; the shared map had no drone voxels | The cloud is stamped "now"; the TF for that time arrives later. A timeout in the callback does not help: the same executor receives the TF. Nothing was logged. | The cloud waits up to 0.5 s for its TF (a timer); sent and dropped clouds are logged every 30 s. To prove on the next run. |
| Trust the rover's own SLAM map and its last pose (option B as built, run 20261208_152130) | The rover's SLAM jumped 2.2 m in one scan in a rack aisle; false walls in the shared map; the whole dispatch 2.1 m off | Two global maps (the drone's and the rover's) with no check between them; one fit over the whole map hid a small part far off | The drone's map is the reference: check 1 (squares) and check 2 (the start place) |
| Find each drone keyframe's correction by a scan match of its slice against the drone's final map (PRs #46 to #48, run 20261208_110328) | 95 % of the keyframe errors from 1.56 m only to 1.02 m; largest 2.64 m unchanged | It repeated, alone and with a 1 m reach, what SLAM had already done with all its scans; each change (limits, the turn's centre, the start) only moved the limit. | SLAM's own corrections from its pose graph (PR #49). |
| Tune AMCL and the odometry on the drone's 2 m slice (step 6, runs 20261207 to 20261208_091036) | Each run lost the rover or placed assets wrong in a new place | The map lacks what the rover's lidar sees, and SLAM's pose errors go into the asset places. Each fix moved the fault. | Stopped (your decision). docs/PLAN.md: the drone and the rover survey together; a shared map. |
| Step 3 as merged in PR #11 (second real run) | The drone hit an obstacle and tipped over at 12:16:26. PX4: "Attitude failure (roll)", "Imbalanced propeller". Then odometry and SLAM ran away (hundreds of metres), explore_lite found no frontiers (26 %), the dock was "out of bounds", and the recording was never closed (no `metadata.yaml`). | The first cause of the hit is not proven (the logs before it were not kept in `./run logs 80`). Proven: PX4 and SLAM disagreed by 2.44 m and 129 deg, and the pilot went on flying Nav2's commands (only a warning). Nav2's commands are in the SLAM frame, so they were flown in a wrong direction. | The pilot holds when PX4 stops following SLAM, and lands after 10 s. Slower flight. Fewer goal changes. The survey ends even without "landed". |

### Next step

0. Step V1 fix: `git fetch -q origin claude/new-session-fllsjt && git checkout FETCH_HEAD`
   (or `git pull` once it is in main), `./run setup`, then `./run WAREHOUSE=gen1 SURVEY=1` to
   the end. Check: the drone takes off and explores; `grep -h "from the SLAM pose"
   ~/survey_logs/latest/slam_drone.log | tail` has few or no lines in flight; after the run,
   `.venv-px4/bin/python tools/px4speed.py external/PX4-Autopilot 100 400 1 --truth
   ~/survey_logs/latest/drone_truth.csv | tail -8`: "PX4 to SLAM" largest under 0.10 m.
1. Step D (deployment) needs no run in the simulation: check that the simulation still works as
   before with the G3 run below (`git pull`, `./run setup`). The real test waits for H0.
   Step G3, the emergency stop: `git pull`, `./run setup` (it installs nav2_collision_monitor),
   then `./run WAREHOUSE=gen1 SURVEY=1` to the end. While the drone explores, in a second
   terminal: `python3 tools/break_place.py block drone`. When the rover drives to its first
   asset: `python3 tools/break_place.py block rover`. Each prints the smallest gap to the box
   (it must stay above 0.01 m) and the collision monitor's lines ("Robot to approach" or
   "Robot to stop"). The run must still finish, with no "Robot to stop due to invalid source"
   in normal driving: `grep -h "collision_monitor" ~/survey_logs/latest/drive_rover.log
   ~/survey_logs/latest/flight_drone.log | grep -v "Possible reasons" | tail -20`. Then the same in
   gen2 and gen3.
   Before (done): step L, the last check: `git pull`, `./run setup`, `./run WAREHOUSE=gen1 SURVEY=0`. When the
   rover drives to its first asset, in a second terminal: `python3 tools/break_place.py move 0 0
   90` (it prints the time). Within 2 s of that time the log must say "sure -> lost" (or
   unsure), and `mission.log` must say "rover: lost ... the dispatch stops" at the same moment;
   the rover stands still. Done: the normal run and the covered lidar.
   Before (done): step R: `git pull`, `./run setup`, then `./run WAREHOUSE=gen1 SURVEY=1` to the end. The rover
   must stay on its dock while the drone flies. After the landing the rover tab says the
   `shared:` lines, a `start_place:` line and "AMCL on .../shared/rover_map.yaml at x ...", then
   the dispatch runs. Then `./run mapcheck ~/survey_logs/latest/survey/shared/rover_map.yaml`
   (the walls must lie on the true warehouse) and `grep "AMCL error" ~/survey_logs/latest/odom_rover.log | tail -5`.
   Then step L (the rover knows when it is lost).
   Before (done): step P (again, after the aim fix): `git pull`, `./run setup` (it builds the new rover model), then
   `./run WAREHOUSE=gen1 SURVEY=0 ROVER_MAP=~/survey_logs/20261216_154343/survey/shared/rover_map.yaml`
   to the end. Look in the Gazebo window: at each asset the camera turns to it. Then look at
   `~/survey_logs/latest/dispatch/closeups/*.jpg` (the asset must be in the picture; a
   wide-angle picture is round at the edges) and `pan_tilt_deg` in `dispatch.yaml`. If the
   camera does not move: `gz topic -l | grep cmd_pos` (the controllers' topics). If it looks
   up instead of down: the tilt's sign.
   Before (done): steps W, S2 and U: `git pull`, `./run setup` (it builds the new rover model), then
   `./run WAREHOUSE=gen1 SURVEY=0 ROVER_MAP=~/survey_logs/20261216_154343/survey/shared/rover_map.yaml`
   to the end. The rover (its new `dispatch_rover` part) visits the suspicious assets and drives
   back to its dock; the scenario tab shows the dispatch lines and the report as before. Then
   `DRY_RUN=1 ./run real drone` (only the drone's parts, no Gazebo) and `./run real drone`
   (it must stop before it starts and list the missing drivers and the missing PX4 port), and
   `./run real rover` (it must list the 4 missing rover drivers). In the simulation the sim tab
   says "Spawning the rover (ugv_rover_2)"; the scenario tab says "rover: IMU arriving" and
   "rover: wheels arriving". Then step R with L (the rover on the drone's map).
1. Step 5a check, gen1 done (passed). Now `git pull`, `./run setup`, then
   `./run WAREHOUSE=gen2 SURVEY=1` and `./run WAREHOUSE=gen3 SURVEY=1`, each to the end
   ("survey: the survey is done"), then `./run stop`, `./run timing` and
   `./run mapcheck ~/survey_logs/latest/survey/map.yaml`. Once in each flight: `top`, mola-cli at
   most 200 % (2 of 16 threads).
2. Then the order of docs/PLAN.md part 0.6: S (split the robot software from the simulation),
   R with L (the rover on the drone's map), G3 (emergency stop), H0 (the hardware list: your
   decision), N, B, F, then the rest.
3. Checks that can run at any time: a recorded run in gen1 and gen3
   (`./run WAREHOUSE=gen1 SURVEY=1 RECORD_RAW=1`, then `./run stop`, then `./run compare`).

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
| 1 | Skeleton: setup, doctor, warehouse, both robots, sensors, MAVROS links, local CI | done |
| 2 | Drone: SLAM position into PX4, take-off and landing, Nav2 at a fixed height | done |
| 3 | Survey: exploration, recording, map saved, landing | done |
| 4 | Screening: dataset from Gazebo, YOLO training, asset list with map positions | done |
| 5 | Rover: AMCL on the saved map, robot_localization, Nav2 | done (your run 2026-12-07) |
| 6 | Dispatch: OR-Tools visit order, close-ups, HTML report, the whole scenario | built, pull request open |

Done: 5 of 6. Left: 1.

## Architecture

![The system architecture: where each part runs and what flows between them](architecture.svg)

One computer runs everything. `./run` opens tabs: Gazebo and the two PX4 autopilots in the sim
tab, the drone's ROS 2 nodes in the drone tab. The detector runs after the survey as plain Python
tools in `.venv`, never inside a ROS node. Dashed boxes are not built yet.

The magenta loop is what lets the drone fly without GPS: the lidar slice goes into slam_toolbox,
and its pose goes back into PX4's EKF2 as vision position. The pilot sends Nav2's commands only
while PX4 follows that pose.

The picture is `docs/architecture.svg` (hand-drawn SVG: edit its text and boxes directly).
Update it, and the table below, when a step changes what runs where.

| Job | Algorithm | Package | Runs in | Step |
|---|---|---|---|---|
| Simulation | physics, sensors, rendering | Gazebo Jetty (gz-sim 10.5) | sim tab | 1 |
| Autopilot | EKF2 state estimation (vision position + heading, barometer, flow), offboard control | PX4 v1.17.0 SITL | sim tab, one per robot | 1, 2 |
| Bridges | topic conversion; MAVLink | ros_gz_bridge; MAVROS 2.17 | drone and rover tabs | 1 |
| Level lidar slice | 3D points cut at the flying height, tilt removed | pointcloud_to_laserscan + drone_frames | drone tab | 2 |
| Map and position | graph SLAM: scan matching, pose graph, loop closure | slam_toolbox (async) | drone tab | 2 |
| Odometry | 2D extended Kalman filter on PX4's body velocities | robot_localization ekf_node | drone tab | 2 |
| SLAM into PX4 | pose → vision_pose; checks that PX4 follows it | survey_patrol slam_to_px4 (glue) | drone tab | 2 |
| Exploration | frontier exploration | explore_lite (m-explore-ros2, from source) | drone tab | 3 |
| Path planning | A* on the costmap grid | Nav2 Smac Planner 2D | drone tab | 3 |
| Path following | MPPI (model predictive path integral), omni model | Nav2 MPPI controller | drone tab | 2 |
| Recovery | spin, wait (behaviour tree) | Nav2 behavior_server, bt_navigator | drone tab | 2 |
| Safety gate | fly only while PX4 follows SLAM; hold, land after 10 s | survey_patrol drone_pilot (glue) | drone tab | 3 |
| Survey pictures | keyframes: every 1 m or turn, JPEG | survey_patrol survey_camera (glue) | drone tab | 3 |
| Recording | MCAP bag | rosbag2 | drone tab | 3 |
| Map file | occupancy grid to PGM + YAML | Nav2 map_saver | drone tab | 3 |
| Training labels | visible 2D boxes from the renderer | Gazebo bounding-box camera + Label system | ./run dataset (.venv + Gazebo) | 4 |
| Detection | YOLO26 nano, fine-tuned | ultralytics 8.4.228, PyTorch 2.15 (ROCm GPU, CPU failsafe) | ./run train, ./run screen (.venv) | 4 |
| Placing assets | depth quantile in the box, pinhole back-projection, camera pose | screening/assets.py | ./run screen (.venv) | 4 |
| One asset per object | greedy clustering per class, radius by size, 2 views | screening/assets.py | ./run screen (.venv) | 4 |
| Score | one-to-one matching to the truth, precision and recall | screening/assets.py | ./run screen (.venv) | 4 |
| Rover odometry | wheel turn rates to speed; 2D EKF on wheel speed + IMU turn rate | survey_patrol wheel_odometry (glue), robot_localization ekf_node | rover tab | 5 |
| Rover position | AMCL particle filter on the saved map | Nav2 AMCL, map_server | rover tab | 5 |
| AMCL into PX4 | pose → vision_pose; checks that PX4 follows it | survey_patrol slam_to_px4 (glue, as the drone's) | rover tab | 5 |
| Rover driving | Smac 2D planner; MPPI, diff-drive model, forward only | Nav2 | rover tab | 5 |
| Rover pilot | speed and turn rate → PX4 OFFBOARD velocity vector; arming | survey_patrol rover_pilot (glue) | rover tab | 5 |
| Visit order | vehicle routing on path lengths | OR-Tools 9.15 routing, Nav2 ComputePathToPose | station | 6 planned |
| Report | one HTML page | survey_patrol (glue) | station | 6 planned |

## The robots

| Robot | Body | Sensors | Dock |
|---|---|---|---|
| drone | PX4 x500 | OAK-D Lite camera (colour and depth), 32-beam 3D lidar, optical flow, rangefinder | D1 |
| rover | Waveshare UGV Rover (no PX4; Gazebo model `ugv_rover`) | 2D lidar, IMU, camera | D4 |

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
| `docs/` | This file, `DEPENDENCIES.md` (what is installed, from where, and why), `architecture.svg` (the diagram). |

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
| `src/survey_patrol_bringup/` | The world (`make_warehouse.py`, `worlds/`, `maps/`), the models `x500_survey` and `ugv_rover` (made from `hardware.yaml`), the bridge and MAVROS configs, `vehicle_link.launch.py` |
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

**Status.** Done (your real run passed on 2026-12-06).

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
- 2026-12-06: fourth `./run` passed: Gazebo with both robots on their docks, "everything is up:
  7 of 7", `/drone/points` at 10 Hz. The real Gazebo cause: `gz` runs the newest version (ROS's
  10.7.0, not `~/gz_ws`'s 10.5.0). **Step 1 done.**

---

## Step 2: Drone flight without GPS

**What.** The drone knows where it is from its 3D lidar, takes off by itself, flies to a goal
clicked in RViz at a fixed height, and lands when asked. The map grows as it flies.

**Why.** Indoors there is no GPS. The drone must get its position from its own sensors before it
can explore (step 3).

**How.** A chain of standard packages; the project's nodes only connect them.

```
/drone/points (3D lidar, Gazebo)
  -> drone_frames            stamps it now; puts the lidar's height and tilt into TF
  -> pointcloud_to_laserscan a level slice at the flying height        -> /drone/scan
  -> slam_toolbox            the map /drone/map, and drone/map -> drone/odom
PX4's velocity and turn rate (/drone/mavros/local_position/odom)
  -> robot_localization      drone/odom -> drone/base_link (the odometry)
drone/map -> drone/base_link
  -> slam_to_px4             /drone/mavros/vision_pose/pose -> PX4's EKF (external vision)
RViz "2D Goal Pose" (/drone/goal_pose)
  -> Nav2 (MPPI, omni)       /drone/cmd_vel
  -> drone_pilot             /drone/mavros/setpoint_raw/local -> PX4 (OFFBOARD)
```

- **Frames.** `drone/base_link` is level and at the start's height: x, y and heading only
  (robot_localization, `two_d_mode`). The drone's height and tilt go into the lidar's transform
  (`drone/base_link -> drone/lidar3d_link`). So pointcloud_to_laserscan cuts a level slice
  whatever the tilt (lesson 7).
- **The slice** is the band from 0.5 m under to 0.3 m over the flying height. Everything in it
  is a wall or an obstacle for the map and for Nav2.
- **Odometry.** robot_localization fuses only PX4's velocity and turn rate, never PX4's position:
  PX4's position follows the SLAM pose we send it. Fusing it would feed slam_toolbox its own
  answer.
- **PX4 without GPS.** PX4 fuses the SLAM position and heading as external vision
  (`EKF2_EV_CTRL 9`); the height comes from the barometer (`EKF2_HGT_REF 0`). Both were set in
  step 1. `slam_to_px4` says when PX4's own position stays close to the SLAM pose: only then
  does PX4 really use it (lesson 3).
- **Take-off.** When PX4 uses the SLAM position, the pilot streams "hold here at 2 m", switches
  PX4 to OFFBOARD and arms it. PX4 climbs. At the height, the pilot waits for Nav2.
- **Flying.** Nav2 plans on the drone's own map (unknown space allowed, so a goal may be at the
  map's edge) and its MPPI controller sends speeds. The pilot turns them into "this velocity at
  this height" for PX4. Without a command it holds where it is.
- **Landing.** `ros2 service call /drone/land std_srvs/srv/Trigger`: PX4's AUTO.LAND. A second
  take-off: `/drone/takeoff`.
- **Order.** slam_toolbox is activated by `slam_activate.sh`, which keeps asking until it is
  active (lesson 5). Nav2 starts only after the odometry exists (lesson 6). Nav2 has no bond
  (`bond_timeout 0`) and no `/tf` remap (lesson 6).
- **The scenario tab** says the drone's state ("taking off", "flying: click a goal ...") and the
  map's known area ("map 412 m2 known").

**Which.**
- pointcloud_to_laserscan 2.1.1, robot_localization 3.11.0, slam_toolbox 2.10.0, Nav2 1.5.3
  (controller with MPPI `mppi::OmniMotionModel`, planner NavFn, behaviors, bt_navigator,
  lifecycle manager), MAVROS 2.17.0 with two more plugins: `vision_pose` (mavros_extras) and
  `setpoint_raw`.
- Checked in each package's source at that version: topic names, QoS, parameter names, MAVROS's
  ENU to NED conversion, PX4 v1.17.0's handling of mixed position and velocity setpoints.

**Where.**

| Path | Holds |
|---|---|
| `src/survey_patrol/survey_patrol/flight.py` | The logic without ROS: the pilot's states, "does PX4 use the SLAM pose", setpoint masks. |
| `src/survey_patrol/survey_patrol/drone_frames.py` | The lidar's transform and its cloud, stamped now. |
| `src/survey_patrol/survey_patrol/slam_to_px4.py` | The SLAM pose to PX4; `/drone/slam/px4_agrees`. |
| `src/survey_patrol/survey_patrol/drone_pilot.py` | Take-off, Nav2's speeds to PX4, landing; `/drone/pilot/state`. |
| `src/survey_patrol/survey_patrol/readiness.py` | Also the flight and map lines of the scenario tab. |
| `src/survey_patrol_bringup/launch/drone_slam.launch.py` | Part `slam_drone`: frames, slice, robot_localization, slam_toolbox, SLAM pose to PX4. |
| `src/survey_patrol_bringup/launch/drone_flight.launch.py` | Part `flight_drone`: Nav2 and the pilot. |
| `src/survey_patrol_bringup/launch/vehicle_link.launch.py` | MAVROS's frames now start with the robot's id. |
| `src/survey_patrol_bringup/config/` | `slam_drone.yaml`, `ekf_drone.yaml`, `nav2_drone.yaml`, `mavros_pluginlists.yaml` |
| `src/survey_patrol_bringup/scripts/slam_activate.sh` | Switches slam_toolbox on, and keeps trying. |
| `src/survey_patrol_bringup/rviz/survey.rviz` | The map, the slice, Nav2's path, the goal tool. |
| `scripts/drone.sh`, `scripts/session.sh` | The two new parts of the drone tab. |
| `scenario.yaml` | `flight_height_m: 2.0` (1.0 to 4.0; `./run FLIGHT_HEIGHT_M=1.5` for one run). |
| `tests/test_flight.py`, `tests/test_drone_config.py` | 15 new unit tests. |

**Test.**
1. `git pull`
2. `SETUP_STEPS=3 ./run setup` (installs the new ROS packages)
3. `./run doctor` (all green)
4. `./run`
5. Scenario tab: "drone: PX4 flies on the SLAM position", then "drone: taking off", then
   "drone: flying: click a goal ...". In Gazebo the drone climbs to about 2 m and hovers.
6. In a second terminal: `./run view`. RViz shows the map growing, the red lidar slice and the
   drone's frames.
7. Click "2D Goal Pose" in RViz's toolbar, then click and drag on the map a few metres away. A
   blue path appears, and the drone flies there. The scenario tab says "map ... m2 known" as the
   map grows.
8. To land: `./run shell`, then `ros2 service call /drone/land std_srvs/srv/Trigger`.

**Status.** Done. Your real run on 2026-12-06 passed.

Shown by that run:
- PX4 accepts the SLAM pose and its position follows it ("PX4 uses the SLAM position").
- PX4 arms in OFFBOARD without a remote control or a ground station.
- The drone holds 2.00 m; slam_toolbox adds scans and the map grows (5 to 70 m2) as it flies.

Still to watch in step 3 (long flights): slam_toolbox's scan matching over the whole warehouse,
and MPPI's speeds (tuning may be needed).

Log:
- 2026-12-06: started. Read the old project's SLAM, PX4 link and Nav2 code; checked each
  package's source at the released version.
- 2026-12-06: built. `./run ci static tests` passed (64 tests). Pull request #9 merged.
- 2026-12-06: your real run passed: take-off by itself to 2 m, a clicked goal flown to, the
  map grew from 5 to 70 m2.

---

## Step 3: Survey

**What.** Once the drone flies, it explores the whole warehouse by itself. While it flies it
records a colour and a depth picture each metre, with where the camera was. When nothing is left
to explore, the map is saved, the drone flies back to its dock and lands.

**Why.** Nobody has a map of the building. The survey makes the map (the rover uses it in step 5)
and the pictures (the screening uses them in step 4).

**How.** Standard packages again; the project's nodes only connect them.

```
the pilot says "flying" (step 2)
  -> scripts/drone.sh survey starts launch/drone_survey.launch.py:
explore_lite (explore_node)  reads Nav2's global costmap, picks the nearest edge between known and
                             unknown space (a "frontier"), sends it to Nav2 (navigate_to_pose);
                             again and again, until no frontier is left: "exploration_complete"
survey_camera                each metre flown (or 30 degrees turned): one colour picture (JPEG),
                             one depth picture, the camera's pose in the map, the two cameras'
                             intrinsics: /drone/survey/...
rosbag2 (ros2 bag record)    records /drone/survey/... into <run folder>/survey/bag (MCAP)
survey_mission               the order: exploring -> fly to the dock (Nav2) -> land (the
                             pilot) -> SLAM takes no more scans -> save the map (Nav2
                             map_saver) -> done (since PR #49). It tells the story:
                             /drone/survey/events -> the scenario tab ("survey: 40% of the floor
                             mapped", ...). When it is done the launch file stops, and rosbag2
                             closes the recording.
```

- **When it starts.** The `survey_drone` part waits until the pilot's state is "flying" (it asks
  for the latched value: the pilot says its state only when it changes). explore_lite starts to
  explore at once when it starts, so it must not start on the ground.
- **What explore_lite reads.** Nav2's global costmap (`/drone/global_costmap/costmap`), as its
  documentation suggests. Its `track_unknown_space` is on (step 2), so unknown space stays
  unknown. A frontier Nav2 cannot reach is given up after 30 s without progress.
- **The pictures.** The colour camera gives 1920 x 1080 pictures 24 times a second (6 MB each):
  far too much to record. `survey_camera` takes one pair each metre flown or 30 degrees turned.
  It subscribes to the cameras only for that moment, so the bridge converts the big pictures only
  then. A colour and a depth picture form a pair when their Gazebo stamps are at most 0.1 s apart.
  Colour is stored as JPEG (quality 90, about 0.3 MB); depth as it came (32-bit float metres,
  640 x 480, 1.2 MB).
- **Where the camera was.** The SLAM pose (x, y, heading) plus PX4's height and tilt, plus where
  the camera sits on the drone (from the model). The camera looks along the pose's x axis.
- **The intrinsics** are the ideal pinhole Gazebo renders, from the model: colour 1920 x 1080,
  1.204 rad wide; depth 640 x 480, 1.274 rad wide (PX4-gazebo-models at PX4 v1.17.0's commit).
  Both cameras sit at the same place on the drone.
- **The dock** is (0, 0) in the drone's map: slam_toolbox's map starts where the drone starts.
- **"% of the floor".** The known area divided by the floor area inside the outer walls
  (40 x 30 m, from `worlds/warehouse.yaml`). It is only for the story line; it never reaches
  100 %: shelves, walls and places the drone cannot reach stay unknown.
- **Time limit.** `survey_timeout_min` (30): then exploration stops, and the map is saved anyway.
- **If PX4 takes over or the drone lands early,** the map is saved and the survey stops.
- **Without the survey:** `./run SURVEY=0` flies only to goals clicked in RViz, as in step 2.

**Which.**
- explore_lite: m-explore-ros2 commit `326cf8a` (built from source, step 1). Its parameters,
  topics (`explore/status`, `explore/resume`, `explore/frontiers`) and action name
  (`navigate_to_pose`) checked in its source at that commit.
- Nav2 1.5.3 `map_saver_server` (service `map_saver/save_map`, `nav2_msgs/srv/SaveMap`), with its
  own lifecycle manager (`bond_timeout 0`).
- rosbag2 0.33.4 (`ros2 bag record -o ... -s mcap --topics ...`), MCAP storage.
- ros2cli 0.40.10 (`ros2 topic echo --qos-durability transient_local`, for the wait).
- OpenCV and NumPy from apt (python3-opencv, python3-numpy) for the JPEG.

**Where.**

| Path | Holds |
|---|---|
| `src/survey_patrol/survey_patrol/survey.py` | The logic without ROS: the mission's order, when a picture is due, the camera's pose, the intrinsics. |
| `src/survey_patrol/survey_patrol/survey_mission.py` | The mission sequencer: explore_lite's status, map_saver, Nav2 to the dock, landing; `/drone/survey/events`. |
| `src/survey_patrol/survey_patrol/survey_camera.py` | The survey pictures and the camera's pose: `/drone/survey/...`. |
| `src/survey_patrol/survey_patrol/readiness.py` | Also the survey's lines in the scenario tab. |
| `src/survey_patrol_bringup/launch/drone_survey.launch.py` | Part `survey_drone`: explore_lite, map_saver, survey_camera, rosbag2, survey_mission. |
| `src/survey_patrol_bringup/rviz/survey.rviz` | Also explore_lite's frontiers and the last picture's camera pose. |
| `scripts/drone.sh`, `scripts/session.sh` | The new part, and its wait until the drone flies. |
| `scenario.yaml` | `survey: true`, `survey_timeout_min: 30` (`./run SURVEY=0` for one run without it). |
| `~/survey_logs/<date_time>/survey/` | What a survey leaves: `map.yaml` + `map.pgm`, and `bag/` (the recording). |
| `tests/test_survey.py` | 13 new unit tests (plus 2 in `test_commands.py` and `test_settings.py`). |

**Test.**
1. `git pull`
2. `SETUP_STEPS=3 ./run setup` (installs nav2_map_server and rosbag2's MCAP storage)
3. `./run doctor` (all green)
4. `./run`
5. Scenario tab: "drone: taking off", "drone: flying", then "survey: started: exploring by
   itself", then "survey: 10% of the floor mapped", "20% ...", as the drone flies by itself.
6. In a second terminal: `./run view`. RViz shows the map growing, explore_lite's frontiers
   (the edges still to explore) and a yellow arrow where the last picture was taken.
7. At the end the scenario tab says: "exploration done", "flying back to the dock", "over the
   dock: landing", "landed on the dock", "the drone's SLAM takes no more scans", "map saved:
   ...", "the survey is done (N pictures recorded)" (this order since PR #49). This can take 10
   to 30 minutes.
8. Then: `./run shell`, `ros2 bag info ~/survey_logs/latest/survey/bag`: about one picture per
   metre flown, on each of the `/drone/survey/...` topics.
9. Send `./run logs 80` and a screenshot of RViz.

The step passes when the drone maps the whole warehouse by itself.

**Status.** Done. Your fourth real run on 2026-12-06 passed.

Not verified yet (only a real run shows them):
- that explore_lite reaches most of the warehouse at 2 m, and how long it takes;
- that explore_lite's frontiers on Nav2's global costmap work with the drone's map (unknown space
  must stay unknown in the costmap);
- that the lazy camera subscriptions give a colour and depth pair within 0.1 s, and how many
  pictures are skipped;
- that Nav2 brings the drone back over the dock closely enough (0.25 m) to land on it;
- that the explore_lite commit builds and runs on Lyrical (the step-2 build suggests it builds).

Log:
- 2026-12-06: started. Read explore_lite's source at the pinned commit, Nav2 1.5.3's map_saver,
  rosbag2 0.33.4's `ros2 bag record`, ros2cli 0.40.10's QoS options and PX4's OakD-Lite model.
- 2026-12-06: built. `./run ci static tests` passed (78 tests). Pull request opened.
- 2026-12-06: merged (PR #11).
- 2026-12-06: first real run: explore worked (50 % in 3.5 min, 56 pictures, recording made).
- 2026-12-06: second real run FAILED. The drone flew around (3.5, 2..5) in the map for about a
  minute, turning often. At 12:16:26 PX4 and SLAM disagreed by 2.44 m and 129 deg, the height
  fell to 1.59 m, and PX4 reported "Attitude failure (roll)" and "Imbalanced propeller": it hit
  something and tipped over. After that, robot_localization's odometry (PX4's velocities) and
  slam_toolbox ran away to hundreds of metres. explore_lite then found no frontiers ("26 %"),
  Nav2 found the dock "out of bounds", and the drone landed where it was. PX4 never disarmed,
  so the survey never ended and the recording has no `metadata.yaml`
  (`ros2 bag reindex` can rebuild it). The pilot had gone on flying Nav2's commands although
  PX4 no longer followed the SLAM pose.
- 2026-12-06: fix (pull request): the pilot holds when PX4 stops following the SLAM pose and lands
  after 10 s; Nav2 slower (vx 0.5, vy 0.3, wz 0.6 instead of 0.8, 0.5, 1.0); explore_lite
  planner_frequency 0.15 (its sample's) instead of 0.5; the survey ends 90 s after "land" without
  "landed". 80 tests pass. Not proven: what made PX4 and SLAM disagree first. The next run's
  logs around the first "does not follow" warning should show it.
- 2026-12-06: merged (PR #12). Third real run: no crash. The pilot held when PX4's heading went
  27 deg from the SLAM heading (position 0.06 m apart), during Nav2's spin recovery, and landed
  after 10 s; the survey saved the map and closed the recording (26 pictures, `ros2 bag info`
  fine). Map at 20 % only: NavFn failed toward the goals for 3 minutes, so the drone stood near
  (5, 0.2) and the recoveries spun it.
- 2026-12-06: fix 2 (pull request): Smac 2D planner (nav2_smac_planner 1.5.3, released for
  Lyrical: rosdistro lyrical/distribution.yaml); spin recovery 0.4 rad/s at most; the "differ"
  warning names both poses. Not proven: that Smac 2D plans where NavFn failed; why PX4's
  heading left the SLAM heading by 27 deg.
- 2026-12-06: merged (PR #13, #14). Fourth real run PASSED: 1032 m2, 86 % of the floor, in
  9 minutes; no "Failed to create plan"; PX4 and SLAM agreed all the time; map saved; back on
  the dock (Nav2: "Goal succeeded"), landed, disarmed; 211 pictures; the recording closed.
  Step 3 done: 3 of 6, 3 left.
- 2026-12-06: survey_camera no longer prints a traceback when the survey's launch ends it (rclpy
  fails in spin() once SIGINT shut its context down: the normal end). Still seen, harmless:
  rosbag2 needs SIGTERM after 5 s, then closes the recording cleanly.

---

## Step 4: Screening

**What.** A YOLO detector finds the assets in the survey's pictures. Each asset gets a position on
the map. The fault table marks the suspects. Precision and recall are printed.

**Why.** The station must know which assets exist and where they are, to choose which ones the
rover visits.

**How.**
- `./run dataset`: Gazebo runs a copy of the warehouse (`worlds/warehouse_dataset.sdf`) where
  each asset is its own model with its class as a label, plus a free camera with the survey
  camera's field of view (1.204 rad). The tool moves the camera to 1000 seeded places (most look
  at an asset from 1.5 to 9 m, at 0.8 to 3.5 m height; places inside solids are skipped).
  Gazebo's bounding-box camera saves each picture with the visible box of each asset. The tool
  turns them into YOLO labels (85 % training, 15 % validation) and writes preview pictures.
- `./run train`: ultralytics trains YOLO26 nano (from the COCO weights in `weights/`) on them,
  30 epochs, input 640 px. The best model becomes `data/detector.pt`.
- `./run screen`: reads the survey's recording with rosbag2_py. For each picture: YOLO's boxes;
  the depth picture (same place, other size and field of view) gives the distance (the near
  30 % of samples in the middle of the box); the camera's pose puts the point on the map.
  Views of one asset are merged (same class, within 0.7 m, more for a large object); an asset
  needs 2 views. The map position becomes a warehouse position through the drone's dock. The
  fault table (`scenario.yaml`) marks the suspect assets. Last, the list is scored against the
  true assets (`maps/warehouse_assets.yaml`): a found asset counts when it has the right class
  and is within 1 m of the true asset's box.
- The truth is used only for the dataset's labels and aim, and for the score.

How to run and debug it: [TRAINING.md](TRAINING.md).

**Which.** ultralytics 8.4.228 (AGPL-3.0), PyTorch 2.15.0 (CPU build) or 2.14.1 (ROCm build), Gazebo's bounding-box camera
and Label system, rosbag2_py, OpenCV (system). All in `.venv`, never in a ROS node.

**Where.**
- `screening/assets.py`: picture point to map, depth, merging, names, faults, score (pure).
- `screening/dataset.py`, `screening/train.py`, `screening/screen.py`, `screening/common.py`.
- `src/survey_patrol_bringup/scripts/make_warehouse.py` -> `worlds/warehouse_dataset.sdf`.
- `requirements.txt`, `requirements-dev.txt`, `requirements-exclude.txt`, `weights.lock`.
- `scripts/setup.sh` (uv, step 5), `scripts/doctor.sh`, `scripts/weights.py`, `run`.
- `tests/test_screening.py`.
- Output: `data/` (git-ignored), and in the run folder `survey/assets.yaml`, `survey/assets/`
  (the best picture of each asset), `survey/screening.txt` (the score).

**Test.** In this order:

1. `git pull`, then `SETUP_STEPS="5 6 7" ./run setup`: uv, the libraries (with your AMD GPU: the
   ROCm build of PyTorch, several GB; without a GPU build: the CPU build, about 300 MB), the
   weights. Then `./run doctor`: all green, and the line that says which device training uses.
2. `./run dataset`: about 10 minutes. It ends with the boxes per class. Look at
   `data/dataset/preview/`: each asset must have one green box with its class name.
3. `./run train`: its first line says the device. On the GPU, minutes; on the CPU (the failsafe)
   slow: measured here 3 s per batch of 16 at 640 px on 4 cores, about 1 to 1.5 hours for 30
   epochs. It ends with precision, recall and mAP50 on the validation pictures.
4. `./run screen`: on the last survey (`~/survey_logs/latest`; another run: `./run screen
   ~/survey_logs/<run>`). It prints the asset list and the score.
5. Passed when precision and recall are both at least 0.8 ("PASS" at the end).

**Status.** Done (PRs #16 to #21; your real run passed on 2026-12-07).
- 2026-12-07: PASSED. `./run screen` on the step-3 survey: 22 found, 18 real; precision 0.82,
  recall 1.00; all 4 faults matched. Step 4 done: 4 of 6, 2 left.
- 2026-12-06: built. Waiting for your real run.
- 2026-12-07: first real run: setup and doctor green; `./run dataset` saved no picture. Fix 1
  (PR #17): the tool subscribes to the camera so Gazebo renders it.
- 2026-12-07: second run: 310 pictures, then a lost reply of Gazebo's set_pose stopped it. Fix 2
  (PR #18): a lost reply is not a failure; a stalled Gazebo is started again.
- 2026-12-07: `./run train` ran on the CPU: PyTorch `2.15.0+cpu` on a PC with an AMD GPU. Fix 3
  (PR #19): setup and doctor warn; install the ROCm build by name.
- 2026-12-07: the ROCm index has no torch 2.15.0 for Python 3.14. Fix 4 (PR #20): a ROCm build
  pins torch 2.14.1 and torchvision 0.29.1 (`requirements-rocm.txt`). Then: GPU usable; training
  on the RX 9060 XT: precision 0.99, recall 0.94, mAP50 0.96 (validation).
- 2026-12-07: `./run screen` stopped writing `assets.yaml` (np.float64). Fix 5 (pull request
  open): plain Python numbers.
- 2026-12-06: your AMD GPU (ROCm): setup's PyTorch build is `auto` (uv finds the GPU through
  ROCm), with the CPU build as failsafe. `./run train` and `./run screen` test the GPU and use
  it, else the CPU; training that fails on the GPU starts again on the CPU. Doctor says which.

---

## Step 5: Rover on the saved map

**What.** The rover finds its position on the map the drone saved, and drives to a goal clicked
in RViz.

**Why.** The rover must reach the suspect assets on the map that the drone made (step 6).

**How.**
- The map: `scenario.yaml` `rover_map: latest` takes the map of the newest finished survey
  (`~/survey_logs/<run>/survey/map.yaml`), or the path of a map.yaml. map_server publishes it
  as `/rover/map`. With no saved map, the rover's parts stop and say so.
- The start: the map's origin is where the drone started mapping (dock D1). The rover's dock
  (D4) in that frame is x 0, y 12, heading 0 (`scripts/settings.py rover_start`). AMCL starts
  there.
- Odometry: `wheel_odometry` turns the four wheels' turn rates (`/rover/joint_states`, what
  wheel encoders give) into a forward speed. robot_localization's EKF fuses it with the IMU's
  turn rate (PX4's IMU through MAVROS): `rover/odom -> rover/base_link`.
- Position: `rover_scan` re-stamps the 2D lidar's scans with the computer's clock and the frame
  `rover/lidar_link` (Gazebo names the frame itself and uses simulation time). AMCL matches the
  scans to the map: `rover/map -> rover/odom`.
- PX4: `slam_to_px4` (the drone's node) sends the map position to PX4 as vision position, as for
  the drone, and says when PX4 follows it.
- Driving: Nav2 (Smac 2D planner, MPPI with the diff-drive model) plans on the saved map plus the
  lidar, and gives a speed and a turn rate. `rover_pilot` sends them to PX4 in OFFBOARD:
  - PX4 v1.17's rover takes a velocity vector as "speed, and the heading to turn to". Its yaw
    controller turns at RO_YAW_P (5) times the heading error. So the pilot sends the speed toward
    "heading + turn rate / 5" (at most 15 degrees off), and PX4 then turns at the asked rate.
  - It drives forward only (Nav2 `vx_min 0`). To stand still it sends 1 mm/s toward the heading to
    keep (a zero vector would mean "turn to north").
  - It arms in OFFBOARD only when PX4 follows the map position, sends nothing when someone picks
    another mode, and arms again when PX4 disarms by itself.
- The scenario tab says `rover: ...` (waiting, engaging, ready, driving).

**Which.** Nav2 1.5.3 (AMCL, map_server, Smac 2D, MPPI, lifecycle manager), robot_localization
3.11.0, MAVROS 2.17, PX4 v1.17.0 rover_differential.

**Where.**
- `src/survey_patrol/survey_patrol/drive.py`: wheel odometry arithmetic and the Driver (pure).
- `src/survey_patrol/survey_patrol/`: `rover_pilot.py`, `wheel_odometry.py`, `rover_scan.py`;
  `readiness.py` (the `rover:` line); `setup.py` (the new nodes).
- `src/survey_patrol_bringup/launch/rover_localization.launch.py` (part `loc_rover`),
  `rover_drive.launch.py` (part `drive_rover`).
- `src/survey_patrol_bringup/config/ekf_rover.yaml`, `nav2_rover.yaml` (Nav2 + AMCL +
  map_server); `rviz/rover.rviz`; `package.xml` (nav2_amcl, tf2_ros).
- `scripts/rover.sh`, `scripts/session.sh` (the rover tab), `scripts/settings.py` (`rover_map`,
  `rover_start`), `scripts/view.sh` and `run` (`./run view rover`), `scripts/log_view.py`,
  `scenario.yaml`.
- `tests/test_drive.py`, `tests/test_rover_config.py`.

**Test.** In this order:

1. Merge the pull request. Then `git pull` and `SETUP_STEPS=3 ./run setup` (rosdep installs
   nav2_amcl).
2. `./run SURVEY=0`: the drone only takes off and hovers; the rover uses the newest saved map.
   The rover tab shows the map's path and the start (x 0, y 12).
3. Wait for the scenario tab's `rover: ready: armed in OFFBOARD, waiting for goals`.
4. `./run view rover`: RViz shows the saved map, the rover's lidar on the walls, and the rover's
   arrow on dock D4. If the lidar points do not lie on the walls, click "2D Pose Estimate" on the
   rover's true place.
5. Click "2D Goal Pose" on free floor a few metres away. Nav2 draws a path; the rover drives along
   it and stops at the goal. The scenario tab says `rover: driving`, then `rover: stopped`.
6. Passed when the rover reaches a clicked goal.

**Status.** Done: your run 20261207_105910 passed (PRs #24, #25, and a follow-up).
- 2026-12-07: third real run (run 20261207_105910): passed. AMCL started at D4 (map 0, 12),
  PX4 followed it, the pilot armed in OFFBOARD. Goals clicked in RViz were driven to; the last
  one: "Reached the goal!", "Goal succeeded" at map (6.8, -0.1). `tf2_monitor` showed
  `rover/map -> rover/odom` arriving. Seen and fixed in the follow-up:
  - The rover stopped twice for 2 to 7 s while it drove: "PX4's position no longer follows the
    map position (AMCL): standing still". In a turn, PX4's heading was 12 deg from AMCL's
    (PX4 -86 deg, AMCL -74 deg; 0.10 m apart), and the check allowed 10 deg. Fixed: once PX4
    follows, the check allows 0.6 m and 30 deg (`keep_distance_m`, `keep_yaw_deg`). The first
    agreement still needs 0.3 m and 10 deg for 2 s. A test uses the run's numbers.
  - `ros2 node list` showed `/rover/lifecycle_manager_navigation` twice. Not proven what the
    second one was: probably a node of the earlier run. `./run stop` looked for our programs by
    path, and Nav2's and AMCL's paths are not ours. Fixed: it also stops every node whose
    namespace is /drone or /rover. The second run's failure (the planner never saw
    `rover/map`, the drone's bt_navigator found no "wait" server) may have the same cause:
    the old nodes answered under the same names. Not proven.
  - Not defects: "NavigatorMutex: Major error! Navigation requested while another navigation
    task is in progress" comes when a new goal is clicked before the old one is reached; Nav2
    then drives to the new goal. One `ros2` command asked for `localization/scan` as Reliable;
    the relay sends Best Effort, so that command got nothing (RViz asks for Best Effort).
- 2026-12-07: second real run (run 20261207_105112): the rover's planner_server stopped after
  60 s: "Invalid frame ID "rover/map" ... frame does not exist"; then bt_navigator rejected
  goals. Your checks afterwards showed AMCL sends the frame, the scans arrive at 30 Hz and the
  EKF's time is right. See the third run.
- 2026-12-07: first real run: AMCL started at the dock, PX4 followed the map position, the pilot
  armed in OFFBOARD ("rover: ready"). But Nav2's controller_server stopped while configuring:
  "Failed to load motion model plugin 'DiffDrive': No 'plugin' param". Nav2 1.5.3 needs
  `FollowPath.DiffDrive.plugin` (as the drone's `omni.plugin`). So no goal was driven. Fixed:
  `plugin: mppi::DiffDriveMotionModel`; a test checks it.
- 2026-12-07: built. Tested here: the Driver, wheel odometry, configs, settings, the rover view
  (132 unit tests, lint, shellcheck). Not tested here (no ROS, Gazebo or PX4): all of the real
  run. Open points, to be seen in your run:
  - The wheel joints' signs (left about +y, right about -y) are read from the r1_rover model, not
    seen in a run. If they are wrong, the EKF's speed has the wrong sign: the rover's arrow moves
    backwards in RViz.
  - PX4's OFFBOARD behaviour of the rover was read from PX4's code (DifferentialOffboardMode),
    not seen in a run.
  - The map is a slice at 2 m (the drone's height); the rover's lidar is at 0.3 m. Walls and
    racks are in both; low objects (machines, pallets) are only in the lidar. AMCL may match
    less well near them.
  - PX4 may disarm a rover that stands still; the pilot arms it again.

---

## Step 6: Dispatch and report

**What.** The rover visits the suspect assets in the shortest order and takes close-ups. One HTML
report shows the result. `./run` does the whole scenario without help.

**Why.** This is the end of the scenario: a check of each suspect, and a report a person can read.

**How.** The `mission` part of the scenario tab (`scripts/mission.sh`) runs after the survey:
1. It waits for this run's survey: the map is saved and the recording is closed. (With
   `SURVEY=0` it uses the survey of the rover's map, `rover_map`, at once.)
2. Screening: `python -m screening.screen` (step 4) on the survey's pictures gives the asset list
   (`<run>/survey/assets.yaml`). The fault table marks the suspects. Its whole output goes to
   `<run>/screening.log`; the tab shows "screening: found N assets, K suspicious: ...".
3. Meanwhile the rover's parts also wait for this run's map, then start AMCL and Nav2 on it.
4. Dispatch: the `dispatcher` node (`survey_patrol/dispatcher.py`, in /rover):
   - For each suspect, places to see it from: free floor of the saved map with 0.7 m of free
     floor around it, 1.2 to 2.5 m from the asset, nothing between, facing it
     (`survey_patrol/dispatch.py` `view_poses`). Up to 3 that Nav2's planner can reach from the
     dock (`ComputePathToPose`), each at least 1 m from the others (`distinct`): the first is
     planned with, the others are tried in turn when Nav2 cannot get the rover to it.
   - Nav2's path lengths between the dock and all these places, then Google OR-Tools' routing
     solver gives the shortest round trip (the rover drives at one speed, so it is also the
     quickest).
   - The visits, one `NavigateToPose` each (at most 300 s; then the next place). At each place the rover stands still
     1.5 s and keeps one camera picture: the close-up (`<run>/dispatch/closeups/<id>.jpg`). The
     result (confirmed / cleared) comes from the fault table. Then back to the dock.
   - `<run>/dispatch/dispatch.yaml`: the order, each stop, its result, the paths.
5. Report: `python -m screening.report` writes `<run>/report.html`: the numbers, each suspect
   with the drone's picture and the rover's close-up and the result, the map with all assets and
   the rover's route, every asset with its picture and position, the detector's score. Every
   picture is inside the one file. `./run report [RUN]` writes it again.

The scenario tab tells the story, one line per event ("rover: at motor_1, close-up taken:
confirmed (suspected: hot spot on the housing)").

Settings: `dispatch: true` in scenario.yaml. `./run DISPATCH=0` is step 5 (goals clicked in
RViz). `./run SURVEY=0` dispatches at once on the newest saved survey: a quick test without a new
survey.

Also in this step (from your run 20261207_110634):
- `./run` refuses to start while ROS nodes of an earlier run are alive in /drone or /rover.
  Your `ps` showed nodes of earlier runs (a second rover Nav2) and of ROS2-Gazebo-Simulation:
  `slam_bridge_node` in /drone and two `ground_navigator_node` in /rover. `slam_bridge_node`
  publishes `/drone/mavros/vision_pose/pose`, `/drone/slam/px4_agrees` and `/tf`: a second pose
  for the drone's PX4. This may be the cause of the drone's 1.56 m landing offset. Not proven.
- The drone's Nav2 starts only once `/drone/map` exists. In that run slam_toolbox took 90 s to
  switch on; the global costmap gave up waiting for `drone/map`, and the lifecycle manager
  aborted all of the drone's Nav2.

**Which.** OR-Tools 9.15.6755 (`pywrapcp` routing, guided local search, 2 s), Nav2
`ComputePathToPose` and `NavigateToPose` (nav2_msgs), OpenCV (the close-up and the map picture).

**Where.** `scripts/mission.sh`, `src/survey_patrol/survey_patrol/dispatch.py` (the logic, no
ROS), `src/survey_patrol/survey_patrol/dispatcher.py` (the node), `screening/report.py`,
`scripts/session.sh`, `scripts/rover.sh`, `scripts/drone.sh`, `scripts/settings.py`,
`scenario.yaml` (`dispatch`), `tests/test_dispatch.py`.

**Test.** `./run` does the whole scenario unattended:
1. `./run stop`
2. `ps -eo pid,args | grep -E '__ns:=/(drone|rover)'`: only the grep line.
3. `./run`
4. The scenario tab: the survey (about 10 minutes), then "screening: found N assets, K
   suspicious", the visit order, one "rover: at ..., close-up taken: ..." line per suspect, "rover:
   back on its dock", "report: ...".
5. Open `~/survey_logs/latest/report.html` in a web browser.

A quicker test of the dispatch alone, on the newest saved survey: `./run SURVEY=0`.

**Status.** Merged (PR #27), first real run failed; fix in a follow-up pull request.
- 2026-12-07: first real run (`./run SURVEY=0`, run 20261207_111409, the map of 20261207_102521):
  the screening found 24 assets, 4 suspicious (9 s on the GPU); OR-Tools gave the order
  gauge_2 -> pump_1 -> motor_1 -> panel_2 -> dock, 109 m. Then every goal was rejected within
  1 s: "could not reach ...", 4 not checked. The broken link: the rover's Nav2 bringup. Its
  bt_navigator waited 10 s for `compute_path_to_pose` and did not find it ("action server not
  available after waiting for 10.00s"); the lifecycle manager then aborted the bringup, and
  bt_navigator answered every goal with "Action server is inactive. Rejecting the goal". The
  planner was up (it answered the dispatcher's path questions), so the bt_navigator's late
  discovery on a busy computer is the probable cause (the screening ran on the GPU at the same
  time); not proven. Fixed:
  - `nav2_watch` (both robots' Nav2 launches): when Nav2 is not active 90 s after its start, it
    moves each server that is not active on through its standard lifecycle services
    (configure, activate), at most 3 times. Nav2's own RESET cannot do this: it stops at the
    first server that is not active (`reset()` is not hard, nav2_lifecycle_manager).
  - The dispatcher starts only when `nav2_watch` says every server is active (`nav2/active`),
    and waits 5 s before its one retry.
  - Seen, not changed: on this older recording the screening had precision 0.75 (6 duplicates:
    two pumps, a gauge, a valve, a compressor and an extinguisher seen twice). The fault "oil
    under the seal" went to pump_1, a duplicate 0.6 m from the true pump 2; the rover still
    drives to the right place. The step-4 merge radius may need to grow for long assets.
- 2026-12-07: second real run (`./run SURVEY=0`, run 20261207_112007, the same map): Nav2 came
  up by itself ("Nav2 is active"; nav2_watch had nothing to do). The dispatch planned
  gauge_2 -> pump_1 -> motor_1 -> panel_2 -> dock, 109 m, about 5 min. gauge_2: reached in 80 s,
  close-up taken, confirmed. pump_1: the rover stood still 0.6 m south of Pump 2 (map (29.1, 10.4),
  warehouse (32.1, 20.4)) for 2.5 min: "Path validation failed", then "Failed to make progress"
  every 10 s and a spin; at 11:24:35 the goal failed. The retry to the same place succeeded at
  11:25:18 (cleared). Why: the viewing place had 0.45 m of free floor on the saved map, but Nav2
  keeps the rover 0.3 m (its radius) plus an inflated zone off the pump that its own lidar sees;
  so the end of the path was in high cost. Fixed: 0.7 m of free floor, and other places to try.
  Also seen: the scenario tab printed "ready ..." and "driving" every second while Nav2's
  controller stopped and started (fixed: 3 s hold). And AMCL jumped 1.75 m once (11:22:40): the
  pilot stood still 3 s until PX4 followed again, as designed.
- 2026-12-07: third real run (`./run SURVEY=0`, run 20261207_114622, the same map, with PRs #31
  and #32): proven: the rover armed in 1.2 s (4 MiB buffers) and Nav2 was active at once (one
  container). The dispatch planned the same order (109 m). gauge_2: reached in 82 s, close-up
  taken, confirmed. Then at map (23.94, -3.79) the planner answered "Start occupied" for every
  goal: pump_1, motor_1, panel_2 (3 places each, 2 s apart) and the dock all failed in 18 s.
  Report written: 1 confirmed, 3 not checked. Fixed: the dispatcher frees the rover (clear,
  then turn round and drive 0.5 m away). The drone's slam_toolbox needed 70 s to become active
  ("Node not found" twice), then flew; not needed for the dispatch.
- 2026-12-07: fourth real run (`./run SURVEY=0`, run 20261207_142359, the same map, with PR #33):
  proven: "Start occupied" no longer stops the dispatch. After gauge_2 (confirmed, 83 s) the
  rover stood in a cost-253 cell; the clear did not help (the cost came back in 1 s), the turn
  and the 0.5 m drive did, and it drove on. pump_1: the first place gave an empty plan, the
  second place worked: cleared. Then the map position (AMCL) jumped by 4 to 9 m five times
  between 14:27:20 and 14:32:08 (slam_to_px4's "PX4's position is ... from the SLAM pose"
  lines); each time PX4 took the new position after some seconds. motor_1 and panel_2: 3 places
  each failed ("Start occupied" or empty plans); the drive home failed. Report: 1 confirmed,
  1 cleared, 2 not checked, in 8 min. Next: truth_check measures the AMCL error in the next run.
- 2026-12-07: fifth and sixth real runs (`./run SURVEY=0`, runs 20261207_143733 and _145040,
  with PRs #34, #35). Results: 2 confirmed, 1 cleared, 1 not checked; then 1 confirmed,
  0 cleared, 3 not checked. truth_check compared nothing: 1348 messages arrived on
  /rover/truth/poses, but no entity in them had a name (Gazebo's `dynamic_pose/info` sends
  entity ids only). In both runs the rover stood close to the electrical panels and the turn of
  180 deg stopped at once: "Collision Ahead" (status 6). The lidar's nearest hits were 0.316 m
  away at 26 to 36 deg (front left). Fixed in a follow-up: the true pose comes from Gazebo's
  PosePublisher on the rover's model (`/model/r1_rover_survey_2/pose`), and the dispatcher
  turns to the most open side that the lidar sees, then drives up to 0.5 m.
- 2026-12-07: seventh real run (`./run SURVEY=0`, run 20261207_150548, with PR #36): 1 confirmed,
  1 cleared, 2 not checked, in 4 min. motor_1 and panel_2: every place gave an empty plan. On the
  way home Nav2 put the rover at map (19.02, 10.88), 8 s later at (21.37, 6.76), 4.7 m apart,
  each time in an obstacle (cost 253). The lidar's nearest hit was 3.76 m: the rover stood on
  open floor. After the run Gazebo had the rover at map (32.77, 11.98); Nav2's last start was
  (21.26, 7.01): about 12.6 m apart, if the rover did not move after it. So the map position
  (AMCL) is wrong, not the costmap. The turn to the open side (-110 deg) did not finish in 20 s
  ("Exceeded time allowance"); a turn of 90 deg earlier took 8 s. Not known why yet.
  truth_check got nothing: the bridge read the wrong Gazebo topic (fixed in a follow-up).
- 2026-12-07: eighth real run (`./run SURVEY=0`, run 20261207_151635, with PR #37): the best so
  far. 1 confirmed (gauge_2), 2 cleared (pump_1, panel_2 at its second place), 1 not checked
  (motor_1: "Controller patience exceeded" at 3 places), back home, in 7 min. truth_check worked
  (1017 comparisons). The map position started exact (0.00 m on the dock) and stayed 0.3 to
  0.8 m from Gazebo's pose (mean AMCL - true: x +0.14 m, y -0.30 m; worst 1.29 m): no jumps
  of metres in this run. At the end the rover turned to the dock and its map position lost
  about 1 m: it stopped at map (0.67, 13.23), 1.3 m from the dock (0, 12), and Nav2 said
  "back on its dock".
- 2026-12-07: ninth and tenth real runs (`./run SURVEY=0`, runs 20261207_153237 and _154321, with
  PR #38). Results: 1 confirmed, 0 cleared, 3 not checked; then 1 confirmed, 1 cleared,
  2 not checked; neither got home. truth_check: AMCL 7 to 9 m and 80 to 90 deg off. In run
  154321 the error began at 15:45:05, before gauge_2: the rover turned 98 deg in 12 s and moved
  2.2 m, the wheels gave 0.000 m/s, the map position moved 0.6 m. The wheel angles at the end:
  left 1220 rad (84 m), right -527 rad (36 m forward): the wheels slip a lot. The rover stood
  upright (Gazebo: roll and pitch near 0) and PX4 stayed in OFFBOARD. A test after the run
  (Nav2's spin of 180 deg, collision checks off) moved the rover 3.1 m. Fixed in a follow-up:
  lidar odometry.
- 2026-12-08: eleventh real run (`./run SURVEY=0`, run 20261208_085615, with PR #39, the lidar
  odometry): 1 confirmed (gauge_2), 1 cleared (pump_1), 2 not checked, not home, in 5 min.
  "scan match rejected": 0. The lidar speed followed the true speed (e.g. 0.20 against
  0.18 m/s; the wheels 0.00 against 0.12 m/s). AMCL jumped next to Pump 2 (see What changed)
  and ended 16.7 m and 85 deg off. Nav2's spin of -1.92 rad again did not finish in 20 s.
- 2026-12-08: twelfth real run (`./run SURVEY=1`, run 20261208_091036, with PR #42): the survey
  mapped 89 % of the floor (203 pictures) and landed about 0.2 m off the dock centre. The
  screening found all 4 suspects, but precision 0.62 (15 of 24 real; recall 0.83): duplicates
  of the wall gauges and the valves, 0.5 to 1.5 m south of the true ones (behind the wall at
  y 6, same x), and 3 assets on the south end of rack RE (map y 3.05). Order gauge_4 -> pump_3
  -> motor_1 -> panel_2 -> dock, 107 m. AMCL 0.03 to 0.30 m off on the way out, then up to
  1.15 m behind near gauge_4: the wheels said 0.00 m/s while the rover moved (see What changed).
  The end of the run was not sent yet.
- Built (PR #27). Tested here: the viewing places, the OR-Tools order, the
report page, the settings and the wiring (148 unit tests, lint). Not tested here (no ROS, Gazebo
or PX4): all of the real run. Open points:
- The rover's camera is 0.6 m high and looks straight ahead: a gauge high on a wall may be at the
  top edge of the close-up, or above it.
- A suspect whose viewing places are all in unknown or narrow space is skipped ("no reachable
  place"): it is shown as "not checked" in the report.
- Screening on the CPU can take some minutes; the rover waits.
