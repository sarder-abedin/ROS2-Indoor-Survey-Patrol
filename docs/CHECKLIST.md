# Implementation checklist

The steps of [PLAN.md](PLAN.md), in order. `[x]` = built and its tests pass; **run** = your run
in Gazebo passed (the only proof that it works). A step is done when both are ticked.
Updated with every pull request.

| Step | What | Built | Run |
|---|---|---|---|
| 1 | Measure the picture timing error | [x] | [x] |
| 2 | Warehouse generator (gen1 .. gen5) | [x] | [x] |
| 3 | Compare two 3D methods on recordings (MOLA chosen) | [x] | [x] |
| 4 | One clock (Gazebo's time everywhere) | [x] | [x] |
| 5a | MOLA flies the drone; flat_map makes its map | [x] | [ ] gen1 passed; gen2 and gen3 to do |
| S1 | `hardware.yaml`: one hardware file for the simulation and the real robots | [x] drone part | [x] gen1, run 20261216_152127 |
| C | Remove unused and unneeded code | [x] | [x] the same run |
| W | Nav2's hard limit is the body (the room is a cost); racks collide as they are seen | [x] | [ ] gen1 |
| S2 | Split the code by machine (drone, rover, ground PC); `./run real <machine>` | [x] drone, ground | [ ] gen1 |
| U | The Waveshare UGV Rover in simulation, from `hardware.yaml`, driven on `cmd_vel` | [x] | [x] gen1, run 20261217_125753 |
| P | The rover's wide-angle camera on its pan-tilt; the dispatcher aims it | [x] | [x] gen1: all 3 close-ups centred (after PR #72) |
| R | The rover makes no map; it finds its place with AMCL on the map made from the drone's survey | [x] from the dock | [x] gen1 SURVEY=1: map 94% within 0.10 m, AMCL 0.05 m |
| L | Each robot knows when it is unsure or lost, and stops | [x] the rover | [x] gen1: normal run, covered lidar, turned rover (lost 1.8 s after the turn, the dispatch stopped) |
| G3 | Emergency stop (collision monitor) on both robots | [x] | [ ] gen1 to gen3 |
| V | The drone hit a rack: why PX4 flew too fast; margin from measured error; speed where the error grows; stop on a lost survey | [ ] | [ ] |
| H0 | The drone's onboard computer and 3D lidar chosen; the rover's drivers; `hardware.yaml` updated | [ ] | - |
| D | Deployment parts: discovery server, clock check, file copies (ground PC as the hub), real sites, `./run setup <machine>` | [x] | [ ] needs real machines (after H0) |
| N | A Wi-Fi link that drops (simulated): each robot holds, lands or stops, and the mission goes on | [ ] | [ ] |
| B | Battery: back to the dock with a reserve, the next flight goes on | [ ] | [ ] |
| F | Flight safety: geofence, lost link, manual takeover, test cards | [ ] | [ ] |
| 5b .. 5e | PX4 on MOLA's height; flat map from the 3D map; final poses; lost | [ ] | [ ] |
| 2b, K | Building families and random starts; every setting has a reason | [ ] | [ ] |
| G1, G2, G4 | Measure clearances; the drone avoids in 3D; the rover sees above its lidar | [ ] | [ ] |
| 6 .. 9 | Picture poses at their moment; asset error parts; fix the largest; train on several warehouses | [ ] | [ ] |
| X1 .. X5 | Real tests: bench, carried by hand, rover, drone in a net, full mission | [ ] | [ ] |
| 10 | The final test on the held-back maps | [ ] | [ ] |

## V in detail (PLAN 0.5b)

- [x] V4: the survey writes why it stopped (`survey/result.yaml`); the mission and the rover's map stop on a survey that did not end by itself, and say why (built, tested; not yet run)
- [x] V1: `tools/px4speed.py`: asked vs flown speed, the position given to PX4 and its jumps (built, tested on made-up data)
- [x] V1 run: read the log of run 20261221_133258: no jump of the SLAM pose; PX4 used every sample; the samples carried PX4's own motion
- [x] V1 fix: slam_to_px4 sends MOLA's own pose at its moment; PX4 may stray from it by no more than the position margin (built, tested)
- [ ] V1 fix run: gen1, `./run WAREHOUSE=gen1 SURVEY=1`: the drone takes off, explores, no "differ" hold in normal flight, PX4-EV under 0.10 m in turns (tools/px4speed.py)
- [ ] V2: the margin from measured errors; `hardware.py` checks it
- [ ] V3: the speed where the error grows (from V1's result)
- [ ] Run: gen1 to gen3, no contact, the error inside the margin

## D in detail (docs/DEPLOYMENT.md)

- [x] `hardware.yaml` `network`: ground PC address, subnet, discovery port, domain, ssh logins, clock limit; checked by `hardware.py`
- [x] ROS 2 between machines: Fast DDS discovery server on the ground PC (`network.sh server`, part `discovery`); `env.sh` sets its address in real mode only; the simulation stays on this PC
- [x] `network.sh check <machine>` before a real start: the ground PC answers, the clock is within 0.05 s (chrony), ssh to both robots from the ground PC
- [x] `transfer.sh`: the ground PC pulls and pushes over ssh (rsync), each copy under a temporary name and renamed, tried 4 times
- [x] `mission.sh` real branch: pull the drone's survey, build the shared map on the ground PC, push it and the asset list to the rover, pull the rover's log and result
- [x] `rover.sh map` real branch: waits for the map from the ground PC
- [x] Real sites (`sites/<name>/site.yaml`): classes, docks, inspection requests; close-ups "to review"; screening without a score; the report says so
- [x] `./run setup ground|drone|rover`: per-machine steps, `requirements-robot.txt`, chrony and ssh (step 8)
- [ ] The `fastdds discovery` command on ROS 2 Lyrical (not run here)
- [ ] Run on the three real machines (after H0): a full mission

## R in detail

- [x] The rover's survey removed (`survey_rover` part, rover_slam, rover_survey, slam_rover.yaml, start_pose)
- [x] `shared_map --rover-at`: the rover on its dock is left out of its own map
- [x] Walls without holes (each voxel marked at its size on the finer grid)
- [x] `rover.sh map`: waits for the drone's survey, builds the map, start_place, then AMCL; stops if the map fails
- [x] `rover_map: latest` takes only a rover map, never the drone's map.yaml
- [x] Run: `./run WAREHOUSE=gen1 SURVEY=1` to the end
- [ ] A start that is not the dock (PLAN 1.3, step R items 1 and 2)

## L in detail

- [x] `localization.py`: the share of the scan on the walls, AMCL's spread, sure / unsure / lost, the hold
- [x] `localization_check` next to AMCL; asks AMCL to update while the rover stands not sure
- [x] Pinning: in which directions the scan fixes the place (it decides where it can; AMCL's spread only where it cannot)
- [x] `rover_pilot` stops while lost; the dispatcher drives on while unsure, takes pictures only when sure
- [x] `tools/where_sure.py`: where the scan alone fixes the place (gen1 69 %, gen2 73 %, gen3 76 %)
- [x] `truth_check` scores the state against the truth
- [x] Run: a normal gen1 dispatch stays sure (no stop): every asset, docked, sure while more than 0.5 m off 0.0 s
- [x] Points inside the rover's footprint left out (the check and AMCL); AMCL not pushed while lost
- [x] Run: its lidar covered (`tools/break_place.py cover`): lost after 1.4 s, stays lost while covered, sure 2.5 s after, "sure while more than 0.5 m off" 0.0 s
- [x] The turn test: a scan that fits clearly better turned means AMCL's heading is wrong: lost (gen1 to gen3: 0 false, 100 % of 30 to 90 deg turns)
- [x] Run: the rover turned in Gazebo (`tools/break_place.py move 0 0 90`): "the scan fits 79% turned +90 deg and 17% at AMCL's heading": lost 1.8 s after the turn, the dispatch stopped
- [x] `tools/break_place.py`: the forced failures (a box round the lidar; move or turn the rover)
- [ ] The drone's part (MOLA's match quality, step 5e)

## G3 in detail

- [x] Nav2's collision monitor in each robot's Nav2 container, last in the lifecycle manager's
      list; `nav2_watch` watches it too
- [x] Every Nav2 speed passes it: the controller and the behaviours publish `cmd_vel_nav`, the
      monitor publishes `cmd_vel`, the pilots read `cmd_vel` (unchanged)
- [x] Its settings from `hardware.yaml` (`hardware.collision_monitor`): the body + 3 x the lidar's
      noise, action "approach", look-ahead = speed / braking (new `limits.braking`), the robot
      itself left out, stop after 5 lidar periods with no scan
- [x] The rover reads its 2D scan; the drone its 3D lidar between its lowest and highest part
- [x] `hardware.py` checks that the zone lies inside Nav2's hard limit; the drone's
      `position_margin` became 0.10 m
- [x] `tools/break_place.py block ROBOT`: a solid box across the moving robot's way; the smallest
      gap and the monitor's log lines
- [ ] Run: `block rover` in gen1, gen2, gen3: smallest gap above 0.01 m, "Robot to approach" or
      "Robot to stop" in the log
- [ ] Run: `block drone` in gen1, gen2, gen3: the same
- [ ] Run: a normal gen1 run (SURVEY=1) still finishes: the monitor does not stop the robots in
      normal driving (no "invalid source" stops)

## S1 in detail

- [x] `hardware.yaml` with the drone (today's simulated x500) and the rover (Waveshare UGV Rover)
- [x] `survey_patrol/hardware.py`: read, check every value, list the guesses
- [x] The drone's Gazebo model built from it (`model.sdf.in` -> `model.sdf`, before each run)
- [x] MOLA and drone_frames: the lidar's mount
- [x] The lidar slice: the lidar's rate, beams and minimum range
- [x] survey_camera: the lens place, picture sizes, fields of view
- [x] Nav2 (drone): robot radius and top speeds
- [x] Tests: a changed value moves the sensor in the model and in the launch files; no mount
      typed in the drone's launch files
- [x] Your run: `./run WAREHOUSE=gen1 SURVEY=1` (20261216_152127): full survey, 110 pictures,
      landed; pictures 0.01 m median, 0.03 m 95 %; mapcheck GOOD, 96 % of the walls within 0.10 m
- [x] The rover's part: in step U

## W in detail

- [x] Rover: `nav2_rover.yaml` footprint = the r1_rover's 0.40 m square + 0.05 m; no
      robot_radius; inflation 0.55 m; MPPI consider_footprint true
- [x] Drone: `hardware.yaml` safety_margin replaced by position_margin (0.05 m, in the hard
      limit) and keep_away (0.40 m, in the inflation only); same inflation as before (0.8 m)
- [x] Warehouses: each rack part collides as it is seen (`make_warehouse.py`; worlds rebuilt)
- [x] Tests: the rover's footprint and MPPI; the drone's inflation from hardware.yaml; a
      rack's collisions equal its visuals
- [x] The dispatcher's crash at its end (segmentation fault): it waits for its spin thread
- [x] Run 20261216_154343: 2 of 3 visits done, no "Start occupied" loop, no crash; the rover
      stopped next to a wall end on its way back ("Controller patience exceeded")
- [x] The way out after any failed goal: `dispatch.escape_move` checks a short move against
      the real body and the lidar; Nav2's checks off for that move only
- [ ] Your run: `./run WAREHOUSE=gen1 SURVEY=1`: the rover visits and drives back to its dock;
      no segmentation fault at the end
- [x] The rover's footprint from `hardware.yaml`: in step U

## S2 in detail

- [x] One table of the parts and their machines (`settings.py parts`); `./run` uses it
- [x] `./run real drone|ground`: that machine's parts only; `drivers.sh` in place of the bridge;
      MAVROS on `hardware.yaml`'s PX4 port and system id
- [x] The checks before a real start: each driver named, the PX4 port there; nothing starts
      otherwise
- [x] `SURVEY_MODE`: Gazebo's clock in simulation, the computer's clock on a real robot; truth
      nodes and Gazebo's clock and truth in the recording only in simulation; no config sets
      use_sim_time
- [x] The mission split: ground PC (screening, report) and rover (`dispatch_rover`), one file
      each way
- [x] A real building has no known floor area: the survey says "N m2 mapped"
- [x] Tests: the parts by machine, the real refusal and the checks, the clock by mode, the
      hand-over
- [ ] Your run: `./run WAREHOUSE=gen1 SURVEY=0 ROVER_MAP=<a good rover map>`: the dispatch lines
      in the scenario tab as before; then `DRY_RUN=1 ./run real drone` and `./run real drone`
- [x] `./run real rover`: in step U (its parts; it stops and names its three missing drivers)
- [ ] The drone's lidar and camera drivers in `hardware.yaml`: in step H0
- [ ] Copying the files between the three machines: in step N

## U in detail

- [x] `hardware.yaml` rover section: wheels (separation, base, radius), body (over the wheels),
      margin and keep_away, limits, lidar, camera, the three real drivers; checks that the sizes
      fit together (wheels inside the body, lidar above the body and level)
- [x] The Gazebo model `ugv_rover` built from it (`model.sdf.in` -> `model.sdf`): a body box,
      six wheels, the four corner ones driven by DiffDrive (skid steering), the wheels' joint
      states, an IMU, the 2D lidar above the body, the camera, the true pose (truth_check only)
- [x] No PX4 for the rover: `sim.sh` spawns it on its dock (Gazebo's create service); no
      `link_rover` part; the readiness check watches its IMU and wheels
- [x] `rover_pilot`: Nav2's `cmd_vel` -> `/rover/base/cmd_vel` within `hardware.yaml`'s limits,
      0 when Nav2 stops for 0.5 s; the one place every speed passes (G3's stop is just before it)
- [x] Wheel odometry: radius, separation and rate from `hardware.yaml`; the EKF's IMU is the
      base's (`/rover/imu/data`), turn rate only
- [x] The sensors' frames from their mounts; the lidar's frame set in the model, so
      `rover_scan` is gone and everything reads `/rover/scan`
- [x] Nav2: the footprint (body + margin) and the speeds from `hardware.yaml`; the base can
      reverse (vx_min -0.2)
- [x] The dispatcher: the escape move's body, the lidar's place, the viewing places' room and
      the speed from `hardware.yaml`
- [x] `./run real rover`: its parts (drivers, odometry, map, drive, survey, dispatch); it stops
      and names the base, lidar and camera drivers that `hardware.yaml` does not give yet
- [x] The lidar odometry on the UGV Rover's lidar (0.8 deg between beams): it picks its beams
      by angle (about 0.75 deg apart, not every 3rd beam) and drops a match faster than the
      rover can move (runs 20261217_122302 and _125137: AMCL 12 to 17 m off)
- [x] Tests: the model (sensors, frames, plugins, no repeated frame names, the lidar above the
      body), the model follows the file, the size checks, the footprint, the spawn pose, the
      base command rule, the real rover's parts and drivers
- [x] Your run: `./run WAREHOUSE=gen1 SURVEY=0 ROVER_MAP=<a good rover map>`: the rover drives
      on its new model (run 20261217_125753: all three assets, back on the dock) (sim tab: "Spawning the rover"; scenario tab: "rover: IMU arriving",
      "rover: wheels arriving", then its visits)
- [ ] The base, lidar, pan-tilt and camera drivers of the real rover in `hardware.yaml`: in step H0
      (PLAN.md 0.8 item 2: Waveshare's driver or a small one of ours, after reading its code)

## P in detail

- [x] `hardware.yaml`: `rover.pan_tilt` (mount, tilt height, ranges, speed, driver) and the
      175 deg 5 MP camera on the tilt; checks: level, both ranges hold 0; a fourth real driver
- [x] The model: `pan` and `tilt` joints with position controllers, the wide-angle camera on
      the tilt, no visuals; the bridge sends `/rover/pan_tilt/pan` and `/rover/pan_tilt/tilt`
- [x] The dispatcher: aims the camera at the asset's point (pan, tilt from the tilt axis),
      takes the close-up, turns back; with a full-circle pan it arrives as its path comes in;
      it aims from where the rover stands (AMCL's transform), not from the goal
- [x] Tests: the aim (left, behind and up, pivot ahead of the centre, past the ranges), the
      arrival heading, the model's joints and controllers, the bridge, the checks
- [ ] Your run: `./run WAREHOUSE=gen1 SURVEY=0 ROVER_MAP=<a good rover map>`: at each asset the
      camera turns to it (Gazebo window), the close-ups in `dispatch/closeups/` show the asset,
      and `dispatch.yaml` has each stop's `pan_tilt_deg`

## C in detail

- [x] Removed: `./run compare`, `screening/compare.py`, `compare_rtabmap.launch.py`,
      `pose_recorder`, their tests and dependencies (RTAB-Map, IMU filter, offline MOLA)
- [x] Removed: `tools/px4why.py`, `tools/near_solid.py`, `screening/assets.pinhole` (a copy)
- [x] Checked: every node, launch file, config file and module left is used by a run, a
      `./run` command or a test
- [x] Your run: as for S1
- [x] Removed in step U: the Aion R1 model, the rover's PX4, MAVROS and `slam_to_px4`, the
      PX4 driving logic (`drive.Driver`), `rover_scan`
- Later, when its replacement exists: the rover's own SLAM survey (`rover_slam`,
  `rover_survey`, step R)

## What you can measure on the real robots

`./run` prints every value of `hardware.yaml` that is still a guess. Measure them, change the
number, and change the comment to `measured`.
