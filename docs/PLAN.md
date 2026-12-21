# Plan

Part 0 sets the goal: real robots in real buildings (2026-12-16). Part 1 is the plan of steps: a design review of how the drone finds its position (B), when each
picture was taken (B4) and how the machines are found (E). Part 2 is the earlier plan (option B,
PRs #45 to #50). It is kept because its findings are the evidence for part 1.

# Part 0: the target is real robots in real buildings (2026-12-16)

The user's direction: the project must work on a real drone, a real rover and in a real
building. Gazebo is the test bench, not the product. Part 0 says what this changes. It comes
before part 1: every step of part 1 is now judged by whether it works on the real robots.

## 0.1 What runs on a real robot

Three groups. Only the first goes on a robot:

1. **The robot software**: localization, mapping, planning, the mission, the pictures, the
   safety checks. It must start and run with no Gazebo, from real sensor drivers.
2. **The simulation adapters**: the Gazebo bridges, Gazebo's clock, `imu_without_truth`
   (removes Gazebo's perfect orientation), the true pose. They stand in for the real drivers.
3. **The scoring tools**: `truth_check`, `./run mapcheck`, `./run timing`, `aisle_check`,
   `near_solid`. They read Gazebo's truth, so they only score a simulation. On the real robots
   the scoring uses measured reference points instead (step X5).

## 0.2 Gaps between today's design and real hardware

Found by reading the code on 2026-12-16. Each gap is a design gap, not a value to tune.

| Id | Gap | Evidence | Why it matters on real hardware |
|---|---|---|---|
| P1 | The robot software and the simulation adapters are in the same launch files | `drone_slam.launch.py` starts `imu_without_truth` and `truth_check` with MOLA | The robot launch cannot start without Gazebo. Nobody can see which part is sim-only |
| P2 | All programs run on one computer; ROS 2 discovery is local only | `scripts/env.sh`: `config/fastdds_localhost.xml` | Each real robot has its own onboard computer, and they talk over Wi-Fi, which drops out. The rover gets the drone's map over that link |
| P3 | Sensor mounts are numbers from the Gazebo model | `drone_slam.launch.py`: `LIDAR_Z_M`; `scan_odometry.py`: `lidar_x=0.1` | Each real robot has its own mounts, and these are measured by a calibration, not read from a model |
| P4 | The simulated sensors are cleaner than real ones | lidar noise was added (3 cm), but no IMU bias or drift, no motion blur of the scan, no glass, mirrors or dust | MOLA and AMCL are tested only in easy conditions |
| P5 | No battery: the survey assumes one flight covers the building | no battery check in `src/` or `scripts/` | A real x500 with a lidar flies for a limited time (to measure). A large building needs several flights, each one going back to the dock before the battery is low |
| P6 | No flight safety limits | no geofence, no defined reaction to a lost link, no manual takeover procedure | A real drone indoors near people needs all of these before its first flight |
| P7 | The world changes | the rover uses the drone's map as if nothing moves | People, forklifts and pallets move. The robots must avoid what is not on the map, and find their place when part of the map is out of date |
| P8 | All evaluation uses Gazebo's truth | `truth_check`, `mapcheck` | A real building has no truth. The results must be measured against reference points |
| P9 | The asset detector is trained on Gazebo pictures only | `./run dataset` (E2) | Real pictures look different. The detector needs real pictures |
| P10 | The rover finds its place with its own SLAM in long aisles | run 20261216_141307: slam_toolbox slid 1.5 m along an aisle while the wheels measured the speed right | Any building with long, plain corridors has this. slam_toolbox gave no sign that it was unsure |
| P12 | Nav2's hard limit had the safety margin in it, and the simulated racks were hit where no sensor saw them | run 20261216_152127: the rover stopped with its body clear of a rack, but its 0.3 m circle touched the rack (cost 253). The planner ("Start occupied") and the drive away ("Collision Ahead") then refused every way out: no visit, no way back to the dock. Each rack collided as one box 0.1 m larger than the loads the lidars saw | Any robot can stop close to a shelf, in any building. A margin inside the hard limit turns "close" into "stuck". A real rack is hit only where it is |
| P11 | The real hardware is not chosen or not written down | the models are the PX4 x500 and Aion R1 with Gazebo sensors | The simulated sensors (range, field of view, rate, noise, mass) must match the real ones, or the simulation proves nothing |

## 0.3 Rules added (they extend 1.2)

8. **One code path.** The robot software is the same in simulation and on the robot. The
   simulation adapters are in their own launch files. The robot launch must start from a
   recording (`ros2 bag play`), with no Gazebo.
9. **One description per physical robot.** Each robot's mounts, sizes and limits are in one
   file per robot (the URDF and a calibration file). The simulation uses the same file.
10. **Sensors are modelled from the datasheet** of the chosen hardware: range, field of view,
    rate, noise, and per-point time where the lidar gives it.
11. **No trust in the network.** Each robot finishes its own safe action (hold, land, stop) when
    the link to the other robot or to the ground station is lost.
12. **Safety on hardware.** Every real test follows a written test card: kill switch, geofence,
    a safety pilot with manual takeover, first in an empty space, then in the building.

## 0.4 New steps

* **Step H0 (P11): the hardware list.** The user writes down the real drone, rover, flight
  controllers, onboard computers, lidars, cameras and IMUs. The simulated models are changed to
  match them (rule 10). Until then, the plan uses today's models and says so.
* **Step S (P1, P3): split the robot software from the simulation.** Two launch sets: robot
  (drivers in, the same nodes as today) and simulation (Gazebo, bridges, truth). Sensor mounts
  come from the robot description file (rule 9). Test: the robot launch runs from a recording
  with Gazebo stopped, and gives the same poses as in the live run.
* **Step D (P2, built 2026-12-21): the deployment parts.** The discovery server on the ground
  PC, the clock check, the file copies (the ground PC is the hub), the real sites and
  `./run setup <machine>`. The steps for a real mission: [DEPLOYMENT.md](DEPLOYMENT.md).
  Not run on real machines yet (it needs H0).
* **Step N (P2): a link that drops.** See 0.7: the simulated Wi-Fi link and its test.
* **Step B (P5): battery.** The mission watches PX4's battery state. It goes back to the dock
  with a reserve, and the next flight goes on from where the last one stopped (the map and the
  list of visited places are kept). Test: a simulated battery that allows half the building.
* **Step F (P6): flight safety.** PX4's geofence around the building's map, the reaction to a
  lost link (hold, then land), a manual takeover switch, and the test cards of rule 12.
* **Step W (P12, done 2026-12-16): the hard limit is the body; the room is a cost.**
  - Nav2's collision shape is the robot's body and 0.05 m for the position error: the rover's
    0.40 m square (a footprint), the drone's prop circle (robot_radius = width_with_props / 2 +
    position_margin, from `hardware.yaml`).
  - The room kept beyond the body is the inflation cost only: the rover's inflation_radius
    0.55 m, the drone's robot_radius + keep_away (`hardware.yaml`). Nav2 keeps away from
    shelves, but a robot that ends up close can still plan its way out.
  - MPPI checks the rover's footprint (consider_footprint true): a square turns wider than a
    circle of its half width.
  - Hard stops by the real distance are the collision monitor's (step G3).
  - A robot can still end with its footprint touching an obstacle (it moves with error; run
    20261216_154343: the 0.5 m square overlapped a wall end by one map cell, the 0.4 m body was
    clear, and the path follower and the backup refused every move). After any failed goal the
    dispatcher moves it out: a short, slow move checked against the real body (no margin) and
    the live lidar, with Nav2's own checks off for that move only. If no move is safe, it stays
    and says so.
  - Simulation: each rack part (upright, beam, load) collides as it is seen; no single box
    around the rack.
  - Test: your run where the rover stood still (gen1): the rover visits and drives back to its
    dock. From step U, the rover's footprint comes from `hardware.yaml` (rover.body).
* **Step X (P4, P7, P8, P9): real tests, in this order.** Each one only after the one before it
  passes:
  1. X1, sensors on the bench: the real drivers publish, the recordings play into the robot
     launch (step S), and MOLA and AMCL run on real data.
  2. X2, the drone's sensors carried by hand through the building (no flight): the map against
     reference points.
  3. X3, the rover alone, slowly, with a person at the emergency stop.
  4. X4, the drone in a net or on a tether, then free in an empty hall, then in the building.
  5. X5, the full mission. Scoring: reference points (marks on the floor and on the racks,
     measured with a tape and a laser distance meter) take the place of Gazebo's truth. The
     targets of 1.4 are checked at those points.

## 0.5 Step R, written for real hardware

The rover's own SLAM slid in the aisles (P10). The rover now finds its place on the drone's map:

1. **The drone surveys first.** The rover waits. The drone's map is the reference, from its 3D
   lidar, which sees along the whole aisle.
2. **The rover's map is made from the drone's data** at the rover's height (the 0.1 to 0.7 m
   band of today's shared map). The rover does not make its own map.
3. **The rover finds its place with AMCL** on that map, from its lidar, wheels and IMU. In a
   long aisle AMCL's guesses spread along the aisle and the wheel motion carries them; the cross
   walls at the end fix them. This comes from how the method works, not from a value set for one
   map.
4. **The rover knows when it is unsure** (with step L). AMCL reports its spread. Above a limit
   the rover takes no new goals; it stops, or turns to see more walls. The limit comes from the
   rover's size and its clearance in an aisle, not from a map.
5. **It avoids what is not on the map** with its own lidar (step G3, collision monitor), for
   people, pallets and open doors.

Tests in simulation first (Gazebo's truth only scores, 1.2 rule 4): the drone-only map is
complete at the rover's height (`./run mapcheck`), and the rover's lidar can fix its place
along the aisles (`tools/aisle_check.py`). Then on the real rover in step X3.

**As built (step R, 2026-12-17; items 1 to 3. Item 4 is step L, item 5 step G3):**

- With SURVEY=1 only the drone surveys. The rover stands on its dock; its odometry runs, and
  its lidar sees the walls. The `survey_rover` part, `rover_slam.launch.py`,
  `rover_survey.launch.py`, `config/slam_rover.yaml` and the `start_pose` node are removed.
  slam_toolbox is no longer used by any robot.
- When the drone's survey is saved, the `map_rover` part runs
  `python -m screening.shared_map <run> --rover-at <dock x> <dock y>`. The rover map is the
  drone's voxels at 0.1 to 0.7 m (occupied) and the floor the drone's lidar hit (free). The
  rover itself, on its dock, is in the drone's data: the voxels within the rover's size
  (`hardware.yaml`: half its diagonal + 0.1 m) of the dock are left out, and that disc is free.
  Each 0.1 m voxel is marked as a disc of half its size on the 0.05 m grid, so a wall has no
  holes between voxel centres.
- Then `screening.start_place` matches the rover's lidar to that map near the dock (the
  odometry creeps a little while the rover stands), and AMCL starts there.
- If the map cannot be built, the rover stops ("The shared map FAILED"). It never falls back to
  the drone's `map.yaml`: that is the slice at the flying height, not what the rover's lidar sees.
- With SURVEY=0, `rover_map: latest` takes only a `survey/shared/rover_map.yaml` of the same
  warehouse.
- Still to do in step R: items 1 and 2 of "Step R" in part 1.3 (a start that is not the dock).
- Run on gen1 (SURVEY=1, 2026-12-17): the rover map lies on the true warehouse (94% of its wall
  cells within 0.10 m; the rover's own SLAM map had 81%); AMCL 0.05 m off at the end.

**As built (step L, the rover; 2026-12-17, changed after the first gen1 run and after the
covered-lidar test):**
`localization_check` runs next to AMCL (`survey_patrol/localization.py` has the rules, without
ROS). Everything comes from the map, the lidar and the rover's size (`hardware.yaml`), so it
works in any layout. At every scan:

- **Own footprint**: points inside the rover's footprint (Nav2's hard limit: the body plus the
  position margin, `hardware.lidar_body`) are left out. No wall can be there, so such a point is
  the rover itself (its mast, the pan-tilt) or something on the lidar (a cover, dirt). AMCL
  leaves them out too (`laser_min_range`: the largest circle round the lidar inside the
  footprint, `hardware.lidar_min_range`).
- **On walls**: the scan is placed at AMCL's pose (at the scan's own time) and the share of its
  points within `near_m` of a wall is counted (`near_m` = 3 x the lidar's noise + one map cell
  + `keep_away`).
- **Pinning**: the scan is slid along 8 directions (every 22.5 deg), up to 3 x `keep_away`
  either way, and its points on the walls are counted at each offset (tolerance `tight_m` =
  3 x the noise + one cell + the rover's travel during one scan). Where walls cross a direction,
  the count has a narrow peak: the scan fixes the position along it, and the peak's middle is
  how far AMCL's pose is off. Where walls only run along it (a long aisle seen from its middle,
  an open hall), the count stays flat: the scan cannot fix the position along it.
- **Turn**: the scan is turned round the lidar, every 5 deg from 15 deg off AMCL's heading.
  When it fits clearly better turned (50 % or more, and 25 % more than at AMCL's heading),
  AMCL's heading is wrong: `lost`. Where it fits as well turned (a symmetric aisle), nothing is
  clearly better and the check says nothing. The 25 % is a proposal (the gap between the lost
  and sure limits).
- **Spread**: AMCL's 2 sigma (larger axis). It is AMCL's own estimate from its settings, not a
  measurement, so it is used only along a direction the scan cannot fix.
- `sure`: at least 50 % on walls, and the position known within `keep_away`, by the scan in
  every direction or, along a direction the scan cannot fix, by AMCL's spread. `lost`: below
  25 % on walls, fewer points beyond the footprint than a tenth of the lidar's beams (blocked or
  broken lidar), or no
  scan for 1 s. `unsure` otherwise. A state gets worse after 1 s, better after 2 s.
- The 50 % and 25 % are proposals (they depend on how much was moved since the survey, not on
  the sensor or the size); the log gives the measured share every 10 s, to check them.
- The reactions:
  - `unsure`: the rover drives on. Nav2 avoids obstacles with the live lidar whatever AMCL
    believes, and AMCL needs motion to correct itself. It takes no close-up: at a viewing place
    it waits up to 2 x the 2 s hold for `sure`, else the stop is recorded "not sure of its
    place" with no picture.
  - `lost`: `rover_pilot` stops the rover (its state says "lost"); the dispatch stops where the
    rover is, and a person checks it. A Nav2 goal under way is cancelled at once (Nav2 and its
    recoveries would go on trying).
  - While `unsure` (not while `lost`), `localization_check` asks AMCL to update without motion
    (`request_nomotion_update`, once a second). While lost the scan does not fit the map, and
    AMCL forced to use it moves to a wrong place. A lost rover becomes sure again when its scan
    fits the map at AMCL's pose (the cover is taken off); else a person must check it.
- `truth_check` logs the state with its error, and counts the seconds `sure` while more than
  0.5 m off (in the simulation only; this must stay 0).
- `tools/where_sure.py` shows, for a layout, where the scan alone fixes the rover's place: 69 %,
  73 % and 76 % of the floor in gen1, gen2 and gen3 (no ROS; the held-back maps are skipped).
  The rest is mostly the middles of long aisles.
- Why it changed (run 20261217_141841, gen1): the first rule needed AMCL's spread within 0.20 m.
  Driving along a 28 m aisle, the spread grew to 1.2 m (the true error to 0.5 m: right to be
  unsure). At pump_2 the true error was 0.014 m, but the spread took 70 s standing still to
  shrink, and the dispatch gave up after 60 s. The scan there fixes the place in every
  direction, so the new rule is sure at once.
- Why it changed again (run 20261218_101632, `tools/break_place.py cover`: a box 6 cm round the
  lidar on the dock): lost after 2 s, then AMCL, asked to update on the box's points, moved its
  pose 0.70 m and 6 deg to a wall. There the box's points were on the wall: "sure" for 55 s
  while 0.7 m off. Both causes are fixed above (the footprint left out; AMCL not pushed while
  lost).
- Tested (2026-12-18, gen1, `tools/break_place.py`): the lidar covered for 30 s on the dock:
  lost after 1.4 s, lost all the time, sure 2.5 s after the cover was taken off, AMCL 0.00 m
  off. The rover turned 90 deg by hand while driving: lost ("20 % of the points on the map's
  walls") and it stood still, but the dispatch waited for Nav2's goal: now cancelled at once.
  Turned again at another place: 40 % on walls, so only `unsure`; the rover drove on 28 s while
  AMCL was 2 to 7.6 m and 90 deg off (AMCL then found the place by itself). Hence the turn test
  above. On the true layouts (gen1 to gen3, 2259 poses, perfect scans): the right pose is never
  called lost; turned 30, 45 or 90 deg: lost at 100 % of the poses (17 to 79 % before); turned
  180 deg: 95 to 100 % (the rest look the same turned round).
- Not done: a kidnapped rover finds its place again (global localization, step R items 1 and
  2); the drone's part of step L (MOLA's match quality, with step 5e). A rover moved more than
  0.6 m (the slide's reach) but still on walls reads `unsure`, not `lost`: it then drives on
  with the live lidar avoiding obstacles; the emergency stop (step G3) is the hard guard.

## 0.5b Step V: the drone hit a rack (run 20261221_133258)

What happened (gen1; Gazebo's truth, `drone_truth.csv`, sim time 146 to 161 s):

* The drone turned round the end of rack RD at 0.97 m/s. Nav2 can ask for at most 0.58 m/s
  (MPPI `vx_max` 0.5, `vy_max` 0.3): PX4 flew faster than it was asked.
* MOLA's error grew from 0.03 m to 0.15 m in that turn (156 to 158 s), away from the rack. Nav2
  saw 0.50 m to the rack face, more than its hard limit of 0.45 m (props 0.35 m +
  `position_margin` 0.10 m). The true gap was 0.36 m: the props touched the rack.
* The drone was thrown (true speed 2 to 5 m/s, heading +100 deg in 0.5 s). MOLA could not follow
  (error 12.5 m); the pilot held, then landed after 10 s (correct). The mission went on with
  the broken survey: shared map, screening, report "mission done" (wrong).

The design errors (none is specific to this map):

| # | Error | Fix (step) |
|---|---|---|
| V1 | Unknown why PX4 flew twice the commanded speed (hypothesis: PX4 chases MOLA's position jumps) | A tool reads PX4's log (`tools/px4speed.py`). Found: not a jump. PX4 was sent its own motion back between MOLA poses, and the pilot allowed a 0.6 m gap where Nav2 keeps 0.10 m. Fix: MOLA's own pose to PX4; the gap limited to the position margin. Built. |
| V2 | `position_margin` (0.10 m) is a guess; MOLA's measured error reached 0.15 m in turns | The margin from measured errors: MOLA's error (95 %) in turns + PX4's tracking error, from the runs' truth files; `hardware.py` refuses a margin below the measured value |
| V3 | Nothing keeps the speed (and so the error) down in turns, near objects, or when the position is unsure | From V1: limit the speed where the error grows (turns, close to solids) and/or smooth what PX4 is given. Nav2's speed limit topic exists (`speed_limit`) |
| V4 | A survey that ended because the drone lost its position is used anyway | The survey writes why it stopped (`survey/result.yaml`); the mission stops (no shared map, no screening, no dispatch, no report) and its tab says why. Built. |

V1, first result (run 20261221_133258, sim 146 to 160 s, `tools/px4speed.py`): PX4 flew the
speed it was asked (0.35 to 0.50 m/s) by its own estimate, and the SLAM position had no jump
before the contact (steps of 0.013 to 0.05 m between samples). But from 155.75 s, in the turn
round the rack end, PX4's own position slid away from the SLAM position: 0.01 m, then 0.10 m at
156.0 s, 0.45 m at 157.5 s. PX4's speed estimate (0.22 to 0.49 m/s) was lower than the true
speed (0.7 to 0.97 m/s), so PX4 flew faster than it knew. So the cause is not a jump of the
SLAM pose: PX4's estimator did not follow the SLAM position in the turn. Open: does PX4 refuse
the samples (test ratio above 1), or take them with too little weight, or are they too old?
The tool now prints these (age, ratio, used, true speed). This is not map specific: any turn
can do it, on the real drone too, and the pilot's check (PX4 more than its limit from the SLAM
pose for 10 s) is too slow for it.

V1, second result (sim 154 to 159 s, with PX4's estimator columns): PX4 used every SLAM
sample (cs_ev_pos 1), its test ratio stayed below 0.34 (it refused none), and each sample was
49 ms old (not late). So PX4 took the samples, but they did not pull it back. The cause is in
our design, verified in the code: slam_to_px4 sent drone/map -> drone/base_link 30 times a
second. Between two MOLA poses (about 10 a second) that transform moves with
drone/odom -> drone/base_link, which robot_localization makes from PX4's own velocity. So two
samples of three told PX4 its own motion back, and when PX4's speed estimate fell behind the
true speed, the samples fell behind with it. A second error: the pilot held only when PX4 was
0.6 m from the SLAM pose (keep_distance_m, a guess), but Nav2 keeps only 0.10 m of room for a
position error (position_margin). The gap passed 0.10 m at 156.0 s, 2 s before the contact.

V1 fix (built, not yet run): slam_to_px4 sends MOLA's own pose (drone/mola_map ->
drone/mola_base_link), once per MOLA pose, with the time its scan was taken. It compares it
with PX4's pose at that same moment, and PX4 may stray from it by no more than the position
margin (hardware.yaml drone.body.position_margin): past that the pilot holds (and lands after
10 s). This holds for any building and for the real drone (its SLAM pose goes to PX4 the same
way).

Order: V4 (no data needed) and V1 (the tool), then V2 and V3 from V1's numbers. Each is tested
with a gen1 to gen3 run; the target: no contact (`near_solid` gap above 0) and the error
inside the margin in every run.

## 0.6 The order from here

5a (gen2, gen3) -> S1 (the hardware file, 0.9) -> C (remove unused code) -> W (the hard limit is
the body) -> S2 (split by machine, 0.7) -> U (the UGV Rover in simulation, 0.8) -> P (the rover's
camera on its pan-tilt) -> R
(0.5) with L -> G3 (emergency stop, needed before any real test) -> V (the rack contact, 0.5b) -> H0 (the drone's computer
and lidar, 0.8) -> N -> B -> F -> 5b .. 5e -> 2b, K -> G1, G2, G4 -> 6 .. 9 -> X1 .. X5 -> 10.

Steps S, N, B and F need no hardware, so they are done in simulation while the hardware is
chosen. Step 10 (the held-back maps) stays as the last simulation test; X5 is the real one.

## 0.7 Three machines: the ground PC, the drone, the rover

The real system has three computers (the user, 2026-12-16): a ground control PC, the drone's
onboard computer and the rover's onboard computer. They talk over Wi-Fi. Today every program
runs on one PC (P2). Each program now gets one home:

| Machine | Runs there | Why there |
|---|---|---|
| Drone | sensor drivers (3D lidar, camera); the link to PX4 (MAVROS); MOLA, `mola_frames`, `flat_map`, `drone_frames`, `slam_to_px4`; Nav2, explore_lite, `drone_pilot`, `survey_mission`; `survey_camera`, `survey_cloud`; the recording; collision monitor (G3); the lost-link and battery reactions (steps N, B, F) | It must fly, avoid and land safely with no link. The point clouds and pictures are too large to send live over Wi-Fi |
| Rover | lidar driver; the link to PX4 (MAVROS); `wheel_odometry`, `scan_odometry`, the EKF; `map_server` and AMCL on the rover's map; Nav2, `rover_pilot`; the visit list, driven one goal after another; close-up pictures; collision monitor | The same: it must drive and stop safely with no link |
| Ground PC | start and stop of the mission; the operator's view (RViz, QGroundControl); the shared map (`screening/shared_map.py`); the asset detection (YOLO, GPU) and the asset places; the visit order (OR-Tools); the report; the archive of every run | The heavy work that is not needed to move a robot, and the person who runs the mission |

What goes over the Wi-Fi, and when:

1. **Live, small:** each robot's state (position, `sure` / `unsure` / `lost`, battery, mission
   step), the operator's commands (start, pause, return to the dock, stop), and the drone's flat
   map at a low rate for the operator's view.
2. **Files, after landing:** the drone's recording and pictures go to the ground PC. The ground
   PC makes the rover's map and the asset list, and sends the rover's map file and the visit
   list to the rover. A file is sent again until its checksum matches; a robot never starts on a
   part of a file.
3. **Never over the Wi-Fi:** raw point clouds and camera streams. They stay on the robot that
   made them, and go to the ground PC as files.

Clocks: the three computers keep one time (chrony, with the ground PC as the source), and each
link to PX4 keeps its own time sync (MAVROS). Step 4's one clock becomes this on hardware.

Changes to the code that this needs (steps S and D built them, except the simulated link):

* The launch files and scripts are split by machine: `drone`, `rover`, `ground`, plus the
  simulation adapters (step S). `./run` in simulation starts all three sets on one PC.
* `mission.sh` is split: the screening and the report go to the ground PC; the dispatcher's
  driving part goes to the rover, and the order is computed on the ground PC and sent as a
  file.
* ROS 2 across the three machines (step D, built): Fast DDS with a discovery server on the
  ground PC (`hardware.yaml` network). Zenoh stays the alternative if the discovery server
  does not hold over Wi-Fi drop-outs (step N tests it). Each robot keeps its own topics inside
  its namespace.
* Files between machines (step D, built): the ground PC pulls the drone's survey, builds the
  shared map, pushes it and the asset list to the rover, and pulls the rover's result
  (`scripts/transfer.sh`, rsync over ssh).

Step N (rewritten): in simulation, each machine's set runs in its own network namespace on the
user's PC, joined by a simulated Wi-Fi link that can add delay, lose packets and be cut
(`tc netem`). Test: the link is cut while the drone flies and while the rover drives; each robot
holds, lands or stops by itself, and the mission goes on when the link returns. A file sent
during a cut arrives whole afterwards.

## 0.8 The hardware (step H0, the user's list of 2026-12-16)

| Machine | The user's choice | What it means for the design |
|---|---|---|
| Rover | Waveshare UGV Rover | See below: it is not a PX4 rover |
| Drone | Holybro (X500 V2 now), may change | PX4 stays; the onboard computer and the 3D lidar are still to choose |
| Ground PC | Linux or Mac | Linux for the ROS 2 part; a Mac only for viewing |

Facts found (web search, 2026-12-16; the Waveshare site could not be opened from here, so the
datasheet and the wiki are not read yet):

* **UGV Rover:** 6 wheels, 4 of them driven (skid steering). An ESP32 board runs the wheel
  speed control; the host computer is a Raspberry Pi 4B or 5 (a Jetson Orin Nano in another
  kit). IMU ICM20948 and a battery voltage sensor (INA219) on the driver board (named for the
  UGV02 board; to confirm for this kit). The ROS 2 kit has a D500 360 deg 2D lidar. The
  user's rover has a 175 deg wide-angle 5 MP camera on a 2-axis pan-tilt (360 deg across,
  the user, 2026-12-17), not the OAK-D Lite. Weight 1874 g without the pan-tilt, 2190 g with it. Waveshare's
  software is for ROS 2 Humble on Debian Bookworm. Not found: the top speed, the encoders, the
  battery size and the run time, the lidar's height above the floor.
* **X500 V2:** about 18 min hover with no payload (5000 mAh); payload about 1 kg (Holybro's
  docs) or 1.5 kg (the product page; the two disagree). It has mounts for a Raspberry Pi 4 or a
  Jetson Nano. Frame 500 mm between motors, so about 0.75 m across the propellers (to measure):
  it needs aisles wider than that plus a margin, and propeller guards indoors.

What changes in the design:

1. **The rover has no PX4.** Today's simulated rover is the Aion R1, driven through PX4 and
   MAVROS (`rover_pilot.py`, `vehicle_link.launch.py`, `slam_to_px4` on the rover). The
   UGV Rover takes speed commands on its ESP32. So: the rover's path becomes the standard one,
   Nav2 -> `cmd_vel` -> a driver for the ESP32 -> the wheels; the wheel odometry and the IMU
   come from that driver. In simulation the rover becomes a model of the UGV Rover (6 wheels,
   skid steering, its mass and size, a D500-like lidar at its real height), driven by Gazebo's
   diff-drive plugin on `cmd_vel`, with no PX4 at all. This removes the rover's PX4 and MAVROS
   from the simulation, which also makes it simpler.
2. **The ESP32 driver.** Either Waveshare's own ROS 2 driver, or a small node of this project
   that speaks the ESP32's serial protocol. Chosen after reading Waveshare's code and wiki
   (not read yet): the one that works on this project's ROS 2 (Lyrical) with the least code.
3. **One ROS 2 version on all three machines.** Waveshare's image is Humble; this project is
   Lyrical. Two versions on one network is not a supported setup. The plan: Lyrical on the
   rover's Raspberry Pi 5 (Ubuntu for the Pi). To check: the Lyrical packages for arm64 that
   the rover needs (Nav2, AMCL, robot_localization), and the D500's driver on Lyrical.
4. **Skid steering slides in turns.** The wheel odometry is wrong in turns (already seen in
   simulation, DEVELOPMENT.md: a turn on the spot moved the rover 3.1 m while the wheels said
   0.07 m/s). The IMU gives the heading; the lidar odometry and AMCL correct the position. This
   is part of step R's test.
5. **The rover is small.** Its lidar sees only a low band. Low objects (pallet edges, forks)
   are seen; table tops and shelf edges above it are not (G3/G4). Its camera views the assets
   from low down; the close-up places must suit that height.
6. **The drone's computer and lidar are open decisions.** They must carry MOLA, Nav2, the
   recording and the camera, inside the payload, and leave a useful flight time. Candidates to
   compare on weight, power, and MOLA's load on recordings: a Jetson Orin NX or Nano, or a
   Raspberry Pi 5 (likely too slow for MOLA at 10 Hz, to measure); a light 3D lidar with an
   IMU and per-point time, such as the Livox Mid-360 (265 g, a common choice for indoor drones;
   MOLA has an example for it). The flight time with this payload is measured, not assumed
   (step B).
7. **The ground PC runs Linux** (Ubuntu with Lyrical) for the shared map, YOLO and the
   mission. A Mac can show the operator's view (Foxglove or QGroundControl) but does not run
   the ROS 2 part: ROS 2 on macOS is not a main platform.

Order: these change step S (split by machine) and step R (the rover). The UGV Rover model in
simulation comes before step R, so that R is tested on the real rover's size, lidar and
steering.

## 0.9 One hardware file for the simulation and the real robots

The user's direction (2026-12-16): one project that runs in simulation and on the real
hardware, with one hardware file that the user edits as more is known; the same file is used
in both.

The file is `hardware.yaml`, next to `scenario.yaml`:

* `scenario.yaml` says **what to do**: the warehouse, the flying height, the survey, the
  dispatch (today's file).
* `hardware.yaml` says **what the robots are**: for each robot its body (size, mass), its
  limits (speed, turn rate, battery reserve), its computer, and each sensor (model, ROS 2
  driver, mount, rate, field of view, range, noise); the ground PC and the network. Each value
  says where it comes from: datasheet, measured, guess or choice.

Who reads it:

| Reader | What it takes |
|---|---|
| The simulation | The Gazebo models are built from it before each run: sensor mounts, rates, fields of view, ranges, noise; later (step U) the rover's body and wheels (its Nav2 footprint too, step W). Today these numbers are written by hand in `models/*/model.sdf` |
| The robot software | The sensor mounts (the TF tree), the lidar mount for MOLA, the robot's size for Nav2 and the safety checks, the speed limits. Today these are copied by hand into the launch files (`LIDAR_Z_M`, `SENSORS`, `lidar_x`) and into `nav2_*.yaml` |
| The real robots only | Which driver to start for each sensor, and the serial ports |

How it is used:

* In simulation: `./run` as today. It reads both files, builds the models, starts Gazebo and
  the simulation adapters, then the same robot software.
* On a real robot: `./run real drone` on the drone's computer, `./run real rover` on the
  rover's, `./run real ground` on the ground PC. Each starts the drivers named in
  `hardware.yaml` in place of Gazebo, then the same robot software.

A check runs before every start (simulation and real): every needed value is there, the units
and ranges make sense (a mount inside the body, a range_min below the range_max), and each
"guess" is listed in the log, so it is clear which results rest on guesses.

A test fails when a launch file, a config file or a model has a mount, a size or a limit
written in it in place of reading it from `hardware.yaml` (rule 9).

Step S is now in two parts:

* **S1, the hardware file.** `hardware.yaml` and its reader with the check; the Gazebo models
  built from it; the launch files and Nav2 settings take the mounts, sizes and limits from it.
  Test: the simulation runs as before (gen1 full survey), and a changed mount in
  `hardware.yaml` moves the sensor in Gazebo and in the TF tree, with no other change.
* **S2, split by machine and the real mode.** The launch sets for the drone, the rover and the
  ground PC (0.7); `./run real <machine>` with the drivers from `hardware.yaml`. Test: each
  robot's set runs from a recording with no Gazebo (rule 8).

Step U then becomes: the rover section of `hardware.yaml` (already the UGV Rover) gets its
Gazebo model, built from the same values.

S1 as built (2026-12-16, not yet run in Gazebo): `survey_patrol/hardware.py` reads and checks
`hardware.yaml` and lists the guesses. `./run` builds the drone's Gazebo model from it
(`models/x500_survey/model.sdf.in` -> `model.sdf`, `settings.py models`). The drone's launch
files take from it the lidar's mount (MOLA, drone_frames), the lidar's rate, beams and range
(the slice), the camera's lens place, picture sizes and fields of view (survey_camera), and
Nav2's robot_radius and top speeds. Only a lidar straight above base_link is accepted for now:
MOLA gets only its height. The rover's section is read from step U on (below).

S2 as built (2026-12-16, not yet run on a real robot):

* **One table of the parts** (`scripts/settings.py parts`): each part of a run has one machine
  (drone, rover, ground) or is the simulation's own (Gazebo and both PX4s, the clock, the sensor
  bridges, the readiness check). `./run` starts every row on one PC, as before.
* **`./run real <machine>`** starts only that machine's rows. The sensor bridge's place is taken
  by `scripts/drivers.sh`, which starts the drivers that `hardware.yaml` names (`driver:` of each
  sensor: the arguments of `ros2 launch`); MAVROS connects to `flight_controller.real_port`.
  Before anything starts it checks every driver and the PX4 port, and names each one that is
  missing.
* **One mode, one clock** (`SURVEY_MODE`, `survey_patrol/sim_clock.py`): `sim` keeps Gazebo's
  time; `real` uses the computer's clock and leaves out what needs Gazebo (truth_check, the IMU
  with Gazebo's orientation taken out, the recording of Gazebo's clock and truth). On the real
  drone MOLA reads PX4's IMU (`drone.imu.real_topic`). No config file sets the clock any more.
* **The mission is split** between the ground PC and the rover, with one file each way: the
  ground PC screens and writes `dispatch/assets.yaml`; the rover's `dispatch_rover` part waits
  for it, drives, and writes `dispatch/dispatch.yaml`; the ground PC then writes the report. In
  simulation the folder is shared; between real machines it is copied (step N). The visit
  order stays on the rover: it needs the rover's Nav2 planner to know what can be reached.
* **The rover had no real mode yet:** its code drove the simulated Aion R1 through PX4; the UGV
  Rover has none (0.8). Step U gave it one (below).
* **The drone's real mode waits for H0:** `hardware.yaml` names no lidar driver and no camera
  driver yet, so `./run real drone` stops before it starts and lists them.

S2's test, changed: a recording of the drone's sensors with no PX4 does not let Nav2 or the
pilot run, so "each set runs from a recording" waits for the real drone (X2). Now: the
simulation runs as before (gen1), `DRY_RUN=1 ./run real drone` lists only the drone's parts with
no Gazebo part, and `./run real drone` on a PC with no drone stops before it starts, with the
list of what is missing.

U as built (2026-12-17; first runs 20261217_122302 and _125137 found one fault, fixed below):

* **The rover is the UGV Rover, built from `hardware.yaml`** (`models/ugv_rover/model.sdf.in`,
  `hardware.rover_sdf`): a body box between six wheels, the four corner wheels driven by
  Gazebo's DiffDrive (skid steering), their joint states, an IMU, the 2D lidar above the body
  (it must not see its own robot) and the camera. The rover section gained what the model and
  Nav2 need: the wheels' separation, base and radius, the body over the wheels, the margin and
  keep_away; `hardware.py` checks that these fit together.
* **No PX4 and no MAVROS for the rover.** `sim.sh` starts PX4 for the drone only and spawns the
  rover on its dock through Gazebo's create service. The `link_rover` part and `slam_to_px4` on
  the rover are gone; the readiness check watches the rover's IMU and wheels.
* **One path for the speeds, the same in both modes:** Nav2 -> `/rover/cmd_vel` ->
  `rover_pilot` (within the limits, 0 when Nav2 stops for 0.5 s) -> `/rover/base/cmd_vel` ->
  DiffDrive in Gazebo, the base driver on the real rover. The base gives back
  `/rover/joint_states` and `/rover/imu/data`. G3's emergency stop sits between Nav2 and
  `rover_pilot` (Nav2 -> `cmd_vel_nav` -> collision monitor -> `cmd_vel` -> `rover_pilot`).
* **The lidar odometry fits any lidar.** The first two runs: the rover drove and turned as
  commanded, but AMCL was 12 to 17 m off within a minute. The cause was the scan matcher: it used
  every 3rd beam, tuned on the old lidar (0.25 deg between beams). On the UGV Rover's lidar
  (0.8 deg) that is 2.4 deg, and a third of the matches were off by more than 0.3 m/s (up to
  28 m/s); the EKF took them and the position ran away. Measured on the live scans: every beam,
  0 of 868 off. Now the matcher picks beams about 0.75 deg apart from the lidar's own spacing,
  and drops any match faster than 1.5 x the rover's top speed or turn rate (`hardware.yaml`).
  The EKF still never drops the lidar's speed: when the wheels slip, the lidar is the one that
  is right (run 20261208_091036).
* **Every rover value from `hardware.yaml`:** the sensors' frames, the wheel odometry's radius,
  separation and rate, Nav2's footprint and speeds, the dispatcher's body, lidar place and
  viewing room. The base can reverse now (Nav2 vx_min -0.2).
* **`./run real rover`** runs the rover's parts with its drivers. `hardware.yaml` names none yet
  (the base, the lidar, the camera: step H0, 0.8 item 2), so it stops and lists them.
* Removed: the Aion R1 model, `drive.Driver` (the PX4 driving logic) and `rover_scan` (the new
  model sets the lidar's frame itself).

U's test: the simulation runs as before on gen1 with `SURVEY=0` and a good rover map: the rover
drives its visits on the new model. With `SURVEY=1` the rover's own SLAM survey still runs (P10,
step R removes it). Passed: run 20261217_125753 (AMCL 0.04 to 0.27 m off, worst 0.48 m; all
three assets seen; back on the dock).

Step P, the rover's camera on its pan-tilt (2026-12-17). The real rover's camera is a 175 deg
wide-angle camera on a pan-tilt that turns all the way round (the user). Until now the rover
had to turn its body to face each asset, which is slow and hard in a narrow aisle (motor_1 in
run 20261217_125753: two escape moves). Now:

* **`hardware.yaml`** has `rover.pan_tilt` (its mount, the tilt axis's height, the pan and
  tilt ranges, its speed, its driver) and the camera's place on the tilt (`camera.offset`),
  175 deg, 5 MP. `hardware.py` checks that the pan-tilt is level and that both ranges hold 0.
  The pan-tilt is a fourth real driver of the rover (step H0): it takes `/rover/pan_tilt/pan`
  and `/rover/pan_tilt/tilt` (rad; tilt + = down) and gives the joints `pan` and `tilt` in
  `/rover/joint_states`.
* **The Gazebo model** has the same chain: `pan_link` (about z) -> `tilt_link` (about y) ->
  `camera_link`, each joint moved by a JointPositionController at the pan-tilt's speed, and a
  wide-angle camera (equidistant lens). The bridge sends the two angles to the controllers.
  These links have no visual and no collision, so the lidar does not see them.
* **The dispatcher aims the camera**: at the viewing place it works out pan and tilt from the
  place, the tilt axis and the asset's point (x, y, z), turns the pan-tilt, takes the close-up,
  and turns it back to straight ahead. When the pan turns all the way round, the rover arrives
  with the heading its path comes in with: no turn on the spot at the end. With a smaller pan
  range it faces the asset as before. An asset past the ranges is said in the log.
* The camera's frame moves now, so only the pan-tilt's base (`rover/pan_link`) has a fixed
  transform. Nothing reads the camera's frame today; the dispatcher aims from `hardware.yaml`.

First run (2026-12-17, gen1): the wide-angle picture, the controllers and the tilt's sign
work; the pan and tilt angles in `dispatch.yaml` match the asset places exactly (panel_1
-18 and -42 deg, gauge_3 -31 and -37 deg). But the angles were worked out from the goal, and
Nav2 stops up to 0.25 m and 0.25 rad from it (`nav2_rover.yaml`): at 1.1 m that is up to
27 deg off, and gauge_3 was off the picture's centre. Now the dispatcher aims from where the
rover stands (the transform map -> base_link, from AMCL); `dispatch.yaml` records it
(`stood`). motor_1 was not reached in that run (the narrow passage again; open).

After S1 comes step C (the user, 2026-12-16): remove code that is not used or not needed.
Each removal is checked first: nothing in the run, the tests or the docs uses it.

The implementation checklist is in `docs/CHECKLIST.md`.

# Part 1: design review, B, B4 and E

## 1.1 Why a design review

PRs #41 to #50 fixed one fault at a time. Each fix came from one run compared with Gazebo's
truth. No robot reads the truth, but every change was chosen after looking at it, on one
warehouse. So the system was fitted to the runs we saw. The faults came from the design:

| Id | Design error | Evidence | Effect |
|---|---|---|---|
| B1 | The drone finds its place from a flat cut of its 3D lidar at the flying height | `slam_drone.yaml`, `pointcloud_to_laserscan` | Most of what it sees is not used; objects below and above the cut are not in the map |
| B2 | Its height comes from the barometer | `scripts/sim.sh`: `EKF2_HGT_REF 0` | The height drifts (`shared.txt`: the floor per keyframe moves) |
| B3 | Its position goes in a circle: SLAM -> PX4 (`EKF2_EV_CTRL 9`) -> PX4's odometry -> `ekf_drone.yaml` -> SLAM | `ekf_drone.yaml` odom0 | It checks itself with its own answer; an error can feed itself (the runaway after landing) |
| B4 | A picture's pose is the latest one when the picture arrives, not the one when it was taken; its time is rewritten | `survey_camera.py`: `lookup_transform(..., Time())`, `stamp = now()`; `drone_frames.py` rewrites the sensor times | The pose belongs to another moment; the size of this is not known |
| E1 | A machine's place = one box centre + one depth value + the pose; the parts are not measured apart | `screening/assets.py` | Nobody knows which part makes the error |
| E2 | The detector is trained on pictures of this warehouse | `./run dataset` | No proof that it works in another building |
| G1 | The drone avoids only what is in one height band: 1.5 to 2.3 m above its start | `drone_slam.launch.py` (`SLICE_BELOW_M`, `SLICE_ABOVE_M`), `nav2_drone.yaml` obstacle_layer on `/drone/scan` | A lamp, cable or object above or below the band is invisible to it |
| G2 | The band is set from PX4's height, which comes from the barometer (B2) | `drone_slam.launch.py` | In run 20261211_094222 the height was 0.79 m wrong, so the band was at the wrong true height |
| G3 | The rover avoids only what its 2D lidar sees, at one height | `nav2_rover.yaml` obstacle_layer on `/rover/localization/scan` | A shelf edge or a table top above the lidar is invisible to it while it drives |
| G4 | No emergency stop: nothing stops a robot when something is very close | no `nav2_collision_monitor` in any config (added in step G3) | Only the planner and the path follower avoid obstacles; if they are late, nothing else acts |
| G5 | The drone goes only around obstacles, never over or under them | `nav2_drone.yaml`: a 2D planner | It cannot pass a low obstacle by climbing |
| G6 | How close the robots come to solid objects is not measured | no check | Nobody knows if a run had a near miss |
| H1 | Every test building is the same kind: a rectangle with racks and a partition wall | `make_layouts.py` | Nothing shows how the robots do in corridors, empty halls, rows of identical rooms, L or U shapes, small or cluttered spaces |
| H2 | The robots must start on fixed docks, and the rover is told where its dock is in the drone's map | `scenario.yaml`, `settings.py rover_start`, `start_place` (looks only within 3 m of that point) | A robot that starts elsewhere has a map that does not line up with the other's; nothing detects it |
| H3 | A robot does not know when it is lost | no check of how well a scan fits the map | In gen2 (run 20261216_100740) both robots jumped about 4 m and went on as if nothing happened |
| H4 | The rover finds its place with a flat 2D lidar only | `rover_slam.launch.py`, AMCL | In gen2 it jumped one rack row (4 m): two aisles look the same at one height. Step 5 helps only the drone |
| H5 | Settings are not tied to a reason; some were chosen after looking at one run | every `config/*.yaml` | Nobody can say whether a value fits another building or another start |

G (obstacle avoidance) was added on 2026-12-15, after the user asked whether the robots avoid
obstacles. Its steps come after step 5, because they need the 3D method of step 5.

H (any building, any start) was added on 2026-12-16, after the user asked that the system works
in any map, any layout, and from any starting point, with no fix that fits only the maps seen.
Its steps L, R, 2b and K come after step 5, in that order, and before G.

The rest of the review (A: how the work is done, C: the rover, D: the map, F: checks that need
the truth) waits until these are done. A2 (more than one warehouse) is needed now, in a small
form: section 1.3.

## 1.2 The rules for every step

1. **Measure first.** A step starts by measuring the problem. If it is small, the step moves down.
2. **Targets are fixed before the test.** The values below are proposals; the user decides.
3. **More than one warehouse.** A result counts only when it holds on the development warehouses.
   The pass or fail is on the held-back warehouses, which are used for nothing else.
4. **Gazebo's truth only scores.** No setting is chosen by looking at one run's truth.
5. **Ready-made, tested methods** before own code.
6. **No setting comes from a map or a start position.** Each setting has a stated reason from the
   robot or the sensor (its size, speed, range, noise, rate), or from the task. A value that is
   right only for one building or one start is a fault, even when the tests pass.
7. **A robot that is not sure says so and acts safely.** It never goes on with a position it
   cannot trust.

## 1.3 The steps, in order

Each step is one pull request. After each step: a summary of what was done, and the test the user
runs.

The order is now in part 0.6. Before it (2026-12-16): 1, 2, 3 (done) -> 4 one clock -> 5 the 3D method on the drone (MOLA,
step 3) -> L know when lost -> R the rover's place from any start -> 2b building families and
random starts -> K every setting has a reason -> G1 .. G4 obstacle avoidance -> 6 .. 9 -> 10
the final test on the held-back maps of every family.

### Step 1 (B4): measure the picture timing error

What: for each picture, write the moment it was taken (Gazebo's time on the colour and depth
pictures), the moment it arrived, and the time of the pose it got. Write Gazebo's true pose with
Gazebo's time. `./run timing RUN` then splits each picture's pose error into:

* **timing**: how far the drone truly moved between the pose's moment and the picture's moment;
* **SLAM**: how far the pose was from the truth at its own moment;
* **height** and **tilt** at the picture's moment.

Status: done. Result of run 20261211_094222 (warehouse `warehouse`, 209 pictures):

| Part of the picture's pose error | Median | 95 % | Largest |
|---|---|---|---|
| Timing (the drone moved between the two moments) | 0.02 m | 0.06 m | 0.10 m |
| SLAM's live pose against the truth at its own moment | 0.26 m | 1.06 m | 2.83 m |
| PX4's height against the truth | 0.79 m | 0.79 m | 1.39 m |

* The timing part is about a fifth of the target: small. Step 6 (the picture's pose at its own
  moment) moves to the end. Step 4 (one clock) stays before step 5, because a method that uses
  the lidar and the IMU together needs the sensors' true times.
* The SLAM part is the large one: steps 3 and 5 are the main work.
* The height error is real, not a fault of the measurement: the first true height is the drone on
  its dock (-0.013 m), and `./run shared` on the same run found the floor 0.55 m too high in the
  drone's own 3D data. In run 20261208_152130 it was about 0.1 m. A height error that changes from
  run to run is how a barometer behaves (B2). Step 5 must take the height from the 3D method.
* SLAM's corrected keyframe poses (`./run shared`, the same run): median 0.13 m, 95 % 0.72 m,
  largest 3.86 m; 28 keyframes made worse by more than 0.2 m. Also far from the target.

Test: one `./run SURVEY=1`, then `./run timing`.

### Step 2 (A2, small): a warehouse generator

What: a script makes 5 warehouses in the format of `worlds/warehouse.yaml`: other sizes, rack
rows, walls, machine places and machine types, from a seed. 3 are for development, 2 are held
back. `./run` can start any of them. The true asset list comes from the same file, as now.

Status: built. `make_layouts.py` makes gen1 .. gen5 from seeds (`worlds/generated/<name>/`);
gen4 and gen5 are held back (`held_back: true`; they start only with `final_test: true`). Each
passes its checks: no solids overlap, the rover reaches every dock and every floor asset, the drone
reaches every asset within camera range at 1.5 to 2.5 m, all 7 classes are there. What varies:
size (31 to 48 m by 26 to 52 m), ceiling, the dock wall (gen2 and gen4: the south wall, the
robots face north), a partition wall with 2 or 3 doors, a cross wall, racks (4 to 7 rows, along x
or y, single or double), pipes along x or y, where the machines, cabinets, gauges, extinguishers
and clutter are. `scenario.yaml warehouse` chooses one; the docks, the true assets and the fault
table follow it (the fault table moved into the warehouse's file). Each run writes
`warehouse.txt`, and `mapcheck`, `screen` and `shared` score a run against its own warehouse.

Known risk, to be shown by the first run there: with the docks on the south wall the robots start
facing north. Until now every run started facing east, where PX4's heading and the SLAM map's
heading are both 0. PX4 may take its heading from its magnetometer, and then PX4 and SLAM differ
by 90 deg (`slam/px4_agrees` stays false). That is a design fault the old warehouse could not show.

Test: each warehouse loads in Gazebo; the drone takes off and lands on its dock; `mapcheck` and
the asset list work on it.

### Step 3 (B): compare two 3D methods on recordings

What: record the drone's raw sensors (3D lidar, IMU, colour, depth) in a flight with the current
system. Then run each candidate on the same recordings, with no flight change:

* **RTAB-Map** (`rtabmap_ros`): lidar odometry with the IMU, 3D loop closure; can add the camera.
* **MOLA** (`mola_lidar_odometry`): 3D lidar odometry.

Both are in the Lyrical release list. Score: the pose error against the truth (median, 95 %,
largest, height), jumps above 0.5 m, processor load. Choose on the 3 development warehouses.

Status: built; two results (below). First result on one recording (run 20261215_094443, warehouse `warehouse`, 603 s
of survey, 6006 lidar scans). Each method starts on the true pose; the error is what it adds.

| Result | Horizontal median / 95 % / largest | Height 95 % | Heading 95 % | Jumps | Poses a second | Cores |
|---|---|---|---|---|---|---|
| MOLA lidar odometry | 0.01 / 0.02 / 0.03 m | 0.05 m | 0.1 deg | 0 | 10.0 | 0.58 |
| RTAB-Map lidar odometry | 0.14 / 0.27 / 0.31 m | 0.19 m | 0.3 deg | 0 | 2.7 | 2.36 |
| RTAB-Map with loop closures | 0.03 / 0.14 / 0.21 m | 0.10 m | 0.4 deg | 0 | 2.4 | (same) |
| Target (1.4) | 0.10 / 0.25 m | 0.10 m | 1 deg | none over 0.5 m | | at most 2 |
| Today's 2D SLAM, live (step 1, another run) | 0.26 / 1.06 / 2.83 m | (barometer: 0.79 m) | | | | |

What it shows, and what it does not:
* Both 3D methods are far better than today's 2D SLAM on the same kind of flight.
* MOLA meets every target with a quarter of a core. RTAB-Map meets the pose targets only with its
  loop closures, and it misses the load target: it needs 2.36 cores and still handles only 2.7 of
  the 10 scans a second, at real time, with nothing else running.
* NOT shown: how they do with real sensor noise. The simulated lidar had no noise at all in this
  run, so every scan was exact and scan matching was easier than on a real drone. These errors
  are a lower bound. The IMU has noise (PX4's x500_base model).
* Lidar noise added since (`models/x500_survey`, `<noise>` in the gpu_lidar): Gaussian, 3 cm
  (1 sigma), the Ouster OS1 Rev7 datasheet's worst precision (best 0.5 cm). Gazebo uses one value
  at every distance, so the worst one is taken: it errs on the hard side. The value comes from the
  datasheet as quoted by web search; the PDF was not reachable to check. A real lidar has more
  faults than this noise (glass, shiny surfaces, motion blur): not simulated. The method is chosen
  on the runs with noise in gen1 .. gen3, not on this run. `./run compare` measures the noise in
  each recording, so a run shows whether it had noise.
* NOT shown: other warehouses (1.3 asks for the 3 development warehouses), and the take-off.
* The RTAB-Map rows are NOT trustworthy: the simulation was still running during the replay, in the
  same ROS domain with the same topic and frame names. RTAB-Map saw the live drone's transforms
  (2.5 million TF_OLD_DATA warnings) and the live cloud publisher. The replay now runs in its own
  ROS domain (42). The live simulation also took processor time, so RTAB-Map's 2.7 scans a second
  may be too low. MOLA reads the recording file directly and was not affected, except for its
  processor time. RTAB-Map must be replayed again.
* RTAB-Map from apt is built without libpointmatcher: its example's `Icp/Strategy 1` falls back to
  0 (PCL's ICP) with a warning. The comparison therefore tests RTAB-Map as installed, not the
  example as written.
* The optimized path of RTAB-Map (`rtabmap-final`) was scored wrongly in this run: RTAB-Map's
  mapPath gives all poses one time stamp. Fixed: each node now gets its own time (`info`).

* **Second result, gen2 with lidar noise** (run 20261216_100740; 100 s of survey, then both
  robots stopped early). `./run compare` measured 3.2 cm of range noise in the recording (the
  model sets 3.0 cm). In this flight today's 2D SLAM jumped about 4.4 m, the distance between two
  rack rows (4.43 m in gen2), between 40 and 70 s after the start of the survey: two aisles look
  the same in a flat cut (gap C5). The rover's 2D SLAM jumped about 4 m in the same way.

  | Result (gen2, noise) | Horizontal median / 95 % / largest | Height 95 % | Heading 95 % | Jumps | Poses a second | Cores |
  |---|---|---|---|---|---|---|
  | MOLA lidar odometry | 0.01 / 0.02 / 0.03 m | 0.01 m | 0.1 deg | 0 | 10.0 | 0.56 |
  | RTAB-Map lidar odometry | 0.01 / 0.07 / 0.08 m | 0.22 m | 0.1 deg | 0 | 3.4 | 1.89 |
  | RTAB-Map with loop closures | 0.01 / 0.02 / 0.04 m | 0.02 m | 0.1 deg | 0 | 3.4 | (same) |
  | Today's 2D SLAM, live, same flight | about 4.4 m after the jump | | | 1 (4.4 m) | | |

  What it shows: on the same recording, with noise, neither 3D method was fooled by the
  look-alike aisles. A 3D scan sees the racks' shelves, the roof and the ends of the aisles; the
  flat cut sees only two straight walls. MOLA again meets every target with about half a core.
  RTAB-Map (replayed this time in its own ROS domain, with nothing else running) meets the pose
  targets with its loop closures, at 1.89 cores and only 3.4 of 10 scans a second.
  What it does NOT show: a long flight (100 s only), gen1 and gen3, loop closure in MOLA (its
  lidar odometry has none; this flight was too short to drift). These stay open for step 5's
  tests and step 9.
* **Decision (2026-12-16, the user agreed): MOLA** for step 5, on the two results above. Reasons: it meets every
  target in both runs, it takes every scan, and it needs a quarter of the processor RTAB-Map
  needs. RTAB-Map stays as the second choice if MOLA drifts in long flights (it has loop
  closures). The remaining gen1 and gen3 recordings become a check, not a condition: steps 4 and
  5 can start now, and each later run with `RECORD_RAW=1` adds a comparison.

* **The recording** (`./run RECORD_RAW=1`): the survey also records `survey/raw` (MCAP, zstd):
  the 3D lidar cloud (`/drone/points`, Gazebo's time), the IMU (`/drone/imu/raw`), Gazebo's clock
  and the true pose (for the score only). Gazebo's IMU message carries the TRUE orientation, which
  no real IMU gives: `imu_without_truth` clears it, so only the gyro and the accelerometer are
  recorded. The colour and depth pictures are not in it yet (the camera can be added to RTAB-Map
  later, if the lidar alone misses the target).
* **The replay** (`./run compare RUN`):
  * MOLA: `mola-lidar-odometry-cli` with its pipeline `lidar3d-default.yaml` reads the recording
    directly. The lidar's mount (0.30 m above base_link) is given as a fixed pose.
  * RTAB-Map: `launch/compare_rtabmap.launch.py` while `ros2 bag play` plays the recording at real
    time, its Gazebo clock as `/clock`. The nodes and parameters are those of RTAB-Map's own 3D
    lidar example (`rtabmap_examples lidar3d.launch.py`), with the IMU, without deskewing (Gazebo's
    lidar has no skew) and without its window. `imu_filter_madgwick` estimates the IMU's
    orientation from the gyro and accelerometer. Three results: the lidar odometry, the pose with
    the loop closures at each moment, and the optimized path at the end.
* **The score** (`survey/compare.txt`): each method's first pose is placed on the true pose at
  that moment, the same for every method; after that only its own poses count. Then: horizontal,
  height and heading error (median, 95 %, largest), jumps above 0.5 m (a step that differs from
  the true step), gaps over 1 s, processor cores needed at real time, and the targets of 1.4 met
  and missed.

Known limits of this step:
* The recording starts when the survey starts, with the drone already at its flying height: the
  take-off is not in it. Step 5 will also need the take-off.
* The recording depends on today's flight, which flies on today's SLAM. A method is scored on the
  path the old method flew; that is fair to both candidates, but it is not a closed-loop test.
  Step 5 is that test.
* The values in `compare_rtabmap.launch.py` are the example's, not chosen for this warehouse. If a
  method misses the target, the first question is which part of it fails (odometry, loop closure,
  the IMU), not which value to change.
* Not verified: that the ROS packages install from apt on the user's computer, that Gazebo's IMU
  arrives on the topic named in `bridge_drone.yaml`, and that both methods run on the recording.

### Step 4 (B4): one clock

What: all nodes use Gazebo's time (`use_sim_time`, `/clock` from the bridge); the code no longer
rewrites the sensor times. Needed by step 5: a lidar-IMU method needs true sensor times. Risk:
PX4 SITL and MAVROS with Gazebo's time; check first.

Test: the timing part of step 1 falls to the size of one camera frame or less.

Status: built; first run 2026-12-16 (run 20261216_104334, gen1, SURVEY=1). Works: "sim: clock
arriving", "8 of 8", both MAVROS links, PX4 uses SLAM on both robots, the rover surveyed. The
drone crashed at 147 s and 153 s (Gazebo time), but NOT because of step 4:

* PX4's own log (`tools/px4why.py`): every SLAM pose reached PX4 21 to 29 ms after its moment,
  steady on both robots; PX4 accepted every pose until the crash. So MAVROS's time conversion on
  Gazebo's clock works. MAVROS logs "TM: Time jump detected" every 51.1 s on both robots; it had
  no effect on the pose times (cause not known; watched).
* The chain (`drone_truth.csv`, `tools/near_solid.py`): at 127 s slam_toolbox's heading went 11
  deg wrong, and its position about 0.8 m sideways (design gaps B1, C5: the 2D slice). PX4 flew
  on it, as it must. Nav2 kept its gap to the racks in the wrong position: the true gap to rack
  RB fell to 0.47 m at 146.4 s (the propeller tips reach about 0.5 m), the drone bounced off (31
  deg tilt, 2.9 m/s). At 152.4 s it struck rack RC (gap 0.36 m), fell to the floor and turned
  over. Our check ("PX4 has not followed the SLAM pose for 10 s") landed it at 162 s: too late,
  and blind to this case, as PX4 and SLAM agreed until the strike.
* What fixes it: step 5 (a 3D method; MOLA held the heading within 0.1 deg on the recorded gen2
  flight), step L (a scan that no longer fits the map says "unsure" before the drone flies on a
  wrong position), G1 (a gap kept to what the lidar sees now, in the drone's own frame, whatever
  the position).

Still to check: `./run timing` on a run with step 4 must say "one clock".

* `scripts/clock.sh` (a new part in the sim tab): ONE ros_gz_bridge for Gazebo's clock, from
  `/world/<world>/clock` to `/clock`. One only: two publishers of `/clock` can deliver an older
  time after a newer one, and a node that sees time go back clears its transforms.
* `survey_patrol/sim_clock.py`: `USE_SIM_TIME = True` in one place. Every launch file starts with
  its `SetParameter(use_sim_time)`, which reaches every node it starts (Nav2's container, MAVROS's
  included launch, slam_toolbox, robot_localization, AMCL, explore_lite, our nodes). MAVROS's
  config also gets it for `/**`. The four configs that said `use_sim_time: false` say true. The
  two `ros2 run` commands that stamp messages (the dispatcher, start_pose) pass
  `-p use_sim_time:=true`. Both recordings use `ros2 bag record --use-sim-time`.
* The sensors' own stamps are kept: `rover_scan` and `drone_frames` no longer put the arrival time
  on each scan; `wheel_odometry` takes the joint states' stamp. `truth_check` and
  `survey_mission` write the node's clock (Gazebo's time) in their files, not the computer's, so
  the truth rows and the message stamps are on one clock.
* `readiness` waits for the clock too ("sim: clock arriving (/clock)"; 8 checks, not 7).
* `./run timing` says "one clock" when the nodes ran on Gazebo's time.
* What does not change: the robots' behaviour, the maps, the tools' files. Runs from before keep
  working with the tools: their times are all on the computer's clock.
* `tests/test_clock.py` fails when a launch file, a config, a script or a node goes back to the
  computer's clock (checked: 8 of its 9 tests fail on the code before this step).

Unverified until the first run: MAVROS with `use_sim_time` (it turns PX4's times into ROS times;
PX4 SITL runs on Gazebo's clock, so it should fit); `ros2 bag record --use-sim-time` on Lyrical;
that SetParameter reaches the nodes of MAVROS's XML launch file (its config sets it as well).

### Step 5 (B): connect the chosen 3D method

What:

1. SLAM uses only the drone's own sensors: 3D lidar + IMU from Gazebo, not PX4's estimate. This
   breaks the circle (B3).
2. PX4 takes x, y, **height** and heading from SLAM (`EKF2_EV_CTRL` horizontal + vertical +
   heading, `EKF2_HGT_REF` vision; check on PX4 v1.17). The barometer is no longer the height
   source (B2). The rangefinder stays as an independent check of the height.
3. The flat maps for Nav2 and explore_lite are cut from the 3D map (B1).
4. The pictures and the shared map take SLAM's final, optimized poses. This replaces the
   correction code of PR #49.
5. When SLAM loses its place: PX4 holds on optical flow and the rangefinder, then lands. Tested.

Test: the targets of 1.4 on the 3 development warehouses.

Built in parts, each one checked in a run before the next. Each part changes one thing, so a
failure points at that part:

* **5a, MOLA flies the drone** (built 2026-12-16; gen1 passed in run 20261216_140256: a full
  survey, 82 pictures, landed on the dock, no crash; at the pictures 0.02 m median, 0.04 m 95 %,
  heading 0.7 deg 95 %; worst of the flight 0.20 m; `./run mapcheck` GOOD, 90 % of the walls
  within 0.09 m; floor known 75 %. Still to do: gen2 and gen3, and MOLA's processor load. The
  run before it, 20261216_134751, sat on the dock: drone_frames and slam_to_px4 got no message
  from MAVROS although matched, a startup race below this project's code (cause unknown; the
  next run was fine). Both nodes now say so after 10 s and make the subscription again
  (`survey_patrol/silent_topic.py`).) A shadow run, where MOLA only
  watches, was built first and then dropped: it compares and controls nothing, and the project
  builds only what the survey uses. Now:
  * MOLA gets only the drone's own sensors: `/drone/points` and `/drone/imu/raw` (Gazebo's true
    orientation removed). The lidar's and the IMU's mounts are fixed numbers, not read from the
    TF: the TF has PX4's tilt in it, and that would bring PX4's estimate back into MOLA (B3).
  * MOLA's pose, `drone/mola_map -> drone/mola_base_link`, becomes the drone's map position:
    `mola_frames` publishes `drone/map -> drone/odom` so that `drone/map -> drone/base_link` is
    MOLA's x, y and heading. Everything after it (slam_to_px4, Nav2, explore_lite, the survey)
    reads the same frames as before. MOLA's height and tilt are not used yet (5b).
  * `flat_map` makes the drone's 2D map, `/drone/map`, from the level lidar slice at MOLA's
    pose. It is a standard log-odds occupancy grid; it does no scan matching, so it cannot move
    the drone. This is item 3 in its simplest form (the slice, not a cut of MOLA's 3D map).
  * slam_toolbox no longer runs on the drone (`config/slam_drone.yaml` is deleted). The rover
    keeps it.
  * The survey stops the flat map once landed (`flat_map/freeze`), as it paused slam_toolbox.
  * The recording no longer has slam_toolbox's pose graph. MOLA's lidar odometry has no loop
    closure, so no pose is corrected later; the shared map keeps each keyframe as taken.

  Test: the drone flies a full survey in gen1, gen2 and gen3 with no crash; truth_check's
  error (`drone_truth.csv`, `./run timing`) meets the targets of 1.4; MOLA uses at most 2 of 16
  threads, and Gazebo stays at a real-time factor of 1.00. Not yet checked in a run: MOLA's live
  launch with these arguments on Lyrical (3.7.0); that MOLA publishes its pose in the TF under
  these frame names; that its map starts at the dock with heading 0 (truth_check assumes this);
  how long a drift without loop closure grows over a 10-minute flight.
* **5b, PX4 on MOLA's height:** `slam_to_px4` sends MOLA's height too. The height then comes
  from vision, no longer from the barometer (`EKF2_HGT_REF`), as in item 2.
* **5c, the flat map from MOLA's 3D map:** the 2D map for Nav2 and explore_lite is cut from
  MOLA's 3D map over a height band, so objects above and below the slice are in it (item 3,
  full form). Only if 5a's map misses obstacles that matter.
* **5d, the final poses:** the pictures and the shared map take MOLA's poses (item 4). If the
  drift of 5a is too large, a loop-closing step (MOLA's map tools) comes here.
* **5e, lost:** item 5, together with step L.

### Step L (H3): a robot knows when it is lost

What: each robot measures, all the time, how well what it sees fits its map, and how sure its
position method is:

1. The drone: the 3D method's own match quality (MOLA's ICP quality, from step 5).
2. The rover: how many lidar beams end on the map's walls (as `start_place` measures it now, but
   at every scan), and the spread of AMCL's particles.
3. Three states, published for every program to read: `sure`, `unsure`, `lost`. The limits come
   from the sensor's noise and the robot's size (rule 6), not from a run.
4. The reaction: `unsure`: slow down and stop taking new goals. `lost`: stop (the rover) or hold
   and then land (the drone, on optical flow and the rangefinder); no picture and no map update
   counts while lost. The robot then tries to find its place again (step R); when it cannot, it
   says so in the mission log.

Test: forced failures in the development warehouses: the robot is moved in Gazebo (kidnapped),
the lidar is blocked for 5 s, the robot is put in a look-alike aisle. Each time the state goes
to `lost` within 2 s, and the robot does not move on with a wrong position. Today's gen2 jump is
the first case: replayed from its recording, it must be flagged.

### Step R (H2, H4): the rover finds its place, from any start, in any layout

Part 0.5 replaces items 3 and 5 below: the rover uses AMCL on the drone's map, not its own SLAM.

What:

1. No start position is given to the rover. It finds its place on the drone's map by itself:
   global localization on the whole map, not a search within 3 m of a given point. Candidate
   ready-made methods (rule 5): AMCL's global start (particles over the whole map), and
   scan-to-map matching over the whole map (for example slam_toolbox's localization mode, or
   a 3D match against the drone's 3D map). Chosen by a comparison on recordings, as in step 3.
2. When several places fit equally well (look-alike aisles), the rover keeps all of them and
   drives a short way to look, until one fits clearly better. It never picks one at random.
3. Until it is sure (step L), the rover does not join the shared map and takes no goals; it
   reports "position unknown".
4. The drone: its map starts where it takes off, wherever that is; nothing in the drone uses a
   given dock position. The landing place is found from the map (the place it took off from).
5. The rover's own position while it drives: the 2D lidar alone jumped in gen2. The options
   are a match against the drone's 3D map at the rover's height band, the wheel odometry and the
   IMU as a check against sudden jumps, or a sensor that sees more (a 3D lidar or a depth
   camera). Decided by a comparison on recordings.

Test: in each development warehouse, the rover starts at random places that it is not told
(other walls, the middle of the floor, another room), 5 starts each. Each time it either finds its
true place within 0.25 m and 2 deg, or says "position unknown"; it never goes on with a wrong
place. Then the survey works as from the dock.

### Step 2b (H1, H2): building families and random starts

What: the generator makes more kinds of building, each with development and held-back maps:

1. the warehouse of today (racks);
2. long corridors with flat walls and few features;
3. a very large empty hall, where the walls are near the lidar's range;
4. rows of identical rooms;
5. L-shaped and U-shaped buildings;
6. small and cluttered spaces.

Each building also gets random starting places for each robot: not on one wall, not 4 m apart,
not facing one way. The robots get no hint of them. Each map passes the generator's checks (the
robots can reach every asset). The held-back maps of every family are used only by step 10.

Test: the whole run (survey, shared map, assets) in one development map of each family, from
random starts. Where a family fails, the failure is measured first (rule 1), then fixed for that
kind of place, never for that map.

### Step K (H5): every setting has a reason

What: a list of every setting in `config/` and the scripts, with its reason (robot, sensor or
task) and where the value comes from. A test fails when a setting is not in the list, or when a
setting names a place, a size or a time of one map. Values that were chosen from one run are
marked, measured again on all development maps, and changed or explained.

Test: the test passes; the user reads the list.

### Steps G1 to G4: obstacle avoidance (after step 5)

#### Step G1 (G6): measure how close the robots come to solid objects

What:

1. `./run clearance`: for each robot, the true path (Gazebo's truth) against the true solids of
   the warehouse description, in 3D. It prints the smallest distance between the robot's body and
   any solid, where it happened, and the time spent closer than a safety distance. A distance of
   0 is a collision. Truth only scores (1.2 rule 4).
2. The generator (step 2) adds obstacles that are outside today's bands, in every warehouse:
   objects hanging from the ceiling down into the drone's flying height, objects with a gap below
   them (a shelf edge, a table) at the rover's height, and low objects near the drone's take-off
   and landing places.

Test: the clearance of today's design in the 3 development warehouses. This measures the problem
before anything is changed (1.2 rule 1).

#### Step G2 (G1, G2, G5): the drone avoids obstacles in 3D

What: the drone's local costmap takes the whole 3D lidar cloud, not one slice: Nav2's voxel layer
(`nav2_costmap_2d`), from below the drone's body to above its rotors, with the height from the 3D
method of step 5, not from the barometer. The take-off and the landing check the space above and
below the drone. Going over or under an obstacle (G5) is decided after G1's measurement: if no
warehouse needs it, it stays out.

Test: no collision and no near miss in the 3 development warehouses, with G1's obstacles.

#### Step G3 (G4): an emergency stop for both robots

What: Nav2's collision monitor (`nav2_collision_monitor`) on each robot. It reads the raw sensor
data directly, not the map or the position, and slows the robot down or stops it when something
is inside a zone around its body. So it still works when the position is wrong.

Test: an object put in the robot's path during a run (a test that places it in Gazebo): the robot
stops before it touches the object, in each development warehouse.

**As built (step G3, 2026-12-18; the run test is open):**

* **Where it sits.** Nav2's collision monitor runs in each robot's Nav2 container, last in the
  lifecycle manager's list (as in nav2_bringup). Nav2's controller and its behaviours (the
  recoveries, and the dispatcher's unstick, which uses them) send their speeds to `cmd_vel_nav`.
  The monitor sends a safe speed on `cmd_vel`. The pilot reads only `cmd_vel`. So no speed from
  Nav2 gets to a pilot without the monitor. If the container stops, the pilot gets no command
  and stops the robot after 0.5 s. A lost rover is stopped by `rover_pilot` (step L).
* **What it reads.** The lidar directly, in the robot's own frame: not the map, not the position.
  So it works when the position is wrong. The rover: its 2D scan. The drone: the points of its 3D
  lidar from its lowest part to its highest part (`body.height` below the lidar's top), so it
  sees objects that the 2D slice for Nav2 does not.
* **One zone. All values come from `hardware.yaml`** (`hardware.collision_monitor`), so the same
  rule works on any robot size, any lidar and any building:
  - The outline: the body (rover: length x width; drone: a circle across the props) plus 3 x the
    lidar's noise. No position margin: the monitor works in the robot's frame, where the position
    error does not apply.
  - The action "approach": the monitor moves the outline ahead along the commanded speed. If the
    outline would reach a lidar point within the look-ahead time, the speed is cut to
    distance / look-ahead, and to 0 at the zone. A move away from a close object is not blocked,
    so a robot that stopped near a rack can still back out.
  - The look-ahead = top speed / braking (the new `limits.braking`, a guess for both robots
    today): the monitor never asks for harder braking than the robot can give.
  - Points inside the outline itself are left out (the "self" exclusion zone): they are the robot
    (the rover's pan-tilt, the drone's props) or something on the lidar. A covered lidar is step
    L's job: the rover says lost and stops.
  - No new scan for 5 lidar periods (0.5 s at 10 Hz): the robot stops. At least 3 points are
    needed: one or two stray readings do not stop it.
* **The zone lies inside Nav2's hard limit** (the body + `position_margin`). If it did not, Nav2
  would plan paths that the monitor then blocks, and the robot would stand still for good.
  `hardware.py` checks this. For the drone it made the position margin 0.10 m (3 x its lidar's
  0.03 m noise); its Nav2 radius is now 0.45 m.
* **Known gaps:**
  - Moves up and down (take-off, landing) do not go through `cmd_vel`: the monitor does not
    guard them (step G2 checks the space above and below).
  - The drone's lidar sees 22.5 deg up and down from its own height. Near the drone, the lower
    part of the zone's height is not seen (today: closer than 0.72 m). The lidar chosen in H0
    must cover it.
  - The rover's 2D lidar sees one height only (step G4).
  - A real lidar can hit the robot outside its outline (a cable, a mast at the edge). Measure it
    on the real robot (H0); the "self" zone can then get the real shape.
* **Test:** `tools/break_place.py block rover` and `block drone`: a solid box 0.3 m in front of
  the moving robot, so close that Nav2 cannot steer round it in time. It passes when the
  smallest gap stays above 0.01 m and the log shows "Robot to approach" or "Robot to stop"; in
  gen1, gen2 and gen3.

#### Step G4 (G3): the rover sees above its lidar

What: two parts.

1. For planning: the shared map already has the drone's 3D points from 0.1 to 0.7 m above the
   floor. G1's measurement shows whether this covers the rover's full height.
2. While it drives: a sensor that sees in front of the rover from the floor to its top. Which
   sensor is decided after G1's measurement. A candidate is a depth camera, whose points go into
   the rover's voxel layer and its collision monitor.

Test: no collision and no near miss for the rover in the 3 development warehouses, with G1's
obstacles.

### Step 6 (B4): each picture's pose at its own moment

What: the pose, tilt and height are looked up at the picture's time (wait for the pose if it is
not there yet), and the colour and depth pictures are paired by time.

Test: step 1's numbers again: the timing part is near zero.

### Step 7 (E1): measure each part of the asset error

What: for each detection, against the true asset: the pose error at the picture, the depth error
(measured distance against the true distance), the box error (the box against the asset's true
place in the picture), the class, and the merge of several views. `./run` prints which part is
the largest.

### Step 8 (E1): fix the largest part

What the measurement shows decides. Candidates: depth over the whole object, not one point;
several views combined (triangulation, with a check for outliers); the asset's place from the 3D
map of step 5.

### Step 9 (E2): train on several warehouses

What: training pictures from the 3 development warehouses, with changes in light, colours and
machine places. Test on the 2 held-back warehouses only.

### Step 10: the final test

All targets of 1.4 on the held-back maps of every building family (step 2b), from random starts,
with the settings frozen before the test.

## 1.4 Targets (proposals; the user decides)

| What | Target |
|---|---|
| Drone pose at the picture's moment | median 0.10 m or less, 95 % 0.25 m or less |
| Drone height at the picture's moment | 0.10 m or less (95 %) |
| Drone heading at the picture's moment | 1 deg or less (95 %) |
| Jumps | none above 0.5 m |
| Asset place | 0.5 m or less from the true place |
| Assets found | precision and recall 0.8 or more, each class |
| Collisions | none: the robot's body never touches a solid, in every development and held-back warehouse (G1's check) |
| Near misses | the robot's body never comes closer than 0.2 m to a solid, except on its dock |
| Emergency stop | the robot stops before an object put in its path, every time (G3's test) |
| Lost | a robot that is wrong by more than 0.5 m says `lost` within 2 s, every time; it never goes on with a wrong position (step L) |
| Any start | from a start it is not told, the rover finds its place within 0.25 m and 2 deg, or says "position unknown"; never a wrong place (step R) |
| Any building | every target here holds in every building family (step 2b), not only in the warehouse type |
| Load | the 3D method uses at most 2 of the 16 threads of the user's computer (Ryzen 7 7700X, 8 cores; Radeon RX 9060 XT; 96 GB), and Gazebo keeps the real-time factor of today (1.00) |

## 1.5 Unverified in part 1

* `rtabmap_ros` and `mola_lidar_odometry` install and run on the user's computer (they are in the
  Lyrical release list; nothing more is checked).
* PX4 v1.17 SITL and MAVROS work with `use_sim_time`.
* `nav2_collision_monitor` and the voxel layer of `nav2_costmap_2d` work with the robots' sensors
  (both are in the Lyrical release list, navigation2 1.5.3; nothing more is checked).
* The 0.2 m near-miss distance is a proposal: the user decides.
* Whether AMCL's global start, slam_toolbox's localization mode or a 3D match finds the rover in
  look-alike layouts: not tried. Step R compares them.
* Whether MOLA (or any 3D method) stays right in long flat corridors and large empty halls: not
  tried. These are the known hard cases for lidar matching; step 2b makes them.
* The 2 s limit for `lost` and the limits for `unsure` and `lost`: proposals; the user decides.
* The `EKF2_EV_CTRL` and `EKF2_HGT_REF` values for vision height on PX4 v1.17.
Checked since: Gazebo's IMU arrives on `/world/<w>/model/<m>/link/base_link/sensor/imu_sensor/imu`
(run 20261215_094443: 148502 IMU messages in 603 s). Gazebo's PosePublisher puts Gazebo's time on the true pose, and the bridge keeps it
(run 20261211_094222: `drone_truth_sim.csv` starts at Gazebo's 10.8 s).

# Part 2 (earlier): one shared map from the drone and the rover (option B)

This plan replaces the run-by-run tuning of steps 3 to 6. Each phase has a test. A phase is done
only when its test passes in a real run. When a test fails, the next change comes from a
measurement, not from a new number.

## 1. Why

Three faults came back in every run of step 6. They have one cause: the system had one flat map,
cut from the drone's 3D lidar at the flying height (1.5 to 2.3 m).

| Fault | Evidence | Cause |
|---|---|---|
| The rover is lost; viewing places are blocked | AMCL jumps of 0.4 to 0.8 m next to Pump 2; motor_1 never reached (runs 20261207_153237 to 20261208_085615) | Pumps (1.0 m), the conveyor (0.9 m), its motor (1.1 m), the pallets and the desk are not in the map. The rover's lidar (0.26 m) sees them. |
| The rover's odometry falls short | The wheels said 0.00 m/s while the rover moved 0.25 m/s (run 20261208_091036) | Skid steering slides in turns. Fixed apart (lidar odometry, PR #39; the EKF drops wheel speeds far from its own, PR #43). |
| Duplicate assets | 6 copies 0.5 to 1.5 m south of the true assets, two behind a wall; 3 false assets on a rack end (run 20261208_091036) | Every detection was put on the map, also where the map shows it cannot be. Not known yet: the drone's pose or the depth. |

## 2. The idea

* Both robots survey at the same time: the drone the upper levels (and the pictures), the rover
  the floor level. Each makes its own SLAM map; both maps are in one frame from the start.
* After the survey, one program builds the **shared map** from all the data:
  a 3D grid of occupied cells (voxels, 0.1 m) from the drone's 3D lidar, the drone's 2D map, and
  the rover's 2D map.
* Every later part reads the shared map: the rover's localization (AMCL), its Nav2, the
  dispatch's viewing places, and the screening's checks of the asset positions.
* An asset position that the geometry forbids is dropped (for example: behind a wall as seen
  from the camera). Some real assets can be lost that way; a false asset is worse than a missed
  one.

## 3. Frames

* One frame for everything: the drone's map frame. Its origin is the drone's dock (D1), facing
  east. The docks are fixed, measured points (maps/warehouse_docks.yaml), as in a real
  warehouse.
* The rover's odometry starts at the rover's dock in that frame (robot_localization
  `initial_state`, from `settings.py rover_start`). slam_toolbox starts its map at the odometry's
  pose, so the rover's SLAM map is in the drone's frame from the start, without a later jump.
* The anchor (run 20261208_100357 showed it is needed): the odometry creeps while the rover
  waits on its dock, so `initial_state` alone is not enough. Right before its SLAM starts, the
  `map_rover` part sets the odometry to the dock again (`start_pose`, robot_localization's
  `set_pose`), and then checks SLAM's first pose against the dock (`start_pose mode:=check`, a
  warning above 0.05 m). While all four wheels stand still, the EKF holds the pose (a
  zero-velocity update, `wheel/still`).
* After the survey, the shared-map program measures how well the two maps agree (scan matching
  on the walls both robots see) and corrects the rover map by that amount if the match is good.

## 4. The run with SURVEY=1 (what happens, in order)

Changed by step R (part 0.5): the rover no longer surveys.

1. Both robots start. The drone flies and explores (explore_lite). The rover stands on its dock.
2. The drone records its pictures and, at each keyframe, a thinned 3D lidar cloud with its
   origin (`survey/cloud`, `survey/cloud_origin`).
3. The drone goes back to its dock, lands and saves its map (`survey/map.yaml`).
4. The shared-map program (`python -m screening.shared_map <run> --rover-at x y`) builds
   `survey/shared/`:
   * `rover_map.yaml/.pgm`: the rover's map. Occupied: the drone's voxels at 0.1 to 0.7 m, less
     the rover itself on its dock. Free: where the drone's lidar hit the floor, and the rover's
     place. Unknown elsewhere.
   * `voxels.npz`: the occupied voxels (for the screening's checks).
   * `corrections.csv`: the drone's keyframe poses corrected against its final map.
   * `shared.txt`: the numbers for the run log.
5. `screening.start_place` finds the rover's place on that map near its dock with its lidar;
   the rover's localization starts there (map_server + AMCL).
6. The screening puts each detection on the map with the corrected pose, drops the ones the
   voxels forbid, keeps an asset only if 2 camera places at least 1 m apart saw it, and writes
   one line per view to `survey/views.csv`.
7. The dispatch and the report, as before, on the rover map.

With SURVEY=0 the rover drives on the newest saved `shared/rover_map.yaml` of the same
warehouse.

## 5. Phases and tests

| Phase | What | Test in a real run |
|---|---|---|
| 0. Measure | The drone gets a true-pose check (Gazebo's pose against the SLAM pose: `drone_truth.csv`). The screening writes `views.csv`. The drone records keyframe clouds. | One SURVEY=1 run: the CSVs say whether the duplicates come from the drone's pose or from the depth. |
| 1. Shared map | `screening/shared_map.py`: voxels, the drone's corrected poses, the rover's map from both robots. | The rover's map has the pumps, the conveyor, the motor, the pallets and the desk (`./run mapcheck` on it). |
| 2. Rover in the survey | The rover explores the floor while the drone flies; both maps in one frame. | `shared.txt`: the rover map and the drone map agree within 0.1 m on the walls. |
| 3. Geometric screening | Occlusion check against the voxels; 2 camera places at least 1 m apart. | No asset behind a wall; no duplicate. Precision and recall measured as they are. |
| 4. Dispatch on the shared map | AMCL and Nav2 on `rover_map.yaml`; the viewing places on it. | `./run` does the whole scenario unattended: every reachable suspect visited, the rover back on its dock, AMCL error below 0.3 m. |

### What run 20261208_100357 showed (the first SURVEY=1 run), and the order from there

* Both surveys ran at once and both robots went back to their docks (87 % and 85 % of the floor).
* The drone's SLAM pose was within 0.04 to 0.38 m of the truth for the whole flight (mostly
  0.1 m). It jumped to 0.92 m only at the landing (the lidar slice then is at the floor). So the
  drone's pose does not explain the asset errors of 1 to 3 m: the projection does (the depth at
  the box, or the box itself).
* The rover's map frame was 0.52 m off from the first second: the rover stood still on its dock,
  its pose read (0.313, 11.583) instead of (0, 12), and crept on at about 7 mm/s. The wheels said
  0 m/s, the lidar odometry 0.01 to 0.02 m/s (its noise), and the EKF took the mean. SLAM then
  started its map on that pose. AMCL after the survey added 0.2 to 0.3 m.
* No drone keyframe was recorded (a TF lookup fault in `survey_cloud`, fixed in PR #44).

Run 20261208_110328 (with the anchor) and `./run shared` on it showed: the anchor works (the
rover's map starts 0.011 m from its dock); each keyframe's own floor removes PX4's height drift
(0.42 m) from the rover's layer (`mapcheck` on the shared map: median 0.06 m, was 0.86 m); the
drone's SLAM pose at the keyframes was up to 2.6 m and 13 deg off in the middle of the flight,
while its final map is good. So the keyframe corrections are what places the pictures: they
must bring the poses near the final map (goal: 95 % within 0.3 m of the truth).

PRs #46 to #48 tried to find each keyframe's correction again: a scan match of its slice against
the drone's final map. On run 110328 that took the error from 0.32 / 1.56 / 2.64 m (median, 95 %,
largest) only to 0.25 / 1.02 / 2.64 m. This was the wrong method, and more tuning would not make
it right. The cause: SLAM already knows each correction. slam_toolbox moved its own past poses at
each loop closure (that is why its final map is good); the keyframes kept the pose of their
moment, and the match tried to guess, alone and with a 1 m reach, what SLAM had found with all
its scans. PR #49 reads SLAM's answer instead (slam_toolbox 2.10, Lyrical, publishes it):

* `new_node_event`: each new SLAM node's scan stamp and pose when it was added. slam_toolbox sets
  the TF map -> odom from that pose and keeps it until the next node.
* `pose_graph`: after each loop closure, every node's corrected pose.
* A keyframe or a picture was stamped through the TF of the last node before it, so it moves
  exactly as that node moved (`node_corrections`, `correction_at`). No match, no limits, no guess.
* For this the map is saved at the end: back on the dock, landed, the drone's SLAM takes no more
  scans (`pause_new_measurements`), then 6 s for its last map update, then the map. The map, the
  last pose graph and the keyframes are then one SLAM state. This also stops the pose running
  away on the dock (run 110328: 51 deg, then 190 m, as the rover drove past).

The check stays the same: `shared.txt` line 3 against Gazebo's truth, and the goal 95 % within
0.3 m. A run from before PR #49 has no SLAM poses: `./run shared` on it moves no keyframe.

Run 20261208_152130 (after PR #49) showed:

* The drone's keyframes are now as good as its map. SLAM moved its own poses by at most 0.12 m.
  The error left against Gazebo (median 0.18 m) is the same at every speed and standing still:
  the drone's whole map frame is about 0.12 m and 0.3 deg from Gazebo's (`mapcheck` best fit
  (-0.09, +0.07) m). It is not in the keyframes, and the truth check is not late (the error
  along the path at 0.3 to 0.6 m/s: -0.01 m). The drone's map passed (`GOOD`).
* The rover's SLAM jumped 2.2 m in one scan (15:31:36.3 to 36.8, at 0.48 m/s, odometry normal)
  in the aisle between racks RB and RC, and kept the error. Only a loop closure moves its pose
  that far in one scan. The rover then drew its walls a second time, 1 to 2 m off; the shared
  map took them; AMCL started from SLAM's last pose and the whole dispatch was 2.1 m off.
  Nothing checked the rover's data: the whole-map fit stayed at median 0.05 m.

The fault is not that the rover maps: it is that its data was trusted without a check. The rule
from here, for any building: **the drone's map is the reference** (its truth check passed in
every run); the rover takes part in the mapping, and its data is checked against the drone's
before it is used:

* Check 1 (`./run shared`, `shared.check_squares`): the rover's map against the drone's walls at
  0.1 to 0.7 m, in 10 m squares. A square fails when less than half of its rover walls have a
  drone wall within 0.3 m; the rover's walls, free floor and track in it are left out (the
  drone's data still fills it). A square where the drone saw nothing is kept and marked "not
  checked". `shared.txt` lists both.
* Check 2 (`screening/start_place.py`, at the switch from SLAM to AMCL): the rover finds its
  place on the shared map with one lidar scan, within 3 m and 15 deg of the pose its SLAM ended
  with. AMCL starts there. SLAM's pose is kept unless another place fits clearly better (15 %
  more of the scan on walls): many places in a warehouse look alike.
* The values (10 m, 0.3 m, half; 3 m, 15 deg, 15 %) are general rules for "agrees with the
  reference", not measured from this warehouse; they are choices and are listed here.
* The rover's loop closures stay on. One jump does not show whether they help or hurt over a
  survey; the next runs' `rover_truth.csv` shows it.

Not solved by this: after a jump the rover's later data is lost, and on its way back to its dock
it can still miss the dock (it drives on its wrong pose); check 2 corrects it only at the switch.

The order from here, one pull request each, each tested in a real run:

1. The rover's anchor and the zero-velocity update (section 3). Test: `rover_truth.csv`'s first
   rows within 0.05 m; the error during the survey stays small; `./run mapcheck` on the rover's
   map shows no global shift.
2. The error of each detection against the true asset in `views.csv` (`./run screen` on a
   survey): is a wrong place from the depth, from the box, or a wrong class?
3. One localizer for the rover for the whole run: its SLAM during the dispatch too, with the
   drone's data as a costmap layer in Nav2 (no AMCL, no switch).

All phases are built together (they need each other's data), but each has its own test and its
own lines in the run log of [DEVELOPMENT.md](DEVELOPMENT.md).

## 6. What is not in this plan

* A second drone (option C): it adds a third PX4, SLAM and Nav2 to the computer, has little room
  above 2 m (pipes at 4.5 and 5.0 m, racks 6.5 m), and does not fix the floor map.
* Tuning the merge radius or AMCL numbers against this warehouse's true asset list.

## 7. Open decisions

* The spec's test for the screening asks for precision and recall of at least 0.8. With
  "a false asset is worse than a missed one" recall can fall below 0.8. The score shows both;
  whether the spec's number changes is your decision.
* The spec's order (the drone surveys, then the rover patrols) changes: the rover also surveys.

## 8. Unverified

The code is built and its tests pass, but these points are proven only by a real run:

- slam_toolbox puts the rover's first node at its odometry pose (run 20261208_100357: the map
  started at the crept odometry pose, so this holds).
- robot_localization's `set_pose` service resets the rover's pose to the dock, and the
  zero-velocity update stops the creep on the dock.
- slam_toolbox 2.10's `new_node_event` and `pose_graph` are in the user's installed version and
  are recorded (checked in the Lyrical release list and the source, not on the user's computer);
  `pause_new_measurements` stops its scans; one node's correction moves the keyframes after it
  to within the final map's error (only the arithmetic is tested; a run shows it).
- Check 2 finds the rover's place from one scan on its dock (only tested with made-up scans; a
  run shows it). A place out of its reach (more than 3 m off) is not found: it says "no fit".
- A keyframe stamped in the short time between a scan and SLAM's processing of it was made with
  the node before; it takes the newer node's motion. The two differ only at a loop closure.
- Smac 2D takes a change of `GridBased.allow_unknown` while it runs.
- `sensor_msgs_py` is installed with ROS.
- The rover's explore time and the CPU load with both surveys at once.
- The gap in PX4's vision position while the rover switches from SLAM to AMCL.
- Whether the asset places were off from SLAM's pose or from the depth (`views.csv` and
  `drone_truth.csv` show it).
