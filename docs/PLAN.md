# Plan: one shared map from the drone and the rover (option B)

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

1. Both robots start. The drone flies and explores (explore_lite, as before). The rover explores
   the floor at the same time (slam_toolbox mapping, explore_lite, Nav2).
2. The drone records its pictures and, at each keyframe, a thinned 3D lidar cloud with its
   origin (`survey/cloud`, `survey/cloud_origin`).
3. Each robot goes back to its dock. The drone lands. The rover saves its map
   (`survey/rover/map.yaml`), its driven track (`survey/rover/track.csv`) and its end pose.
4. The shared-map program (`python -m screening.shared_map`) builds `survey/shared/`:
   * `rover_map.yaml/.pgm`: the rover's map. Occupied: the rover's own map, plus the drone's
     voxels at 0.1 to 0.7 m. Free: where the rover drove or its lidar saw free floor, or where
     the drone's lidar hit the floor. Unknown elsewhere.
   * `voxels.npz`: the occupied voxels (for the screening's checks).
   * `corrections.csv`: the drone's keyframe poses corrected against its final map.
   * `shared.txt`: the numbers (map agreement, corrections) for the run log.
5. The rover's localization starts on `rover_map.yaml` (map_server + AMCL), at its end pose.
6. The screening puts each detection on the map with the corrected pose, drops the ones the
   voxels forbid, keeps an asset only if 2 camera places at least 1 m apart saw it, and writes
   one line per view to `survey/views.csv`.
7. The dispatch and the report, as before, on the shared map.

With SURVEY=0 the rover drives on the newest saved `shared/rover_map.yaml` (or, for an older
survey without it, on `map.yaml`).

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
