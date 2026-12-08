# Debugging

The commands to find out what went wrong in a run, what each one tells, and when to run it.
Every command here was used on real runs (step 1 to step 6). The faults they found are in
[DEVELOPMENT.md](DEVELOPMENT.md) ("What failed and why"). Screening and training have their own
table: [TRAINING.md](TRAINING.md#debugging).

Rules for all commands:

- Run them as your own user. **Do not use sudo**: the logs are yours, and sudo runs another
  user's environment (no ROS, other paths).
- A log file is not a command. To read part of it, use `grep` or `tail`, e.g.
  `grep truth_check ~/survey_logs/latest/loc_rover.log | tail -30`, not
  `~/survey_logs/latest/loc_rover.log | tail -30`.
- `ros2 ...` commands need ROS 2 and the workspace: run them in `./run shell`. `gz ...` commands
  work in any terminal of the PC that runs the simulation.
- "While the run is open" means the simulation still runs (before `./run stop`). The log commands
  also work after `./run stop`: `~/survey_logs/latest` is the last run.

## Contents

1. [First steps](#1-first-steps)
2. [The logs](#2-the-logs)
3. [The scenario tab's rover lines](#3-the-scenario-tabs-rover-lines)
4. [The rover's position: truth_check](#4-the-rovers-position-truth_check)
5. [The rover's odometry](#5-the-rovers-odometry)
6. [PX4 and MAVROS](#6-px4-and-mavros)
7. [Nav2](#7-nav2)
8. [Gazebo](#8-gazebo)
9. [The drone and the survey](#9-the-drone-and-the-survey)
10. [ROS 2 discovery and the network](#10-ros-2-discovery-and-the-network)
11. [The map](#11-the-map)

## 1. First steps

| Command | What it tells | When to run it |
|---|---|---|
| `./run doctor` | Checks the install (ROS, Gazebo, PX4, the venv, the UDP buffer limits, the YAML settings) and says what to fix. | After `./run setup`, after `git pull` with new packages, and first when a run does not start. |
| `./run logs 80` | The last 80 lines of every part of the run, in one piece, with each part's state (running, or `### STOPPED (exit N)`). | First, when a run stops or a part fails. Paste it into the chat. A larger number gives more lines. |
| `./run stop` | Stops every part and checks that nothing is left. | Before every new run, and before `git pull`. |
| `ps -eo pid,args \| grep -E '__ns:=/(drone\|rover)'` | ROS nodes still alive. Only the grep line itself must show. | After `./run stop`, when a new run behaves oddly (old nodes still answer). |
| `./run ci` | The local tests (unit tests, lint, settings). | After a change to the code, before a real run. It refuses to run while a simulation is open. |

## 2. The logs

Each run writes its logs to `~/survey_logs/<date_time>/`. `~/survey_logs/latest` is the last run.
One file for each part:

| File | The part | Look here for |
|---|---|---|
| `sim.log` | Gazebo and the two PX4s | Gazebo start errors, PX4 messages ("Attitude failure", failsafes) |
| `bridge_drone.log`, `bridge_rover.log` | ros_gz_bridge | "Creating GZ->ROS Bridge" lines: which Gazebo topic goes to which ROS topic |
| `link_drone.log`, `link_rover.log` | MAVROS | the link to PX4 |
| `slam_drone.log` | the drone's SLAM, EKF, slam_to_px4 | "Node not found", SLAM against PX4 position |
| `flight_drone.log` | the drone's Nav2 and pilot | take-off, landing, holds |
| `survey_drone.log` | explore_lite, the survey, the recording (SURVEY=1 only) | frontiers, "survey done", the saved map |
| `loc_rover.log` | the rover's map_server, AMCL, EKF, wheel_odometry, scan_odometry, slam_to_px4, truth_check | the rover's position and odometry (sections 4, 5) |
| `drive_rover.log` | the rover's Nav2 (one component container) and rover_pilot | goals, behaviors (spin, drive_on_heading), the pilot's mode |
| `readiness.log` | the readiness check | which part is not ready yet |
| `mission.log` | screening, the dispatch, the report | the same lines as the scenario tab (section 3) |
| `screening.log`, `report.log` | `python -m screening.screen` and `.report` | screening and report errors |
| `build.log` | colcon | build errors (`./run` builds first) |
| `gazebo_window.log` | Gazebo's window | window and rendering errors |

| Command | What it tells | When to run it |
|---|---|---|
| `grep "rover:" ~/survey_logs/latest/mission.log \| head -25` | The rover's dispatch from the start: each asset, close-up, failure and retry. | When the scenario tab has scrolled past the start. |
| `grep -h "Collision\|spin\|Spin" ~/survey_logs/latest/*.log \| tail -20` | Nav2's behaviors: which spin or drive ran, and why it stopped ("Collision Ahead", "Exceeded time allowance"). | When the scenario tab says "the turn did not finish" or "the drive away did not finish". |
| `grep -h "mode\|OFFBOARD\|failsafe\|Failsafe" ~/survey_logs/latest/drive_rover.log \| tail -20` | The rover pilot's states: waiting for the map position, OFFBOARD and armed, "Nav2 asked to drive backwards". | When the rover does not move, or moves when it should stand. |
| `grep -h "truth" ~/survey_logs/latest/*.log \| head -20` | The truth bridge line and truth_check's first lines. | When truth_check says "no pose ... from Gazebo". |

## 3. The scenario tab's rover lines

What the dispatch's lines mean, and what to run next.

| Line | Meaning | Next |
|---|---|---|
| `Start occupied` (error 205), "Nav2 says the rover stands in an obstacle at (x, y)" | Nav2's global costmap has an obstacle (cost 253 or more) where Nav2 thinks the rover is. Either the rover truly touches something, or its map position is wrong. The dispatcher clears the costmaps, then turns to the most open side and drives up to 0.5 m. | Compare with Gazebo: section 4. If "nearest hit" in the line is more than 1 m, nothing is near the rover: the map position is wrong. |
| `no valid path found`, `Resulting plan has 0 poses in it` | The planner found no path from the rover's map position to the viewing place. | Section 4 (a wrong position gives this), then the place itself (too close to a machine). |
| `Failed to make progress`, `Controller patience exceeded` | The rover drove but did not get nearer to the goal (blocked, or the goal is in an obstacle the lidar sees). | `./run view rover`: look at the costmap around the goal. |
| `the turn did not finish (status 6)` | Nav2's spin was aborted (status 6 = ABORTED). | Section 2: the spin lines tell "Collision Ahead" or "Exceeded time allowance". |
| `not back on its dock` | The drive home failed; the line gives Nav2's reason. | As above, by the reason. |
| `could not reach <asset>: no close-up` | All 3 viewing places of the asset failed. The report shows it as "not checked". | The lines before it give the reasons. |

## 4. The rover's position: truth_check

truth_check compares the rover's map position (AMCL + robot_localization) with Gazebo's true pose
of the rover, in the map's frame. Diagnosis only: nothing drives on it. It writes
`~/survey_logs/latest/rover_truth.csv` with these columns:

| Column | Meaning |
|---|---|
| 1 `t` | time (s, PC clock) |
| 2-4 `true_x, true_y, true_yaw` | Gazebo's pose (m, m, rad) |
| 5-7 `amcl_x, amcl_y, amcl_yaw` | the map position |
| 8 `error_m`, 9 `error_deg` | the distance and heading difference |
| 10 `true_speed` | from Gazebo's poses, m/s |
| 11 `wheel_speed` | from the wheels (wheel_odometry), m/s |
| 12 `scan_speed` | from the lidar (scan_odometry), m/s |

| Command | What it tells | When to run it |
|---|---|---|
| `grep truth_check ~/survey_logs/latest/loc_rover.log \| tail -5` | Every 10 s: "AMCL error X m, Y deg (worst Z m)". | About 1 minute into a run: truth_check works. |
| `grep truth_check ~/survey_logs/latest/loc_rover.log \| grep -v INFO \| tail -20` | The WARNING lines: the error was above 0.5 m, with both positions and the three speeds. | After a run, always. |
| `wc -l ~/survey_logs/latest/rover_truth.csv` | How many comparisons (2 each second). Only 1 line (the header): no comparison was made. | After a run. |
| `head -4 ~/survey_logs/latest/rover_truth.csv` | The start: on the dock both positions must be the same. If not, truth_check's map origin is wrong. | Once, when the errors look like a fixed offset. |
| `tail -3 ~/survey_logs/latest/rover_truth.csv` | Where the rover stopped, truly and in the map. The dock D4 is map (0, 12). | After a run, to see if the rover is on its dock. |
| `sort -t, -k8 -g ~/survey_logs/latest/rover_truth.csv \| tail -5` | The 5 largest errors. | After a run. |
| `awk -F, 'NR>1{dx+=$5-$2; dy+=$6-$3; n++} END{printf "mean dx %.2f dy %.2f over %d\n", dx/n, dy/n, n}' ~/survey_logs/latest/rover_truth.csv` | The mean offset of the map position. A steady offset of some 0.1 m is the map; a large one is AMCL. | When the errors look alike everywhere. |
| `awk -F, 'NR==1{next} {r[NR]=$0} $8>1 && !f{f=NR} END{for(i=f-12;i<=f+12;i++) if(i in r) print r[i]}' ~/survey_logs/latest/rover_truth.csv` | 6 s before and after the error first went above 1 m: what the rover did when AMCL lost it. | When the error grew to metres. |
| `awk -F, '$1>=T1 && $1<=T2' ~/survey_logs/latest/rover_truth.csv` | All rows between two times (put the times from a log line in for T1, T2). | To look at one event closely. |

If truth_check says "no pose of ... from Gazebo on truth/pose in 30 s", check the topic in
section 8.

## 5. The rover's odometry

The EKF (robot_localization) fuses the wheels' speed, the lidar's speed (scan matching) and the
IMU's turn rate. AMCL corrects it with the lidar on the map. If the odometry misses motion, AMCL
loses the rover.

| Command | What it tells | When to run it |
|---|---|---|
| `awk -F, 'NR>1 && $10>0.15 && $11<$10/2' ~/survey_logs/latest/rover_truth.csv \| wc -l` | How many times the wheels gave less than half of the true speed (slip). | After a run, when the map position was lost. |
| `awk -F, 'NR>1 && $10>0.15 && ($12<$10/2 \|\| $12>$10*2)' ~/survey_logs/latest/rover_truth.csv \| wc -l` | The same for the lidar odometry. Should be near 0. | After a run. |
| `grep -c "scan match rejected" ~/survey_logs/latest/loc_rover.log` | How often scan matching found no good match (then the wheels count alone). A few are normal. | After a run. |
| `ros2 topic echo --once /rover/joint_states` | The four wheel joints: position (rad since the start) and velocity (rad/s). Left wheels motor_0, motor_1 (+ = forward); right motor_2, motor_3 (- = forward). Wheel radius 0.0686 m. | While the run is open, when the wheel speed looks wrong. Very different left and right totals mean much slip. |
| `ros2 topic hz /rover/scan/odometry` | The lidar odometry's rate: the same as the lidar's (`ros2 topic hz /rover/localization/scan`). | While the run is open, when the lidar speed column is `nan`. |
| `ros2 topic echo --once /rover/odometry/filtered` | The EKF's output, which Nav2 reads. | While the run is open. |

A test of the odometry (it moves the rover: run it only when the dispatch has ended):

1. `timeout 5 gz topic -e -t /r1_rover_survey_2/pose -n 1 | grep -A4 "position\|orientation"`
2. In `./run shell`:
   ```
   ros2 action send_goal /rover/spin nav2_msgs/action/Spin "{target_yaw: 3.14, time_allowance: {sec: 30}, disable_collision_checks: true}" > ~/spin.txt 2>&1 &
   sleep 3; timeout 2 ros2 topic echo /rover/joint_states --field velocity | head -12
   wait; tail -5 ~/spin.txt
   ```
3. Step 1 again.

A turn on the spot should not move the rover. Run 20261207_154321: it moved 3.1 m while the
wheels gave 0.07 m/s; this proved the slip and led to the lidar odometry.

## 6. PX4 and MAVROS

| Command | What it tells | When to run it |
|---|---|---|
| `ros2 topic echo --once /rover/mavros/state` (or `/drone/...`) | MAVROS's link to PX4: `connected`, `armed`, `mode` (OFFBOARD, AUTO.LAND, ...). | When a robot does not move, or moves when it should stand. |
| `ros2 topic echo --once /rover/pilot/state` (or `/drone/...`) | The pilot's state: waiting, flying or driving, landed ... | Same. |
| `ros2 topic echo --once /rover/slam/px4_agrees` (or `/drone/...`) | True when PX4 uses the map (SLAM or AMCL) position we send it. The pilots wait for this before OFFBOARD. | When a pilot says "waiting until PX4 uses the map position". |
| `grep slam_to_px4 ~/survey_logs/latest/loc_rover.log \| tail -20` | "PX4's position is X m and Y deg from the SLAM pose": PX4 and the map position disagree. Large values show jumps of the map position. | When the map position jumped. |
| `ros2 service call /drone/land std_srvs/srv/Trigger` | Lands the drone (PX4's AUTO.LAND). | When the drone must come down now. |
| `ros2 service call /drone/takeoff std_srvs/srv/Trigger` | Takes off again. | After a manual landing. |

## 7. Nav2

| Command | What it tells | When to run it |
|---|---|---|
| `./run view rover` | RViz on the rover: the saved map, the lidar, the costmaps, the plan. "2D Goal Pose" sends the rover to a click. | To see where Nav2 thinks the rover is, and what blocks it. |
| `./run view` | RViz on the drone. | During the survey. |
| `ros2 node list` | The ROS nodes. A node that shows twice (for example `/rover/lifecycle_manager_navigation`) is an old process still alive. | When Nav2 does not become active. Then `./run stop` and the `ps` check in section 1. |
| `ros2 action list` | Nav2's action servers (navigate_to_pose, spin, drive_on_heading ...). | When the dispatch says a server is not there. |

## 8. Gazebo

| Command | What it tells | When to run it |
|---|---|---|
| `gz topic -l \| grep -i pose` | Gazebo's pose topics. The rover's true pose is on `/r1_rover_survey_2/pose` (its PosePublisher). | When truth_check gets no pose. |
| `gz topic -i -t /r1_rover_survey_2/pose` | Who publishes and who subscribes. "No publishers" means a wrong topic name. | Same. |
| `timeout 5 gz topic -e -t /r1_rover_survey_2/pose -n 1` | The rover's true pose now. For an upright rover, orientation x and y are near 0 and position z is about 0.05. | To see where the rover truly is, or if it tipped over. Run it twice, 10 s apart, to see if it moves. |
| `timeout 10 gz topic -e -t /world/warehouse/pose/info -n 1 \| head -5` | Any message from Gazebo: the simulation runs. | When a `gz topic -e` prints nothing. Nothing here: the simulation is stopped or paused. |
| `gz model -m <name> -p` | A model's pose (e.g. a dock or the drone). | To check a position by hand. |

## 9. The drone and the survey

| Command | What it tells | When to run it |
|---|---|---|
| `ros2 topic hz /drone/points` | The 3D lidar (about 10 Hz). | Sensors check, step 1. |
| `ros2 topic hz /drone/camera/image_raw`, `/drone/camera/depth` | The cameras. | Same. |
| `ros2 topic hz /drone/scan` | The lidar slice the map is made of (10 Hz). | When the map does not grow. |
| `ros2 topic echo /drone/survey/events` | The survey's story. | During the survey. |
| `ros2 topic echo --once /drone/explore/status` | explore_lite: exploring or complete. | When the survey seems to stop. |
| `ros2 topic hz /drone/survey/camera_pose` | Survey pictures (one each metre flown). | When the survey has few pictures. |
| `ros2 topic pub --once /drone/explore/resume std_msgs/msg/Bool '{data: false}'` | Stops exploring. | To end the survey early. |
| `ros2 bag info ~/survey_logs/latest/survey/bag` | The recording: topics, number of pictures. No `metadata.yaml` means the recording was not closed (`ros2 bag reindex` rebuilds it). | After the survey. |

## 10. ROS 2 discovery and the network

| Command | What it tells | When to run it |
|---|---|---|
| `nstat -az UdpRcvbufErrors` | UDP packets lost in full socket buffers. Millions mean ROS processes lose each other ("Node not found", "action server not available"). | When parts do not find each other. `./run doctor` checks the buffer limits. |
| `ros2 service list` | The services the processes see. | When a part waits for a service. |

## 11. The map

| Command | What it tells | When to run it |
|---|---|---|
| `./run mapcheck` | How well the newest saved map matches the true warehouse (`./run mapcheck <map.yaml>` for another one). | After a survey, or when the rover's position is wrong everywhere. |
| `./run report [RUN]` | Writes the HTML report of the last (or a given) run again. | When the report is missing or old. |
