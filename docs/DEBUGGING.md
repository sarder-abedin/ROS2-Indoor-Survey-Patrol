# Debugging

The commands to find out what went wrong in a run. For each command: when to run it, what its
output looks like, and how to read it. Every command here was used on real runs (step 1 to
step 6). Example outputs come from those runs, sometimes shortened or rounded; where no run
gave one, the example shows only the format, with <placeholders>. The faults they found are in
[DEVELOPMENT.md](DEVELOPMENT.md) ("What failed and why"). Screening and training have their own
table: [TRAINING.md](TRAINING.md#debugging).

Rules for all commands:

- Run them as your own user. **Do not use sudo**: the logs are yours, and sudo runs another
  user's environment (no ROS, other paths).
- A log file is not a command. To read part of it, use `grep` or `tail`, e.g.
  `grep truth_check ~/survey_logs/latest/odom_rover.log | tail -30`, not
  `~/survey_logs/latest/odom_rover.log | tail -30`.
- Copy a command exactly. A character added at the end (e.g. a full stop after a file name)
  gives "No such file or directory".
- `ros2 ...` commands need ROS 2 and the workspace: run them in `./run shell`. `gz ...` commands
  work in any terminal of the PC that runs the simulation.
- "While the run is open" means the simulation still runs (before `./run stop`). The log commands
  also work after `./run stop`: `~/survey_logs/latest` is the last run.
- Times: the logs give seconds since 1970 (e.g. `1796654705`); the scenario tab gives the clock
  (15:45:05). In these runs 1796652603 was 15:10:03: add or subtract the difference.

## Contents

1. [First steps](#1-first-steps)
2. [The logs](#2-the-logs)
3. [The scenario tab's rover lines](#3-the-scenario-tabs-rover-lines)
3b. [`./run real <machine>` (steps S2 and D)](#3b-run-real-machine-steps-s2-and-d-docsdeploymentmd)
4. [The rover's position: truth_check](#4-the-rovers-position-truth_check)
5. [The rover's odometry](#5-the-rovers-odometry)
6. [PX4 and MAVROS](#6-px4-and-mavros)
7. [Nav2](#7-nav2)
8. [Gazebo](#8-gazebo)
9. [The drone and the survey](#9-the-drone-and-the-survey)
10. [ROS 2 discovery and the network](#10-ros-2-discovery-and-the-network)
11. [The map](#11-the-map)
12. [The shared map (docs/PLAN.md)](#12-the-shared-map-docsplanmd)

## 1. First steps

### `./run doctor`

- **When:** after `./run setup`; after `git pull` when new packages came; first when a run does
  not start.
- **Output** (format): one line for each check, then a summary:
  ```
    ok       Gazebo Jetty <version> (<where>)
    PROBLEM  UDP buffer limit net.core.rmem_max is 212992, under 4 MiB: ROS 2 loses packets
             fix: sudo sysctl -w net.core.rmem_max=4194304 (and add it to /etc/sysctl.d/ to keep it)
  1 problem(s). Run the fix commands above (or ./run setup, which does them all), then ./run doctor again.
  ```
- **How to read it:** `ok` is fine. `PROBLEM` must be fixed: run the `fix:` command under it.
  `WARN` works but is worth fixing (`do:`). "All green: ./run is ready." means nothing is
  missing.

### `./run logs 80`

- **When:** first, when a run stops or a part fails. Paste the output into the chat.
- **Output:** for each part of the run, a header and its last 80 lines:
  ```
  ==== ./run logs: /home/<you>/survey_logs/20261207_154321 (the run is open) ====
  ---------------- odom_rover: running ----------------
  ...
  ---------------- mission: ### STOPPED (exit 0) ###
  ```
- **How to read it:** each header gives the part's state. `running`: still going.
  `### STOPPED (exit 0)`: ended normally. `### STOPPED (exit N)` with N not 0: that part
  failed; its last lines give the reason. `(ended with the run)`: the run is closed. A larger
  number (`./run logs 200`) gives more lines.

### `./run stop`

- **When:** before every new run, and before `git pull`.
- **Output:** `Everything is stopped.`
- **How to read it:** that line means nothing is left. "Something is still running:" lists
  processes it could not stop; stop them with `kill -9 <pid>` and run `./run stop` again.

### `ps -eo pid,args | grep -E '__ns:=/(drone|rover)'`

- **When:** after `./run stop`, when a new run behaves oddly.
- **Output:** good: only the `grep` line itself.
- **How to read it:** any other line is a ROS node of an earlier run that is still alive. It
  still answers on the network and can confuse the new run (for example a node that shows twice
  in `ros2 node list`). Stop it with `kill <pid>`.

### `./run ci`

- **When:** after a change to the code, before a real run.
- **Output:** each job and its result; the test count (e.g. `165 passed`).
- **How to read it:** every job must pass. A failed job prints the failing test and why. It
  refuses to run while a simulation is open: `./run stop` first.

## 2. The logs

Each run writes its logs to `~/survey_logs/<date_time>/`. `~/survey_logs/latest` is the last run.
One file for each part:

| File | The part | Look here for |
|---|---|---|
| `sim.log` | Gazebo, the drone's PX4, the rover's spawn | Gazebo start errors, PX4 messages ("Attitude failure", failsafes), "Gazebo did not spawn the rover" |
| `bridge_drone.log`, `bridge_rover.log` | ros_gz_bridge | "Creating GZ->ROS Bridge" lines: which Gazebo topic goes to which ROS topic |
| `link_drone.log` | MAVROS (the drone only: the rover has no PX4) | the link to PX4 |
| `slam_drone.log` | the drone's SLAM, EKF, slam_to_px4 | "Node not found", SLAM against PX4's position |
| `flight_drone.log` | the drone's Nav2, its emergency stop (collision monitor) and pilot | take-off, landing, holds; `grep collision_monitor`: "Robot to ..." (step G3) |
| `survey_drone.log` | explore_lite, the survey, the recording (SURVEY=1 only) | frontiers, "survey done", the saved map |
| `slam_drone.log` (truth_check) | the drone's true-pose check | `grep truth_check`: how far the SLAM pose is from Gazebo's (section 12) |
| `odom_rover.log` | the rover's EKF, wheel_odometry, scan_odometry, truth_check | the rover's odometry and its position error (sections 4, 5) |
| `map_rover.log` | the rover's map frame: with SURVEY=1 it waits for the drone's survey, builds the rover map, finds the rover's place (start_place); then map_server + AMCL and localization_check (step L) | the `shared:` and `start_place:` lines, "The shared map FAILED", "AMCL on ... at x" (section 12); `grep "localization:"`: sure / unsure / lost and why, the share on walls every 10 s (points inside the rover's footprint left out) |
| `shared_map.log` | `python -m screening.shared_map` | shared-map errors (section 12) |
| `drive_rover.log` | the rover's Nav2 and its emergency stop (collision monitor), in one component container, and rover_pilot | goals, behaviors (spin, drive_on_heading), the pilot's mode; `grep collision_monitor`: "Robot to ..." (step G3) |
| `readiness.log` | the readiness check | which part is not ready yet |
| `mission.log` | the ground PC's part: screening, the hand-over to the rover, the report | the same lines as the scenario tab (section 3) |
| `dispatch_rover.log` | the rover's dispatch (`survey_patrol dispatcher`) | the visits, the close-ups, "Nav2 did not move the rover", the way back to the dock |
| `drivers_drone.log` | `./run real drone` only: the real sensor drivers | a driver that is not installed or that stopped |
| `screening.log`, `report.log` | `python -m screening.screen` and `.report` | screening and report errors |
| `build.log` | colcon | build errors (`./run` builds first) |
| `gazebo_window.log` | Gazebo's window | window and rendering errors |

In each log a line starts with the node's name and level, e.g.
`[truth_check-10] [WARN] [1796654319.878378799] [rover.truth_check]: ...`: `INFO` is normal,
`WARN` and `ERROR` are the lines to read.

### `grep "rover:" ~/survey_logs/latest/mission.log | head -25`

- **When:** when the scenario tab has scrolled past the start of the dispatch.
- **Output:**
  ```
  15:43:56 rover: driving to gauge_2 (gauge)
  15:45:30 rover: Nav2 says the rover stands in an obstacle at (24.09, -3.78) (Start occupied, cost 253 there): ...
  15:45:50 rover: at gauge_2, close-up taken: confirmed (suspected: needle in the red)
  ```
- **How to read it:** the rover's story from the start: each asset, close-up, failure and
  retry. Find the first line that is not "driving", "at ...", or "stopped": the fault starts
  there. Section 3 says what each line means.

### `grep -h "Collision\|spin\|Spin" ~/survey_logs/latest/*.log | tail -20`

- **When:** the scenario tab says "the turn did not finish" or "the drive away did not finish".
- **Output:**
  ```
  [rover.behavior_server]: Turning -1.92 for spin behavior.
  [rover.behavior_server]: Exceeded time allowance before reaching the Spin goal - Exiting Spin
  ```
- **How to read it:** `Turning X`: the turn asked, in rad. `spin completed successfully`: fine.
  `Collision Ahead`: Nav2's local costmap (the rover's own lidar) has an obstacle in the turn;
  something is truly near the rover. `Exceeded time allowance`: the turn did not finish in time;
  the rover turned too slowly or not at all. Lines with `drone.behavior_server` are the drone's;
  ignore them for the rover.

### `grep -h "collision_monitor" ~/survey_logs/latest/drive_rover.log ~/survey_logs/latest/flight_drone.log | grep -v "Possible reasons" | tail -20`

- **When:** a robot slows down or stops with no reason in the other logs, or after
  `tools/break_place.py block` (step G3).
- **Output:**
  ```
  [rover.collision_monitor]: Robot to approach for 0.500000 seconds away from collision
  [rover.collision_monitor]: Robot to continue normal operation
  ```
- **How to read it:** the emergency stop between Nav2 and the pilot. `Robot to approach`: an
  object is in the robot's way; the speed is cut, to 0 at the zone round the body. `Robot to
  continue normal operation`: the way is clear again. `Robot to stop due to invalid source`: no
  new lidar data for 0.5 s (5 lidar periods), or no transform from the lidar to the robot: look
  at the lidar (`ros2 topic hz /rover/scan`, `/drone/points`) and at the odometry. Many of these
  in a normal run mean the lidar data arrive late (a busy computer). An `ERROR` at the start
  (a parameter) means the bringup failed: `nav2_watch` then says which server is not active.

### `grep rover_pilot ~/survey_logs/latest/drive_rover.log | tail -20`

- **When:** the rover does not move, or moves when it should stand.
- **Output:**
  ```
  [rover.rover_pilot]: pilot: waiting for the rover's odometry (/rover/odometry/filtered, the odom_rover part)
  [rover.rover_pilot]: ready: the odometry is there; Nav2's commands are driven (at most 0.5 m/s, 45 deg/s)
  [rover.rover_pilot]: driving (Nav2)
  ```
- **How to read it:** "ready" must come once, at the start. If the last line is "waiting for the
  rover's odometry", look at `odom_rover.log`. "driving" with a rover that stands: the speeds do
  not reach the base; see the next command.

### `timeout 3 ros2 topic echo /rover/base/cmd_vel --field linear.x` (in `./run shell`)

- **When:** the pilot says "driving" but the rover stands.
- **Output:** numbers, 20 a second; not 0 while Nav2 drives.
- **How to read it:** nothing: the pilot is not running (the drive_rover part). Numbers but the
  rover stands: in the simulation, the bridge does not pass them to Gazebo (`bridge_rover.log`:
  a line "Creating ROS->GZ Bridge: [rover/base/cmd_vel ...]" must be there); on the real rover,
  the base driver does not take them.

### `grep -h "truth" ~/survey_logs/latest/*.log | head -20`

- **When:** truth_check says "no pose ... from Gazebo".
- **Output:**
  ```
  [rover_sensor_bridge]: Creating GZ->ROS Bridge: [/ugv_rover_2/pose (gz.msgs.Pose) -> rover/truth/pose (geometry_msgs/msg/PoseStamped)] (Lazy 1)
  [rover.truth_check]: comparing rover/map -> rover/base_link with Gazebo's pose of ugv_rover_2 (...)
  ```
- **How to read it:** the bridge line names the Gazebo topic it reads. That topic must exist
  and have a publisher (section 8, `gz topic -i`). If the bridge line is missing, the bridge part
  did not start: see `bridge_rover.log`.

## 3. The scenario tab's rover lines

What the dispatch's lines mean, and what to run next.

| Line | Meaning | Next |
|---|---|---|
| `Start occupied` (error 205), "Nav2 says the rover stands in an obstacle at (x, y)" | Nav2's global costmap has an obstacle (cost 253 or more) where Nav2 thinks the rover is. Either the rover truly touches something (its body, a 0.5 m square, overlaps an obstacle: Nav2's hard limit is the body since step W), or its map position is wrong. The dispatcher clears the costmaps; then it moves the rover out (up to 0.5 m, slowly), on a way that it checks against the rover's real body (0.4 m) and the lidar, with Nav2's own checks off for that move. | Compare with Gazebo: section 4. If "nearest hit" in the line is more than 1 m, nothing is near the rover: the map position is wrong. |
| `cost there now 255` (after "cleared 2 of 2 costmaps") | 255 = unknown: the clear worked, the cell is not yet seen again. 253 again: the obstacle came back at once. | - |
| `Nav2 did not move the rover ... turning N deg and driving D m, checked against its body and the lidar` | The way out after a failed goal (step W): a turn only if nothing is near the body's corners, then a slow drive of up to 0.5 m on the heading with the most room. | If it comes again and again at one place, compare the map position with Gazebo (section 4). |
| `PX4's position is 0.12 m and 3 deg from the SLAM pose: PX4 does not use it (yet)` (slam_drone.log), then in flight_drone.log `PX4's position no longer follows the SLAM pose: holding here` | PX4's own position is further from MOLA's pose than the position margin (hardware.yaml drone.body.position_margin) at the moment of MOLA's scan. Nav2 keeps only that much room for a position error, so the pilot stops flying Nav2's commands until PX4 is back; after 10 s it lands. | Often in normal flight: `tools/px4speed.py` (PX4-EV, ratio, used, age) for that time. A margin that is too small for the measured error is V2 (PLAN 0.5b). |
| `mission: STOPPED: the survey did not end by itself (the drone lands)` (or `PX4 took over`); in the rover's map part: `The rover has no map: ...` | The drone landed before the survey ended. The pilot lands it when PX4 stops following the SLAM pose for 10 s (a lost position: "PX4 has not followed the SLAM pose" in `flight_drone.log`). The map after that moment may be wrong, so no shared map, screening, dispatch or report is made (PLAN 0.5b, V4). | `grep -h "MOLA error" ~/survey_logs/latest/slam_drone.log \| tail`, then the PX4 log: `.venv-px4/bin/python tools/px4speed.py external/PX4-Autopilot FROM TO` (Gazebo seconds, as in `drone_truth.csv`). |
| `mission: the asset list is handed to the rover (...dispatch/assets.yaml)` | The ground PC's part has screened the pictures; the rover's `dispatch_rover` part starts its visits once this file is there. | Nothing comes after it: look at `dispatch_rover.log`. |
| `dispatch: the rover's part stopped with no result` | The rover's dispatch ended with no `dispatch/dispatch.yaml` (a crash, or no map). The report is still written. | `dispatch_rover.log`, its last lines. |
| `No asset list within N s: no dispatch` (in `dispatch_rover.log`) | The ground PC's part did not hand over an asset list in time (the screening failed or is slow). | `mission.log` and `screening.log`. |
| `no valid path found`, `Resulting plan has 0 poses in it` | The planner found no path from the rover's map position to the viewing place. | Section 4 (a wrong position gives this), then the place itself (too close to a machine). |
| `Failed to make progress`, `Controller patience exceeded` | The rover drove but did not get nearer to the goal (blocked, or the goal is in an obstacle the lidar sees), or its footprint touches an obstacle so every move is refused ("Soft reset triggered by trajectory validator"). The dispatcher then moves it out as for "Start occupied" and tries again, at most twice. If the line says "no safe move for its body", the lidar sees an obstacle within the body's reach on every side it can drive to. | `./run view rover`: look at the costmap around the goal. |
| `the turn did not finish (status 6)`, `the move away did not finish` | Nav2's behavior was aborted (status 6 = ABORTED). | Section 2: the spin lines say "Collision Ahead" or "Exceeded time allowance". |
| `not back on its dock` | The drive home failed; the line gives Nav2's reason. | As above, by the reason. |
| `could not reach <asset>: no close-up` | All 3 viewing places of the asset failed. The report shows it as "not checked". | The lines before it give the reasons. |
| `dispatch done: 1 confirmed, 2 cleared, 1 not checked, in 7 min` | The result. The goal: every suspect checked, the rover back on its dock. | `./run logs 80` if assets were not checked. |

## 3b. `./run real <machine>` (steps S2 and D; docs/DEPLOYMENT.md)

| Line | Meaning | Next |
|---|---|---|
| `hardware.yaml: drone.lidar_3d.driver is not set: ...` | The real lidar's ROS 2 driver is not named in `hardware.yaml`. Nothing was started. | Write the `ros2 launch` arguments of its driver there (it must publish the topic in the line). |
| `drone.flight_controller.real_port: /dev/ttyTHS1 is not there` | No PX4 on that serial port. | Check the cable and the port name (`ls /dev/tty*`); change `real_port`. |
| `The driver package X is not installed` (in `drivers_drone.log`) | The driver named in `hardware.yaml` is not in this ROS 2 install. | Install it, or fix the name. |
| `A sensor driver stopped (exit N)` | A driver ended: the drone's drivers stop, so the drone does not fly with a missing sensor. | The lines before it in `drivers_drone.log`. |
| `hardware.yaml: rover.base.driver is not set: ...` | The real rover's base driver (the ESP32 board's) is not named in `hardware.yaml`. Nothing was started. | Step H0: write its `ros2 launch` arguments there. The line says what it must take and publish. |
| `network: the ground PC (...) does not answer` | A robot cannot reach the ground PC. Nothing was started. | The Wi-Fi, and `network.ground_ip` in `hardware.yaml`. Start the ground PC first. |
| `network: the clock is X s off the ground PC's` | chrony has not yet put the robot's clock in step. | Wait a minute, or `sudo chronyc makestep`. `chronyc sources` must show the ground PC with `*`. |
| `network: no ssh to the rover (...) without a password` | The ground PC cannot copy files to that robot. | On the ground PC: `ssh-copy-id` with the login in the line (docs/DEPLOYMENT.md, setup step 3). |
| `network: this PC does not have the ground PC's address` | `./run real ground` on a PC whose address is not `network.ground_ip`. | Set the PC's fixed address, or change `network.ground_ip` on all three machines. |
| `mission: waiting for the rover's run` (no end) | The rover's `./run real rover` has not started, or it started more than 10 min before the ground PC. | Start the rover after the ground PC. |
| `mission: the copy ... FAILED (ssh, Wi-Fi)` | 4 tries of the copy failed. | `ssh <login> true` from the ground PC; the Wi-Fi. |
| The robots do not see each other's topics | ROS 2 discovery goes through the ground PC's server (part `discovery`). | On a robot in `./run shell`: `echo $ROS_DISCOVERY_SERVER` must be `<ground_ip>:<port>`; `ros2 node list` must list the other machine's nodes. |

## 4. The rover's position: truth_check

truth_check compares the rover's map position (AMCL + robot_localization) with Gazebo's true pose
of the rover, in the map's frame (its origin is the drone's dock D1; the rover's dock D4 is map
(0, 12)). Diagnosis only: nothing drives on it. It writes `~/survey_logs/latest/rover_truth.csv`,
two rows each second:

| Column | Meaning |
|---|---|
| 1 `t` | time (s since 1970, PC clock) |
| 2-4 `true_x, true_y, true_yaw` | Gazebo's pose (m, m, rad) |
| 5-7 `amcl_x, amcl_y, amcl_yaw` | the map position (m, m, rad) |
| 8 `error_m`, 9 `error_deg` | the distance and heading difference between them |
| 10 `true_speed` | from Gazebo's poses, m/s |
| 11 `wheel_speed` | from the wheels (wheel_odometry), m/s |
| 12 `scan_speed` | from the lidar (scan_odometry), m/s |

`nan` in a speed column: no message of that kind came yet. Older runs have fewer columns.

What the error means:

| Error (column 8) | Meaning |
|---|---|
| under 0.3 m | good |
| 0.3 to 0.8 m | usable; Nav2 still reaches most goals |
| over 1 m | AMCL is losing the rover: "Start occupied" and empty plans follow |
| several metres, heading 30 deg or more off | AMCL has lost the rover; it does not come back by itself |

### `grep truth_check ~/survey_logs/latest/odom_rover.log | tail -5`

- **When:** about 1 minute into a run, to see that truth_check works.
- **Output:**
  ```
  [rover.truth_check]: AMCL error 0.32 m, 2 deg (worst 1.23 m); true (29.20, 6.86)
  ```
- **How to read it:** every 10 s: the error now, the worst so far, and the true position.
  "no pose of ugv_rover_2 from Gazebo on truth/pose in 30 s ... (0 messages arrived)":
  no comparison; check the topic (section 8).

### `grep truth_check ~/survey_logs/latest/odom_rover.log | grep -v INFO | tail -20`

- **When:** after every run. (`tail -15` or `-30` gives fewer or more lines.)
- **Output:**
  ```
  [WARN] [1796654333.878360246] [rover.truth_check]: AMCL is 7.80 m and 87 deg from the true position: true (29.90, 14.96) -126 deg, AMCL (23.35, 10.74) -39 deg; speed true 0.47 m/s, wheels 0.03 m/s
  ```
  (From run 20261207_153237. Since the lidar odometry, each line ends with
  ", lidar <speed> m/s" too.)
- **How to read it:** only the moments when the error was over 0.5 m (at most one line each 2 s).
  No lines at all: the error stayed under 0.5 m, which is good.
  - The two positions show which way AMCL is off.
  - The heading difference: a few deg is normal; tens of deg means AMCL has lost the rover.
  - The three speeds: "true" is the truth. If "wheels" is much lower than "true", the wheels
    slipped. If "lidar" is much lower too, the lidar odometry missed it as well (section 5).
  - The same positions in many lines while "speed true" is 0.00: the rover stands still; the
    error does not change any more.

### `wc -l ~/survey_logs/latest/rover_truth.csv`

- **When:** after a run.
- **Output:** `865 /home/<you>/survey_logs/latest/rover_truth.csv`
- **How to read it:** the number of lines; about 2 for each second the rover was localised.
  `1`: only the header, no comparison was made (truth_check got no pose).

### `head -4 ~/survey_logs/latest/rover_truth.csv`

- **When:** once, when the errors look like a fixed offset.
- **Output:**
  ```
  t,true_x,true_y,true_yaw,amcl_x,amcl_y,amcl_yaw,error_m,error_deg
  1796653017.27,-0.000,12.000,0.000,-0.000,12.000,0.000,0.000,0.0
  ```
- **How to read it:** at the start the rover stands on its dock D4, map (0, 12): both positions
  must be (0, 12) and the error 0. If the true position is not (0, 12), truth_check's map origin
  (the drone's dock in `scenario.yaml`) is wrong, and all its errors are off by the same amount.

### `tail -3 ~/survey_logs/latest/rover_truth.csv`

- **When:** after a run, to see where the rover stopped.
- **Output:**
  ```
  1796654430.38,30.094,15.326,-1.542,24.408,9.898,-0.574,7.861,55.5,0.004,-0.000
  ```
- **How to read it:** the last rows: where the rover truly stopped (columns 2, 3) and where Nav2
  thought it was (columns 5, 6). On its dock both are near (0, 12). Here the rover stood at
  (30.09, 15.33), but Nav2 thought (24.41, 9.90): 7.9 m off, and it never got home.

### `sort -t, -k8 -g ~/survey_logs/latest/rover_truth.csv | tail -5`

- **When:** after a run. (`tail -3` gives fewer lines.)
- **Output:**
  ```
  1796653431.27,0.667,13.227,0.273,0.092,12.075,0.238,1.288,2.0
  ```
- **How to read it:** the rows with the largest errors, the largest last. The last row's column 8
  is the worst error of the run (here 1.29 m). Its time (column 1) says when: look at the
  scenario tab or the logs near that time.

### `awk -F, 'NR>1{dx+=$5-$2; dy+=$6-$3; n++} END{printf "mean dx %.2f dy %.2f over %d\n", dx/n, dy/n, n}' ~/survey_logs/latest/rover_truth.csv`

- **When:** when the errors look alike everywhere.
- **Output:** `mean dx 0.14 dy -0.30 over 1017`
- **How to read it:** the mean of (map position - true position) over the run. A few tenths of a
  metre: the saved map is slightly shifted or bent against the world (the drone's SLAM); Nav2
  plans on the same map, so it does little harm. Metres: AMCL was lost for a long time.

### `awk -F, 'NR==1{next} {r[NR]=$0} $8>1 && !f{f=NR} END{for(i=f-12;i<=f+12;i++) if(i in r) print r[i]}' ~/survey_logs/latest/rover_truth.csv`

- **When:** the error grew to metres: to see how it started.
- **Output:** the 25 rows around the moment the error first went over 1 m (6 s before and after).
- **How to read it:** follow the rows down.
  - Column 4 (true heading) changes a lot and columns 2-3 (true position) move: the rover turned
    while it drove.
  - Columns 5-6 (map position) move much less than columns 2-3: the odometry missed the motion.
  - Column 11 (wheels) near 0 while column 10 (true) is 0.2 m/s or more: wheel slip.
  - Column 7 (map heading) close to column 4: the IMU's heading is fine; only the distance is
    lost.

### `awk -F, '$1>=T1 && $1<=T2' ~/survey_logs/latest/rover_truth.csv`

- **When:** to look at one event closely. Put the times from a log line in for T1 and T2, e.g.
  `$1>=1796653418 && $1<=1796653440`.
- **How to read it:** as the command above. Run 20261207_151635 at the dock: the rover truly moved
  1.39 m in a turn, the map position 0.36 m; the rover stopped 1.3 m from the dock while Nav2
  said "back on its dock".

## 5. The rover's odometry

The EKF (robot_localization) fuses the wheels' speed, the lidar's speed (scan matching) and the
IMU's turn rate. AMCL corrects it with the lidar on the map. If the odometry misses motion, AMCL
loses the rover.

### `awk -F, 'NR>1 && $10>0.15 && $11<$10/2' ~/survey_logs/latest/rover_truth.csv | wc -l`

- **When:** after a run, when the map position was lost.
- **Output:** a number, e.g. `114`.
- **How to read it:** how many rows (half seconds) the wheels gave less than half of the true
  speed while the rover truly moved faster than 0.15 m/s. The rover turns by skidding, so some
  are normal in turns. Many (tens or more) means the wheels alone cannot be trusted; the lidar
  odometry must carry it.

### `awk -F, 'NR>1 && $10>0.15 && ($12<$10/2 || $12>$10*2)' ~/survey_logs/latest/rover_truth.csv | wc -l`

- **When:** after a run.
- **Output:** a number.
- **How to read it:** the same for the lidar odometry: how many rows its speed was less than half
  or more than twice the true speed. It should be near 0. Many: the scan matching is wrong;
  look at "scan match rejected" below.

### `grep -c "scan match rejected" ~/survey_logs/latest/odom_rover.log`

- **When:** after a run.
- **Output:** a number. (The log lines themselves:
  `grep "scan match rejected" ~/survey_logs/latest/odom_rover.log | tail -3`.)
- **How to read it:** each warning means one scan found no good match (fewer than 60 % of the
  points on a wall, or walls that do not fix the motion, e.g. a corridor); the wheels then count
  alone for that scan. The node logs the 1st, 10th, 100th and each 1000th time, so the count is
  of log lines, not of scans; the last line says "N so far". A line that says "faster than the
  rover can move" is a match beyond 1.5 x the speed or turn rate in `hardware.yaml`: it is
  dropped too. 0 to 2 lines: fine. 3 or 4 lines
  (100 or more rejected scans): look at where the rover was then.

### `ros2 topic echo --once /rover/joint_states`

- **When:** while the run is open, when the wheel speed looks wrong.
- **Output:**
  ```
  name: [motor_0, motor_1, motor_2, motor_3]
  position: [1220.46, 1220.46, -526.54, -526.54]          (rounded)
  velocity: [-1.6e-08, -1.7e-08, 1.5e-08, 1.3e-08]
  ```
- **How to read it:** the four wheels. motor_0, motor_1 are the left wheels (+ = forward);
  motor_2, motor_3 the right wheels (- = forward). Wheel radius 0.0686 m.
  - `velocity` near 0: the wheels stand.
  - `position` is the angle since the start (rad). Times 0.0686 gives the distance each side
    rolled. Here the left rolled 84 m and the right 36 m: on a normal run both are close, so a
    large difference means much slip.

### `ros2 topic hz /rover/scan/odometry`

- **When:** while the run is open, when the lidar speed column is `nan`.
- **Output** (format): `average rate: <Hz>` (and more lines).
- **How to read it:** must be the same rate as the lidar (`ros2 topic hz
  /rover/localization/scan`). Lower: some scans are rejected or the node is too slow. Nothing:
  the node does not run; see `odom_rover.log`.

### `ros2 topic echo --once /rover/odometry/filtered`

- **When:** while the run is open.
- **How to read it:** the EKF's output that Nav2 reads. `twist.linear.x` is the forward speed;
  compare it with the true speed (truth_check).

### The spin test

It moves the rover: run it only when the dispatch has ended.

1. `timeout 5 gz topic -e -t /ugv_rover_2/pose -n 1 | grep -A4 "position\|orientation"`
2. In `./run shell`:
   ```
   ros2 action send_goal /rover/spin nav2_msgs/action/Spin "{target_yaw: 3.14, time_allowance: {sec: 30}, disable_collision_checks: true}" > ~/spin.txt 2>&1 &
   sleep 3; timeout 2 ros2 topic echo /rover/joint_states --field velocity | head -12
   wait; tail -5 ~/spin.txt
   ```
3. Step 1 again.

How to read it: step 2 prints the wheel speeds during the turn and "Goal finished with status:
SUCCEEDED". A "BrokenPipeError" after the wheel speeds is harmless (`head` stopped reading). A
turn on the spot should not move the rover: compare the position of step 1 and step 3. More than
about 0.3 m: the rover slides in turns. Run 20261207_154321: it moved 3.1 m while the wheels gave
0.07 m/s; this led to the lidar odometry.

## 6. PX4 and MAVROS

### `ros2 topic echo --once /drone/mavros/state`

- **When:** the drone does not move, or moves when it should stand. (The rover has no PX4: see
  section 3, `rover_pilot`.)
- **Output:**
  ```
  connected: true
  armed: true
  mode: OFFBOARD
  ```
- **How to read it:** `connected: false`: MAVROS has no link to PX4 (see `link_drone.log`).
  While it flies: `armed: true` and `mode: OFFBOARD`. Another mode (AUTO.LAND, AUTO.RTL ...):
  PX4 left OFFBOARD (a failsafe) and does not follow Nav2.

### `ros2 topic echo --once /rover/pilot/state` (or `/drone/pilot/state`)

- **When:** as above.
- **How to read it:** the pilot's own state (waiting, flying or driving, landed ...). If it waits,
  its log line says for what.

### `ros2 topic echo --once /drone/slam/px4_agrees`

- **When:** the drone's pilot says "waiting until PX4 uses the map position".
- **Output:** `data: true` or `data: false`.
- **How to read it:** `true`: PX4 uses the map position (SLAM or AMCL) we send it; the pilot can
  switch to OFFBOARD. `false` for long: PX4 does not take it; see the slam_to_px4 lines below.

### `grep slam_to_px4 ~/survey_logs/latest/slam_drone.log | tail -20`

- **When:** the map position jumped, or px4_agrees stays false.
- **Output:** `PX4's position is 9.02 m and 163 deg from the SLAM pose`
- **How to read it:** PX4's position and the map position disagree by that much. A few cm and
  deg: fine. Metres: the map position jumped (MOLA lost its place), and PX4 follows it some
  seconds later.

### `ros2 service call /drone/land std_srvs/srv/Trigger` and `/drone/takeoff`

- **When:** the drone must come down now; take off again after a manual landing.
- **How to read it:** the reply has `success: true` and a message. `success: false`: the message
  says why (e.g. not flying).

## 7. Nav2

### `./run view rover` (the drone: `./run view`)

- **When:** to see where Nav2 thinks the rover is, and what blocks it.
- **How to read it:** RViz shows the saved map, the rover costmap, the lidar scan, the planned
  path and AMCL's pose. If the lidar's points do not lie on the map's walls, the map position is
  wrong. A goal inside the costmap's coloured zone cannot be reached. "2D Goal Pose" sends the
  rover to a click (with DISPATCH=0). A QoS warning at the start is harmless if the map shows.
- **`./run view` (the drone's view) also shows the rover:** its frames (axes) and its lidar
  (green), drawn on the drone's map. Both maps start at the drone's dock, so one fixed transform
  (drone/map -> rover/map, rover_odometry.launch.py) joins them. If the green points do not lie
  on the drone map's walls, the rover's map frame does not agree with the drone's. Tick "rover
  map" to see the rover's SLAM map, then the shared map, over the drone's map.

### `ros2 node list`

- **When:** Nav2 does not become active.
- **How to read it:** the ROS nodes. A node that shows twice (e.g.
  `/rover/lifecycle_manager_navigation`) is an old process still alive: `./run stop`, then the
  `ps` check in section 1.

### `ros2 action list`

- **When:** the dispatch says a server is not there.
- **How to read it:** Nav2's action servers. `/rover/navigate_to_pose`, `/rover/spin` and
  `/rover/drive_on_heading` must be there. Missing: Nav2's bringup did not finish
  (`drive_rover.log`).

## 8. Gazebo

### `gz topic -l | grep -i pose`

- **When:** truth_check gets no pose.
- **Output:**
  ```
  /ugv_rover_2/pose
  /world/warehouse/dynamic_pose/info
  /world/warehouse/pose/info
  ```
- **How to read it:** the rover's true pose is on `/ugv_rover_2/pose` (its PosePublisher).
  Missing: the plugin did not load (the rover's `model.sdf`). A topic in the list may also be
  there only because something subscribes to it: check with `gz topic -i`.

### `gz topic -i -t /ugv_rover_2/pose`

- **When:** as above.
- **Output:**
  ```
  Publishers [Address, Message Type]:
    tcp://127.0.0.1:42649, gz.msgs.Pose
  ```
- **How to read it:** a publisher must be listed. "No publishers on topic": nothing sends on this
  name (run 20261207_150548, with the rover's earlier model: the bridge read
  `/model/<model>/pose`, which had only subscribers).

### `timeout 5 gz topic -e -t /ugv_rover_2/pose -n 1 | grep -A4 "position\|orientation"`

- **When:** to see where the rover truly is, or if it tipped over.
- **Output:**
  ```
  position { x: 39.12  y: 21.32  z: 0.047 }
  orientation { x: -0.0002  y: -0.00003  z: 0.154  w: 0.988 }
  ```
- **How to read it:** Gazebo's world frame: map = world - (3, 10), so this is map (36.12, 11.32).
  Upright: orientation x and y near 0, position z about 0.05. The heading in degrees is
  2 * atan2(z, w) (here 17.8 deg). Run it twice, 10 s apart: a change of more than a few cm
  means the rover moves. No output in 5 s: no message came (see the next command).

### `timeout 10 gz topic -e -t /world/warehouse/pose/info -n 1 | head -5`

- **When:** a `gz topic -e` prints nothing.
- **Output:** `header { stamp { sec: 506 ...`
- **How to read it:** any output: the simulation runs (sec is the simulation time). Nothing: the
  simulation is stopped or paused.

### `gz model -m <name> -p`

- **When:** to check a model's pose by hand (a dock, the drone).
- **How to read it:** the model's position and orientation in the world (map = world - (3, 10)).

## 9. The drone and the survey

### `ros2 topic hz /drone/points`, `/drone/camera/image_raw`, `/drone/camera/depth`, `/drone/scan`

- **When:** the sensors check (step 1), or the map does not grow.
- **Output** (format): `average rate: <Hz>` (and more lines).
- **How to read it:** the lidar and its slice about 10 Hz; the cameras about their set rate.
  Nothing: the bridge part does not run (`bridge_drone.log`), or Gazebo is paused.

### `ros2 topic echo /drone/survey/events`

- **When:** during the survey.
- **How to read it:** the survey's story, line by line (take-off, exploring, the map saved, the
  survey done). It stops at the step that is stuck.

### `ros2 topic echo --once /drone/explore/status`

- **When:** the survey seems to stop.
- **How to read it:** explore_lite exploring, or complete (no frontiers left). Complete too early
  with a small map: the drone did not see the rest (look at the map in `./run view`).

### `ros2 topic hz /drone/survey/camera_pose`

- **When:** the survey has few pictures.
- **How to read it:** one picture for each metre flown; nothing while the drone flies: the survey
  camera does not take pictures (`survey_drone.log`).

### `ros2 topic pub --once /drone/explore/resume std_msgs/msg/Bool '{data: false}'`

- **When:** to end the survey early.
- **How to read it:** "publishing #1": sent. The survey then saves the map and lands.

### `ros2 bag info ~/survey_logs/latest/survey/bag`

- **When:** after the survey.
- **How to read it:** the recording: its topics and message counts (the pictures). An error about
  a missing `metadata.yaml`: the recording was not closed; `ros2 bag reindex` rebuilds it.

### `./run timing` (the picture timing, docs/PLAN.md part 1, step 1)

- **When:** after a survey, to see how much of a picture's pose error comes from time (the pose
  belongs to another moment than the picture) and how much from SLAM. Only runs made with step 1
  have the two files it reads: `picture_timing.csv` (survey_camera) and `drone_truth_sim.csv`
  (truth_check, Gazebo's true pose with Gazebo's time). Simulation only.
- **How to read it:** `picture taken -> published` is the delay in the node; `picture taken -
  time of its SLAM pose` above 0 means the pose is older than the picture. `TIMING` is how far
  the drone truly moved between the two moments, `SLAM` how far the pose was from the truth at its
  own moment, `TOTAL` both. The last two lines compare the timing part with the pose target and
  show what the heading and tilt errors do to a point 5 m away. The numbers per picture are in
  `survey/timing_pictures.csv`.
- **If it says "is missing":** the run is older than step 1, or the survey did not start.
- **If few pictures are scored:** the true pose did not come for a time (`grep truth_check
  ~/survey_logs/latest/slam_drone.log`).
- **If `sim` is `nan` in `picture_timing.csv`:** Gazebo's clock did not reach survey_camera
  (`ros2 topic hz /drone/clock`; the bridge part). Then the times cannot be turned into Gazebo's.

### The drone's clock, position and flight (steps 4 and 5a)

- **One clock (step 4): a node on the wrong clock.** Since step 4 every node uses Gazebo's time.
  `ros2 topic hz /clock` must show a rate (the `clock` part in the sim tab). `ros2 param get
  /drone/flat_map use_sim_time` (or any node) must say True. A node on the computer's clock
  shows transforms "from the future" or "earlier than all the data in the transform cache" all
  the time, or its timers never fire while /clock is missing. MAVROS: "TM: Time jump detected"
  every 51 s was seen on both robots in run 20261216_104334 with no effect: what counts is the
  pose's age at PX4 (PX4's log, `vehicle_visual_odometry` against `vehicle_local_position`;
  steady 20 to 30 ms is right; jumps or a negative age are wrong).
- **"... has a publisher, but no message reached this node" (drone_frames, slam_to_px4).** The
  startup race of run 20261216_134751: the node is matched to MAVROS's topic but gets nothing
  (`ros2 topic hz` on the same topic shows a rate). The node makes its subscription again by
  itself; if the error repeats every 30 s, `./run stop` and start again. Not yet known why it
  happens (not load: 63 % of the processor was idle; not the 100-participant limit: 42 were up).
- **The drone does not take off after step 5a: "still no SLAM pose ... MOLA, mola_frames".**
  mola_frames publishes drone/map -> drone/odom only after MOLA's first pose. Check, in the
  slam_drone part's log: MOLA's process (`mola-cli`) is up; `ros2 topic hz /drone/imu/raw` and
  `/drone/points` show a rate; `ros2 run tf2_ros tf2_echo drone/mola_map drone/mola_base_link`
  shows a pose. No pose there: MOLA's launch arguments or frame names do not fit this MOLA
  version (step 5a is not yet checked in a run on Lyrical 3.7.0). A pose there but mola_frames
  still waits: the odometry (drone/odom -> drone/base_link, robot_localization) has no transform
  at MOLA's moment; `ros2 run tf2_ros tf2_echo drone/odom drone/base_link`. A pose that runs away
  at the start: the lidar's mount height (LIDAR_POSE_Z: hardware.yaml drone.lidar_3d.mount) or the IMU topic is wrong.
- **The drone's map (step 5a) has walls in the wrong place, or no walls.** flat_map only draws
  the slice at MOLA's pose; it does not correct the pose. Walls doubled or bent: MOLA's pose
  drifted (compare drone_truth.csv). No walls: `ros2 topic hz /drone/scan` (the slice) and
  flat_map's report lines ("dropped": the TF at the scan's moment was not there).
- **The drone tilts hard, falls, "Imbalanced propeller", "Attitude failure".** A strike, or bad
  control? The true pose in `drone_truth_sim.csv` against the warehouse's solids gives the gap
  to the nearest solid: near 0.5 m (the propeller tips) just before the tilt is a strike (step
  G1 makes this a command, `./run clearance`). Then compare the true
  and the SLAM position in drone_truth.csv: a position error of the size of the gap that was
  lost means the drone flew on a wrong position (run 20261216_104334: 0.8 m, after slam_toolbox's
  heading went 11 deg wrong).
- **`rover.sh: line N: [: : integer expected`** (fixed 2026-12-16): the survey's time limit was
  empty, because bash cannot compute with `SURVEY_TIMEOUT_MIN=30.0`. The wait then had no time
  limit. After `git pull` the line must not come back.
- **"lidar range noise":** measured in the recording itself (the first 20 scans, while the drone
  stands on its dock). About 3 cm: the model's noise reached the data. 0 cm: a recording made
  before the noise was added, or the noise block did not load (check `./run setup` ran after the
  change). Much more than 3 cm: the drone was not standing still in those scans.
- **TF_OLD_DATA for drone/base_link many times a second, and the drone does not fly:** programs
  of an earlier comparison may still be alive. `pgrep -af "imu_to_tf|imu_filter_madgwick|rtabmap|mola"`
  shows them; `./run stop` stops them.
- **The simulation may still run:** the replay is in its own ROS domain (42), so it cannot mix
  with live topics. But the simulation takes processor time, and RTAB-Map then handles fewer
  scans. For fair processor numbers, stop it first (`./run stop`).
- **If `ros2 bag info` shows no `/drone/imu/raw` messages:** Gazebo's IMU topic name in
  `bridge_drone.yaml` is wrong; `gz topic -l | grep imu` shows the right one.

## 10. ROS 2 discovery and the network

### `nstat -az UdpRcvbufErrors`

- **When:** parts do not find each other ("Node not found", "action server not available").
- **Output** (format): `UdpRcvbufErrors   <count>   <rate>`. Run 20261207_113327: about
  230 million.
- **How to read it:** UDP packets lost in full socket buffers since the PC started. Millions mean
  ROS processes miss each other's messages. Check the buffer limits with `./run doctor`. Run it
  twice during a run: a number that grows fast is the live problem.

### `ros2 service list`

- **When:** a part waits for a service.
- **How to read it:** the services the processes see. The service is there but a part still
  waits: discovery is slow (see `nstat` above).

## 11. The map

### `cat ~/survey_logs/latest/warehouse.txt`

- **When:** to know which warehouse a run was in (docs/PLAN.md part 1, step 2). `./run mapcheck`
  prints it as its first line. A run made before step 2 has no file: it was in `warehouse`.
- **If mapcheck shows the whole map off:** the map is scored against the warehouse of its run's
  `warehouse.txt`. A wrong file there gives a wrong score.
- **If a held-back warehouse is refused:** gen4 and gen5 start only with `FINAL_TEST=1`. They are
  for the final test only (docs/PLAN.md 1.3, step 10).

### `./run mapcheck` (another map: `./run mapcheck <map.yaml or run folder>`)

- **When:** after a survey, or when the rover's position is wrong everywhere.
- **Output** (format):
  ```
  map: <map.yaml>
  <N> wall cells at <resolution> m
  as saved:  median <m> m, 90% within <m> m, <share>% within <m> m
  best fit:  shift (<dx>, <dy>) m, turn <deg> deg; then median <m> m, ...
  per <size> m square (warehouse x, y): cells, median off, mean offset to the truth
    x <x0>..<x1> y <y0>..<y1>  <cells>  <m> m  (<dx>, <dy>) m  <-
  <verdict>
  ```
  Run 20261207_102521's map: 17104 wall cells; best fit 0.13 m and 0.3 deg off; then 86 % of the
  cells within 0.1 m; one square about 0.4 m off (warehouse y 20..30, x 20..40).
- **How to read it:** how well the saved map's walls match the true warehouse. "as saved": the
  distance of the walls from the true walls. "best fit": the shift and turn that would fit it
  best. Squares marked `<-` are off by more than 0.3 m (a local error). The last line is the
  verdict:
  - `GOOD`: the map lies on the true warehouse (as saved, or within 0.25 m and 1 deg).
  - `SHIFTED`: the shape is good but the whole map is moved or turned (its origin or start
    heading is off).
  - `BENT`: no single shift fits (drift during the survey); the marked squares show where.

  A SHIFTED or BENT map makes AMCL wrong: make a new survey (`./run` with SURVEY=1).

### `./run report [RUN]`

- **When:** the report is missing or old.
- **How to read it:** it writes the HTML report of the last (or a given) run again and prints its
  path; open it in a web browser.

## 12. The shared map (docs/PLAN.md)

With `./run` (SURVEY=1) the drone and the rover survey at the same time. Then the `map_rover`
part builds the shared map in `~/survey_logs/latest/survey/shared/` and switches the rover from
its SLAM map to AMCL on it.

### `cat ~/survey_logs/latest/survey/shared/shared.txt`

- **When:** after both surveys; the scenario tab shows the same lines.
- **Output** (format):
  ```
  shared: drone keyframes <N>, SLAM nodes <K>, pose graphs <G> (one after each loop closure): each keyframe moved as SLAM moved the node before it: median <m> m, 95 % <m> m, largest <m> m, turn largest <deg> deg
  shared: floor per keyframe: z <z> m in the map frame, 5 to 95 %: <a> to <b> m (PX4's height drift); <n> keyframes with too little floor left out of the rover's layer
  shared: keyframe poses against Gazebo's truth (simulation only, <n> keyframes): SLAM's error before the correction median <m> m, 95 % <m> m, largest <m> m; after: median <m> m, 95 % <m> m, largest <m> m; made worse by more than 0.2 m: <k>
  shared: rover map against the drone's voxels at 0.1 to 0.7 m: median <m> m, <p>% within 0.10 m; best fit (<dx>, <dy>) m <deg> deg (applied); after: median <m> m, <p>% within 0.10 m
  shared: rover map checked against the drone's in 10 m squares (map frame): <J> judged, <F> failed and LEFT OUT (...): x <a>..<b> y <c>..<d> (<n> walls, <p>% agree), ...; not checked (the drone saw nothing there): ...
  shared: rover's map: <A> m2 free, <B> m2 occupied (<V> drone voxels at the rover's height, rover track <T> poses): <path>
  ```
- **How to read it:**
  - Line 1: the keyframes are moved by SLAM's own loop closures, read from the recording
    (slam_toolbox's `new_node_event` and `pose_graph`). G 0 means SLAM closed no loop: nothing
    moves. "no SLAM poses in the recording" means the survey is from before these topics were
    recorded: the keyframes stay at SLAM's pose of their moment.
  - Line 2: how far PX4's height drifted between keyframes. The rover's band (0.1 to 0.7 m) is
    measured from each keyframe's own floor, so the drift does not put floor into it.
  - Line 3 (simulation only): "before" is SLAM's own error when each keyframe was taken (true
    pose minus SLAM pose in the same row of `drone_truth.csv`). "after" is that error once the
    keyframe moved as SLAM moved its node. It should be about the drone map's own error
    (`./run mapcheck` on `survey/map.yaml`): the goal is 95 % below 0.3 m. If "after" is not
    smaller, or "made worse" is more than a few, send this file.
  - Line 4 is Phase 2's test: the rover's map and the drone's voxels must agree. "after:" with a
    median of 0.05 m or less and 80 % or more within 0.10 m is good. "NOT applied: a poor match"
    means the two maps do not fit: send this file and `map_rover.log`.
  - Line 5 (check 1): squares where the rover's walls do not lie on the drone's. The rover's
    SLAM pose was wrong while it drew them; its data there is left out of the rover's map.
    "0 failed" is good. Failed squares: look at `rover_truth.csv` for when its pose went wrong.
    "not checked": the drone saw nothing there; the rover's data is kept as it is.
  - Line 6: the rover's map. A small free area means the rover drove little and the drone saw
    little floor.

### `grep -E "survey:|slam_toolbox takes|pause" ~/survey_logs/latest/survey_drone.log | tail -8`

- **When:** to see the end of the drone's survey.
- **Output, in order:** "flying back to the dock (the map is saved there, at the end)", "over
  the dock: landing", "landed on the dock", "the drone's SLAM takes no more scans; the map is
  saved in 6 s", "slam_toolbox takes no more scans", "map saved: ...", "the survey is done".
- **How to read it:** the map is saved after the landing, so the map, SLAM's last pose graph and
  every keyframe are from one SLAM state. "pause_new_measurements service is not there" or "did
  NOT confirm the pause": SLAM keeps taking scans on the dock (its pose can run away while the
  rover drives past): send the log.

### `grep -A1 "Check 2" ~/survey_logs/latest/map_rover.log` (and `start_place.log`)

- **When:** after the surveys, at the switch from the rover's SLAM to AMCL (check 2).
- **Output:** `start_place: the SLAM pose (<x>, <y>) m <deg> deg: <p>% of the scan on the map's
  walls; the best place within 3 m: <q>%, <d> m away.` and then one of: "The SLAM pose is right:
  AMCL starts at ...", "WARN: the rover is NOT where its SLAM says: AMCL starts at ..., <m> m
  from it", "WARN: no place fits the scan well: AMCL starts from the SLAM pose, NOT checked".
- **How to read it:** "NOT where its SLAM says" with a few metres: the rover's SLAM jumped
  during the survey (check `shared.txt` line 5 and `rover_truth.csv`); AMCL starts at the place
  the scan fits. "no fit": the rover is more than 3 m from its SLAM pose, or the map lacks what
  it sees: send `start_place.log`.

### `./run shared [RUN]`

- **When:** to build a finished run's shared map again (after a change to
  `screening/shared_map.py`), without a new simulation. It writes the run's `survey/shared/`
  again and prints the `shared:` lines.

### `./run mapcheck ~/survey_logs/latest/survey/shared/rover_map.yaml`

- **When:** after a survey: Phase 1's test.
- **Output:** as in section 11, plus one line:
  `true solids at 0.1 to 0.7 m with no wall cell within 0.15 m: <ids, or none>`
- **How to read it:** the ids are the objects the rover can bump into that are NOT in its map.
  `none` passes. The rover's map is compared with the true solids at 0.1 to 0.7 m (pumps, the
  conveyor, the motor, pallets, the desk), not with the drone's slice.

### `head -3 ~/survey_logs/latest/survey/shared/corrections.csv`

- **Output:** `t,tx,ty,th,node` and one line per SLAM node (one each 0.5 m or 0.5 rad).
- **How to read it:** tx, ty (m) and th (rad) are the motion SLAM gave that node after it was
  added (its loop closures): a turn by th about the map's origin, then (tx, ty). A keyframe or a
  picture takes the motion of the last node before it. Rows of 0: added after the last loop
  closure, not moved. A file from before PR #49 has `rms,share,used` (keyframe matches).

### `grep truth_check ~/survey_logs/latest/slam_drone.log | grep -v INFO | tail -15`

- **When:** to see if the drone's SLAM pose was wrong (Phase 0).
- **Output:** `SLAM is <m> m and <deg> deg from the true position: true (<x>, <y>) ..., SLAM (<x>,
  <y>) ...` when the error is above 0.3 m. The CSV is `~/survey_logs/latest/drone_truth.csv`
  (the rover's columns; `amcl_*` is the SLAM pose there).
- **How to read it:** no lines: the drone's pose was within 0.3 m the whole flight. Many lines in
  one part of the flight: the pictures taken then were placed off by that much.

### `awk -F, '$15!="ok"' ~/survey_logs/latest/survey/views.csv | cut -d, -f1,9,12,13,15,16 | head -20`

- **When:** after the screening: which detections were left out, and why (Phase 3).
- **Output:** `picture,class,x,y,status,asset` lines, e.g. `57,gauge,8.900,-4.700,hidden,`.
- **How to read it:** status `hidden`: an occupied voxel lies between the camera and the point
  (behind a wall). `one place`: the asset was seen only from camera places less than 1 m apart.
  Both are left out of the asset list. Columns 3 to 8 of `views.csv` hold the camera's place and
  the pose correction of each view.

### `grep start_pose ~/survey_logs/latest/map_rover.log`

- **When:** to see if the rover's map starts on its dock (the anchor, docs/PLAN.md section 3).
- **Output:** "the odometry starts at the dock (0.00, 12.00) m, 0 deg", then "the rover's map
  starts 0.004 m and 0.1 deg from the dock ...".
- **How to read it:** the second line above 0.05 m is a WARN: the rover's map is not in the
  drone's frame, and every rover position is off by about that much. "try N: ... is not there"
  or "is not at the dock": robot_localization's set_pose did not work; send `odom_rover.log`.
  The first rows of `rover_truth.csv` give the true error at the start.

### `grep -E "Switching|shared|FAILED" ~/survey_logs/latest/map_rover.log`

- **When:** the rover does not start to patrol after the surveys.
- **How to read it:** "Switching from SLAM to AMCL on <map> at x .. y .. heading ..": the rover
  now localizes on the shared map, from where its survey ended. "The shared map FAILED": AMCL uses
  the drone's map instead; `shared_map.log` says why.

