# Deployment on real hardware

How to run the mission on the real drone, rover and ground PC. The simulation does not change:
`./run` on one PC works as before.

**Status (2026-12-21):** the network, the file copies, the real sites and the per-machine setup
are built and have tests. **None of it has run on real machines yet.** A real start also needs
the drivers (step H0: every `driver:` in `hardware.yaml` is `none` today), so `./run real`
stops before it starts anything, and says what is missing.

## 1. The three machines

| Machine | Command | What it runs |
|---|---|---|
| Ground PC | `./run real ground` | the ROS 2 discovery server, the screening (YOLO), the shared map, the report |
| Drone (its onboard computer) | `./run real drone` | its drivers, MAVROS, MOLA, flat_map, Nav2, the emergency stop, the survey |
| Rover (its onboard computer) | `./run real rover` | its drivers, odometry, AMCL, the localization check, Nav2, the emergency stop, the dispatcher |

The same program runs in the simulation and on the real machine. Only the sensor source
changes: Gazebo in the simulation, the drivers of `hardware.yaml` on the real machine.

## 2. What goes between the machines

* **ROS 2 topics:** each robot finds the others through the **discovery server** on the ground
  PC (Fast DDS). Its address is `network.ground_ip` and `network.discovery_port`. All three
  machines use `network.ros_domain_id`.
* **Files:** the ground PC is the hub. It copies the files over ssh (rsync). The robots never
  copy files themselves. Each copy lands under a temporary name and is then renamed, so the
  other side never reads half a file. Each copy is tried 4 times (the Wi-Fi can drop).

| When | From | To | What |
|---|---|---|---|
| The drone's survey has ended | drone | ground PC | `survey/` (the map, the pictures, the recording) |
| The shared map is built (on the ground PC) | ground PC | rover | `survey/shared/` (the rover's map) |
| The screening is done | ground PC | rover | `dispatch/assets.yaml` (the assets to visit) |
| While the rover drives, every 10 s | rover | ground PC | `dispatch_rover.log` (its progress lines) |
| The rover's dispatch has ended | rover | ground PC | `dispatch/` (the result and the close-ups) |

* **Clock:** the ground PC is the time source (chrony). The robots follow it. A robot does not
  start when its clock is more than `network.max_clock_offset` (0.05 s) off.

## 3. One-time setup

On each machine (Ubuntu 26.04, with this repository cloned):

1. **Edit `hardware.yaml`** (the same file on all three machines):
   * the `network` section: the ground PC's address, the subnet, and the robots' ssh logins;
   * the drivers, serial ports and mounts of the real sensors (step H0).
2. **Install:** run one of these, as yourself (not with sudo; setup asks for sudo when it
   needs it):

   | Machine | Command | Steps |
   |---|---|---|
   | Ground PC | `./run setup ground` | ROS 2, the project's Python with YOLO, the weights, the build, the clock |
   | Drone | `./run setup drone` | ROS 2, the robot's Python (no YOLO, no PyTorch), the build, the clock, ssh |
   | Rover | `./run setup rover` | the same as the drone |

   `./run setup` with no machine name is unchanged: it installs the simulation (with the PX4
   simulator).
3. **Give the ground PC ssh access to the robots, without a password** (on the ground PC, once):

   ```
   ssh-keygen -t ed25519        # only if ~/.ssh/id_ed25519 does not exist
   ssh-copy-id survey@<drone address>
   ssh-copy-id survey@<rover address>
   ```

   Use the logins in `hardware.yaml` (`network.drone_ssh`, `network.rover_ssh`).
4. **Write the site file:** `sites/<name>/site.yaml` (copy `sites/example/site.yaml`), and set
   `site: <name>` in `scenario.yaml`. The site file has:
   * `classes`: the detector's class names;
   * `docks`: where each robot starts, in metres, in the map frame;
   * `inspect`: the inspection requests (from a maintenance ticket or an alarm). Each one names a
     class, a position and a reason. The asset of that class nearest the position (within
     1.5 m) is visited.

## 4. A mission

1. Put the robots on their docks. Connect the three machines to the same Wi-Fi.
2. Start, in this order (each in its own terminal):
   1. on the ground PC: `./run real ground`
   2. on the rover: `./run real rover`
   3. on the drone: `./run real drone`
3. Before each start, `./run real` checks:
   * the drivers and the serial ports (`hardware.yaml`);
   * the network: the ground PC answers, the clock is in step, and (on the ground PC) the ssh
     logins work.

   If something is wrong, nothing starts, and the message says what to fix.
4. The mission then runs by itself:
   1. The drone surveys and lands on its dock.
   2. The ground PC copies the survey, builds the shared map, and copies it to the rover.
   3. The rover finds its place on the map (AMCL).
   4. The ground PC screens the pictures and sends the assets to visit to the rover.
   5. The rover visits them, takes the close-ups and drives back to its dock.
   6. The ground PC copies the result and writes `report.html`.
5. **Each close-up result is "to review":** a person looks at the picture and decides. On a real
   site no fault table says what the picture shows (that table exists only in the simulation).

To see what a machine would start, without starting it: `DRY_RUN=1 ./run real rover`.

## 5. What is not done yet

| Missing | Effect | Step |
|---|---|---|
| The drivers in `hardware.yaml` | `./run real` stops before it starts anything | H0 |
| A test on real machines | the network, the copies and the clock check are untested on real machines; the `fastdds discovery` command was not run here (no ROS 2 Lyrical in this container) | X1 to X5 |
| Behaviour when the Wi-Fi drops during the mission | a copy is tried 4 times; ROS 2 topics are not tested over a link that drops | N (the simulated link test) |
| Battery and flight safety | no return on low battery, no geofence, no reaction to a lost link | B, F (required before the first real flight) |
| Measured values | braking, the sensor mounts and the noise in `hardware.yaml` are guesses | H0, X1 |
| A Mac as the ground PC | the ground parts need Linux (ROS 2) | - |

## 6. Files

| File | What it does |
|---|---|
| `hardware.yaml`, section `network` | the addresses, the port, the domain, the ssh logins, the clock limit |
| `config/fastdds_network.xml` | ROS 2's transport between machines (the simulation uses `fastdds_localhost.xml`) |
| `scripts/env.sh` | real mode: the discovery server's address; simulation: ROS 2 on this PC only |
| `scripts/network.sh` | `server`: the discovery server; `check <machine>`: the network and the clock |
| `scripts/transfer.sh` | the file copies (the ground PC pulls and pushes over ssh) |
| `scripts/mission.sh` | the ground PC's part; its real branch copies the files |
| `scripts/rover.sh map` | real mode: waits for the map from the ground PC |
| `scripts/setup.sh` | `./run setup ground|drone|rover` |
| `requirements-robot.txt` | the robots' Python libraries (OR-Tools only) |
| `sites/<name>/site.yaml` | a real building: classes, docks, inspection requests |
