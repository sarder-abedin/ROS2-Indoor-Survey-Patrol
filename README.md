# ROS2-Indoor-Survey-Patrol

An indoor survey patrol in simulation, started with one command.

A drone explores an unknown warehouse without GPS and records what it sees. A detector (YOLO)
finds the assets in the pictures and puts them on the map. A rover then drives to the suspicious
assets, in the shortest order, and takes close-ups. The run ends with one HTML report.

Gazebo has no heat, leak or gauge needle. So a fault table in the warehouse's file decides which assets
are suspect and what each close-up shows. Everything else (mapping, detection, navigation, the
visit order) is real processing.

# Gazebo view Rover + Drone + Indoor Warehouse
<img width="1250" height="1087" alt="image" src="https://github.com/user-attachments/assets/b80273c2-e510-45f3-b026-a2f0e370dbd5" />

# Rviz view with drone and rover sensors
<img width="1903" height="1098" alt="image" src="https://github.com/user-attachments/assets/5ea5d505-09d4-4a73-a139-472281dd91d1" />

# YOLO based warehouse asset detection
<img width="1264" height="779" alt="image" src="https://github.com/user-attachments/assets/54a9b98b-9c8d-4dd5-9403-611f7a699ca1" />

## Requirements

Ubuntu 26.04. `./run setup` installs the rest: ROS 2 Lyrical, Gazebo Jetty, PX4 v1.17.0, MAVROS
and the Python libraries.

## Install

```bash
git clone --recurse-submodules https://github.com/sarder-abedin/ROS2-Indoor-Survey-Patrol.git
cd ROS2-Indoor-Survey-Patrol
./run setup
./run doctor
```

`./run setup` asks for your password and takes a long time the first time. `./run doctor` must be
all green.

## Run

```bash
./run
```

The tabs sim, drone, rover and scenario open in one window. To change tabs, click a tab name at the
bottom. To stop everything:

```bash
./run stop
```

## Commands

| Command | What it does |
|---|---|
| `./run` | Builds the workspace and starts the whole patrol. |
| `./run NAME=value` | The same, with one setting changed, e.g. `./run HEADLESS=1`. |
| `./run WAREHOUSE=gen1` | The same in another warehouse: `warehouse` (the first one) or `gen1` .. `gen3`. `gen4` and `gen5` are held back for the final test. |
| `./run real drone` | On the drone's computer: only the drone's parts, with the drivers of `hardware.yaml` (`rover` on the rover's computer, `ground` on the ground PC). It checks the drivers, the network and the clock first. See [docs/DEPLOYMENT.md](docs/DEPLOYMENT.md). |
| `./run stop` | Stops everything. |
| `./run logs [N]` | The last N lines of every part, to paste into a chat. |
| `./run view` | RViz on the running survey (the drone). |
| `./run view rover` | RViz on the rover: click "2D Goal Pose" and it drives there (step 5). |
| `./run mapcheck [MAP]` | How well a saved survey map matches the true warehouse (shift, bend, where). |
| `./run shared [RUN]` | Builds a run's shared map (drone + rover) again, from its recording. |
| `./run timing [RUN]` | How much of each picture's pose error comes from timing, and how much from SLAM. |
| `./run shell` | A terminal with ROS 2 and the workspace loaded. |
| `./run dataset` | Makes the training pictures in Gazebo (step 4). |
| `./run train` | Trains the YOLO detector on them (step 4). |
| `./run screen [RUN]` | Finds the assets in the last survey's pictures and scores the list (step 4). |
| `./run report [RUN]` | Writes the last run's HTML report again (step 6). `./run` writes it at the end of the dispatch. |
| `./run setup` | Installs everything. Safe to run again. |
| `./run setup ground` | On a real machine: installs only what it runs (`ground`, `drone` or `rover`), plus the clock and ssh ([docs/DEPLOYMENT.md](docs/DEPLOYMENT.md)). |
| `./run doctor` | Checks the install and says what to fix. |
| `./run ci` | The local tests. |

Settings are in `scenario.yaml`. Logs are in `~/survey_logs/` (`latest` is the last run).

## More

- `docs/DEVELOPMENT.md`: the steps of the project, their status, and how each one works.
- `docs/PLAN.md`: the plan for the shared map (the drone and the rover survey together).
- `docs/DEPENDENCIES.md`: what is installed, from where, and why.
- `docs/DEBUGGING.md`: the debug commands, what each tells, and when to run it.
- `docs/TRAINING.md`: how to make the pictures, train the detector and screen a survey; PyTorch
  on the GPU (AMD ROCm, NVIDIA, CPU); debugging.
