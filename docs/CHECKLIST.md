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
| S2 | Split the code by machine (drone, rover, ground PC); `./run real <machine>` | [ ] | [ ] |
| U | The Waveshare UGV Rover in simulation, from `hardware.yaml`, driven on `cmd_vel` | [ ] | [ ] |
| R + L | The rover finds its place with AMCL on the drone's map; each robot knows when it is lost | [ ] | [ ] |
| G3 | Emergency stop (collision monitor) on both robots | [ ] | [ ] |
| H0 | The drone's onboard computer and 3D lidar chosen; `hardware.yaml` updated | [ ] | - |
| N | Three computers and a Wi-Fi link that drops (simulated) | [ ] | [ ] |
| B | Battery: back to the dock with a reserve, the next flight goes on | [ ] | [ ] |
| F | Flight safety: geofence, lost link, manual takeover, test cards | [ ] | [ ] |
| 5b .. 5e | PX4 on MOLA's height; flat map from the 3D map; final poses; lost | [ ] | [ ] |
| 2b, K | Building families and random starts; every setting has a reason | [ ] | [ ] |
| G1, G2, G4 | Measure clearances; the drone avoids in 3D; the rover sees above its lidar | [ ] | [ ] |
| 6 .. 9 | Picture poses at their moment; asset error parts; fix the largest; train on several warehouses | [ ] | [ ] |
| X1 .. X5 | Real tests: bench, carried by hand, rover, drone in a net, full mission | [ ] | [ ] |
| 10 | The final test on the held-back maps | [ ] | [ ] |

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
- [ ] The rover's part: in step U (the simulation still uses the Aion R1 until then)

## C in detail

- [x] Removed: `./run compare`, `screening/compare.py`, `compare_rtabmap.launch.py`,
      `pose_recorder`, their tests and dependencies (RTAB-Map, IMU filter, offline MOLA)
- [x] Removed: `tools/px4why.py`, `tools/near_solid.py`, `screening/assets.pinhole` (a copy)
- [x] Checked: every node, launch file, config file and module left is used by a run, a
      `./run` command or a test
- [x] Your run: as for S1
- Later, when their replacement exists: the rover's own SLAM survey (`rover_slam`,
  `rover_survey`, step R), the Aion R1 model and the rover's PX4 (step U)

## What you can measure on the real robots

`./run` prints every value of `hardware.yaml` that is still a guess. Measure them, change the
number, and change the comment to `measured`.
