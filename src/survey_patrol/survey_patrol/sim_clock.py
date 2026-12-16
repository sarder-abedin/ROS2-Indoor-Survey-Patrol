"""One clock for every program (docs/PLAN.md part 1, step 4): Gazebo's time.

Before step 4 the programs used the computer's clock and Gazebo stamped its sensors with its own
time, so rover_scan and drone_frames put the arrival time on each scan. A method that uses the
lidar and the IMU together (step 5) needs the time each measurement was TAKEN, so now:

* Gazebo's clock is on /clock (scripts/clock.sh, one bridge for the whole simulation);
* every node has use_sim_time true: each launch file starts with launch_action(), which sets it
  for every node it starts (also Nav2's and MAVROS's), and the `ros2 run` commands in scripts/
  pass `-p use_sim_time:=true`;
* the sensors' own stamps are kept.

On a real robot there is no Gazebo: USE_SIM_TIME is then false and the sensors' drivers stamp with
the computer's clock. Nothing else changes.
"""

USE_SIM_TIME = True
PARAMS = {"use_sim_time": USE_SIM_TIME}


def launch_action():
    """The launch action that gives every node started after it use_sim_time (SetParameter)."""
    from launch_ros.actions import SetParameter
    return SetParameter(name="use_sim_time", value=USE_SIM_TIME)
