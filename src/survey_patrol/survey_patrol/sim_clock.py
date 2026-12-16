"""The run's mode, and with it the clock of every program (docs/PLAN.md part 1, step 4; 0.7).

SURVEY_MODE (set by ./run for every part) is "sim" (default) or "real":

* sim: Gazebo's clock is on /clock (scripts/clock.sh). Every node has use_sim_time true: each
  launch file starts with launch_action(), which sets it for every node it starts (also Nav2's
  and MAVROS's), and the `ros2 run` commands in scripts/ pass `-p use_sim_time:=...` from the
  same mode. The sensors' own stamps are kept, so a method that uses the lidar and the IMU
  together has the time each measurement was TAKEN.
* real: there is no Gazebo. use_sim_time is false and the sensors' drivers stamp with the
  computer's clock. The parts that only exist in simulation (Gazebo's truth: truth_check, the
  IMU without Gazebo's orientation) are not started (SIM below).

No config file sets use_sim_time: a value there would win over the mode.
"""
import os

MODES = ("sim", "real")
MODE = os.environ.get("SURVEY_MODE", "sim") or "sim"
if MODE not in MODES:
    raise ValueError(f"SURVEY_MODE={MODE!r}: must be one of {', '.join(MODES)}")
SIM = MODE == "sim"
USE_SIM_TIME = SIM
PARAMS = {"use_sim_time": USE_SIM_TIME}


def launch_action():
    """The launch action that gives every node started after it use_sim_time (SetParameter)."""
    from launch_ros.actions import SetParameter
    return SetParameter(name="use_sim_time", value=USE_SIM_TIME)
