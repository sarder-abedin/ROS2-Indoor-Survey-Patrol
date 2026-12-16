"""Step 5a (docs/PLAN.md part 1): MOLA runs live in shadow beside slam_toolbox, and is scored."""
import ast
import math
import os
import subprocess
import sys

from test_drone_config import launch_module

from screening import shadow

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_mola_gets_only_the_drones_own_sensors_and_its_own_frames():
    module = launch_module("drone_slam.launch.py")
    args = module.mola_args()
    assert args["lidar_topic_name"] == "/drone/points"
    assert args["imu_topic_name"] == "/drone/imu/raw"           # Gazebo's true orientation gone
    # the sensor mounts are fixed numbers: the TF has PX4's tilt in it (the circle B3)
    assert args["ignore_lidar_pose_from_tf"] == "true"
    assert args["ignore_imu_pose_from_tf"] == "true"
    assert module.LIDAR_Z_M == 0.30                               # models/x500_survey lidar3d_link
    # in shadow: its own tree, never drone/map or drone/base_link (they have parents already)
    frames = {args["mola_tf_base_link"], args["mola_lo_reference_frame"],
              args["mola_state_estimator_reference_frame"]}
    assert frames == {"drone/mola_base_link", "drone/mola_map"}
    assert args["publish_localization_following_rep105"] == "False"
    assert args["use_sim_time"] == "True"
    assert args["use_mola_gui"] == "False" and args["use_rviz"] == "False"


def test_the_lidar_mount_matches_the_model():
    sdf = open(os.path.join(REPO, "src", "survey_patrol_bringup", "models", "x500_survey",
                            "model.sdf")).read()
    link = sdf[sdf.index('<link name="lidar3d_link">'):]
    pose = link[link.index("<pose"):link.index("</pose>")]
    assert pose.split(">")[1].split()[:3] == ["0", "0", "0.30"]


def test_the_slam_part_starts_mola_the_clean_imu_and_its_truth_check():
    text = open(os.path.join(REPO, "src", "survey_patrol_bringup", "launch",
                             "drone_slam.launch.py")).read()
    assert 'executable="imu_without_truth"' in text
    assert "*mola_actions()" in text
    assert 'name="truth_check_mola"' in text and '"map_frame": MOLA_MAP_FRAME' in text
    # one IMU cleaner only: the survey part no longer starts its own
    survey = open(os.path.join(REPO, "src", "survey_patrol_bringup", "launch",
                               "drone_survey.launch.py")).read()
    assert 'executable="imu_without_truth"' not in survey


def test_truth_check_takes_the_frames_it_compares():
    text = open(os.path.join(REPO, "src", "survey_patrol", "survey_patrol",
                             "truth_check.py")).read()
    assert 'p("map_frame", "")' in text and 'p("base_frame", "")' in text


def test_the_drone_script_names_the_mola_csv(sandbox):
    env, _ = sandbox
    done = subprocess.run([os.path.join(REPO, "scripts", "drone.sh"), "slam"],
                          env=dict(env, DRY_RUN="1", SURVEY_LOG_DIR="/x/run"),
                          capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    assert "mola_truth_csv:=/x/run/drone_truth_mola.csv" in done.stdout


def _truth(path, rows):
    with open(path, "w") as f:
        f.write("t,true_x,true_y,true_yaw,amcl_x,amcl_y,amcl_yaw,error_m,error_deg,"
                "true_speed,wheel_speed,scan_speed\n")
        for t, m, d in rows:
            f.write(f"{t},0,0,0,0,0,0,{m},{d},nan,nan,nan\n")


def test_shadow_scores_both_and_stops_at_a_crash(tmp_path):
    _truth(tmp_path / "drone_truth.csv",
           [(10 + i * 0.5, 0.05 if i < 20 else 0.9, 0.5) for i in range(40)])
    _truth(tmp_path / "drone_truth_mola.csv", [(10 + i * 0.5, 0.02, 0.1) for i in range(40)]
           + [(40.0, 50.0, 90.0)])                           # after the crash: left out
    with open(tmp_path / "drone_truth_sim.csv", "w") as f:
        f.write("sim_t,x,y,z,yaw,roll,pitch\n10,0,0,2,0,0,0\n35,0,0,2,0,%f,0\n" % math.radians(40))
    text = shadow.report(str(tmp_path))
    lines = text.splitlines()
    assert any("tilted over 30 deg at 35.0 s" in s for s in lines)
    slam = next(s for s in lines if s.startswith("slam_toolbox"))
    mola = next(s for s in lines if s.startswith("MOLA"))
    assert "over 0.5 m: at 10 s" in slam and "targets met: 1 of 4" in slam
    assert "largest 0.02 m" in mola and "over 0.5 m: none" in mola
    assert "targets met: 4 of 4" in mola


def test_shadow_without_the_mola_file(tmp_path):
    _truth(tmp_path / "drone_truth.csv", [(1, 0.1, 0.1)])
    assert "no rows" in shadow.report(str(tmp_path)).splitlines()[-1]


def test_run_has_the_shadow_command():
    text = open(os.path.join(REPO, "run")).read()
    assert "shadow)" in text and "screening.shadow" in text
    ast.parse(open(os.path.join(REPO, "screening", "shadow.py")).read())
    assert sys.modules["screening.shadow"] is shadow
