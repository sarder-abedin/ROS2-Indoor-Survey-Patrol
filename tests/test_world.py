"""The generated warehouse, its docks and assets, and the robot models."""
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

from conftest import REPO

BRINGUP = os.path.join(REPO, "src", "survey_patrol_bringup")


def test_generated_files_are_current():
    done = subprocess.run([sys.executable, os.path.join(BRINGUP, "scripts", "make_warehouse.py"),
                           "--check"], capture_output=True, text=True)
    assert done.returncode == 0, done.stdout + done.stderr


def test_assets_are_unique_and_in_known_classes():
    with open(os.path.join(BRINGUP, "maps", "warehouse_assets.yaml")) as handle:
        truth = yaml.safe_load(handle)
    ids = [a["id"] for a in truth["assets"]]
    assert len(ids) == len(set(ids))
    assert {a["class"] for a in truth["assets"]} <= set(truth["classes"])


def test_world_has_floor_texture_and_docks():
    world = ET.parse(os.path.join(BRINGUP, "worlds", "warehouse.sdf")).getroot()
    assert world.find("world").get("name") == "warehouse"
    text = open(os.path.join(BRINGUP, "worlds", "warehouse.sdf")).read()
    assert "concrete.png" in text     # a textured floor: optical flow needs texture
    assert os.path.isfile(os.path.join(BRINGUP, "models", "warehouse_floor", "concrete.png"))
    with open(os.path.join(BRINGUP, "maps", "warehouse_docks.yaml")) as handle:
        docks = yaml.safe_load(handle)["docks"]
    assert [d["id"] for d in docks] == ["D1", "D2", "D3", "D4", "D5"]


def model(name):
    folder = os.path.join(BRINGUP, "models", name)
    if os.path.isfile(os.path.join(folder, "model.sdf.in")):     # built from hardware.yaml
        from survey_patrol import hardware
        template = open(os.path.join(folder, "model.sdf.in")).read()
        build = hardware.drone_sdf if name == "x500_survey" else hardware.rover_sdf
        root = ET.fromstring(build(hardware.load(), template))
    else:
        root = ET.parse(os.path.join(folder, "model.sdf")).getroot()
    sensors = {s.get("name"): s for s in root.iter("sensor")}
    includes = {i.find("uri").text.strip() for i in root.iter("include")}
    return root, sensors, includes


def test_drone_model_has_its_sensors():
    root, sensors, includes = model("x500_survey")
    lidar = sensors["lidar_3d"]
    assert lidar.get("type") in ("gpu_lidar", "lidar")
    assert lidar.find(".//vertical/samples").text.strip() == "32"
    # A real lidar's range noise (the OS1 Rev7 datasheet's worst precision, 1 sigma): scan
    # matching is compared on realistic scans, not on exact ones (docs/PLAN.md part 1, step 3).
    noise = lidar.find("ray/noise")
    assert noise is not None and noise.find("type").text.strip() == "gaussian"
    assert float(noise.find("mean").text) == 0.0
    assert float(noise.find("stddev").text) == 0.03
    assert "x500" in includes
    assert any("OakD-Lite" in i for i in includes)
    assert "model://optical_flow" in includes
    assert len([s for s in sensors.values() if s.get("type") in ("gpu_lidar", "lidar")]) == 2
    assert not any("OdometryPublisher" in (p.get("filename") or "") for p in root.iter("plugin"))


def test_rover_model_has_its_sensors():
    # the Waveshare UGV Rover, built from hardware.yaml (step U): no PX4, no included model
    root, sensors, includes = model("ugv_rover")
    assert includes == set()
    assert {s.get("type") for s in sensors.values()} == {"imu", "gpu_lidar", "wideanglecamera"}
    frames = {s.find("gz_frame_id").text for s in sensors.values()}
    assert frames == {"rover/base_link", "rover/lidar_link", "rover/camera_link"}
    plugins = {p.get("filename") for p in root.iter("plugin")}
    assert {"gz-sim-diff-drive-system", "gz-sim-joint-state-publisher-system",
            "gz-sim-pose-publisher-system", "gz-sim-joint-position-controller-system"} == plugins
    # the camera sits on the pan-tilt: pan about z, tilt about y, each moved by a position
    # controller; the bridge sends both commands to the controllers' topics
    joints = {j.get("name"): j for j in root.iter("joint")}
    assert joints["pan"].find("axis/xyz").text.split() == ["0", "0", "1"]
    assert joints["tilt"].find("axis/xyz").text.split() == ["0", "1", "0"]
    assert (joints["pan"].find("child").text, joints["tilt"].find("child").text,
            joints["camera_joint"].find("parent").text) == ("pan_link", "tilt_link", "tilt_link")
    controlled = {p.find("joint_name").text for p in root.iter("plugin")
                  if p.get("filename") == "gz-sim-joint-position-controller-system"}
    assert controlled == {"pan", "tilt"}
    bridge = yaml.safe_load(open(os.path.join(BRINGUP, "config", "bridge_rover.yaml")))
    topics = {b["ros_topic_name"]: b["gz_topic_name"] for b in bridge}
    for joint in ("pan", "tilt"):
        assert topics[f"rover/pan_tilt/{joint}"] == f"/model/{{model}}/joint/{joint}/0/cmd_pos"
    # SDF 1.9: every frame name once (links, joints)
    names = [e.get("name") for e in root.iter() if e.tag in ("link", "joint")]
    assert len(names) == len(set(names))


def test_the_rovers_lidar_sees_over_its_own_body():
    # Gazebo's lidar sees every visual, its own robot's too: the body and the wheels stay below
    # its beam (hardware.py rover_sdf)
    root, sensors, _ = model("ugv_rover")
    lidar_z = float(next(ln for ln in root.iter("link") if ln.get("name") == "lidar_link")
                    .find("pose").text.split()[2])
    for link in root.iter("link"):
        for visual in link.iter("visual"):
            z = float((link.find("pose").text if link.find("pose") is not None
                       else "0 0 0").split()[2]) + float(visual.find("pose").text.split()[2])
            box = visual.find("geometry/box/size")
            half = float(box.text.split()[2]) / 2 if box is not None else \
                float(visual.find("geometry/cylinder/radius").text)
            assert z + half < lidar_z, link.get("name")
