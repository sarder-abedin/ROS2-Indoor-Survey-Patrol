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
        root = ET.fromstring(hardware.drone_sdf(hardware.load(), template))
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
    root, sensors, includes = model("r1_rover_survey")
    assert "r1_rover" in includes and "model://lidar_2d_v2" in includes
    assert "camera" in {s.get("type") for s in sensors.values()}
    assert not any("OdometryPublisher" in (p.get("filename") or "") for p in root.iter("plugin"))
