"""More than one warehouse (docs/PLAN.md part 1, step 2): the generator (make_layouts.py), the
files of each warehouse (make_warehouse.py), and the warehouse setting (scripts/settings.py)."""
import copy
import os
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml

from conftest import REPO
import make_layouts
import make_warehouse
import settings
from settings import SettingsError

GENERATED = ["gen1", "gen2", "gen3", "gen4", "gen5"]


def spec_of(name):
    return make_warehouse.load_spec(make_warehouse.files(name)["source"])


def test_every_warehouse_is_listed_default_first():
    assert make_warehouse.names() == ["warehouse"] + GENERATED


@pytest.mark.parametrize("name", GENERATED)
def test_each_generated_warehouse_is_what_its_seed_makes_and_passes_its_checks(name):
    seed, side, held_back = make_layouts.WAREHOUSES[name]
    spec, _ = make_layouts.generate(seed, side, held_back)
    assert spec == spec_of(name)
    assert make_layouts.check(spec) == []
    assert set(a["class"] for a in spec["assets"]) == set(spec["classes"])
    assert [d["id"] for d in spec["docks"]] == ["D1", "D2", "D3", "D4", "D5"]
    assert {d["heading_deg"] for d in spec["docks"]} == {0.0 if side == "west" else 90.0}


def test_two_are_held_back_and_the_rest_are_not():
    held = [n for n in GENERATED if spec_of(n).get("held_back")]
    assert held == ["gen4", "gen5"]
    assert not spec_of("warehouse").get("held_back")


def test_the_warehouses_differ():
    sizes = {tuple(spec_of(n)["size"]) for n in make_warehouse.names()}
    racks = {len(spec_of(n)["racks"]) for n in make_warehouse.names()}
    sides = {spec_of(n)["docks"][0].get("heading_deg", 0.0) for n in make_warehouse.names()}
    assert len(sizes) == 6 and len(racks) >= 3 and sides == {0.0, 90.0}


def test_the_check_finds_an_overlap():
    spec = copy.deepcopy(spec_of("gen1"))
    rack = spec["racks"][0]["rect"]
    spec["clutter"].append({"id": "in_a_rack", "box": [rack[0], rack[1], 0, rack[0] + 0.5,
                                                       rack[1] + 0.5, 1.0]})
    assert any("in_a_rack" in p and "overlap" in p for p in make_layouts.check(spec))


def test_the_check_finds_a_blocked_door():
    """Closing every door of the partition wall cuts the rover off from the machines."""
    spec = copy.deepcopy(spec_of("gen1"))
    xs = [w[0] for w in spec["inner_walls"] if w[0] == w[2]]
    x = min(xs)                          # the partition wall, parallel to the dock wall (west)
    spec["inner_walls"].append([x, 0.0, x, spec["size"][1]])
    problems = make_layouts.check(spec)
    assert any("rover cannot get near P1" in p for p in problems), problems
    assert any("drone cannot get near" in p for p in problems), problems


def test_the_check_finds_a_dock_that_is_not_clear_and_a_missing_class():
    spec = copy.deepcopy(spec_of("gen2"))
    x, y = spec["docks"][3]["at"]
    spec["clutter"].append({"id": "on_the_dock", "box": [x - 0.2, y - 0.2, 0, x + 0.2, y + 0.2,
                                                         1.0]})
    spec["assets"] = [a for a in spec["assets"] if a["class"] != "valve"]
    problems = make_layouts.check(spec)
    assert any("dock D4 is not clear" in p for p in problems), problems
    assert "no valve" in problems


def test_a_rack_along_x_has_its_parts_inside_its_rect():
    rack = {"id": "RX", "rect": [10.0, 5.0, 22.0, 7.4], "height_m": 6.0, "levels": 3}
    xml = "\n".join(make_warehouse._rack_link(rack))
    for pose in ET.fromstring(xml).iter("pose"):
        if pose.text.split()[:3] == ["0", "0", "0"]:
            continue                                         # the link's own pose
        x, y = (float(v) for v in pose.text.split()[:2])
        assert 10.0 <= x <= 22.0 and 5.0 <= y <= 7.4
    uprights = [v for v in ET.fromstring(xml).iter("visual") if v.get("name").startswith(
        "upright")]
    assert len(uprights) == 2 * (round(12.0 / 2.7) + 1)     # bays along x, the longer side


def test_a_pipe_along_y():
    spec = copy.deepcopy(spec_of("warehouse"))
    spec["pipes"] = [{"id": "PY", "x": 5.0, "z": 4.5, "diameter_m": 0.3, "y": [1.0, 9.0]}]
    pipe = next(s for s in make_warehouse.Layout(spec).machines if s.id == "PY")
    assert pipe.shape == "cylinder_y" and pipe.box == (4.85, 1.0, 4.35, 5.15, 9.0, 4.65)


def test_files_refuses_a_name_that_is_not_a_warehouse():
    for bad in ("gen9", "../warehouse", "", ".hidden"):
        with pytest.raises(ValueError, match="no warehouse"):
            make_warehouse.files(bad)
    paths = make_warehouse.files("gen2")
    assert paths["source"].endswith(os.path.join("generated", "gen2", "warehouse.yaml"))
    assert paths["docks"].endswith(os.path.join("gen2", "docks.yaml"))


@pytest.mark.parametrize("name", ["warehouse", "gen1", "gen2", "gen3"])
def test_settings_take_the_docks_and_faults_of_the_chosen_warehouse(name):
    s = settings.load(environ={"WAREHOUSE": name})
    docks = {d["id"]: d for d in yaml.safe_load(open(make_warehouse.files(name)["docks"]))[
        "docks"]}
    drone = s["fleet"]["drone"]
    assert (drone.x, drone.y, drone.heading_deg) == (*docks[drone.dock]["at"],
                                                     docks[drone.dock]["heading_deg"])
    assert [f["class"] for f in s["faults"]] == ["motor", "pump", "gauge", "panel"]
    assert s["files"]["source"] == make_warehouse.files(name)["source"]


def test_a_held_back_warehouse_needs_final_test():
    with pytest.raises(SettingsError, match="HELD BACK"):
        settings.load(environ={"WAREHOUSE": "gen4"})
    s = settings.load(environ={"WAREHOUSE": "gen4", "FINAL_TEST": "1"})
    assert s["warehouse"] == "gen4"


def test_an_unknown_warehouse_is_refused():
    with pytest.raises(SettingsError, match="no warehouse 'gen9'"):
        settings.load(environ={"WAREHOUSE": "gen9"})


def test_a_fault_table_in_scenario_yaml_is_refused(tmp_path):
    with open(settings.DEFAULT_FILE) as handle:
        data = yaml.safe_load(handle)
    data["faults"] = []
    path = tmp_path / "scenario.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(SettingsError, match="moved to the warehouse's file"):
        settings.load(str(path), environ={})


def test_a_run_is_scored_in_its_own_warehouse(tmp_path):
    run = tmp_path / "20261211_100000"
    (run / "survey" / "shared").mkdir(parents=True)
    (run / "warehouse.txt").write_text("gen2\n")
    assert settings.run_of(str(run / "survey" / "shared" / "rover_map.yaml")) == str(run)
    assert settings.load_for_run(str(run), environ={"WAREHOUSE": "gen1"})["warehouse"] == "gen2"
    (run / "warehouse.txt").write_text("gen5\n")      # a final test's run: allowed afterwards
    assert settings.load_for_run(str(run), environ={})["warehouse"] == "gen5"
    old = tmp_path / "20261201_100000"
    (old / "survey").mkdir(parents=True)              # made before step 2: no warehouse.txt
    assert settings.run_of(str(old / "survey" / "map.yaml")) == str(old)
    assert settings.load_for_run(str(old), environ={"WAREHOUSE": "gen1"})["warehouse"] == \
        "warehouse"


def test_the_rover_takes_the_latest_map_of_its_own_warehouse(tmp_path):
    for run, name in (("20261211_090000", "gen1"), ("20261211_100000", "warehouse")):
        (tmp_path / run / "survey" / "shared").mkdir(parents=True)
        (tmp_path / run / "survey" / "shared" / "rover_map.yaml").write_text("image: m.pgm\n")
        (tmp_path / run / "warehouse.txt").write_text(name)
    os.utime(tmp_path / "20261211_090000" / "survey" / "shared" / "rover_map.yaml", (1, 1))
    s = settings.load(environ={"WAREHOUSE": "gen1"})
    assert "20261211_090000" in settings.rover_map(s, str(tmp_path))
    s = settings.load(environ={"WAREHOUSE": "gen2"})
    with pytest.raises(SettingsError, match="no rover map of warehouse 'gen2'"):
        settings.rover_map(s, str(tmp_path))


def test_the_simulator_starts_the_chosen_world_on_its_docks():
    env = dict(os.environ, DRY_RUN="1", WAREHOUSE="gen2")
    out = subprocess.run(["bash", os.path.join(REPO, "scripts", "sim.sh")], env=env,
                         capture_output=True, text=True).stdout
    assert os.path.join("generated", "gen2", "warehouse.sdf") in out
    d1 = next(d for d in spec_of("gen2")["docks"] if d["id"] == "D1")
    assert f"PX4_GZ_MODEL_POSE={d1['at'][0]:g},{d1['at'][1]:g},0,0,0,1.5708" in out


def test_a_rack_is_hit_only_where_it_is_seen():
    """Each rack part's collision is its visual: no wall the sensors cannot see."""
    rack = {"id": "RX", "rect": [10.0, 5.0, 22.0, 7.4], "height_m": 6.0, "levels": 3}
    link = ET.fromstring("\n".join(make_warehouse._rack_link(rack)))

    def shapes(tag):
        return sorted((e.get("name"), e.find("pose").text, e.find("geometry/box/size").text)
                      for e in link.iter(tag))
    assert shapes("collision") and shapes("collision") == shapes("visual")
