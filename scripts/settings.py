#!/usr/bin/env python3
"""Reads scenario.yaml (the settings of ./run), checks it, and answers the shell scripts.

    settings.py env [NAME=value ...]   `export NAME=value` lines for the run's settings
    settings.py ids                    the robots' ids, one per line
    settings.py vehicle <id> <field>   one value of a robot (fields: see VEHICLE_FIELDS)
    settings.py spawn rover            Gazebo's request that puts the rover on its dock (sim.sh)
    settings.py bridge <id>            the robot's ros_gz_bridge config (YAML) on stdout
    settings.py rover_map              the saved map the rover drives on (rover_map: a path, or
                                       latest: the newest survey's shared/rover_map.yaml of
                                       the same warehouse in ~/survey_logs)
    settings.py survey_folder <map>    the survey folder of such a map
    settings.py rover_start            "x y yaw": the rover's dock in that map's frame
    settings.py warehouse <key>        a path of the chosen warehouse: source (its description),
                                       sdf, dataset_sdf, docks, assets; world_dir: sdf's folder
    settings.py check                  check everything; exit 1 with the reason
    settings.py models                 build the Gazebo models from hardware.yaml (model.sdf from
                                       model.sdf.in), list hardware.yaml's guesses
    settings.py world                  Gazebo's world name (its clock: /world/<name>/clock)
    settings.py parts sim              the parts of a simulated run: "tab|part|machine|command"
    settings.py parts real <machine>   the parts that run on one real machine (drone, rover,
                                       ground), same lines (docs/PLAN.md 0.7, step S2)
    settings.py realcheck <machine>    what stops a real start (drivers, ports); exit 1 if any
    settings.py drivers <machine>      the real sensor drivers: one `ros2 launch` argument list
                                       per line (shell-quoted)
    settings.py reallink drone         "fcu_url system_id" of the real drone's PX4
    settings.py netenv                 `export NAME=value` lines of a real machine's ROS 2
                                       discovery (hardware.yaml network; scripts/env.sh)
    settings.py net <key>              one value of hardware.yaml's network section
    settings.py ssh <robot>            user@address of a robot's computer (scripts/transfer.sh)
    settings.py chrony <machine>       the clock settings of a real machine (./run setup)
    settings.py survey_result <file>   exit 1 and the reason when a survey may not be used
    settings.py place                  what a run's warehouse.txt says: the warehouse, or
                                       site:<name> for a real run (SURVEY_MODE=real)

SURVEY_MODE=real (./run real <machine>): the building is a real site (sites/<site>/site.yaml:
its docks, the detector's classes and the inspection requests) in place of a Gazebo warehouse.

A top-level setting of scenario.yaml (e.g. headless) is changed for one run by NAME=value in
capitals: as an argument (./run HEADLESS=1, checked: a typo is refused) or in the environment
(HEADLESS=1 ./run). An argument wins over the environment, the environment over the file.

Only the standard library and PyYAML (ROS installs it).
"""

import argparse
import math
import os
import shlex
import sys

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRINGUP = os.path.join(REPO, "src", "survey_patrol_bringup")
DEFAULT_FILE = os.path.join(REPO, "scenario.yaml")
sys.path.insert(0, os.path.join(BRINGUP, "scripts"))
import make_warehouse  # noqa: E402  (the warehouses' files: one place says where they are)
sys.path.insert(0, os.path.join(REPO, "src", "survey_patrol"))
from survey_patrol import hardware  # noqa: E402  (hardware.yaml: what the robots are)
MODELS_DIR = os.path.join(BRINGUP, "models")
WORLD = "warehouse"

# The two robots. Fixed, so every topic and frame name is known in advance. The number names the
# model in Gazebo (<model>_<instance>). The drone flies with PX4: PX4 instance N listens for
# MAVROS on UDP 14540 + N and is MAVLink system 1 + N (PX4's rcS: MAV_SYS_ID = px4_instance + 1).
# Get tgt_system wrong and PX4 ignores arming and mode commands while the link looks healthy
# (learned in ROS2-Gazebo-Simulation). The rover has no PX4 (step U): Gazebo's DiffDrive takes
# its speeds, as its base driver does on the real rover.
ROLES = {
    "drone": {"instance": 1, "autostart": 4001},   # PX4 airframe 4001_gz_x500
    "rover": {"instance": 2, "autostart": None},   # no PX4
}
SCALARS = {"headless": bool, "gz_verbose": int,      # what NAME=value may change
           "flight_height_m": float, "survey": bool, "survey_timeout_min": float,
           "rover_map": str, "dispatch": bool, "warehouse": str, "final_test": bool,
           "record_raw": bool, "site": str}
SITES = os.path.join(REPO, "sites")   # real buildings (SURVEY_MODE=real): sites/<name>/site.yaml
SITE_PREFIX = "site:"                  # a real run's warehouse.txt: site:<name>
TO_REVIEW = "to review"                # a real close-up's result: a person judges the picture
RUN_WAREHOUSE = "warehouse.txt"   # in a run's folder: the warehouse it ran in (scripts/session.sh)
LOGS_ROOT = os.environ.get("SURVEY_LOGS_ROOT", os.path.expanduser("~/survey_logs"))
# the drone's flying height: above the clutter, below the overhead pipes (4.5 m)
FLIGHT_HEIGHT_RANGE_M = (1.0, 4.0)
VEHICLE_FIELDS = ("type", "instance", "fcu_url", "tgt_system", "model", "gz_model", "autostart",
                  "dock", "pose")
FAULT_RADIUS_M = 1.5
# The three computers of the real system (docs/PLAN.md 0.7). In simulation they are one PC.
MACHINES = ("drone", "rover", "ground")


class SettingsError(ValueError):
    """scenario.yaml (or a NAME=value) is wrong; the message says where and why."""


def _bool(text):
    value = str(text).strip().lower()
    if value in ("1", "true", "yes", "on"):
        return True
    if value in ("0", "false", "no", "off", ""):
        return False
    raise ValueError(f"{text!r} is not true/false (1/0)")


def _read_yaml(path, what):
    try:
        with open(path) as handle:
            return yaml.safe_load(handle)
    except OSError as exc:
        raise SettingsError(f"cannot read {what} {path}: {exc.strerror}") from None
    except yaml.YAMLError as exc:
        raise SettingsError(f"{path} is not valid YAML: {exc}") from None


def load(path=None, overrides=(), environ=None):
    """The checked settings: a dict. `overrides` are "NAME=value" texts (arguments)."""
    path = path or DEFAULT_FILE
    environ = os.environ if environ is None else environ
    data = _read_yaml(path, "the settings file")
    if not isinstance(data, dict):
        raise SettingsError(f"{path} must be a mapping of settings.")
    known = set(SCALARS) | {"fleet", "seeds"}
    if "faults" in data:
        raise SettingsError(f"{path}: the fault table moved to the warehouse's file "
                            "(worlds/warehouse.yaml, `faults`): it names places in one building.")
    unknown = set(data) - known
    if unknown:
        raise SettingsError(f"{path}: unknown setting(s) {sorted(unknown)}; "
                            f"known: {sorted(known)}.")
    given = {}
    for text in overrides:
        name, sep, value = text.partition("=")
        if not sep or name.lower() not in SCALARS or name != name.upper():
            names = ", ".join(n.upper() for n in SCALARS)
            raise SettingsError(f"{text!r}: not a setting. Settings that NAME=value can change: "
                                f"{names}.")
        given[name.lower()] = value
    settings = {}
    for name, kind in SCALARS.items():
        if name not in data:
            raise SettingsError(f"{path}: setting {name!r} is missing.")
        raw, source = data[name], path
        if name.upper() in environ:
            raw, source = environ[name.upper()], f"the environment ({name.upper()})"
        if name in given:
            raw, source = given[name], f"the command line ({name.upper()})"
        try:
            settings[name] = _bool(raw) if kind is bool else kind(raw)
        except ValueError as exc:
            raise SettingsError(f"{name} from {source}: {exc}") from None
    low, high = FLIGHT_HEIGHT_RANGE_M
    if not low <= settings["flight_height_m"] <= high:
        raise SettingsError(f"flight_height_m {settings['flight_height_m']:g} is outside "
                            f"{low:g} .. {high:g} m.")
    if not 1.0 <= settings["survey_timeout_min"] <= 240.0:
        raise SettingsError(f"survey_timeout_min {settings['survey_timeout_min']:g} is outside "
                            "1 .. 240 minutes.")
    if environ.get("SURVEY_MODE", "sim") == "real":
        return _load_site(settings, data, path)
    try:
        paths = make_warehouse.files(settings["warehouse"])
    except ValueError as exc:
        raise SettingsError(f"warehouse: {exc}.") from None
    spec = _read_yaml(paths["source"], "the warehouse's file")
    settings["place"] = settings["warehouse"]
    if spec.get("held_back") and not settings["final_test"]:
        raise SettingsError(f"warehouse {settings['warehouse']!r} is HELD BACK for the final "
                            "test (docs/PLAN.md 1.3, step 10): it starts only with "
                            "final_test: true (FINAL_TEST=1). Develop on another one.")
    settings["files"] = paths
    settings["fleet"] = _fleet(data.get("fleet"), path, docks(paths["docks"]))
    settings["faults"] = _faults(spec.get("faults") or [], paths["source"], paths["assets"])
    seeds = data.get("seeds") or {}
    if not isinstance(seeds, dict) or not all(isinstance(v, int) for v in seeds.values()):
        raise SettingsError(f"{path}: seeds must be a mapping of whole numbers.")
    settings["seeds"] = seeds
    return settings


def site_files(name):
    """The files of a real site, in the same keys as a warehouse's: one site.yaml holds its
    docks, the classes and the inspection requests. ValueError when there is no such site."""
    path = os.path.join(SITES, name, "site.yaml")
    if not name or os.sep in name or name.startswith(".") or not os.path.isfile(path):
        have = sorted(d for d in os.listdir(SITES)
                      if os.path.isfile(os.path.join(SITES, d, "site.yaml"))) \
            if os.path.isdir(SITES) else []
        raise ValueError(f"no site {name!r} (have: {', '.join(have) or 'none'}; a site is "
                         "sites/<name>/site.yaml)")
    return {"source": path, "docks": path, "assets": path}


def _load_site(settings, data, path):
    """load() for a real run: the site in place of the warehouse (no Gazebo, no true assets)."""
    try:
        paths = site_files(settings["site"])
    except ValueError as exc:
        raise SettingsError(f"site: {exc}.") from None
    spec = _read_yaml(paths["source"], "the site's file")
    classes = spec.get("classes")
    if not isinstance(classes, list) or not classes or \
            not all(isinstance(c, str) for c in classes):
        raise SettingsError(f"{paths['source']}: classes must be the detector's class names.")
    settings["files"] = paths
    settings["place"] = SITE_PREFIX + settings["site"]
    settings["fleet"] = _fleet(data.get("fleet"), path, docks(paths["docks"]))
    settings["faults"] = _inspections(spec.get("inspect") or [], paths["source"], classes)
    seeds = data.get("seeds") or {}
    if not isinstance(seeds, dict) or not all(isinstance(v, int) for v in seeds.values()):
        raise SettingsError(f"{path}: seeds must be a mapping of whole numbers.")
    settings["seeds"] = seeds
    return settings


def _inspections(requests, path, classes):
    """A real site's inspection requests (site.yaml `inspect`), in the fault table's form. They
    come from people (a maintenance ticket, an alarm), not from a simulated fault: the rover's
    close-up is for a person to judge (result "to review")."""
    if not isinstance(requests, list):
        raise SettingsError(f"{path}: inspect must be a list.")
    out = []
    for i, r in enumerate(requests):
        where = f"{path}: inspect[{i}]"
        if not isinstance(r, dict) or set(r) != {"class", "at", "reason"}:
            raise SettingsError(f"{where} needs exactly class, at and reason.")
        if r["class"] not in classes:
            raise SettingsError(f"{where}: class {r['class']!r} is not one of {classes}.")
        try:
            x, y = (float(v) for v in r["at"])
        except (TypeError, ValueError):
            raise SettingsError(f"{where}: at must be [x, y] in metres.") from None
        out.append({"class": r["class"], "at": [x, y], "suspect": str(r["reason"]),
                    "close_up": TO_REVIEW})
    return out


def docks(path=None):
    """{dock id: (x, y, heading_deg)} from a warehouse's docks file (default: the default
    warehouse's, maps/warehouse_docks.yaml)."""
    data = _read_yaml(path or make_warehouse.files()["docks"], "the docks file")
    return {d["id"]: (float(d["at"][0]), float(d["at"][1]), float(d.get("heading_deg", 0.0)))
            for d in data["docks"]}


def _is_model(name):
    """A robot model: its model.sdf, or the template it is built from (settings.py models)."""
    return any(os.path.isfile(os.path.join(MODELS_DIR, name, f))
               for f in ("model.sdf", "model.sdf.in"))


# the models built from hardware.yaml
TEMPLATED = {"x500_survey": hardware.drone_sdf, "ugv_rover": hardware.rover_sdf}


def build_models(hw):
    """model.sdf from model.sdf.in, with hardware.yaml's values, for every templated model.
    Returns the models built."""
    built = []
    for name in sorted(os.listdir(MODELS_DIR)):
        template = os.path.join(MODELS_DIR, name, "model.sdf.in")
        if not os.path.isfile(template):
            continue
        if name not in TEMPLATED:
            raise SettingsError(f"{template}: no builder for it in settings.py TEMPLATED")
        with open(template) as handle:
            text = TEMPLATED[name](hw, handle.read())
        out = os.path.join(MODELS_DIR, name, "model.sdf")
        with open(out + ".tmp", "w") as handle:
            handle.write(text)
        os.replace(out + ".tmp", out)
        built.append(name)
    return built


def _fleet(fleet, path, known_docks):
    if not isinstance(fleet, dict) or set(fleet) != set(ROLES):
        raise SettingsError(f"{path}: fleet must name exactly {sorted(ROLES)} "
                            f"(got {sorted(fleet) if isinstance(fleet, dict) else fleet!r}).")
    out, used = {}, {}
    for vid, entry in fleet.items():
        if not isinstance(entry, dict) or set(entry) != {"model", "dock"}:
            raise SettingsError(f"{path}: fleet.{vid} needs exactly model and dock.")
        model, dock = str(entry["model"]), str(entry["dock"])
        if not _is_model(model):
            have = sorted(d for d in os.listdir(MODELS_DIR) if _is_model(d))
            raise SettingsError(f"{path}: fleet.{vid}.model {model!r} is not in "
                                f"src/survey_patrol_bringup/models (have: {', '.join(have)}).")
        if dock not in known_docks:
            raise SettingsError(f"{path}: fleet.{vid}.dock {dock!r} does not exist "
                                f"(have: {', '.join(sorted(known_docks))}).")
        if dock in used:
            raise SettingsError(f"{path}: {used[dock]} and {vid} both start on dock {dock}.")
        used[dock] = vid
        out[vid] = Vehicle(vid, model, dock, known_docks[dock])
    return out


def _faults(faults, path, assets_file):
    if not isinstance(faults, list):
        raise SettingsError(f"{path}: faults must be a list.")
    truth = _read_yaml(assets_file, "the assets file")
    classes = truth["classes"]
    out = []
    for i, f in enumerate(faults):
        where = f"{path}: faults[{i}]"
        if not isinstance(f, dict) or set(f) != {"class", "at", "suspect", "close_up"}:
            raise SettingsError(f"{where} needs exactly class, at, suspect and close_up.")
        if f["class"] not in classes:
            raise SettingsError(f"{where}: class {f['class']!r} is not one of {classes}.")
        try:
            x, y = (float(v) for v in f["at"])
        except (TypeError, ValueError):
            raise SettingsError(f"{where}: at must be [x, y] in metres.") from None
        if f["close_up"] not in ("confirmed", "cleared"):
            raise SettingsError(f"{where}: close_up must be confirmed or cleared.")
        # A typo in `at` would make a fault that can never be found: check it names a real asset.
        near = [a["id"] for a in truth["assets"] if a["class"] == f["class"]
                and ((a["at"][0] - x) ** 2 + (a["at"][1] - y) ** 2) ** 0.5 <= FAULT_RADIUS_M]
        if not near:
            raise SettingsError(f"{where}: no {f['class']} within {FAULT_RADIUS_M} m of "
                                f"({x:g}, {y:g}) in the warehouse.")
        out.append({"class": f["class"], "at": [x, y], "suspect": str(f["suspect"]),
                    "close_up": f["close_up"]})
    return out


class Vehicle:
    """One robot with its derived values."""

    def __init__(self, vid, model, dock, dock_pose):
        self.id, self.model, self.dock = vid, model, dock
        self.type = vid
        self.instance = ROLES[vid]["instance"]
        self.autostart = ROLES[vid]["autostart"]
        self.x, self.y, self.heading_deg = dock_pose

    @property
    def fcu_url(self):
        """MAVROS's connection: PX4 instance N sends to UDP port 14540 + N."""
        return f"udp://:{14540 + self.instance}@"

    @property
    def tgt_system(self):
        return 1 + self.instance

    @property
    def gz_model(self):
        """The model's name in Gazebo: PX4 appends the instance number; the rover is spawned
        with the same kind of name (spawn_request)."""
        return f"{self.model}_{self.instance}"

    def spawn_request(self):
        """gz.msgs.EntityFactory (text format) that puts the model on its dock: Gazebo's
        /world/<world>/create service. For the rover, which no PX4 spawns."""
        sdf = os.path.join(MODELS_DIR, self.model, "model.sdf")
        half = math.radians(self.heading_deg) / 2
        return (f'sdf_filename: "{sdf}" name: "{self.gz_model}" allow_renaming: false '
                f"pose {{ position {{ x: {self.x:g} y: {self.y:g} z: 0.02 }} "
                f"orientation {{ z: {math.sin(half):.6f} w: {math.cos(half):.6f} }} }}")

    @property
    def pose(self):
        """PX4_GZ_MODEL_POSE: x,y,z,roll,pitch,yaw (yaw in radians)."""
        return f"{self.x:g},{self.y:g},0,0,0,{math.radians(self.heading_deg):g}"

    def field(self, name):
        if name not in VEHICLE_FIELDS:
            raise SettingsError(f"unknown field {name!r}; have {', '.join(VEHICLE_FIELDS)}.")
        return getattr(self, name)


def bridge_yaml(vehicle):
    """The robot's ros_gz_bridge config: config/bridge_<id>.yaml with {world} and {model}."""
    path = os.path.join(BRINGUP, "config", f"bridge_{vehicle.id}.yaml")
    entries = _read_yaml(path, "the bridge template")
    if not isinstance(entries, list) or not entries:
        raise SettingsError(f"{path} must be a non-empty list of bridge entries.")
    out = []
    for entry in entries:
        entry = dict(entry)
        entry["gz_topic_name"] = entry["gz_topic_name"].format(world=WORLD, model=vehicle.gz_model)
        if not entry["ros_topic_name"].startswith(vehicle.id + "/"):
            raise SettingsError(f"{path}: ros_topic_name {entry['ros_topic_name']!r} must start "
                                f"with '{vehicle.id}/'.")
        out.append(entry)
    return yaml.safe_dump(out, sort_keys=False)


def rover_map(settings, logs_root=None):
    """The saved map's yaml the rover drives on: rover_map as a path, or for "latest" the rover's
    map of the newest survey under logs_root that has one (<run>/survey/shared/rover_map.yaml,
    made from the drone's data at the rover's height, step R). Never the drone's own map.yaml:
    that is a slice at the flying height, not what the rover's lidar sees."""
    want = settings["rover_map"].strip()
    if want != "latest":
        path = os.path.abspath(os.path.expanduser(want))
        if not os.path.isfile(path):
            raise SettingsError(f"rover_map {want!r}: no such file.")
        return path
    root = logs_root or LOGS_ROOT
    try:
        runs = os.listdir(root)
    except OSError:
        runs = []
    # only a map of the same warehouse: another building's map would put the rover anywhere
    maps = [os.path.join(root, r, "survey", "shared", "rover_map.yaml") for r in runs
            if r != "latest" and run_warehouse(os.path.join(root, r)) == settings["place"]]
    maps = [m for m in maps if os.path.isfile(m)]
    if not maps:
        raise SettingsError(f"rover_map latest: no rover map of "
                            f"{settings['place']!r} in {root}/*/survey/shared/"
                            "rover_map.yaml. Run a survey first (./run with survey: true), or "
                            "set rover_map to a rover_map.yaml.")
    return max(maps, key=os.path.getmtime)


def run_warehouse(run):
    """The warehouse a run folder ran in (its warehouse.txt); "warehouse" for a run made before
    there were more (docs/PLAN.md part 1, step 2)."""
    try:
        with open(os.path.join(run, RUN_WAREHOUSE)) as handle:
            return handle.read().strip() or make_warehouse.DEFAULT
    except OSError:
        return make_warehouse.DEFAULT


def run_of(path):
    """The run folder that a map, a survey folder or a run folder belongs to: the nearest folder
    up from `path` with a warehouse.txt, or the parent of a "survey" folder. None if not found."""
    folder = os.path.abspath(path if os.path.isdir(path) else os.path.dirname(path))
    for _ in range(4):
        if os.path.isfile(os.path.join(folder, RUN_WAREHOUSE)):
            return folder
        if os.path.basename(folder) == "survey":
            return os.path.dirname(folder)
        folder = os.path.dirname(folder)
    return None


def load_for_run(run, path=None, environ=None):
    """The settings with the warehouse a run ran in (its warehouse.txt), whatever the setting is
    now: the tools after a run score it against its own building. A held-back warehouse's run was
    a final test, so it is allowed here. run None: load() as it is."""
    if not run:
        return load(path, environ=environ)
    name = run_warehouse(run)
    if name.startswith(SITE_PREFIX):     # a real run: its site, read in the real mode
        env = dict(os.environ if environ is None else environ, SURVEY_MODE="real")
        return load(path, [f"SITE={name[len(SITE_PREFIX):]}"], env)
    overrides = [f"WAREHOUSE={name}"]
    try:
        spec = _read_yaml(make_warehouse.files(name)["source"], "the warehouse's file")
    except ValueError as exc:
        raise SettingsError(f"{run}: warehouse {name!r}: {exc}.") from None
    if spec.get("held_back"):
        overrides.append("FINAL_TEST=1")
    return load(path, overrides, environ)


def survey_result(path):
    """None when the survey at path (its result.yaml, written by survey_mission at its end) is
    complete; else the reason it may not be used. A survey that did not end by itself (the
    drone landed early: the pilot lands it when PX4 stops following the SLAM pose, a lost
    position; or PX4 took over) may have a wrong map after that moment (docs/PLAN.md 0.5b)."""
    try:
        with open(path) as handle:
            result = yaml.safe_load(handle) or {}
    except (OSError, yaml.YAMLError) as exc:
        return f"no survey result ({exc})"
    if result.get("complete") is True:
        return None
    return (f"the survey did not end by itself ({result.get('why', 'unknown')}): its map may "
            "be wrong after that moment, so it is not used. Look at the flight_drone lines (a "
            "lost position lands the drone), then run the survey again.")


def survey_folder(map_yaml):
    """The survey folder of a map the rover drives on: <run>/survey for survey/map.yaml and for
    survey/shared/rover_map.yaml."""
    folder = os.path.dirname(os.path.abspath(map_yaml))
    return os.path.dirname(folder) if os.path.basename(folder) == "shared" else folder


def rover_start(settings):
    """(x, y, yaw) of the rover's dock in the saved map's frame. The map's origin is where the
    drone started mapping: its dock, facing its dock's heading (slam_toolbox starts there)."""
    drone, rover = settings["fleet"]["drone"], settings["fleet"]["rover"]
    h = math.radians(drone.heading_deg)
    dx, dy = rover.x - drone.x, rover.y - drone.y
    x = math.cos(h) * dx + math.sin(h) * dy
    y = -math.sin(h) * dx + math.cos(h) * dy
    yaw = math.radians(rover.heading_deg - drone.heading_deg)
    return x, y, math.atan2(math.sin(yaw), math.cos(yaw))


def parts(settings, mode, machine=None):
    """The parts of a run, in start order: (tab, part, machine, command). A command is a script
    of scripts/ and its arguments.

    sim: every machine's parts on one PC, plus the simulation's own (Gazebo and both PX4s, the
    clock, the sensor bridges, the readiness check), in tabs sim, drone, rover, scenario.
    real: the parts of one machine only; the sensor drivers of hardware.yaml take the bridge's
    place. A part is the same program in both modes (docs/PLAN.md 0.9)."""
    if mode not in ("sim", "real"):
        raise SettingsError(f"mode {mode!r}: sim or real")
    sim = mode == "sim"
    if not sim and machine not in MACHINES:
        raise SettingsError(f"which machine is this? ./run real {'|'.join(MACHINES)}")
    out = [("sim", "sim", "sim", "sim.sh"), ("sim", "clock", "sim", "clock.sh")] if sim else []
    for rid in settings["fleet"]:
        if not sim and rid != machine:
            continue
        out.append((rid, f"bridge_{rid}", "sim", f"bridge.sh {rid}") if sim else
                   (rid, f"drivers_{rid}", rid, f"drivers.sh {rid}"))
        if rid == "drone":      # step 2: the drone maps and flies; step 3: its survey
            out += [(rid, "link_drone", rid, "link.sh drone"),
                    (rid, "slam_drone", rid, "drone.sh slam"),
                    (rid, "flight_drone", rid, "drone.sh flight")]
            if settings["survey"]:
                out.append((rid, "survey_drone", rid, "drone.sh survey"))
        if rid == "rover":      # odometry, map frame (the drone's map, step R), driving
            out += [(rid, "odom_rover", rid, "rover.sh odom"),
                    (rid, "map_rover", rid, "rover.sh map"),
                    (rid, "drive_rover", rid, "rover.sh drive")]
            if settings["dispatch"]:    # step 6: it visits the assets the ground PC found
                out.append((rid, "dispatch_rover", rid, "rover.sh dispatch"))
    if sim:
        out.append(("scenario", "readiness", "sim", "ros.sh ros2 run survey_patrol readiness"))
    if not sim and machine == "ground":
        # the ROS 2 discovery server every real node finds the others through (step N)
        out.append(("ground", "discovery", "ground", "network.sh server"))
    if settings["dispatch"] and (sim or machine == "ground"):
        # step 6 on the ground PC: the screening, the hand-over to the rover, the report
        out.append(("scenario" if sim else "ground", "mission", "ground", "mission.sh"))
    if not out:
        raise SettingsError(f"nothing runs on the {machine} with these settings (the ground PC "
                            "runs the mission: dispatch: true)")
    return out


def env_lines(settings):
    """`export NAME=value` lines (true/false as 1/0) for the shell."""
    lines = []
    for name in SCALARS:
        value = settings[name]
        if isinstance(value, bool):
            value = int(value)
        lines.append(f"export {name.upper()}={shlex.quote(str(value))}")
    return lines


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--file", default=os.environ.get("SCENARIO_FILE"))
    sub = parser.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("env")
    e.add_argument("overrides", nargs="*")
    sub.add_parser("ids")
    sub.add_parser("check")
    sub.add_parser("models")
    sub.add_parser("world")
    sub.add_parser("rover_map")
    sub.add_parser("rover_start")
    w = sub.add_parser("warehouse")
    w.add_argument("key")
    f = sub.add_parser("survey_folder")
    f.add_argument("map")
    v = sub.add_parser("vehicle")
    v.add_argument("id")
    v.add_argument("field")
    b = sub.add_parser("bridge")
    b.add_argument("id")
    pa = sub.add_parser("parts")
    pa.add_argument("mode", choices=("sim", "real"))
    pa.add_argument("machine", nargs="?")
    for name in ("realcheck", "drivers"):
        sub.add_parser(name).add_argument("machine", choices=MACHINES)
    sub.add_parser("reallink").add_argument("machine", choices=("drone",))
    sub.add_parser("netenv")
    sub.add_parser("net").add_argument("key")
    sub.add_parser("ssh").add_argument("machine", choices=("drone", "rover"))
    sub.add_parser("chrony").add_argument("machine", choices=MACHINES)
    sub.add_parser("place")
    sub.add_parser("survey_result").add_argument("path")
    sub.add_parser("spawn").add_argument("id", choices=("rover",))
    args = parser.parse_args(argv)
    if args.cmd == "survey_result":
        why = survey_result(args.path)
        if why:
            print(why)
        return 1 if why else 0
    if args.cmd in ("realcheck", "drivers", "reallink", "netenv", "net", "ssh", "chrony"):
        try:
            hw = hardware.load()
        except hardware.HardwareError as exc:
            print(f"hardware.yaml: {exc}", file=sys.stderr)
            return 2
        if args.cmd == "realcheck":
            found = hardware.real_problems(hw, args.machine)
            for line in found:
                print(f"hardware.yaml: {line}", file=sys.stderr)
            return 1 if found else 0
        if args.cmd == "drivers":
            for _, launch in hardware.drivers(hw, args.machine)[0]:
                print(shlex.join(launch))
            return 0
        if args.cmd == "netenv":
            for name, value in hardware.network_env(hw).items():
                print(f"export {name}={shlex.quote(value)}")
            return 0
        if args.cmd == "net":
            if args.key not in hw["network"]:
                print(f"hardware.yaml: no network.{args.key}", file=sys.stderr)
                return 2
            print(hw["network"][args.key])
            return 0
        if args.cmd == "ssh":
            print(hardware.ssh_target(hw, args.machine))
            return 0
        if args.cmd == "chrony":
            print("\n".join(hardware.chrony_conf(hw, args.machine)))
            return 0
        url, system = hardware.real_link(hw, args.machine)
        print(url, system)
        return 0
    if args.cmd == "models":
        try:
            hw = hardware.load()
        except hardware.HardwareError as exc:
            print(f"hardware.yaml: {exc}", file=sys.stderr)
            return 2
        try:
            built = build_models(hw)
        except SettingsError as exc:
            print(exc, file=sys.stderr)
            return 2
        print(f"models built from {hardware.path()}: {', '.join(built)}")
        guessed = hardware.guesses()
        if guessed:
            print(f"hardware.yaml: {len(guessed)} value(s) still a guess (measure them on the "
                  f"real robots): {', '.join(guessed)}")
        return 0
    try:
        settings = load(args.file, getattr(args, "overrides", ()))
        fleet = settings["fleet"]
        if args.cmd == "env":
            print("\n".join(env_lines(settings)))
        elif args.cmd == "place":
            print(settings["place"])
        elif args.cmd == "ids":
            print("\n".join(fleet))
        elif args.cmd == "rover_map":
            print(rover_map(settings))
        elif args.cmd == "survey_folder":
            print(survey_folder(args.map))
        elif args.cmd == "rover_start":
            print(" ".join(f"{v:.3f}" for v in rover_start(settings)))
        elif args.cmd == "warehouse":
            paths = settings["files"]
            if args.key == "world_dir":
                print(os.path.dirname(paths["sdf"]))
            elif args.key in paths:
                print(paths[args.key])
            else:
                raise SettingsError(f"no warehouse path {args.key!r} (have: world_dir, "
                                    f"{', '.join(sorted(paths))}).")
        elif args.cmd == "world":
            print(WORLD)
        elif args.cmd == "parts":
            for part in parts(settings, args.mode, args.machine):
                print("|".join(part))
        elif args.cmd == "check":
            robots = ", ".join(f"{v.id} ({v.model} on {v.dock})" for v in fleet.values())
            print(f"settings ok: {settings['place']}; {robots}; "
                  f"{len(settings['faults'])} fault(s) in the table")
        else:
            if args.id not in fleet:
                raise SettingsError(f"no robot {args.id!r} (have: {', '.join(fleet)}).")
            if args.cmd == "vehicle":
                print(fleet[args.id].field(args.field))
            elif args.cmd == "spawn":
                print(fleet[args.id].spawn_request())
            else:
                sys.stdout.write(bridge_yaml(fleet[args.id]))
    except SettingsError as exc:
        where = "./run" if args.cmd == "parts" else "scenario.yaml"
        print(f"{where}: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
