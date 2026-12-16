"""hardware.yaml: what the robots are (docs/PLAN.md 0.9). One file for the simulation and the
real robots.

    hardware.load()                 the checked file as a dict (HardwareError lists every problem)
    hardware.mount(hw, path)        a sensor's mount: (x, y, z) m and (roll, pitch, yaw) rad
    hardware.guesses()              the values still marked "guess", as "drone.lidar_3d.mount"
    hardware.drone_sdf(hw, text)    the drone's Gazebo model from its template (model.sdf.in)
    hardware.nav2_params(...)       a Nav2 settings file with the robot's size and limits

The file is found at $SURVEY_HARDWARE, else $SURVEY_REPO/hardware.yaml, else next to this
source tree. Only PyYAML, so the scripts, the launch files and the tests all use it.
"""
import math
import os
import re
from string import Template

import yaml

FILE = "hardware.yaml"


class HardwareError(ValueError):
    pass


def path():
    if os.environ.get("SURVEY_HARDWARE"):
        return os.environ["SURVEY_HARDWARE"]
    if os.environ.get("SURVEY_REPO"):
        return os.path.join(os.environ["SURVEY_REPO"], FILE)
    here = os.path.dirname(os.path.abspath(__file__))     # src/survey_patrol/survey_patrol
    return os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(here))), FILE)


# What the code reads now (step S1: the drone). Each entry: a dotted path and its kind.
REQUIRED = {
    "drone.body.width_with_props": "positive",
    "drone.body.position_margin": "not_negative",
    "drone.body.keep_away": "not_negative",
    "drone.limits.speed": "positive",
    "drone.limits.yaw_rate": "positive",
    "drone.lidar_3d.mount": "mount",
    "drone.lidar_3d.rate": "positive",
    "drone.lidar_3d.horizontal_samples": "count",
    "drone.lidar_3d.vertical_samples": "count",
    "drone.lidar_3d.vertical_fov": "angles",
    "drone.lidar_3d.range": "range",
    "drone.lidar_3d.noise": "not_negative",
    "drone.camera.mount": "mount",
    "drone.camera.lens_offset": "xyz",
    "drone.camera.width": "count",
    "drone.camera.height": "count",
    "drone.camera.horizontal_fov": "fov",
    "drone.camera.depth_width": "count",
    "drone.camera.depth_height": "count",
    "drone.camera.depth_horizontal_fov": "fov",
    "drone.rangefinder_down.mount": "mount",
    "drone.rangefinder_down.range": "range",
    "drone.optical_flow.mount": "mount",
}


def _get(hw, dotted):
    node = hw
    for key in dotted.split("."):
        if not isinstance(node, dict) or key not in node:
            raise KeyError(dotted)
        node = node[key]
    return node


def _number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _problem(kind, v):
    """What is wrong with value v of this kind, or None."""
    if kind == "positive":
        return None if _number(v) and v > 0 else "must be a number above 0"
    if kind == "not_negative":
        return None if _number(v) and v >= 0 else "must be a number, 0 or more"
    if kind == "count":
        return None if isinstance(v, int) and not isinstance(v, bool) and v > 0 else \
            "must be a whole number above 0"
    if kind == "fov":
        return None if _number(v) and 0 < v < 180 else "must be between 0 and 180 degrees"
    if kind == "range":
        ok = isinstance(v, list) and len(v) == 2 and all(_number(x) for x in v)
        return None if ok and 0 <= v[0] < v[1] else "must be [min, max] with 0 <= min < max"
    if kind == "angles":
        ok = isinstance(v, list) and len(v) == 2 and all(_number(x) for x in v)
        return None if ok and -90 <= v[0] < v[1] <= 90 else \
            "must be [low, high] degrees, -90 <= low < high <= 90"
    if kind == "xyz":
        ok = isinstance(v, list) and len(v) == 3 and all(_number(x) for x in v)
        return None if ok and max(abs(x) for x in v) <= 0.5 else \
            "must be [x, y, z], each within 0.5 m"
    if kind == "mount":
        ok = isinstance(v, list) and len(v) == 6 and all(_number(x) for x in v)
        if not ok:
            return "must be [x, y, z, roll, pitch, yaw] (m, m, m, deg, deg, deg)"
        return None if max(abs(x) for x in v[:3]) <= 2.0 else "is more than 2 m from base_link"
    raise ValueError(kind)


def problems(hw):
    """Every problem in the file, as text; empty when it is fine."""
    if not isinstance(hw, dict):
        return ["the file is not a YAML mapping"]
    out = []
    for dotted, kind in REQUIRED.items():
        try:
            v = _get(hw, dotted)
        except KeyError:
            out.append(f"{dotted}: missing")
            continue
        p = _problem(kind, v)
        if p:
            out.append(f"{dotted} = {v!r}: {p}")
    lidar = hw.get("drone", {}).get("lidar_3d", {}).get("mount")
    if not out and any(abs(float(v)) > 1e-9 for i, v in enumerate(lidar) if i != 2):
        # MOLA gets only the lidar's height (LIDAR_POSE_Z, drone_slam.launch.py)
        out.append(f"drone.lidar_3d.mount = {lidar!r}: only a lidar straight above base_link, "
                   "level and facing forward, is supported now ([0, 0, z, 0, 0, 0])")
    return out


def load(file=None):
    file = file or path()
    try:
        with open(file) as handle:
            hw = yaml.safe_load(handle)
    except OSError as e:
        raise HardwareError(f"{file}: cannot read it ({e.strerror})") from None
    except yaml.YAMLError as e:
        raise HardwareError(f"{file}: not valid YAML ({e})") from None
    found = problems(hw)
    if found:
        raise HardwareError(f"{file}:\n  " + "\n  ".join(found))
    return hw


def guesses(file=None):
    """The dotted paths of the values whose comment starts with "guess"."""
    keys, out = [], []
    with open(file or path()) as handle:
        for line in handle:
            m = re.match(r"^( *)([A-Za-z_][\w]*):(.*)$", line.rstrip("\n"))
            if not m:
                continue
            depth = len(m.group(1)) // 2
            keys[depth:] = [m.group(2)]
            comment = m.group(3).split("#", 1)
            if len(comment) == 2 and comment[1].strip().lower().startswith("guess"):
                out.append(".".join(keys))
    return out


def mount(hw, dotted):
    """A sensor's mount: ((x, y, z) m, (roll, pitch, yaw) rad)."""
    v = _get(hw, dotted + ".mount")
    return tuple(float(x) for x in v[:3]), tuple(math.radians(float(a)) for a in v[3:])


def _pose(hw, dotted):
    xyz, rpy = mount(hw, dotted)
    return " ".join(f"{v:.6g}" for v in xyz + rpy)


def drone_sdf(hw, template):
    """The drone's model.sdf from its template: ${name} fields filled from hardware.yaml."""
    lidar = hw["drone"]["lidar_3d"]
    low, high = (math.radians(a) for a in lidar["vertical_fov"])
    fields = {
        "lidar_pose": _pose(hw, "drone.lidar_3d"),
        "lidar_rate": f"{lidar['rate']:g}",
        "lidar_h_samples": str(lidar["horizontal_samples"]),
        "lidar_v_samples": str(lidar["vertical_samples"]),
        "lidar_v_min": f"{low:.6g}",
        "lidar_v_max": f"{high:.6g}",
        "lidar_range_min": f"{lidar['range'][0]:g}",
        "lidar_range_max": f"{lidar['range'][1]:g}",
        "lidar_noise": f"{lidar['noise']:g}",
        "camera_pose": _pose(hw, "drone.camera"),
        "rangefinder_pose": _pose(hw, "drone.rangefinder_down"),
        "rangefinder_range_min": f"{hw['drone']['rangefinder_down']['range'][0]:g}",
        "rangefinder_range_max": f"{hw['drone']['rangefinder_down']['range'][1]:g}",
        "flow_pose": _pose(hw, "drone.optical_flow"),
    }
    return Template(template).substitute(fields)


def camera_lens(hw, robot):
    """The colour lens's place on base_link: the camera's mount plus its lens offset (m)."""
    xyz, _ = mount(hw, f"{robot}.camera")
    return [round(a + float(b), 6) for a, b in zip(xyz, hw[robot]["camera"]["lens_offset"])]


def robot_radius(hw, robot):
    """Nav2's hard limit: the body (across the props) and the position error. Any room kept
    beyond it is a cost (keep_away), not part of the limit: a robot that stopped close to a
    shelf must still be able to plan its way out."""
    body = hw[robot]["body"]
    return body["width_with_props"] / 2 + body["position_margin"]


def nav2_params(text, hw, robot):
    """A Nav2 settings file (YAML text) with the robot's size and limits from hardware.yaml:
    the costmaps' robot_radius and inflation_radius (robot_radius + keep_away), the controller's
    top speeds. Other settings are kept."""
    params = yaml.safe_load(text)
    root = params["/**"]
    speed = float(hw[robot]["limits"]["speed"])
    turn = math.radians(float(hw[robot]["limits"]["yaw_rate"]))
    radius = robot_radius(hw, robot)
    for costmap in ("local_costmap", "global_costmap"):
        costmap_params = root[costmap][costmap]["ros__parameters"]
        costmap_params["robot_radius"] = round(radius, 4)
        costmap_params["inflation_layer"]["inflation_radius"] = round(
            radius + float(hw[robot]["body"]["keep_away"]), 4)
    follow = root["controller_server"]["ros__parameters"]["FollowPath"]
    follow["vx_max"] = speed
    follow["vx_min"] = max(float(follow["vx_min"]), -speed)
    follow["vy_max"] = min(float(follow["vy_max"]), speed)
    follow["wz_max"] = round(turn, 4)
    return yaml.safe_dump(params, sort_keys=False)
