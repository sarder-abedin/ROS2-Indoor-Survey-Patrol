"""hardware.yaml: what the robots are (docs/PLAN.md 0.9). One file for the simulation and the
real robots.

    hardware.load()                 the checked file as a dict (HardwareError lists every problem)
    hardware.mount(hw, path)        a sensor's mount: (x, y, z) m and (roll, pitch, yaw) rad
    hardware.guesses()              the values still marked "guess", as "drone.lidar_3d.mount"
    hardware.drone_sdf(hw, text)    the drone's Gazebo model from its template (model.sdf.in)
    hardware.rover_sdf(hw, text)    the rover's Gazebo model from its template (model.sdf.in)
    hardware.footprint(hw)          the rover's footprint for Nav2: its body and the margin
    hardware.lidar_body(hw)         that footprint as the rover's 2D lidar sees it (step L)
    hardware.lidar_min_range(hw)    AMCL's laser_min_range: the circle inside the footprint
    hardware.nav2_params(...)       a Nav2 settings file with the robot's size and limits
    hardware.collision_monitor(...) the emergency stop's settings (Nav2's collision monitor, G3)
    hardware.drivers(hw, machine)   the real sensors' `ros2 launch` arguments, and what is missing
    hardware.real_link(hw, machine) MAVROS's fcu_url and PX4's system id on the real drone
    hardware.real_problems(...)     what stops `./run real <machine>` (step S2)

The file is found at $SURVEY_HARDWARE, else $SURVEY_REPO/hardware.yaml, else next to this
source tree. Only PyYAML, so the scripts, the launch files and the tests all use it.
"""
import math
import os
import re
import shlex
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


# What the code reads. Each entry: a dotted path and its kind.
REQUIRED = {
    "drone.body.width_with_props": "positive",
    "drone.body.position_margin": "not_negative",
    "drone.body.keep_away": "not_negative",
    "drone.body.height": "positive",
    "drone.limits.speed": "positive",
    "drone.limits.yaw_rate": "positive",
    "drone.limits.braking": "positive",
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
    "drone.imu.real_topic": "topic",
    "drone.flight_controller.real_port": "text",
    "drone.flight_controller.real_system_id": "count",
    "rover.base.wheel_separation": "positive",
    "rover.base.wheel_base": "positive",
    "rover.base.wheel_radius": "positive",
    "rover.body.length": "positive",
    "rover.body.width": "positive",
    "rover.body.height": "positive",
    "rover.body.mass": "positive",
    "rover.body.position_margin": "not_negative",
    "rover.body.keep_away": "not_negative",
    "rover.limits.speed": "positive",
    "rover.limits.yaw_rate": "positive",
    "rover.limits.braking": "positive",
    "rover.lidar_2d.mount": "mount",
    "rover.lidar_2d.rate": "positive",
    "rover.lidar_2d.samples": "count",
    "rover.lidar_2d.range": "range",
    "rover.lidar_2d.noise": "not_negative",
    "rover.pan_tilt.mount": "mount",
    "rover.pan_tilt.tilt_height": "not_negative",
    "rover.pan_tilt.pan_range": "turn",
    "rover.pan_tilt.tilt_range": "angles",
    "rover.pan_tilt.speed": "positive",
    "rover.camera.offset": "xyz",
    "rover.camera.width": "count",
    "rover.camera.height": "count",
    "rover.camera.horizontal_fov": "fov",
    "network.ground_ip": "ipv4",
    "network.subnet": "subnet",
    "network.discovery_port": "port",
    "network.ros_domain_id": "domain",
    "network.drone_ssh": "ssh",
    "network.rover_ssh": "ssh",
    "network.max_clock_offset": "positive",
}

# The sensors that a ROS 2 driver gives on the real robot (step S2), and what the robot software
# reads from each: the topics the simulation's bridge gives (scripts/settings.py bridge). The
# drone's rangefinder and optical flow sensor are wired to PX4, not to the onboard computer. The
# rover has no PX4: its base driver takes the speeds and gives the wheels and the IMU (step U).
REAL_SENSORS = {
    "drone": {
        "lidar_3d": "publish /drone/points (PointCloud2) in frame drone/lidar3d_link",
        "camera": "publish /drone/camera/image_raw and /drone/camera/depth in frame "
                  "drone/camera_link",
    },
    "rover": {
        "base": "take /rover/base/cmd_vel (Twist) and publish /rover/joint_states (the driven "
                "wheels' turn rates) and /rover/imu/data (Imu, frame rover/base_link)",
        "lidar_2d": "publish /rover/scan (LaserScan) in frame rover/lidar_link",
        "pan_tilt": "take /rover/pan_tilt/pan and /rover/pan_tilt/tilt (Float64, rad) and "
                    "publish joints pan and tilt in /rover/joint_states",
        "camera": "publish /rover/camera/image_raw in frame rover/camera_link",
    },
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
    if kind == "turn":
        ok = isinstance(v, list) and len(v) == 2 and all(_number(x) for x in v)
        return None if ok and -180 <= v[0] < v[1] <= 180 else \
            "must be [low, high] degrees, -180 <= low < high <= 180"
    if kind == "xyz":
        ok = isinstance(v, list) and len(v) == 3 and all(_number(x) for x in v)
        return None if ok and max(abs(x) for x in v) <= 0.5 else \
            "must be [x, y, z], each within 0.5 m"
    if kind == "topic":
        return None if isinstance(v, str) and re.fullmatch(r"(/[A-Za-z_]\w*)+", v) else \
            "must be a ROS topic name, like /drone/mavros/imu/data_raw"
    if kind == "text":
        return None if isinstance(v, str) and v.strip() else "must be a text"
    if kind == "ipv4":
        ok = isinstance(v, str) and re.fullmatch(r"(\d{1,3}\.){3}\d{1,3}", v) and \
            all(int(x) <= 255 for x in v.split("."))
        return None if ok else "must be an IPv4 address, like 192.168.1.10"
    if kind == "subnet":
        ok = isinstance(v, str) and "/" in v and _problem("ipv4", v.split("/")[0]) is None \
            and v.split("/")[1].isdigit() and 8 <= int(v.split("/")[1]) <= 30
        return None if ok else "must be an IPv4 network, like 192.168.1.0/24"
    if kind == "port":
        return None if isinstance(v, int) and 1024 <= v <= 65535 else \
            "must be a port number, 1024 .. 65535"
    if kind == "domain":
        # ROS 2's safe range for a domain id (ROS_DOMAIN_ID): 0 .. 101 on Linux
        return None if isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= 101 else \
            "must be a whole number, 0 .. 101"
    if kind == "ssh":
        return None if isinstance(v, str) and re.fullmatch(r"[a-z_][\w.-]*@[\w.-]+", v) else \
            "must be user@address, like survey@192.168.1.11"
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
    if out:
        return out
    lidar = hw["drone"]["lidar_3d"]["mount"]
    if any(abs(float(v)) > 1e-9 for i, v in enumerate(lidar) if i != 2):
        # MOLA gets only the lidar's height (LIDAR_POSE_Z, drone_slam.launch.py)
        out.append(f"drone.lidar_3d.mount = {lidar!r}: only a lidar straight above base_link, "
                   "level and facing forward, is supported now ([0, 0, z, 0, 0, 0])")
    return out + rover_problems(hw) + stop_zone_problems(hw)


def stop_zone_problems(hw):
    """The emergency stop's zone (collision_monitor) must lie inside Nav2's hard limit: else Nav2
    plans paths that the emergency stop then blocks, and the robot stands still for good."""
    out = []
    for robot, lidar in (("drone", "lidar_3d"), ("rover", "lidar_2d")):
        margin, needed = hw[robot]["body"]["position_margin"], stop_margin(hw, robot)
        if margin < needed:
            out.append(f"{robot}.body.position_margin = {margin:g}: must be at least "
                       f"3 x {robot}.{lidar}.noise ({needed:g} m), the emergency stop's zone "
                       "round the body (step G3)")
    return out


def rover_problems(hw):
    """The rover's values that do not fit together (its Gazebo model and Nav2 need them to)."""
    base, body = hw["rover"]["base"], hw["rover"]["body"]
    lidar = hw["rover"]["lidar_2d"]["mount"]
    out = []
    if base["wheel_separation"] >= body["width"]:
        out.append("rover.base.wheel_separation must be less than rover.body.width (the width "
                   "is measured over the wheels)")
    if base["wheel_base"] + 2 * base["wheel_radius"] > body["length"]:
        out.append("rover.base.wheel_base + 2 x wheel_radius must not be more than "
                   "rover.body.length (the length is measured over the wheels)")
    if not 2 * base["wheel_radius"] + CHASSIS_MIN_M + LIDAR_CLEAR_M <= lidar[2] <= body["height"]:
        out.append(f"rover.lidar_2d.mount: its height {lidar[2]:g} m must be above the wheels "
                   f"and the body (at least 2 x wheel_radius + {CHASSIS_MIN_M + LIDAR_CLEAR_M:g}"
                   " m) and not above rover.body.height")
    if any(abs(float(v)) > 1e-9 for v in lidar[3:]):
        out.append(f"rover.lidar_2d.mount = {lidar!r}: only a level lidar facing forward is "
                   "supported now (roll, pitch, yaw 0)")
    pt = hw["rover"]["pan_tilt"]
    if any(abs(float(v)) > 1e-9 for v in pt["mount"][3:]):
        out.append(f"rover.pan_tilt.mount = {pt['mount']!r}: only a level pan-tilt is "
                   "supported now (roll, pitch, yaw 0)")
    for key, limit in (("pan_range", 180), ("tilt_range", 90)):
        low, high = pt[key]
        if not -limit <= low < 0 < high <= limit:
            out.append(f"rover.pan_tilt.{key} = {pt[key]!r}: must hold 0 (straight ahead) and "
                       f"stay within -{limit} and {limit} degrees")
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


def drivers(hw, machine):
    """The real sensor drivers of a machine: ([(sensor, ros2 launch arguments)], problems)."""
    out, missing = [], []
    for sensor, gives in REAL_SENSORS.get(machine, {}).items():
        text = str(hw.get(machine, {}).get(sensor, {}).get("driver", "none")).strip()
        if text.lower() in ("", "none"):
            missing.append(f"{machine}.{sensor}.driver is not set: write the `ros2 launch` "
                           f"arguments of its ROS 2 driver; it must {gives}")
        else:
            out.append((sensor, shlex.split(text)))
    return out, missing


def real_link(hw, machine):
    """(fcu_url, system id) of the real drone's PX4 for MAVROS."""
    fc = hw[machine]["flight_controller"]
    return fc["real_port"], fc["real_system_id"]


def serial_device(fcu_url):
    """The device file of a serial fcu_url (serial:///dev/ttyTHS1:921600 -> /dev/ttyTHS1), or None
    for a network link."""
    m = re.match(r"^serial://(/[^:]+)(:\d+)?$", fcu_url)
    return m.group(1) if m else None


def real_problems(hw, machine, exists=os.path.exists):
    """What stops `./run real <machine>`: every problem, as text; empty when it can start."""
    if machine not in REAL_SENSORS:
        return []
    _, out = drivers(hw, machine)
    if machine == "rover":     # no PX4: its base driver opens the serial port itself
        return out
    device = serial_device(real_link(hw, machine)[0])
    if device and not exists(device):
        out.append(f"{machine}.flight_controller.real_port: {device} is not there (is PX4 "
                   "connected? is it the right port?)")
    return out


def network_env(hw):
    """The environment of a real machine's ROS 2 nodes (scripts/env.sh, SURVEY_MODE=real): every
    node is a "super client" of the Fast DDS discovery server on the ground PC (it learns about
    every other node there, as `ros2 topic list` needs), in the mission's own domain."""
    net = hw["network"]
    return {"ROS_DISCOVERY_SERVER": f"{net['ground_ip']}:{net['discovery_port']}",
            "ROS_SUPER_CLIENT": "TRUE",
            "ROS_DOMAIN_ID": str(net["ros_domain_id"])}


def ssh_target(hw, machine):
    """user@address of a robot's computer, for the ground PC's copies (scripts/transfer.sh)."""
    if machine not in ("drone", "rover"):
        raise ValueError(f"no ssh target for {machine!r}: only the robots have one")
    return hw["network"][f"{machine}_ssh"]


def chrony_conf(hw, machine):
    """The lines of /etc/chrony/conf.d/survey-patrol.conf (./run setup <machine>): the ground PC
    serves the time to the robots' network, even with no internet; the robots take it from the
    ground PC and step their clock at once when it is far off."""
    net = hw["network"]
    if machine == "ground":
        return [f"allow {net['subnet']}", "local stratum 10"]
    return [f"server {net['ground_ip']} iburst prefer", "makestep 0.1 -1"]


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


# The rover's Gazebo model (rover_sdf): what hardware.yaml does not say, chosen here
WHEEL_MASS_KG = 0.05          # each of the six wheels
MAX_WHEEL_WIDTH_M = 0.05
CHASSIS_MIN_M = 0.02          # the body box at least this tall
# the body's top this far below the lidar's beam: the lidar must not see its own robot
# (Gazebo's lidar sees every visual)
LIDAR_CLEAR_M = 0.03


def _box_inertia(mass, x, y, z):
    return (mass * (y * y + z * z) / 12, mass * (x * x + z * z) / 12, mass * (x * x + y * y) / 12)


def rover_sdf(hw, template):
    """The rover's model.sdf from its template: a box body between the wheels, six wheels (the
    four at the corners driven, as on the UGV Rover), the 2D lidar, the camera on its pan-tilt
    and an IMU, all
    from hardware.yaml's rover section. base_link is the centre of the body, on the floor."""
    rover = hw["rover"]
    base, body, lidar, cam = rover["base"], rover["body"], rover["lidar_2d"], rover["camera"]
    pt = rover["pan_tilt"]
    r, sep = float(base["wheel_radius"]), float(base["wheel_separation"])
    wheel_w = min(MAX_WHEEL_WIDTH_M, float(body["width"]) - sep)
    box_l = float(body["length"])
    box_w = sep - wheel_w
    box_bottom = r
    box_top = float(lidar["mount"][2]) - LIDAR_CLEAR_M
    box_h = box_top - box_bottom
    box_mass = float(body["mass"]) - 6 * WHEEL_MASS_KG
    ixx, iyy, izz = _box_inertia(box_mass, box_l, box_w, box_h)
    wheel_i = WHEEL_MASS_KG * (3 * r * r + wheel_w * wheel_w) / 12
    fields = {
        "box_pose": f"0 0 {box_bottom + box_h / 2:.6g} 0 0 0",
        "box_size": f"{box_l:.6g} {box_w:.6g} {box_h:.6g}",
        "box_mass": f"{box_mass:.6g}",
        "box_ixx": f"{ixx:.6g}", "box_iyy": f"{iyy:.6g}", "box_izz": f"{izz:.6g}",
        "wheel_radius": f"{r:.6g}", "wheel_width": f"{wheel_w:.6g}",
        "wheel_mass": f"{WHEEL_MASS_KG:g}", "wheel_ixx": f"{wheel_i:.6g}",
        "wheel_iyy": f"{WHEEL_MASS_KG * r * r / 2:.6g}",
        "wheel_separation": f"{sep:.6g}",
        "max_speed": f"{float(rover['limits']['speed']):g}",
        "max_turn": f"{math.radians(float(rover['limits']['yaw_rate'])):.6g}",
        "lidar_pose": _pose(hw, "rover.lidar_2d"),
        "lidar_rate": f"{lidar['rate']:g}",
        "lidar_samples": str(lidar["samples"]),
        "lidar_range_min": f"{lidar['range'][0]:g}",
        "lidar_range_max": f"{lidar['range'][1]:g}",
        "lidar_noise": f"{lidar['noise']:g}",
        "pan_pose": _pose(hw, "rover.pan_tilt"),
        "tilt_pose": f"0 0 {float(pt['tilt_height']):.6g} 0 0 0",
        "camera_pose": " ".join(f"{float(v):.6g}" for v in cam["offset"]) + " 0 0 0",
        "pan_lower": f"{math.radians(pt['pan_range'][0]):.6g}",
        "pan_upper": f"{math.radians(pt['pan_range'][1]):.6g}",
        "tilt_lower": f"{math.radians(pt['tilt_range'][0]):.6g}",
        "tilt_upper": f"{math.radians(pt['tilt_range'][1]):.6g}",
        "pan_tilt_speed": f"{math.radians(float(pt['speed'])):.6g}",
        "camera_hfov": f"{math.radians(float(cam['horizontal_fov'])):.6g}",
        "camera_cutoff": f"{math.radians(float(cam['horizontal_fov'])) / 2:.6g}",
        "camera_width": str(cam["width"]),
        "camera_height": str(cam["height"]),
    }
    half_base = float(base["wheel_base"]) / 2
    wheels = []
    for side, y in (("left", sep / 2), ("right", -sep / 2)):
        for place, x in (("front", half_base), ("middle", 0.0), ("rear", -half_base)):
            wheels.append(Template(WHEEL).substitute(
                fields, name=f"wheel_{side}_{place}", pose=f"{x:.6g} {y:.6g} {r:.6g} 0 0 0"))
    fields["wheels"] = "".join(wheels)
    return Template(template).substitute(fields)


# One wheel of the rover and its joint (rover_sdf). The joint has the wheel's name (DiffDrive and
# the joint states use it), the link <name>_link: SDF 1.9 wants every frame name once. The
# cylinder lies along y; the joint turns about +y, so on both sides a positive turn rate drives
# the rover forward.
WHEEL = """
    <link name="${name}_link">
      <pose relative_to="base_link">${pose}</pose>
      <inertial>
        <mass>${wheel_mass}</mass>
        <inertia>
          <ixx>${wheel_ixx}</ixx><iyy>${wheel_iyy}</iyy><izz>${wheel_ixx}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="collision">
        <pose>0 0 0 1.5708 0 0</pose>
        <geometry><cylinder><radius>${wheel_radius}</radius><length>${wheel_width}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="visual">
        <pose>0 0 0 1.5708 0 0</pose>
        <geometry><cylinder><radius>${wheel_radius}</radius><length>${wheel_width}</length></cylinder></geometry>
        <material><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
    </link>
    <joint name="${name}" type="revolute">
      <parent>base_link</parent>
      <child>${name}_link</child>
      <axis><xyz>0 1 0</xyz></axis>
    </joint>
"""


def footprint(hw):
    """The rover's footprint for Nav2: its body (length and width over the wheels) and the
    position margin, as [[x, y], ...] around base_link. This is the hard limit: a cell with an
    obstacle under it is a collision."""
    body = hw["rover"]["body"]
    x = round(float(body["length"]) / 2 + float(body["position_margin"]), 4)
    y = round(float(body["width"]) / 2 + float(body["position_margin"]), 4)
    return [[x, y], [x, -y], [-x, -y], [-x, y]]


def lidar_body(hw):
    """The rover's footprint (footprint()) as its 2D lidar sees it: (x, y, yaw) of the lidar on
    base_link, then the footprint's half length and half width. No wall can be inside the
    footprint (Nav2 keeps it clear), so a lidar point there is the rover itself (its mast, the
    pan-tilt) or something on the lidar (a cover, dirt): not the building."""
    (mx, my, _), (_, _, myaw) = mount(hw, "rover.lidar_2d")
    fx, fy = footprint(hw)[0]
    return (mx, my, myaw, fx, fy)


def lidar_min_range(hw):
    """AMCL's laser_min_range: the largest circle round the lidar inside the footprint (AMCL
    takes a radius, not a rectangle), so AMCL too leaves out what is on the rover."""
    mx, my, _, fx, fy = lidar_body(hw)
    return round(max(0.0, min(fx - abs(mx), fy - abs(my))), 3)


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


def stop_margin(hw, robot):
    """The emergency stop's zone round the body: 3 x the lidar's noise (1 sigma), so a reading
    of something the body touches always falls inside it."""
    lidar = hw[robot]["lidar_3d" if robot == "drone" else "lidar_2d"]
    return round(3 * float(lidar["noise"]), 4)


def _box(x, y):
    """A rectangle round base_link, half length x and half width y, as Nav2 writes polygons."""
    x, y = round(x, 4), round(y, 4)
    return str([[x, y], [x, -y], [-x, -y], [-x, y]])


def collision_monitor(hw, robot):
    """The emergency stop (step G3): ROS parameters for Nav2's collision monitor (Nav2 1.5.3).
    It sits between Nav2 and the robot's pilot (cmd_vel_nav -> cmd_vel) and reads the lidar
    directly, not the map or the position, so it works when the position is wrong.

    One zone, "body": the robot's outline plus stop_margin(), action "approach". The monitor
    moves the outline ahead along the commanded speed; when it would reach a lidar point within
    time_before_collision, the speed is scaled down (to distance / time_before_collision), and
    to 0 at the zone. A move away from something close is not held back.
      time_before_collision = top speed / braking: the monitor never asks for harder braking
                              than the robot can give (hardware.yaml limits.braking)
      exclusion zone "self"  = the outline itself: a lidar point inside it is the robot (the
                              rover's pan-tilt, the drone's props) or something on the lidar
                              (step L calls that lost); it can never be a wall
      source_timeout        = 5 lidar periods (0.5 s at 10 Hz): a busy computer can deliver a
                              scan late; with no new scan for longer the monitor stops the robot
      min_points            = 3: one or two stray readings do not stop the robot
    The drone's source is the 3D lidar's points between its lowest and highest part (body.height
    below the lidar's top to stop_margin above it), so it sees what the 2D slice misses."""
    body, limits = hw[robot]["body"], hw[robot]["limits"]
    margin = stop_margin(hw, robot)
    lidar = hw[robot]["lidar_3d" if robot == "drone" else "lidar_2d"]
    params = {
        "base_frame_id": f"{robot}/base_link",
        "odom_frame_id": f"{robot}/odom",
        "cmd_vel_in_topic": "cmd_vel_nav",
        "cmd_vel_out_topic": "cmd_vel",
        "state_topic": "collision_monitor_state",
        "transform_tolerance": 0.5,
        "source_timeout": round(5.0 / float(lidar["rate"]), 3),
        "base_shift_correction": True,
        "polygons": ["body"],
        "body.action_type": "approach",
        "body.time_before_collision": round(float(limits["speed"]) / float(limits["braking"]), 3),
        "body.min_points": 3,
        "self.enabled": True,
    }
    if robot == "rover":
        x, y = float(body["length"]) / 2, float(body["width"]) / 2
        params.update({"body.type": "polygon", "body.points": _box(x + margin, y + margin),
                       "self.type": "polygon", "self.points": _box(x, y),
                       "observation_sources": ["scan"], "scan.type": "scan",
                       "scan.topic": "scan", "scan.exclusion_zones": ["self"]})
    else:
        radius = float(body["width_with_props"]) / 2
        (_, _, top), _ = mount(hw, "drone.lidar_3d")
        params.update({"body.type": "circle", "body.radius": round(radius + margin, 4),
                       "self.type": "circle", "self.radius": round(radius, 4),
                       "observation_sources": ["points"], "points.type": "pointcloud",
                       "points.topic": "points", "points.exclusion_zones": ["self"],
                       "points.min_height": round(top - float(body["height"]), 4),
                       "points.max_height": round(top + margin, 4),
                       "points.min_range": float(lidar["range"][0])})
    return params


def nav2_params(text, hw, robot):
    """A Nav2 settings file (YAML text) with the robot's size and limits from hardware.yaml:
    the costmaps' size (the drone: a robot_radius; the rover: its footprint) and their
    inflation_radius (the size's outer radius + keep_away), the controller's top speeds. Other
    settings are kept."""
    params = yaml.safe_load(text)
    root = params["/**"]
    speed = float(hw[robot]["limits"]["speed"])
    turn = math.radians(float(hw[robot]["limits"]["yaw_rate"]))
    keep_away = float(hw[robot]["body"]["keep_away"])
    for costmap in ("local_costmap", "global_costmap"):
        costmap_params = root[costmap][costmap]["ros__parameters"]
        if robot == "rover":
            corners = footprint(hw)
            costmap_params["footprint"] = str(corners)
            outer = math.hypot(*corners[0])
        else:
            outer = robot_radius(hw, robot)
            costmap_params["robot_radius"] = round(outer, 4)
        costmap_params["inflation_layer"]["inflation_radius"] = round(outer + keep_away, 4)
    follow = root["controller_server"]["ros__parameters"]["FollowPath"]
    follow["vx_max"] = speed
    follow["vx_min"] = max(float(follow["vx_min"]), -speed)
    follow["vy_max"] = min(float(follow["vy_max"]), speed)
    follow["wz_max"] = round(turn, 4)
    return yaml.safe_dump(params, sort_keys=False)
