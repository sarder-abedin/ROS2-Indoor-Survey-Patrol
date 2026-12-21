#!/usr/bin/env python3
"""Forced-failure tests, simulation only: the rover's localization check (step L) and the
emergency stop of both robots (step G3).

  python3 tools/break_place.py cover [S]      a small box round the rover's lidar for S s
                                              (default 60), as a hand or a cloth over it
  python3 tools/break_place.py uncover        removes that box (if cover was stopped early)
  python3 tools/break_place.py move DX DY DEG moves the rover by DX, DY m (world) and turns it
  python3 tools/break_place.py block ROBOT [D] [S]
                                              a solid box D m (default 0.3) in front of the
                                              moving rover or drone, for S s (default 20)

cover: the box does not move with the rover, so cover first waits until the rover stands still
(on its dock, or at a close-up), then puts the box on. The box is only seen (no collision).
Expected (docs/CHECKLIST.md, step L): cover -> "localization: ... -> lost" within 2 s, the rover
stays still and the dispatch stops; move or turn -> the state leaves "sure" within 2 s.

block: waits until the robot drives (0.15 m/s or more), then puts a solid box across its way,
as a person or a cart stepping out: so close that Nav2 cannot steer round it in time, only the
emergency stop can stop the robot before it. It follows the robot for S s and prints the
smallest gap between the box and the robot's outline (hardware.yaml; in 3D, so passing over or
under it is not a touch), its track near the box, and what the collision
monitor logged. Expected (docs/CHECKLIST.md, step G3): the gap stays above 0.01 m (the robot
never touches the box) and the log has "Robot to approach" or "Robot to stop".
"""
import math
import re
import subprocess
import sys
import time
from pathlib import Path

import yaml

WORLD = "/world/warehouse"
COVER = "lidar_cover"


def repo():
    """The repository holding this file, or the working folder (when run from a copy)."""
    for r in (Path(__file__).resolve().parents[1], Path.cwd()):
        if (r / "scripts" / "settings.py").is_file():
            return r
    sys.exit("scripts/settings.py not found: run this from the repository folder")


def gz(service, reqtype, req, reptype="gz.msgs.Boolean"):
    out = subprocess.run(["gz", "service", "-s", f"{WORLD}/{service}", "--reqtype", reqtype,
                          "--reptype", reptype, "--timeout", "3000", "--req", req],
                         capture_output=True, text=True).stdout
    if "data: true" not in out:
        sys.exit(f"Gazebo refused {service}: {out.strip() or 'no answer (is the simulation up?)'}")


def rover_name(robot="rover"):
    return subprocess.run([sys.executable, str(repo() / "scripts" / "settings.py"), "vehicle",
                           robot, "gz_model"], capture_output=True, text=True,
                          check=True).stdout.strip()


def rover_pose(name, wait=False):
    """x, y, z, yaw of the rover in Gazebo's world, from 'gz model -p'; with wait, until the
    rover is in Gazebo."""
    out = subprocess.run(["gz", "model", "-m", name, "-p"], capture_output=True, text=True).stdout
    rows = [list(map(float, r.split())) for r in re.findall(r"\[([-\d.e ]+)\]", out)]
    rows = [r for r in rows if len(r) == 3]
    if len(rows) < 2 and wait:
        time.sleep(1.0)
        return rover_pose(name, wait)
    if len(rows) < 2:
        sys.exit(f"no pose for '{name}' from 'gz model -p':\n{out}")
    (x, y, z), (_, _, yaw) = rows[0], rows[1]
    return x, y, z, yaw


def cover(name, seconds):
    """A closed box round the lidar, just outside its shortest range (hardware.yaml), so it
    returns points a few cm away and nothing from the room: a covered lidar."""
    lidar = yaml.safe_load((repo() / "hardware.yaml").read_text())["rover"]["lidar_2d"]
    mx, my, mz = lidar["mount"][:3]
    half = max(2 * lidar["range"][0], 0.05)      # m from the lidar to each side of the box
    print("waiting until the rover stands still (on its dock or at a close-up) ...", flush=True)
    last = rover_pose(name, wait=True)
    while True:
        x, y, z, yaw = rover_pose(name, wait=True)
        turn = abs(math.remainder(yaw - last[3], 2 * math.pi))
        if math.hypot(x - last[0], y - last[1]) < 0.01 and turn < math.radians(1):
            break
        last = (x, y, z, yaw)
    x, y = x + mx * math.cos(yaw) - my * math.sin(yaw), y + mx * math.sin(yaw) + my * math.cos(yaw)
    sides = ""
    for i, (dx, dy, sx, sy) in enumerate(((half, 0, 0.01, 2 * half), (-half, 0, 0.01, 2 * half),
                                          (0, half, 2 * half, 0.01), (0, -half, 2 * half, 0.01))):
        sides += (f"<visual name='s{i}'><pose>{dx} {dy} 0 0 0 0</pose><geometry><box>"
                  f"<size>{sx} {sy} 0.1</size></box></geometry></visual>")
    sdf = (f"<sdf version='1.9'><model name='{COVER}'><static>true</static>"
           f"<link name='l'>{sides}</link></model></sdf>")
    gz("create", "gz.msgs.EntityFactory",
       f'sdf: "{sdf}" pose {{ position {{ x: {x} y: {y} z: {z + mz} }} }}')
    print(f"{time.strftime('%H:%M:%S')} box {half:.2f} m round the lidar at ({x:.2f}, {y:.2f})"
          f" for {seconds:.0f} s", flush=True)
    try:
        time.sleep(seconds)
    except KeyboardInterrupt:
        pass
    finally:
        gz("remove", "gz.msgs.Entity", f'name: "{COVER}" type: MODEL')
        print("box removed")


def move(name, dx, dy, deg):
    x, y, z, yaw = rover_pose(name)
    yaw += math.radians(deg)
    req = (f'name: "{name}" position {{ x: {x + dx} y: {y + dy} z: {z + 0.02} }} '
           f'orientation {{ z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)} }}')
    gz("set_pose", "gz.msgs.Pose", req)
    print(f"{time.strftime('%H:%M:%S')} rover moved from ({x:.2f}, {y:.2f})"
          f" to ({x + dx:.2f}, {y + dy:.2f}), turned {deg:+.0f} deg")


BLOCK = "path_block"
LOGS = {"rover": "drive_rover.log", "drone": "flight_drone.log"}   # the collision monitor's part


def body_of(robot):
    """The robot's body sizes: hardware.yaml <robot>.body."""
    return yaml.safe_load((repo() / "hardware.yaml").read_text())[robot]["body"]


def gap_3d(robot, body, pose, box, z, box_z, box_half_height):
    """The smallest gap (m) between the robot and the box in 3D: the plan gap (gap_to_box) and
    the height gap (the robot's body.height against the box's height), so a robot that passes
    over or under the box is not counted as touching it."""
    plan = gap_to_box(robot, body, pose, box)
    half = float(body.get("height", 0.0)) / 2
    up = max(0.0, abs(z - box_z) - box_half_height - half)
    return math.hypot(plan, up)


def gap_to_box(robot, body, pose, box):
    """The smallest gap (m) between the robot's outline at pose (x, y, yaw) and the box
    (x, y, yaw, half length, half width); 0 when they overlap. The rover's outline is its body
    rectangle, the drone's a circle across the props (hardware.yaml)."""
    x, y, yaw = pose
    bx, by, byaw, hx, hy = box
    if robot == "drone":
        r = float(body["width_with_props"]) / 2
        outline = [(x + r * math.cos(a * math.pi / 18), y + r * math.sin(a * math.pi / 18))
                   for a in range(36)] + [(x, y)]
    else:
        lx, ly = float(body["length"]) / 2, float(body["width"]) / 2
        edge = [(lx * t / 5, ly * s) for t in range(-5, 6) for s in (-1, 1)] + \
               [(lx * s, ly * t / 5) for t in range(-5, 6) for s in (-1, 1)] + [(0.0, 0.0)]
        outline = [(x + u * math.cos(yaw) - v * math.sin(yaw),
                    y + u * math.sin(yaw) + v * math.cos(yaw)) for u, v in edge]
    best = math.inf
    for px, py in outline:
        dx, dy = px - bx, py - by
        u = abs(dx * math.cos(byaw) + dy * math.sin(byaw)) - hx
        v = abs(-dx * math.sin(byaw) + dy * math.cos(byaw)) - hy
        best = min(best, math.hypot(max(u, 0.0), max(v, 0.0)))
    return best


def block(robot, ahead, seconds):
    """A solid box across the moving robot's way, `ahead` m from its outline; the smallest gap
    while it stays (see the module's docstring)."""
    name, body = rover_name(robot), body_of(robot)
    print(f"waiting until the {robot} drives ...", flush=True)
    last, t_last = rover_pose(name, wait=True), time.monotonic()
    while True:
        time.sleep(0.3)
        now, t = rover_pose(name, wait=True), time.monotonic()
        speed = math.hypot(now[0] - last[0], now[1] - last[1]) / (t - t_last)
        if speed >= 0.15:
            break
        last, t_last = now, t
    heading = math.atan2(now[1] - last[1], now[0] - last[0])     # where it goes (the drone
    reach = (float(body["width_with_props"]) / 2 if robot == "drone"    # flies sideways too)
             else float(body["length"]) / 2)
    hx, hy = 0.1, 0.4                            # a 0.2 m thick, 0.8 m wide box across the way
    bx = now[0] + (reach + ahead + hx) * math.cos(heading)
    by = now[1] + (reach + ahead + hx) * math.sin(heading)
    bz = now[2] if robot == "drone" else 0.5     # the drone's height; on the floor, 1 m high
    size = f"{2 * hx} {2 * hy} 1.0"
    geometry = f"<geometry><box><size>{size}</size></box></geometry>"
    sdf = (f"<sdf version='1.9'><model name='{BLOCK}'><static>true</static><link name='l'>"
           f"<collision name='c'>{geometry}</collision><visual name='v'>{geometry}</visual>"
           f"</link></model></sdf>")
    gz("create", "gz.msgs.EntityFactory",
       f'sdf: "{sdf}" pose {{ position {{ x: {bx} y: {by} z: {bz} }} '
       f'orientation {{ z: {math.sin(heading / 2)} w: {math.cos(heading / 2)} }} }}')
    start = time.time()
    print(f"{time.strftime('%H:%M:%S')} box {ahead:.2f} m in front of the {robot} (speed "
          f"{speed:.2f} m/s) at ({bx:.2f}, {by:.2f}) for {seconds:.0f} s", flush=True)
    smallest, box = math.inf, (bx, by, heading, hx, hy)
    print(f"box: {2 * hx:.1f} x {2 * hy:.1f} m, height {bz - 0.5:.2f} to {bz + 0.5:.2f} m; "
          f"the {robot}'s track while within 0.5 m of it (time, x, y, height, speed, gap):",
          flush=True)
    last, t_last = now, time.monotonic()
    try:
        while time.time() - start < seconds:
            x, y, z, yaw = rover_pose(name)
            t = time.monotonic()
            gap = gap_3d(robot, body, (x, y, yaw), box, z, bz, 0.5)
            speed = math.hypot(x - last[0], y - last[1]) / max(t - t_last, 1e-3)
            last, t_last = (x, y, z, yaw), t
            smallest = min(smallest, gap)
            if gap < 0.5:
                print(f"  {time.strftime('%H:%M:%S')} {x:7.2f} {y:7.2f} {z:5.2f} "
                      f"{speed:4.2f} m/s  gap {gap:.2f} m", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        gz("remove", "gz.msgs.Entity", f'name: "{BLOCK}" type: MODEL')
    print(f"box removed; smallest gap to it {smallest:.2f} m: "
          + ("TOUCHED (the emergency stop did not stop it)" if smallest <= 0.01
             else "the robot did not touch it"))
    log = Path.home() / "survey_logs" / "latest" / LOGS[robot]
    lines = []
    if log.is_file():
        for line in log.read_text(errors="replace").splitlines():
            stamp = re.search(r"\[(\d{10}\.\d+)\] \[\w+\.collision_monitor\]", line)
            if stamp and float(stamp.group(1)) >= start - 1 and "Robot to" in line:
                lines.append(line[line.index("Robot to"):])
    print(f"collision monitor ({log}): " + ("; ".join(lines) if lines else "no 'Robot to' line"))


def main():
    args = sys.argv[1:]
    if args[:1] == ["cover"] and len(args) <= 2:
        cover(rover_name(), float(args[1]) if len(args) == 2 else 60.0)
    elif args[:1] == ["uncover"]:
        gz("remove", "gz.msgs.Entity", f'name: "{COVER}" type: MODEL')
        print("walls removed")
    elif args[:1] == ["move"] and len(args) == 4:
        move(rover_name(), *map(float, args[1:]))
    elif args[:1] == ["block"] and len(args) in (2, 3, 4) and args[1] in LOGS:
        rest = [float(a) for a in args[2:]] + [0.3, 20.0][len(args) - 2:]
        block(args[1], *rest)
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
