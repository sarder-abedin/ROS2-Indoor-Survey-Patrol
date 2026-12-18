#!/usr/bin/env python3
"""Forced-failure test of the rover's localization check (step L), simulation only.

  python3 tools/break_place.py cover [S]      a small box round the rover's lidar for S s
                                              (default 60), as a hand or a cloth over it
  python3 tools/break_place.py uncover        removes that box (if cover was stopped early)
  python3 tools/break_place.py move DX DY DEG moves the rover by DX, DY m (world) and turns it

The box does not move with the rover, so cover first waits until the rover stands still (on
its dock, or at a close-up), then puts the box on.
Expected (docs/CHECKLIST.md, step L): cover -> "localization: ... -> lost" within 2 s, the rover
stays still and the dispatch stops; move or turn -> the state leaves "sure" within 2 s.
The box is only seen (no collision).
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


def rover_name():
    return subprocess.run([sys.executable, str(repo() / "scripts" / "settings.py"), "vehicle",
                           "rover", "gz_model"], capture_output=True, text=True,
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


def main():
    args = sys.argv[1:]
    if args[:1] == ["cover"] and len(args) <= 2:
        cover(rover_name(), float(args[1]) if len(args) == 2 else 60.0)
    elif args[:1] == ["uncover"]:
        gz("remove", "gz.msgs.Entity", f'name: "{COVER}" type: MODEL')
        print("walls removed")
    elif args[:1] == ["move"] and len(args) == 4:
        move(rover_name(), *map(float, args[1:]))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
