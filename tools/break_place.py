#!/usr/bin/env python3
"""Forced-failure test of the rover's localization check (step L), simulation only.

  python3 tools/break_place.py cover          walls round the rover's lidar (it sees only them)
  python3 tools/break_place.py uncover        removes those walls
  python3 tools/break_place.py move DX DY DEG moves the rover by DX, DY m (world) and turns it

Expected (docs/CHECKLIST.md, step L): cover -> "localization: ... -> lost" within 2 s and the
rover stands still; move or turn -> the state leaves "sure" within 2 s.
The walls are only seen (no collision), so the rover cannot hit them.
"""
import math
import re
import subprocess
import sys
from pathlib import Path

WORLD = "/world/warehouse"
COVER = "lidar_cover"
HALF = 0.7          # m from the rover's centre to each wall; a rack face is further away


def gz(service, reqtype, req, reptype="gz.msgs.Boolean"):
    out = subprocess.run(["gz", "service", "-s", f"{WORLD}/{service}", "--reqtype", reqtype,
                          "--reptype", reptype, "--timeout", "3000", "--req", req],
                         capture_output=True, text=True).stdout
    if "data: true" not in out:
        sys.exit(f"Gazebo refused {service}: {out.strip() or 'no answer (is the simulation up?)'}")


def rover_name():
    # the repository holding this file, or the working folder (when run from a copy in /tmp)
    for repo in (Path(__file__).resolve().parents[1], Path.cwd()):
        settings = repo / "scripts" / "settings.py"
        if settings.is_file():
            break
    else:
        sys.exit("scripts/settings.py not found: run this from the repository folder")
    return subprocess.run([sys.executable, str(settings), "vehicle", "rover", "gz_model"],
                          capture_output=True, text=True, check=True).stdout.strip()


def rover_pose(name):
    """x, y, z, yaw of the rover in Gazebo's world, from 'gz model -p'."""
    out = subprocess.run(["gz", "model", "-m", name, "-p"], capture_output=True, text=True).stdout
    rows = [list(map(float, r.split())) for r in re.findall(r"\[([-\d.e ]+)\]", out)]
    rows = [r for r in rows if len(r) == 3]
    if len(rows) < 2:
        sys.exit(f"no pose for '{name}' from 'gz model -p':\n{out}")
    (x, y, z), (_, _, yaw) = rows[0], rows[1]
    return x, y, z, yaw


def cover(name):
    x, y, _, _ = rover_pose(name)
    walls = ""
    for i, (dx, dy, sx, sy) in enumerate(((HALF, 0, 0.05, 2 * HALF), (-HALF, 0, 0.05, 2 * HALF),
                                          (0, HALF, 2 * HALF, 0.05), (0, -HALF, 2 * HALF, 0.05))):
        walls += (f"<visual name='w{i}'><pose>{dx} {dy} 0.4 0 0 0</pose><geometry><box>"
                  f"<size>{sx} {sy} 0.8</size></box></geometry></visual>")
    sdf = (f"<sdf version='1.9'><model name='{COVER}'><static>true</static>"
           f"<link name='l'>{walls}</link></model></sdf>")
    req = f'sdf: "{sdf}" pose {{ position {{ x: {x} y: {y} z: 0 }} }}'
    gz("create", "gz.msgs.EntityFactory", req)
    print(f"walls {HALF} m round the rover at ({x:.2f}, {y:.2f}); remove them: uncover")


def move(name, dx, dy, deg):
    x, y, z, yaw = rover_pose(name)
    yaw += math.radians(deg)
    req = (f'name: "{name}" position {{ x: {x + dx} y: {y + dy} z: {z + 0.02} }} '
           f'orientation {{ z: {math.sin(yaw / 2)} w: {math.cos(yaw / 2)} }}')
    gz("set_pose", "gz.msgs.Pose", req)
    print(f"rover moved from ({x:.2f}, {y:.2f}) to ({x + dx:.2f}, {y + dy:.2f}),"
          f" turned {deg:+.0f} deg")


def main():
    args = sys.argv[1:]
    if args[:1] == ["cover"]:
        cover(rover_name())
    elif args[:1] == ["uncover"]:
        gz("remove", "gz.msgs.Entity", f'name: "{COVER}" type: MODEL')
        print("walls removed")
    elif args[:1] == ["move"] and len(args) == 4:
        move(rover_name(), *map(float, args[1:]))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
