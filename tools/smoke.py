#!/usr/bin/env python3
"""The static checks of ./run ci (job `static`): fast, no ROS, no simulator.

  flake8          every Python file (python -m flake8, the settings in setup.cfg)
  bash -n         every shell script parses
  shellcheck      every shell script (skipped with a note when shellcheck is not installed)
  xmllint         every .sdf, .xml, .config, package.xml is well-formed (skipped without xmllint)
  YAML            every .yaml / .rviz / .repos parses
  generated       the warehouse files are current (make_warehouse.py --check), and the generated
                  warehouses are what their seeds make (make_layouts.py --check)
  settings        scenario.yaml is valid (settings.py check)
Exit 1 when one check failed.
"""
import glob
import os
import shutil
import subprocess
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SKIP_DIRS = {".git", ".venv", ".venv-px4", ".tools", "build", "install", "log", "external",
             "vendor", "weights", "data", "__pycache__", ".pytest_cache"}


def files(*patterns):
    found = []
    for folder, dirs, names in os.walk(ROOT):
        dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS)
        for name in sorted(names):
            path = os.path.join(folder, name)
            if any(glob.fnmatch.fnmatch(name, p) for p in patterns):
                found.append(path)
    return found


def shell_scripts():
    out = []
    for path in files("*"):
        if path.endswith(".sh") or os.path.basename(path) == "run":
            out.append(path)
    return out


def run(label, command):
    done = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    if done.returncode == 0:
        print(f"ok       {label}")
        return True
    print(f"FAILED   {label}\n{done.stdout}{done.stderr}")
    return False


def main():
    results = []
    results.append(run("flake8", [sys.executable, "-m", "flake8"] + files("*.py")))
    scripts = shell_scripts()
    results.append(all(run(f"bash -n {os.path.relpath(s, ROOT)}", ["bash", "-n", s])
                       for s in scripts if not s.endswith("px4_rcS_drone.sh")))
    if shutil.which("shellcheck"):
        results.append(run("shellcheck", ["shellcheck", "-x", "-P", "SCRIPTDIR"] + scripts))
    else:
        print("skipped  shellcheck (not installed: sudo apt install shellcheck)")
    xml = files("*.sdf", "*.xml", "model.config")
    if shutil.which("xmllint"):
        results.append(run(f"xmllint ({len(xml)} files)", ["xmllint", "--noout"] + xml))
    else:
        print("skipped  xmllint (not installed: sudo apt install libxml2-utils)")
    bad = []
    for path in files("*.yaml", "*.yml", "*.rviz", "*.repos", "*.lock"):
        if path.endswith(".lock"):
            continue
        try:
            with open(path) as handle:
                yaml.safe_load(handle)
        except yaml.YAMLError as exc:
            bad.append(f"{os.path.relpath(path, ROOT)}: {exc}")
    print(("ok       YAML" if not bad else "FAILED   YAML\n" + "\n".join(bad)))
    results.append(not bad)
    results.append(run("generated warehouse files are current",
                       [sys.executable, "src/survey_patrol_bringup/scripts/make_warehouse.py",
                        "--check"]))
    results.append(run("generated warehouses are what their seeds make",
                       [sys.executable, "src/survey_patrol_bringup/scripts/make_layouts.py",
                        "--check"]))
    results.append(run("scenario.yaml", [sys.executable, "scripts/settings.py", "check"]))
    failed = results.count(False)
    print("smoke check: " + ("all passed" if not failed else f"{failed} check(s) FAILED"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
