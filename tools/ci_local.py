#!/usr/bin/env python3
"""./run ci: the project's CI, on this computer (GitHub Actions is not used).

It reads tools/ci.yml, so it runs exactly the jobs written there and never drifts from them:
  - every job's `run:` steps, one job after the other, with the workflow's and the step's env
  - pytest without the plugins installed on this computer (PYTEST_DISABLE_PLUGIN_AUTOLOAD=1):
    ROS's own pytest plugins break --ignore and pull in tests that are not ours
  - not the steps that install things (apt-get, pip install, rosdep): install once (./run setup,
    or requirements-ci.txt); the Python packages of requirements-ci.txt are checked first
  - a job in a ROS container only where ROS 2 Lyrical is installed; else SKIPPED
  - colcon builds into the CI's own folder, never the workspace's build/ and install/
  - the test jobs never beside an open simulation (./run's tmux session, or a PX4 running)

Usage:  ./run ci [job ...]     ./run ci --list     (--out DIR: where the logs go)
Logs: ~/survey_logs/ci_<date>_<time>/<job>.log and summary.md. Exit 1 when a job failed.
"""
import argparse
import datetime
import importlib.metadata
import os
import re
import shutil
import subprocess
import sys
import time

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORKFLOW = os.path.join(ROOT, "tools", "ci.yml")
INSTALL = re.compile(r"^\s*(sudo\s+)?(apt-get|apt|pip|pip3|rosdep)\b|\bpip install\b")
ROS_SETUP = os.environ.get("ROS_SETUP_BASH", "/opt/ros/lyrical/setup.bash")
DISTURBS_A_RUN = ("tests",)


class Job:
    def __init__(self, key, title, steps, needs_ros):
        self.key, self.title, self.steps, self.needs_ros = key, title, steps, needs_ros


def load_jobs(path=WORKFLOW):
    """[Job] in file order; a step is (name, shell text, env)."""
    with open(path) as handle:
        flow = yaml.safe_load(handle)
    flow_env = {k: str(v) for k, v in (flow.get("env") or {}).items()}
    jobs = []
    for key, job in flow["jobs"].items():
        steps = []
        for i, step in enumerate(job.get("steps") or []):
            if "run" not in step or INSTALL.search(step["run"]):
                continue
            env = dict(flow_env, **{k: str(v) for k, v in (step.get("env") or {}).items()})
            steps.append((step.get("name") or f"step {i + 1}", step["run"], env))
        in_ros = "ros:" in str(job.get("container", ""))
        jobs.append(Job(key, job.get("name") or key, steps, in_ros))
    return jobs


def localize(command, python):
    """The step as it runs here: `python` is this Python; colcon's build/ install/ log/ go to the
    CI's folder ($CI_LOCAL_TMP)."""
    command = re.sub(r"(?m)(^|\s|&&\s*)python(\s)", lambda m: f"{m.group(1)}{python}{m.group(2)}",
                     command)
    command = re.sub(r"(?m)-m colcon build\b",
                     '-m colcon --log-base "$CI_LOCAL_TMP/log" build --build-base '
                     '"$CI_LOCAL_TMP/build" --install-base "$CI_LOCAL_TMP/install"', command)
    return re.sub(r"(?m)^(\s*)source install/", r'\1source "$CI_LOCAL_TMP"/install/', command)


def missing_packages(requirements=os.path.join(ROOT, "requirements-ci.txt")):
    missing = []
    with open(requirements) as handle:
        for line in handle:
            name = re.split(r"[<>=!~;\[\s]", line.split("#")[0].strip(), maxsplit=1)[0]
            if not name:
                continue
            try:
                importlib.metadata.version(name)
            except importlib.metadata.PackageNotFoundError:
                missing.append(name)
    return missing


def open_run():
    """What shows that a simulation is open here ("" = none)."""
    socket = os.environ.get("SURVEY_TMUX_SOCKET", "survey")
    if shutil.which("tmux") and subprocess.run(["tmux", "-L", socket, "has-session"],
                                               capture_output=True).returncode == 0:
        return "./run's tabs are open"
    if shutil.which("pgrep") and subprocess.run(["pgrep", "-f", "px4_sitl_default/bin/px4"],
                                                capture_output=True).returncode == 0:
        return "PX4 is running"
    return ""


def last_result(text):
    lines = [ln.strip("= \n") for ln in text.splitlines()
             if re.search(r"\b(passed|failed|error)\b", ln) and re.search(r"\d", ln)]
    return lines[-1] if lines else ""


def run_job(job, out_dir, python):
    """(state, seconds, detail)."""
    if job.needs_ros and not os.path.exists(ROS_SETUP):
        return "SKIPPED", 0.0, f"needs ROS 2 Lyrical ({ROS_SETUP})"
    log_path = os.path.join(out_dir, f"{job.key}.log")
    start = time.monotonic()
    with open(log_path, "w") as log:
        for name, run, env in job.steps:
            command = localize(run, python)
            log.write(f"\n######## {name}\n$ {command}\n")
            log.flush()
            full = dict(os.environ, **env, CI_LOCAL_TMP=out_dir, PYTEST_DISABLE_PLUGIN_AUTOLOAD="1")
            code = subprocess.run(["bash", "-eo", "pipefail", "-c", command], cwd=ROOT,
                                  stdout=log, stderr=subprocess.STDOUT, env=full).returncode
            if code != 0:
                log.flush()
                with open(log_path) as text:
                    why = f"{name} (exit {code}) {last_result(text.read())}".strip()
                return "FAILED", time.monotonic() - start, why
    with open(log_path) as text:
        return "passed", time.monotonic() - start, last_result(text.read())


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("jobs", nargs="*", help="only these jobs")
    parser.add_argument("--list", action="store_true", help="show the jobs, run nothing")
    parser.add_argument("--out", help="the folder for the logs and summary.md")
    args = parser.parse_args(argv)
    jobs = load_jobs()
    unknown = [j for j in args.jobs if j not in {job.key for job in jobs}]
    if unknown:
        print(f"unknown job(s): {', '.join(unknown)} (the jobs: ./run ci --list)", file=sys.stderr)
        return 2
    if args.jobs:
        jobs = [job for job in jobs if job.key in args.jobs]
    python = sys.executable or "python3"
    if args.list:
        for job in jobs:
            ros = "  [only with ROS 2 installed]" if job.needs_ros else ""
            print(f"{job.key}  ({job.title}){ros}")
            for _, run, env in job.steps:
                pre = " ".join(f"{k}={v}" for k, v in env.items())
                text = " ; ".join(" ".join(ln.split()) for ln in localize(run, python).splitlines()
                                  if ln.strip())
                print(f"    {pre + ' ' if pre else ''}{text}")
        return 0
    lacking = missing_packages()
    if lacking:
        print(f"This Python ({python}) lacks what the CI needs: {', '.join(lacking)}.\n"
              f"Install it once:  SETUP_STEPS=5 ./run setup   (or: {python} -m pip install "
              "-r requirements-ci.txt in a venv)", file=sys.stderr)
        return 2
    disturbing = [job.key for job in jobs if job.key in DISTURBS_A_RUN]
    running = open_run() if disturbing else ""
    if running:
        print(f"A simulation is open ({running}). The test jobs ({', '.join(disturbing)}) do not "
              "run beside it.\nStop it first (./run stop), or run the other jobs only: "
              "./run ci static ros-build", file=sys.stderr)
        return 2
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.abspath(args.out or os.path.join(os.path.expanduser("~"), "survey_logs",
                                                       f"ci_{stamp}"))
    os.makedirs(out_dir, exist_ok=True)
    print(f"CI, run here: {len(jobs)} job(s); logs in {out_dir}", flush=True)
    rows, failed = [], 0
    for job in jobs:
        print(f"  {job.key:<12} ", end="", flush=True)
        state, seconds, detail = run_job(job, out_dir, python)
        failed += state == "FAILED"
        print(f"{state:<8} {seconds:6.0f} s  {detail}", flush=True)
        rows.append((job, state, seconds, detail))
    verdict = "every job passed" if not failed else f"{failed} job(s) FAILED"
    lines = ["### CI, run locally (`./run ci`)", "",
             f"{datetime.datetime.now():%Y-%m-%d %H:%M}, Python {sys.version.split()[0]}: "
             f"**{verdict}**.", "", "| Job | Result | Time | Detail |", "|---|---|---|---|"]
    for job, state, seconds, detail in rows:
        lines.append(f"| {job.title} | {state} | {seconds:.0f} s | {detail.replace('|', '/')} |")
    with open(os.path.join(out_dir, "summary.md"), "w") as handle:
        handle.write("\n".join(lines) + "\n")
    print(f"\n{verdict}. Summary: {os.path.join(out_dir, 'summary.md')}")
    if failed:
        print("A failed job's whole output: <logs folder>/<job>.log")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
