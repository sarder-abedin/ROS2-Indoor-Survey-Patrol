"""Shared test fixtures. The tests never touch a real run:

- HOME is a temporary folder (logs, ~/survey_logs/latest, ~/gz_ws go there);
- the tmux socket is the test's own (SURVEY_TMUX_SOCKET), never "survey";
- tmux, pgrep and gz are stubs on PATH that record their calls; no real pkill is ever run;
- ROS_SETUP_BASH points to a file that does not exist unless a test writes one.
"""
import os
import subprocess
import sys
import uuid

import pytest

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)   # the screening package
sys.path.insert(0, os.path.join(REPO, "scripts"))
sys.path.insert(0, os.path.join(REPO, "tools"))
sys.path.insert(0, os.path.join(REPO, "src", "survey_patrol"))
sys.path.insert(0, os.path.join(REPO, "src", "survey_patrol_bringup", "scripts"))

STUB = """#!/bin/sh
echo "$(basename "$0") $*" >> "{calls}"
exit {code}
"""


@pytest.fixture
def sandbox(tmp_path):
    """An environment for running the project's scripts safely. Returns (env, calls file)."""
    home = tmp_path / "home"
    home.mkdir()
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    calls = tmp_path / "calls.txt"
    calls.touch()
    # tmux has-session fails (no run open); pgrep finds nothing; gz lists no world.
    for name in ("tmux", "pgrep", "gz"):
        stub = bin_dir / name
        stub.write_text(STUB.format(calls=calls, code=1))
        stub.chmod(0o755)
    env = {k: v for k, v in os.environ.items()
           if not k.startswith(("ROS_", "SURVEY_", "TMUX", "HEADLESS", "GZ_", "DRY_RUN"))}
    env.update(HOME=str(home), PATH=f"{bin_dir}:{os.environ['PATH']}",
               SURVEY_TMUX_SOCKET=f"test-{uuid.uuid4().hex[:8]}",
               ROS_SETUP_BASH=str(tmp_path / "no_ros" / "setup.bash"),
               GZ_WS=str(tmp_path / "no_gz_ws"),
               # not the real install/setup.bash: once the workspace is built, it would source the
               # real ROS (and its Gazebo paths) into every test
               SURVEY_OVERLAY_SETUP=str(tmp_path / "no_overlay" / "setup.bash"))
    return env, calls


def run(cmd, env, **kw):
    return subprocess.run(cmd, cwd=REPO, env=env, capture_output=True, text=True, timeout=60,
                          **kw)
