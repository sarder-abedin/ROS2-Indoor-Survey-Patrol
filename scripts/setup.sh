#!/usr/bin/env bash
# ./run setup: installs everything this project needs, once. Safe to run again: every step checks
# what is already there. It prints each step and stops at the first one that fails, saying which.
# Where each kind of dependency comes from, and why: docs/DEPENDENCIES.md.
#
#   1  apt: ROS 2 Lyrical (adds ROS's apt source when it is missing), build tools, PX4's build
#      packages (OpenCV for its optical-flow plugin), tmux
#   2  vcs import: ROS packages not released for Lyrical, from source (survey.repos: explore_lite)
#   3  rosdep: every ROS package our package.xml files (and the vendored ones) depend on, from apt
#      (Gazebo Jetty comes with them: ROS's gz vendor packages), and MAVROS's GeographicLib data
#   4  PX4: the submodule at v1.17.0, its own Python build venv (.venv-px4), make px4_sitl_default
#   5  .venv: the project's Python venv (sees ROS) with requirements.txt and requirements-dev.txt
#   6  model weights: downloaded once into weights/, checked by checksum (weights.lock)
#   7  colcon build of the workspace, with the venv active
#
#   SETUP_STEPS="5 7" ./run setup   only these steps (e.g. after a requirements change)
#   DRY_RUN=1 ./run setup           print the commands, run nothing
set -Eeo pipefail   # -E: the ERR trap also fires inside functions and ( ... )

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"
DISTRO=lyrical
PX4_DIR="$REPO/external/PX4-Autopilot"
PX4_VENV="$REPO/.venv-px4"
STEPS="${SETUP_STEPS:-1 2 3 4 5 6 7}"
CURRENT=""

fail() {
    echo "" >&2
    echo "SETUP STOPPED at step $CURRENT: $1" >&2
    [ -n "${2:-}" ] && echo "  $2" >&2
    echo "Fix that, then run ./run setup again (finished steps are quick the second time)." >&2
    exit 1
}
trap 'fail "a command failed (its output is above)."' ERR

run() {   # print a command, then run it (only print with DRY_RUN=1)
    echo "  \$ $*"
    [ -n "${DRY_RUN:-}" ] && return 0
    "$@"
}

step() {  # step <n> <title>: true when the step is to be run
    case " $STEPS " in *" $1 "*) ;; *) return 1 ;; esac
    CURRENT="$1 ($2)"
    echo ""
    echo "==== [$1/7] $2 ===="
}

if [ "$(id -u)" = 0 ]; then
    fail "do not run setup as root." "Run it as yourself: it asks for sudo where it needs it."
fi
# shellcheck disable=SC1091
. /etc/os-release
if [ "${VERSION_ID:-}" != "26.04" ]; then
    echo "Note: this is $PRETTY_NAME; the project is made for Ubuntu 26.04 (ROS 2 Lyrical)."
fi

# ---------------------------------------------------------------------------------------------
if step 1 "apt: ROS 2 Lyrical, build tools, PX4's build packages"; then
    if ! apt-cache policy "ros-$DISTRO-ros-base" 2>/dev/null | grep -q 'Candidate: [0-9]'; then
        # ROS's documented way: the ros2-apt-source package (installation guide for Ubuntu debs)
        echo "ROS's apt source is not set up: adding it (docs.ros.org, Ubuntu deb packages)."
        run sudo apt-get update
        run sudo apt-get install -y curl software-properties-common
        run sudo add-apt-repository -y universe
        tag="$(curl -sSf https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
               | grep -F '"tag_name"' | awk -F'"' '{print $4}')"
        [ -n "$tag" ] || [ -n "${DRY_RUN:-}" ] || fail "could not read the latest ros-apt-source release." \
            "Is the internet reachable? Try: curl -sSf https://api.github.com"
        deb="/tmp/ros2-apt-source.deb"
        run curl -sSfL -o "$deb" \
            "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$tag/ros2-apt-source_$tag.${UBUNTU_CODENAME:-$VERSION_CODENAME}_all.deb"
        run sudo dpkg -i "$deb"
    fi
    run sudo apt-get update
    # ros-base + the tools (colcon, rosdep, vcstool: ros-dev-tools); tmux for ./run; shellcheck and
    # xmllint for ./run ci; PX4's general build packages (its Tools/setup/ubuntu.sh list, without
    # the Python ones: those go into .venv-px4) and OpenCV for PX4's optical-flow Gazebo plugin.
    run sudo apt-get install -y --no-install-recommends \
        "ros-$DISTRO-ros-base" ros-dev-tools python3-venv python3-dev tmux shellcheck libxml2-utils \
        build-essential ccache cmake file g++ gcc git libssl-dev libxml2-dev make ninja-build \
        rsync unzip zip libopencv-dev
fi

# ---------------------------------------------------------------------------------------------
if step 2 "vcs import: ROS packages built from source (survey.repos)"; then
    run mkdir -p src/vendor
    run vcs import --input survey.repos src/vendor
    # m-explore-ros2 also has map_merge, which this project does not use (no map merging): skip it
    # (COLCON_IGNORE: neither colcon nor rosdep looks inside)
    run touch src/vendor/m-explore-ros2/map_merge/COLCON_IGNORE
    if [ -z "${DRY_RUN:-}" ]; then
        want="$(awk '/m-explore-ros2:/{f=1} f && /version:/{print $2; exit}' survey.repos)"
        have="$(git -C src/vendor/m-explore-ros2 rev-parse HEAD)"
        [ "$have" = "$want" ] || fail "src/vendor/m-explore-ros2 is at $have, survey.repos pins $want." \
            "Remove src/vendor/m-explore-ros2 and run setup again."
    fi
fi

# ---------------------------------------------------------------------------------------------
if step 3 "rosdep: the ROS packages our package.xml files need (apt)"; then
    if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
        run sudo rosdep init
    fi
    run rosdep update --rosdistro "$DISTRO"
    run rosdep install --from-paths src --ignore-src --rosdistro "$DISTRO" -y
    # MAVROS refuses to start without GeographicLib's geoid data (even indoors without GPS)
    if [ ! -f /usr/share/GeographicLib/geoids/egm96-5.pgm ]; then
        run sudo "/opt/ros/$DISTRO/lib/mavros/install_geographiclib_datasets.sh"
    fi
fi

# ---------------------------------------------------------------------------------------------
if step 4 "PX4 v1.17.0: submodule, build venv, make px4_sitl_default"; then
    run git submodule update --init --recursive external/PX4-Autopilot
    # PX4's build needs Python packages ROS cannot share: empy below 4 (Ubuntu 26.04 and ROS have
    # 4.2). So they get their own venv, without the system's packages (requirements-px4.txt: the
    # exact versions a PX4 v1.17.0 SITL build was tested with, on Python 3.14).
    if [ ! -x "$PX4_VENV/bin/python" ]; then
        run /usr/bin/python3 -m venv "$PX4_VENV"
    fi
    run touch "$PX4_VENV/COLCON_IGNORE"
    run "$PX4_VENV/bin/python" -m pip install --quiet -r requirements-px4.txt
    # PX4 builds its Gazebo bridge and plugins only if it finds Gazebo now: load the project's
    # environment (ROS's gz vendor packages or ~/gz_ws), then put PX4's venv first.
    (
        # shellcheck source=env.sh
        source "$REPO/scripts/env.sh"
        command -v deactivate >/dev/null 2>&1 && deactivate
        export PATH="$PX4_VENV/bin:$PATH"
        command -v gz >/dev/null 2>&1 || fail "Gazebo's gz is not found, so PX4 would build without it." \
            "Step 3 installs it (ros-$DISTRO-gz-sim-vendor through ros_gz). Run: SETUP_STEPS=3 ./run setup"
        cd "$PX4_DIR"
        run make px4_sitl_default
        if [ -z "${DRY_RUN:-}" ]; then
            # which Gazebo PX4 was built against (./run doctor compares it with the one in use)
            { command -v gz; gz sim --versions 2>/dev/null | head -n 1; } > build/px4_sitl_default/survey_gz_used.txt
        fi
    )
    if [ -z "${DRY_RUN:-}" ]; then
        bin="$PX4_DIR/build/px4_sitl_default"
        [ -e "$bin/bin/px4-gz_bridge" ] || fail "PX4 was built without its Gazebo bridge (gz_bridge)." \
            "PX4 found no Gazebo while building. Check 'gz sim --versions' in ./run shell, then: rm -rf $bin && SETUP_STEPS=4 ./run setup"
        [ -f "$bin/src/modules/simulation/gz_plugins/libOpticalFlowSystem.so" ] || fail \
            "PX4's optical-flow plugin was not built (the drone needs it without GPS)." \
            "It needs OpenCV: sudo apt install libopencv-dev, then: rm -rf $bin && SETUP_STEPS=4 ./run setup"
    fi
fi

# ---------------------------------------------------------------------------------------------
if step 5 "the project's Python venv (.venv)"; then
    # --system-site-packages: the venv sees rclpy, cv_bridge, numpy, OpenCV ... from apt (ROS's
    # "Using Python packages with ROS 2" way). Nothing ROS is built against is installed by pip.
    # A .venv made another way (by hand, copied from another project, without
    # --system-site-packages) cannot see ROS's Python: rclpy, numpy and cv2 are then missing and pip
    # installs its own numpy. Setup does not repair it in place: it is removed and made again.
    if [ -e .venv ] && ! grep -qs 'include-system-site-packages = true' .venv/pyvenv.cfg; then
        fail ".venv exists but was not made by ./run setup (no --system-site-packages): it cannot see ROS's Python." \
            "Remove it, then run setup again: deactivate 2>/dev/null; rm -rf .venv && ./run setup"
    fi
    if [ ! -x .venv/bin/python ]; then
        run /usr/bin/python3 -m venv --system-site-packages .venv
    fi
    run touch .venv/COLCON_IGNORE
    # The constraints: numpy at the system's version, so pip never installs its own over it.
    numpy_version="$(/usr/bin/python3 -c 'import numpy; print(numpy.__version__)' 2>/dev/null || true)"
    [ -n "$numpy_version" ] || [ -n "${DRY_RUN:-}" ] || fail "the system's numpy is missing." \
        "sudo apt install python3-numpy (rosdep installs it with ROS; SETUP_STEPS=3 ./run setup)"
    {
        echo "# written by ./run setup: pip may not replace what ROS is built against"
        echo "numpy==$numpy_version"
    } > .venv/constraints.txt
    run .venv/bin/python -m pip install --quiet -c .venv/constraints.txt \
        -r requirements.txt -r requirements-dev.txt
    if [ -z "${DRY_RUN:-}" ]; then
        own="$(find .venv/lib -maxdepth 3 -path '*/site-packages/*' \( -iname 'numpy*' -o -iname 'opencv*' \
               -o -iname 'cv2*' \) -printf '%f ' 2>/dev/null || true)"
        [ -z "$own" ] || fail "pip put its own copy of $own into .venv (it would hide the system's)." \
            "Remove it: .venv/bin/python -m pip uninstall -y <name>, and tell us which requirement pulled it in."
    fi
fi

# ---------------------------------------------------------------------------------------------
if step 6 "model weights (weights.lock)"; then
    run .venv/bin/python scripts/weights.py fetch
fi

# ---------------------------------------------------------------------------------------------
if step 7 "colcon build (with the venv active)"; then
    (
        # shellcheck source=env.sh
        source "$REPO/scripts/env.sh"
        case " $SURVEY_ENV_MISSING " in *" ros "*|*" venv "*)
            fail "missing: $SURVEY_ENV_MISSING." "Run the earlier steps first: ./run setup" ;; esac
        # python -m colcon: the installed nodes then start with the venv's Python, which sees
        # both rclpy and the pip libraries
        run python -m colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
    )
fi

trap - ERR
echo ""
echo "Setup finished. Check it with:  ./run doctor"
