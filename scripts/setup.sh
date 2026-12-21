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
#   5  .venv: the project's Python venv (sees ROS), with requirements.txt and requirements-dev.txt,
#      installed by uv (a pinned uv is downloaded into .tools/uv, checked by checksum)
#   6  model weights: downloaded once into weights/, checked by checksum (weights.lock)
#   7  colcon build of the workspace, with the venv active
#
#   8  real machines only: the clock (chrony, in step with the ground PC) and ssh (the ground PC
#      copies the files over it), from hardware.yaml's network section (docs/DEPLOYMENT.md)
#
#   ./run setup                     this PC runs the simulation: steps 1 to 7 (as before)
#   ./run setup ground|drone|rover  a real machine: only what it runs. ground: 1 2 3 5 6 7 8 (no
#                                   PX4 simulator); drone and rover: 1 2 3 5 7 8 (no PX4
#                                   simulator, no YOLO, no PyTorch: requirements-robot.txt)
#   SETUP_STEPS="5 7" ./run setup   only these steps (e.g. after a requirements change)
#   DRY_RUN=1 ./run setup           print the commands, run nothing
#   TORCH_BACKEND=cpu SETUP_STEPS=5 ./run setup    which PyTorch build (default: auto, then the
#                                                  last one chosen): auto = uv finds the GPU
#                                                  (AMD: ROCm; NVIDIA: CUDA), else CPU; or cpu,
#                                                  rocm7.2, rocm7.1, cu130 ... A ROCm build
#                                                  uses requirements-rocm.txt (its torch pin).
set -Eeo pipefail   # -E: the ERR trap also fires inside functions and ( ... )

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"
DISTRO=lyrical
PX4_DIR="$REPO/external/PX4-Autopilot"
PX4_VENV="$REPO/.venv-px4"
MACHINE="${1:-}"
case "$MACHINE" in
    "") DEFAULT_STEPS="1 2 3 4 5 6 7" ;;
    ground) DEFAULT_STEPS="1 2 3 5 6 7 8" ;;
    drone|rover) DEFAULT_STEPS="1 2 3 5 7 8" ;;
    *) echo "usage: ./run setup [ground|drone|rover]  (nothing: this PC runs the simulation)" >&2
       exit 2 ;;
esac
STEPS="${SETUP_STEPS:-$DEFAULT_STEPS}"
REQUIREMENTS=(-r requirements.txt -r requirements-dev.txt)
case "$MACHINE" in drone|rover) REQUIREMENTS=(-r requirements-robot.txt) ;; esac
CURRENT=""
# uv (Astral, MIT/Apache-2.0): its release archive from GitHub, pinned by version and checksum
# (the .sha256 files of the release). Ubuntu 26.04 has no uv package.
UV_VERSION=0.13.13
declare -A UV_SHA256=(
    [x86_64]=f5721ccf97321af0b405ca7d615a830a332848e3dfb293bcd93e95c829ab37a9
    [aarch64]=0fde2c32458c8679c6abfd391a99a3c313527d777859ac2331aa9882bff0aa9e
)
UV="$REPO/.tools/uv/uv"
# The AMD GPU's name for ROCm (gfx1200 ...), or nothing. From rocm_agent_enumerator if ROCm is
# installed, else from the kernel (amdgpu's KFD topology): PyTorch's ROCm build brings its own ROCm
# libraries and needs only the kernel driver, so ROCm itself may be missing.
amd_gpu() {
    { rocm_agent_enumerator 2>/dev/null | grep -v '^gfx000$' ||
      awk '$1 == "gfx_target_version" && $2 > 0 { printf "gfx%d%d%x\n", int($2 / 10000), int($2 / 100) % 100, $2 % 100 }' \
          /sys/class/kfd/kfd/topology/nodes/*/properties 2>/dev/null; } | head -1 || true
}
# PyTorch's build: as asked, else as chosen before (.venv/torch-backend), else auto
TORCH_BACKEND="${TORCH_BACKEND:-$(cat "$REPO/.venv/torch-backend" 2>/dev/null || echo auto)}"
# The ROCm index that has requirements-rocm.txt's torch. uv's own "auto" finds an AMD GPU only
# with ROCm installed, and would not use requirements-rocm.txt: so setup picks ROCm itself.
ROCM_BACKEND=rocm7.2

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

install_uv() {  # the pinned uv into .tools/uv (a uv of another version there is replaced)
    if [ -x "$UV" ] && [ "$("$UV" --version | awk '{print $2}')" = "$UV_VERSION" ]; then
        echo "  uv $UV_VERSION: ok"
        return 0
    fi
    local arch sha tgz url
    arch="$(uname -m)"
    sha="${UV_SHA256[$arch]:-}"
    [ -n "$sha" ] || fail "no pinned uv for this processor ($arch)." "Add its checksum to UV_SHA256 in scripts/setup.sh."
    tgz="uv-$arch-unknown-linux-gnu.tar.gz"
    url="https://github.com/astral-sh/uv/releases/download/$UV_VERSION/$tgz"
    run mkdir -p .tools/uv
    run curl -fsSL -o ".tools/$tgz" "$url"
    if [ -z "${DRY_RUN:-}" ] && ! echo "$sha  .tools/$tgz" | sha256sum -c --quiet -; then
        rm -f ".tools/$tgz"
        fail "the uv download's checksum is not the pinned one ($url)."
    fi
    run tar -xzf ".tools/$tgz" -C .tools/uv --strip-components=1
    run rm -f ".tools/$tgz"
}

step() {  # step <n> <title>: true when the step is to be run
    case " $STEPS " in *" $1 "*) ;; *) return 1 ;; esac
    CURRENT="$1 ($2)"
    echo ""
    echo "==== [step $1] $2 ===="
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
    # a real machine: the clock (chrony) and ssh (step 8)
    case "$MACHINE" in
        ground) run sudo apt-get install -y --no-install-recommends chrony openssh-client ;;
        drone|rover) run sudo apt-get install -y --no-install-recommends chrony openssh-server ;;
    esac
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
    # "Using Python packages with ROS 2" way). Nothing ROS is built against is installed into it.
    # A .venv made another way (by hand, copied from another project, without
    # --system-site-packages) cannot see ROS's Python: rclpy, numpy and cv2 are then missing.
    # Setup does not repair it in place: it is removed and made again. (A .venv made by an
    # earlier setup with python3 -m venv is fine: uv installs into it.)
    if [ -e .venv ] && ! grep -qs 'include-system-site-packages = true' .venv/pyvenv.cfg; then
        fail ".venv exists but was not made by ./run setup (no --system-site-packages): it cannot see ROS's Python." \
            "Remove it, then run setup again: deactivate 2>/dev/null; rm -rf .venv && ./run setup"
    fi
    install_uv
    if [ ! -x .venv/bin/python ]; then
        run "$UV" venv --system-site-packages --python /usr/bin/python3 .venv
    fi
    run touch .venv/COLCON_IGNORE
    [ -n "${DRY_RUN:-}" ] || /usr/bin/python3 -c 'import numpy' 2>/dev/null || fail \
        "the system's numpy is missing." "sudo apt install python3-numpy (rosdep installs it with ROS; SETUP_STEPS=3 ./run setup)"
    # uv does not count the system's packages as installed: requirements-exclude.txt keeps numpy,
    # OpenCV and setuptools out. A change of TORCH_BACKEND replaces torch and torchvision (the
    # installed ones would satisfy the pins).
    if [ "$TORCH_BACKEND" = auto ] && [ -n "$(amd_gpu)" ]; then
        echo "  AMD GPU found ($(amd_gpu)): PyTorch build $ROCM_BACKEND"
        TORCH_BACKEND=$ROCM_BACKEND
    fi
    reinstall=()
    if [ -f .venv/torch-backend ] && [ "$(cat .venv/torch-backend)" != "$TORCH_BACKEND" ]; then
        reinstall=(--reinstall-package torch --reinstall-package torchvision)
    fi
    echo "  PyTorch build: $TORCH_BACKEND. The first time this downloads about 300 MB (CPU build) or"
    echo "  several GB (a GPU build: ROCm or CUDA)."
    venv_install() {
        local rocm=()
        case "$1" in rocm*) rocm=(--overrides requirements-rocm.txt) ;; esac
        run "$UV" pip install --python .venv/bin/python --torch-backend "$1" "${rocm[@]}" \
            --excludes requirements-exclude.txt "${@:2}" "${REQUIREMENTS[@]}"
    }
    asked="$TORCH_BACKEND"
    if ! venv_install "$TORCH_BACKEND" "${reinstall[@]}"; then
        [ "$TORCH_BACKEND" != cpu ] || fail "uv could not install requirements.txt (its output is above)."
        # the failsafe: PyTorch may have no $TORCH_BACKEND build of the pinned version
        echo "  WARNING: no PyTorch '$TORCH_BACKEND' build could be installed (see above): installing" \
             "the CPU build instead. Training then runs on the CPU." >&2
        TORCH_BACKEND=cpu
        venv_install cpu --reinstall-package torch --reinstall-package torchvision
    fi
    if [ -z "${DRY_RUN:-}" ]; then
        # keep what was asked, not the failsafe: the next setup tries the GPU build again
        echo "$asked" > .venv/torch-backend
        .venv/bin/python -c "import torch; print('  PyTorch', torch.__version__, '- GPU usable:', torch.cuda.is_available())" || true
        amd="$(amd_gpu)"
        if [ -n "$amd" ] && .venv/bin/python -c 'import torch, sys; sys.exit(not torch.__version__.endswith("+cpu"))' 2>/dev/null; then
            echo "  WARNING: this PC has an AMD GPU ($amd), but the PyTorch build is CPU only:" >&2
            echo "           the ROCm build did not install (see above). Try again with:" >&2
            echo "           TORCH_BACKEND=$ROCM_BACKEND SETUP_STEPS=5 ./run setup" >&2
        fi
        own="$(find .venv/lib -maxdepth 3 -path '*/site-packages/*' \( -iname 'numpy*' -o -iname 'opencv*' \
               -o -iname 'cv2*' \) -printf '%f ' 2>/dev/null || true)"
        [ -z "$own" ] || fail "uv put its own copy of $own into .venv (it would hide the system's)." \
            "Remove it: $UV pip uninstall --python .venv/bin/python <name>, and tell us which requirement pulled it in."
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

# ---------------------------------------------------------------------------------------------
if step 8 "the clock (chrony) and ssh, for a real machine (hardware.yaml network)"; then
    [ -n "$MACHINE" ] || fail "step 8 is for a real machine." "Run: ./run setup ground|drone|rover"
    conf="/etc/chrony/conf.d/survey-patrol.conf"
    lines="$(python3 scripts/settings.py chrony "$MACHINE")" \
        || fail "hardware.yaml's network section has a problem (above)." "Fix it, then run setup again."
    echo "  $conf:"
    printf '    %s\n' "${lines//$'\n'/$'\n'    }"
    if [ -z "${DRY_RUN:-}" ]; then
        printf '# made by ./run setup %s (hardware.yaml network); made again on each setup\n%s\n' \
            "$MACHINE" "$lines" | sudo tee "$conf" >/dev/null
    fi
    run sudo systemctl restart chrony
    if [ "$MACHINE" = ground ]; then
        echo "  The ground PC copies the robots' files over ssh, without a password. Once, for each robot:"
        echo "    ssh-keygen -t ed25519      (only if ~/.ssh/id_ed25519 is missing)"
        echo "    ssh-copy-id $(python3 scripts/settings.py ssh drone)"
        echo "    ssh-copy-id $(python3 scripts/settings.py ssh rover)"
    else
        run sudo systemctl enable --now ssh
    fi
fi

trap - ERR
echo ""
echo "Setup finished. Check it with:  ./run doctor"
