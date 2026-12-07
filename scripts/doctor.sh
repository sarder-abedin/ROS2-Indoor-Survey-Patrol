#!/usr/bin/env bash
# ./run doctor: checks the install. Installs nothing. Every problem comes with the command that
# fixes it. Exit 0 when everything is fine, 1 otherwise.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO" || exit 1
DISTRO=lyrical
PX4_DIR="$REPO/external/PX4-Autopilot"
PX4_BUILD="$PX4_DIR/build/px4_sitl_default"
PX4_COMMIT=d6f12ad1c4f70ad3230afd7d86e971421e02fef4    # tag v1.17.0
problems=0

ok()  { printf '  ok       %s\n' "$1"; }
bad() {  # bad <what> <fix command>
    printf '  PROBLEM  %s\n           fix: %s\n' "$1" "$2"
    problems=$((problems + 1))
}
# The AMD GPU's name for ROCm (gfx1200 ...), or nothing. From rocm_agent_enumerator if ROCm is
# installed, else from the kernel (amdgpu's KFD topology): PyTorch's ROCm build brings its own ROCm
# libraries and needs only the kernel driver, so ROCm itself may be missing.
amd_gpu() {
    { rocm_agent_enumerator 2>/dev/null | grep -v '^gfx000$' ||
      awk '$1 == "gfx_target_version" && $2 > 0 { printf "gfx%d%d%x\n", int($2 / 10000), int($2 / 100) % 100, $2 % 100 }' \
          /sys/class/kfd/kfd/topology/nodes/*/properties 2>/dev/null; } | head -1 || true
}
warn() {  # warn <what> <what to do>: worth fixing, but nothing fails without it
    printf '  WARN     %s\n           do: %s\n' "$1" "$2"
}
check() {  # check <what> <fix> <command...>: ok when the command succeeds
    local what="$1" fix="$2"; shift 2
    if "$@" >/dev/null 2>&1; then ok "$what"; else bad "$what" "$fix"; fi
}

# The environment every part uses
set +u
# shellcheck source=env.sh
source "$REPO/scripts/env.sh" >/dev/null 2>&1
set -u

echo "System"
# shellcheck disable=SC1091
. /etc/os-release
if [ "${VERSION_ID:-}" = "26.04" ]; then ok "Ubuntu 26.04"; else
    printf '  note     this is %s; the project is made for Ubuntu 26.04\n' "${PRETTY_NAME:-?}"; fi
check "tmux (the tabs of ./run)" "sudo apt install tmux" command -v tmux
check "ROS 2 Lyrical (/opt/ros/$DISTRO)" "./run setup" test -f "${ROS_SETUP_BASH:-/opt/ros/$DISTRO/setup.bash}"
check "colcon, rosdep, vcs (ros-dev-tools)" "sudo apt install ros-dev-tools" \
    bash -c 'command -v colcon && command -v rosdep && command -v vcs'

echo "ROS packages (package.xml files, through rosdep)"
if command -v rosdep >/dev/null 2>&1 && [ -d /etc/ros/rosdep ]; then
    if out="$(rosdep check --from-paths src --ignore-src --rosdistro "$DISTRO" 2>&1)"; then
        ok "every dependency of src/ is installed"
    else
        bad "rosdep check lists missing packages: $(grep -oE '(apt|pip)\s+\S+' <<<"$out" | awk '{print $2}' | paste -sd' ' -)" \
            "SETUP_STEPS=3 ./run setup"
    fi
else
    bad "rosdep is not initialised" "SETUP_STEPS=3 ./run setup"
fi
want="$(awk '/m-explore-ros2:/{f=1} f && /version:/{print $2; exit}' survey.repos)"
have="$(git -C src/vendor/m-explore-ros2 rev-parse HEAD 2>/dev/null || echo none)"
if [ "$have" = "$want" ]; then ok "explore_lite source at the pinned commit (survey.repos)"
else bad "explore_lite source: $have, survey.repos pins ${want:0:12}" "SETUP_STEPS=2 ./run setup"; fi
check "MAVROS's GeographicLib data" "SETUP_STEPS=3 ./run setup" \
    test -f /usr/share/GeographicLib/geoids/egm96-5.pgm

echo "Gazebo"
gz_now="$(command -v gz 2>/dev/null || true)"
gz_version="$(gz sim --versions 2>/dev/null | head -n 1 || true)"
if [ -n "$gz_version" ] && [ "${gz_version%%.*}" = 10 ]; then
    where="ROS's apt vendor packages"
    [[ "$gz_now" == "$HOME/gz_ws/"* ]] && where="built from source in ~/gz_ws"
    ok "Gazebo Jetty $gz_version ($where)"
else
    bad "Gazebo Jetty: 'gz sim --versions' says '${gz_version:-nothing}' ($gz_now)" "SETUP_STEPS=3 ./run setup"
fi
# `gz` reads every sim*.yaml on GZ_CONFIG_PATH and runs the NEWEST version (of equal ones, the last). With
# ~/gz_ws, a sim*.yaml of another Gazebo (ROS's vendor) would start that Gazebo's simulator with
# ~/gz_ws's libraries ("symbol lookup error ... gz::transport"). env.sh takes those folders out.
other_sim=""
IFS=: read -r -a cfg_dirs <<<"${GZ_CONFIG_PATH:-}"
for d in "${cfg_dirs[@]}"; do
    for f in "$d"/sim*.yaml; do
        [ -e "$f" ] || continue
        [[ "$f" == "$HOME/gz_ws/"* ]] || other_sim+=" $f"
    done
done
if [[ "$gz_now" == "$HOME/gz_ws/"* ]]; then
    if [ -n "$other_sim" ]; then
        bad "'gz sim' could start another Gazebo's simulator:$other_sim (a mix of two Gazebos)" \
            "git pull (scripts/env.sh takes ROS's vendor Gazebo out of GZ_CONFIG_PATH), then ./run doctor"
    else
        ok "'gz sim' sees only ~/gz_ws's simulator"
    fi
fi

echo "PX4"
commit="$(git -C "$PX4_DIR" rev-parse HEAD 2>/dev/null || echo none)"
if [ "$commit" = "$PX4_COMMIT" ]; then ok "PX4-Autopilot submodule at v1.17.0"
else bad "PX4-Autopilot submodule is at $commit, not v1.17.0" "git submodule update --init --recursive external/PX4-Autopilot"; fi
check "PX4 built (px4_sitl_default)" "SETUP_STEPS=4 ./run setup" test -x "$PX4_BUILD/bin/px4"
check "PX4 built with its Gazebo bridge" "rm -rf $PX4_BUILD && SETUP_STEPS=4 ./run setup" \
    test -e "$PX4_BUILD/bin/px4-gz_bridge"
check "PX4's optical-flow plugin (needs OpenCV)" \
    "sudo apt install libopencv-dev && rm -rf $PX4_BUILD && SETUP_STEPS=4 ./run setup" \
    test -f "$PX4_BUILD/src/modules/simulation/gz_plugins/libOpticalFlowSystem.so"
if [ -f "$PX4_BUILD/survey_gz_used.txt" ]; then
    built_with="$(head -n 1 "$PX4_BUILD/survey_gz_used.txt")"
    if [ "$built_with" = "$gz_now" ]; then ok "PX4 was built with the Gazebo in use now"
    else bad "PX4 was built with $built_with, the gz in use is ${gz_now:-none}" "rm -rf $PX4_BUILD && SETUP_STEPS=4 ./run setup"; fi
fi
check "OpenCV development files" "sudo apt install libopencv-dev" pkg-config --exists opencv4

echo "Python"
venv_cfg="$REPO/.venv/pyvenv.cfg"
venv_ok=1
if [ -f "$venv_cfg" ] && grep -q 'include-system-site-packages = true' "$venv_cfg"; then
    ok ".venv exists and sees ROS's Python packages"
else
    venv_ok=0
    if [ -f "$venv_cfg" ]; then
        bad ".venv was made without --system-site-packages (by hand or copied?): it cannot see ROS's Python. The rclpy, numpy and cv2 problems below come from this." \
            "deactivate 2>/dev/null; rm -rf .venv && SETUP_STEPS='5 6 7' ./run setup"
    else
        bad ".venv is missing" "SETUP_STEPS='5 6 7' ./run setup"
    fi
fi
venv_fix() {  # the fix for a problem inside .venv: the .venv itself first, when it is wrong
    if [ "$venv_ok" = 1 ]; then echo "$1"; else echo "fix the .venv problem above first"; fi
}
check ".venv has a COLCON_IGNORE" "touch .venv/COLCON_IGNORE" test -f "$REPO/.venv/COLCON_IGNORE"
if [ -x "$REPO/.venv/bin/python" ]; then
    py="$REPO/.venv/bin/python"
    check "rclpy importable in .venv" "$(venv_fix 'SETUP_STEPS=3 ./run setup')" "$py" -c "import rclpy"
    uv_want="$(sed -n 's/^UV_VERSION=//p' "$REPO/scripts/setup.sh")"
    uv_have="$("$REPO/.tools/uv/uv" --version 2>/dev/null | awk '{print $2}')"
    check "uv $uv_want (.tools/uv: installs the venv's packages)" "SETUP_STEPS=5 ./run setup" \
        test "$uv_have" = "$uv_want"
    check "requirements.txt installed (ortools, ultralytics, torch)" "SETUP_STEPS=5 ./run setup" \
        "$py" -c "import ortools, ultralytics, torch, torchvision"
    torch_build="$("$py" -c "import torch; print(torch.__version__)" 2>/dev/null || echo none)"
    # The GPU for training (./run train): not required, the CPU is the failsafe, so a warning only
    gpu="$(cd "$REPO" && "$py" -c "from screening.common import pick_device; print(pick_device()[1])" 2>/dev/null)"
    case "$torch_build" in
        none) ;;   # reported above
        *+cpu) amd="$(amd_gpu)"
               if [ -n "$amd" ]; then
                   warn "PyTorch $torch_build is the CPU build, but this PC has an AMD GPU ($amd)" \
                        "TORCH_BACKEND=rocm7.2 SETUP_STEPS=5 ./run setup (the ROCm build, requirements-rocm.txt)"
               else
                   ok "PyTorch $torch_build (CPU build): ./run train uses the CPU"
                   echo "  info     for a GPU: TORCH_BACKEND=auto SETUP_STEPS=5 ./run setup"
               fi ;;
        *) case "$gpu" in
               GPU*) ok "PyTorch $torch_build: ./run train uses $gpu" ;;
               *) warn "PyTorch $torch_build is a GPU build, but ./run train will use ${gpu:-the CPU}" \
                      "AMD: groups render and video (sudo usermod -aG render,video \$USER, then log in again); rocminfo must list the GPU; a GPU ROCm does not list may need HSA_OVERRIDE_GFX_VERSION (see docs/DEPENDENCIES.md)" ;;
           esac ;;
    esac
    check "requirements-dev.txt installed (pytest, flake8)" "SETUP_STEPS=5 ./run setup" \
        "$py" -c "import pytest, flake8"
    # numpy and OpenCV must be the system's (what ROS is built against), not pip's copies
    for mod in numpy cv2; do
        where="$("$py" -c "import $mod; print($mod.__file__)" 2>/dev/null || echo missing)"
        case "$where" in
            /usr/lib/python3/*) ok "$mod is the system's ($where)" ;;
            missing) bad "$mod is not importable" "$(venv_fix "SETUP_STEPS=3 ./run setup (rosdep installs python3-$mod)")" ;;
            *) bad "$mod comes from $where, not the system" "$(venv_fix ".tools/uv/uv pip uninstall --python .venv/bin/python ${mod/cv2/opencv-python}")" ;;
        esac
    done
fi
check "PX4's build venv (.venv-px4) with empy 3" "SETUP_STEPS=4 ./run setup" \
    "$REPO/.venv-px4/bin/python" -c "import em, sys; sys.exit(0 if em.__version__.startswith('3.') else 1)"
if [ -x "$REPO/.venv/bin/python" ]; then
    check "model weights (weights.lock)" "SETUP_STEPS=6 ./run setup" "$REPO/.venv/bin/python" scripts/weights.py check
fi
if [ -f "$REPO/data/detector.pt" ]; then ok "the trained detector (data/detector.pt)"
else echo "  info     no trained detector yet (data/detector.pt): ./run dataset, then ./run train"; fi

echo "Workspace"
check "built (install/setup.bash)" "SETUP_STEPS=7 ./run setup" test -f "$REPO/install/setup.bash"
for pkg in survey_patrol survey_patrol_bringup explore_lite; do
    check "package $pkg built" "SETUP_STEPS=7 ./run setup" test -d "$REPO/install/$pkg"
done
node="$REPO/install/survey_patrol/lib/survey_patrol/readiness"
if [ -f "$node" ]; then
    if head -n 1 "$node" | grep -q "$REPO/.venv/bin/python"; then ok "the nodes run with the venv's Python"
    else bad "the nodes were built without the venv ($(head -n 1 "$node"))" "rm -rf build install && SETUP_STEPS=7 ./run setup"; fi
fi
# These two use the system's Python (PyYAML from apt), so a broken or active venv cannot fail them.
check "the generated warehouse files are current" \
    "/usr/bin/python3 src/survey_patrol_bringup/scripts/make_warehouse.py" \
    /usr/bin/python3 src/survey_patrol_bringup/scripts/make_warehouse.py --check
check "scenario.yaml is valid" "read: /usr/bin/python3 scripts/settings.py check" \
    /usr/bin/python3 scripts/settings.py check

echo "ROS 2 discovery (scripts/env.sh, the same in every tab)"
if [ "${FASTDDS_DEFAULT_PROFILES_FILE:-}" = "$REPO/config/fastdds_localhost.xml" ] \
        && [ "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" = SYSTEM_DEFAULT ]; then
    ok "Fast DDS profile: localhost, UDP only, up to 100 processes"
else
    bad "scripts/env.sh did not set the discovery profile" "read scripts/env.sh (it is the project's, not yours)"
fi
# The profile asks for 4 MiB UDP buffers; Linux gives no more than these limits.
for _limit in rmem_max wmem_max; do
    _value=$(cat "/proc/sys/net/core/$_limit" 2>/dev/null || echo 0)
    if [ "$_value" -ge 4194304 ]; then
        ok "UDP buffer limit net.core.$_limit: $_value"
    else
        bad "UDP buffer limit net.core.$_limit is $_value, under 4 MiB: ROS 2 loses packets" \
            "sudo sysctl -w net.core.$_limit=4194304 (and add it to /etc/sysctl.d/ to keep it)"
    fi
done
unset _limit _value

echo ""
if [ "$problems" -eq 0 ]; then
    echo "All green: ./run is ready."
    exit 0
fi
echo "$problems problem(s). Run the fix commands above (or ./run setup, which does them all), then ./run doctor again."
exit 1
