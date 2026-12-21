# shellcheck shell=bash
# THE environment of this project. Sourced (not run) by every tab of ./run, ./run shell, ./run ci,
# ./run setup's build step and the tools, so no part starts with a different environment.
#
#   1. ROS 2 Lyrical                     (ROS_SETUP_BASH, default /opt/ros/lyrical/setup.bash)
#   2. Gazebo, if built from source      (~/gz_ws/install/setup.bash; else Gazebo Jetty comes from
#                                         ROS's apt vendor packages, already in step 1)
#   3. the project's venv                (.venv: Python libraries, sees ROS's Python too)
#   4. the workspace overlay             (install/setup.bash)
#   5. ROS 2 discovery                   simulation: this computer only (config/
#                                        fastdds_localhost.xml); SURVEY_MODE=real: the three
#                                        machines, through the ground PC's discovery server
#                                        (config/fastdds_network.xml, hardware.yaml network)
#
# What exists is loaded; what does not is listed in SURVEY_ENV_MISSING (./run doctor says how to
# install it). Do not source it with `set -u`: ROS's own setup scripts read unset variables.

SURVEY_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export SURVEY_REPO
SURVEY_ENV_MISSING=""

# 1. ROS 2
_ros="${ROS_SETUP_BASH:-/opt/ros/lyrical/setup.bash}"
if [ -f "$_ros" ]; then
    # shellcheck disable=SC1090
    source "$_ros"
else
    SURVEY_ENV_MISSING+=" ros"
fi

# 2. Gazebo built from source (optional). Libraries of a source-built OGRE-Next or DART, as some
# Ubuntu 26.04 machines needed for it (ROS2-Gazebo-Simulation's setup guide), are found too.
_gz_ws="${GZ_WS:-$HOME/gz_ws}/install/setup.bash"
_gz_source() {
    [ -f "$_gz_ws" ] || return 0
    # shellcheck disable=SC1090
    source "$_gz_ws"
    # The `gz` tool reads every *.yaml on GZ_CONFIG_PATH and runs the NEWEST version of a command
    # (gz-tools2 src/gz.in; of equal versions, the last folder). ROS's vendor sim can be newer
    # than ~/gz_ws's (10.7.0 against 10.5.0 on the first test computer), so the order of the
    # folders does not help. The vendor's gz-sim-main then runs with
    # ~/gz_ws's libraries and stops: "symbol lookup error ... undefined symbol ... gz::transport"
    # (found in the first real runs). So with ~/gz_ws, ROS's vendor Gazebo folders are taken out
    # of GZ_CONFIG_PATH: only ~/gz_ws's commands are seen. ROS sourced again re-adds them, so this
    # runs again after the workspace overlay.
    local share="${_gz_ws%/setup.bash}/share/gz" entry kept=""
    local -a entries
    IFS=: read -r -a entries <<<"${GZ_CONFIG_PATH:-}"
    for entry in "${entries[@]}"; do
        case "$entry" in
            ""|"$share"|*/opt/gz_*_vendor/*) ;;
            *) kept+="${kept:+:}$entry" ;;
        esac
    done
    export GZ_CONFIG_PATH="$share${kept:+:$kept}"
}
_gz_source
for _lib in "$HOME/ogre_next_install/lib" "$HOME/dart_install/lib"; do
    if [ -f "$_gz_ws" ] && [ -d "$_lib" ]; then
        case ":${LD_LIBRARY_PATH:-}:" in
            *":$_lib:"*) ;;
            *) export LD_LIBRARY_PATH="$_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
        esac
    fi
done

# 3. The project's venv (made by ./run setup with --system-site-packages: it sees ROS's Python)
if [ -f "$SURVEY_REPO/.venv/bin/activate" ]; then
    # shellcheck disable=SC1091
    VIRTUAL_ENV_DISABLE_PROMPT=1 source "$SURVEY_REPO/.venv/bin/activate"
else
    SURVEY_ENV_MISSING+=" venv"
fi

# 4. The workspace overlay. It re-sources ROS, which would put ROS's vendor `gz` in front of a
# source-built one again: load ~/gz_ws once more after it (found in ROS2-Gazebo-Simulation).
_overlay="${SURVEY_OVERLAY_SETUP:-$SURVEY_REPO/install/setup.bash}"   # the tests give their own
if [ -f "$_overlay" ]; then
    # shellcheck disable=SC1090
    source "$_overlay"
    _gz_source
else
    SURVEY_ENV_MISSING+=" workspace"
fi

# 5. ROS 2 discovery. Every part gets exactly this, whatever the user's shell had.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp           # the XML files are Fast DDS files
export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT  # ROS leaves discovery to Fast DDS
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS             # older switches that would fight the XML
if [ "${SURVEY_MODE:-sim}" = real ]; then
    # The real machines (docs/DEPLOYMENT.md): UDP over the Wi-Fi, discovery through the ground
    # PC's discovery server, the mission's domain. From hardware.yaml's network section.
    export FASTDDS_DEFAULT_PROFILES_FILE="$SURVEY_REPO/config/fastdds_network.xml"
    if _net="$(python3 "$SURVEY_REPO/scripts/settings.py" netenv 2>/dev/null)"; then
        eval "$_net"
    else
        SURVEY_ENV_MISSING+=" network"
    fi
    unset _net
else
    # The simulation: this computer only, room for 100 processes, UDP only (the XML says why)
    export FASTDDS_DEFAULT_PROFILES_FILE="$SURVEY_REPO/config/fastdds_localhost.xml"
    unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
    # Gazebo's own transport on this computer only (the simulator, `gz topic`, the bridges)
    export GZ_IP=127.0.0.1
fi

SURVEY_ENV_MISSING="${SURVEY_ENV_MISSING# }"
export SURVEY_ENV_MISSING
unset _ros _gz_ws _lib _overlay
unset -f _gz_source
