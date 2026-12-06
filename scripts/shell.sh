#!/usr/bin/env bash
# ./run shell: an interactive terminal with ROS 2 and the workspace loaded, exactly as the tabs of
# ./run have them (scripts/env.sh), to look at a running run.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Your ~/.bashrc runs first (your prompt, aliases), then env.sh again: if ~/.bashrc loads another
# ROS or sets other discovery settings, the project's win.
rc="$(mktemp)"
cat > "$rc" <<RC
[ -f "\$HOME/.bashrc" ] && source "\$HOME/.bashrc"
source "$REPO/scripts/env.sh"
[ -n "\$SURVEY_ENV_MISSING" ] && echo "not set up: \$SURVEY_ENV_MISSING (./run doctor)"
echo "ROS 2 + the workspace are loaded. For example:"
echo "  ros2 topic hz /drone/points             the drone's 3D lidar (about 10 Hz)"
echo "  ros2 topic hz /drone/camera/image_raw   its colour camera"
echo "  ros2 topic hz /drone/camera/depth       its depth camera"
echo "  ros2 topic echo --once /drone/mavros/state   MAVROS's link to the drone's PX4"
echo "  ros2 topic echo --once /drone/pilot/state    the drone: waiting, flying, landed ..."
echo "  ros2 topic hz /drone/scan               the lidar slice the map is made of (10 Hz)"
echo "  ros2 service call /drone/land std_srvs/srv/Trigger      land the drone"
echo "  ros2 service call /drone/takeoff std_srvs/srv/Trigger   take off again"
echo "  ros2 topic echo /drone/survey/events     the survey's story (step 3)"
echo "  ros2 topic echo --once /drone/explore/status   explore_lite: exploring or complete"
echo "  ros2 topic hz /drone/survey/camera_pose  survey pictures (one each metre flown)"
echo "  ros2 topic pub --once /drone/explore/resume std_msgs/msg/Bool '{data: false}'  stop exploring"
echo "  ros2 bag info ~/survey_logs/latest/survey/bag   the recording (after the survey)"
cd "$REPO"
rm -f "$rc"
RC
exec bash --rcfile "$rc" -i
