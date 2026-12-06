#!/bin/sh
# The drone's PX4 start script, given to px4 with -s (scripts/sim.sh). It runs PX4's own rcS, then
# sets one parameter PX4's rcS cannot be told to set. Copied from ROS2-Gazebo-Simulation
# (src/px4_sim_bringup/scripts/px4_rcS_drone_no_gcs_failsafe.sh), where every line was needed.
#
# NAV_DLL_ACT 0: the x500 airframe (4001_gz_x500) sets NAV_DLL_ACT 2 with `param set-default`, which
# makes "no ground-station link" block arming in every mode. There is no ground station here, and
# MAVROS announces itself as an onboard computer, never as a ground station, so that link never
# exists. PX4_PARAM_NAV_DLL_ACT=0 cannot fix it: PX4's rcS applies PX4_PARAM_* BEFORE the airframe
# file (rcS lines 129 and 233 in v1.17.0), and 0 is the compiled default, so the airframe's
# set-default 2 wins. Setting it after rcS does.
#
# Sourced, not run in a sub-shell: rcS defines `param` as a shell alias, which only exists in the
# shell that defined it. PX4 runs this file with its own shell, which passes arguments to `.`.
# The rover's airframe never sets NAV_DLL_ACT, so it starts with PX4's plain rcS.
# shellcheck disable=SC2240
# shellcheck disable=SC1091  # PX4's own start script, in the PX4 build folder
. etc/init.d-posix/rcS "$1"
param set NAV_DLL_ACT 0
