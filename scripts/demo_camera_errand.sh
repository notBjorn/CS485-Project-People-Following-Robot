#!/usr/bin/env bash
# The errand demo (demo_errand.sh) with camera following: the robot follows the person by
# camera in turtlebot4_house. The person asks it to go to the kitchen, then walks off to
# the bedroom. The robot drives to the kitchen with Nav2 on the SLAM map, then has to find
# the person without UWB: it goes back to where it left them and looks round, then tries
# each room, nearest first, until the camera finds them; then it drives up to them and
# follows them again.
#
#   ./scripts/demo_camera_errand.sh                 TIAGo, routine "errand"
#   ./scripts/demo_camera_errand.sh morning         another routine
#   ./scripts/demo_camera_errand.sh robot:=turtlebot4
#
# Sets up YOLO the first time. Opens Gazebo. Ctrl+C stops everything.
# Logs: log/demo_errand_camera/.
exec "$(dirname "$0")/demo_errand.sh" "$@" follow:=camera
