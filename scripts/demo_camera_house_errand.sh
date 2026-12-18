#!/usr/bin/env bash
# The house tour + errand demo (demo_house_errand.sh) with camera following: the robot
# follows the person by camera through every room of turtlebot4_house and back to the
# living room. There the person sends it to the kitchen and walks off to the bedroom to
# wait. Without UWB the robot has to search for them: back where it left them first,
# then room by room, turning to look at each, until the camera finds them.
#
#   ./scripts/demo_camera_house_errand.sh
#   ./scripts/demo_camera_house_errand.sh robot:=turtlebot4
#
# Sets up YOLO the first time. Opens Gazebo. Ctrl+C stops everything.
# Logs: log/demo_house_errand_camera/.
exec "$(dirname "$0")/demo_house_errand.sh" "$@" follow:=camera
