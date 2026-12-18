#!/usr/bin/env bash
# Demo 3 with camera following: demo_uwb_house.sh's walk through every room of
# turtlebot4_house, with the robot following the person by camera (YOLO + depth +
# person_tracker) instead of UWB. Same follower and limits: it slows within 6 ft of the
# person, stops 2 ft from them, backs away if they come closer and steps aside when they
# walk at it. When it loses sight of them (round a doorway), it goes to where it last
# saw them and turns to look.
#
#   ./scripts/demo_camera_house.sh                      # TIAGo (head camera)
#   ./scripts/demo_camera_house.sh robot:=turtlebot4    # OAK-D
#
# Sets up YOLO the first time (./scripts/setup_yolo.sh yolo26n.pt). Opens Gazebo.
# Ctrl+C stops everything. Logs: log/demo_camera_house/.
exec "$(dirname "$0")/demo_uwb_house.sh" "$@" follow:=camera
