#!/usr/bin/env bash
# Open the turtlebot4_house world: a detailed, furnished house (living room, dining room,
# bedroom, bathroom, and a kitchen east of the dining room; 0.9 m doors, 1.2 m into the
# kitchen) with a few small objects the robot can push, and one person wearing a UWB tag
# in the living room (either robot carries the anchors). Gazebo + robot (TIAGo, or
# robot:=turtlebot4) + RViz. The robot spawns 2.2 m behind the person, as in
# demo_uwb_house.sh. Extra args pass through, e.g. rviz:=false robot:=turtlebot4
# If the small objects jitter, open turtlebot4_house_step_adjust instead: the same world
# with a 1 ms physics step (3 ms here), which costs more CPU:
#   ./scripts/launch_sim.sh world:=turtlebot4_house_step_adjust x:=0.0 y:=-1.2 yaw:=1.5708
exec "$(dirname "$0")/launch_sim.sh" world:=turtlebot4_house x:=0.0 y:=-1.2 yaw:=1.5708 "$@"
