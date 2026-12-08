#!/usr/bin/env bash
# Walk the person in turtlebot4_house between named places (human_waypoints, places mode):
#   ./scripts/launch_person.sh             stand still; send places with person_go_to.sh
#   ./scripts/launch_person.sh morning     run a routine (config/routines_turtlebot4_house.yaml:
#                                          tour, morning, day, errand)
# Routes go through the doorways and keep 0.45 m from walls and furniture
# (config/places_turtlebot4_house.yaml). Extra args pass through, e.g. seed:=3 to repeat
# a shuffled routine. Start the house first (launch_errands.sh, or launch_sim.sh
# world:=turtlebot4_house). Don't also run launch_human_waypoints.sh or
# launch_human_teleop.sh: they all drive the person.
source "$(dirname "$0")/env.sh"
ROUTINE=""
case "$1" in
    ""|*:=*) ;;
    *) ROUTINE="$1"; shift ;;
esac
CONFIG="$(ros2 pkg prefix people_follower)/share/people_follower/config"
# Gazebo's VelocityControl keeps the last command, and the bridge stops together
# with the node, so on exit tell Gazebo directly to stop the person.
trap 'gz topic -t /model/human/cmd_vel -m gz.msgs.Twist -p "linear: {x: 0}" 2>/dev/null' EXIT
# Pass routine:= only with a name: ros2 launch rejects an empty "routine:=", and the
# launch file's default (empty) already means stand still and wait
ROUTINE_ARG=()
[ -n "$ROUTINE" ] && ROUTINE_ARG=(routine:="$ROUTINE")
ros2 launch people_follower human_waypoints.launch.py \
    places_file:="$CONFIG/places_turtlebot4_house.yaml" \
    routines_file:="$CONFIG/routines_turtlebot4_house.yaml" \
    "${ROUTINE_ARG[@]}" "$@"
