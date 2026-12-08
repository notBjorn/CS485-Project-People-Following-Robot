#!/usr/bin/env bash
# Demo (errands): the robot follows the person by UWB in turtlebot4_house. The person asks
# it to go to the kitchen, then walks off to the bedroom. The robot pauses following,
# drives to the kitchen with Nav2 on the house map, comes back to the person wherever they
# are now (by UWB) and follows them again.
#   ./scripts/demo_errand.sh                    TIAGo, routine "errand"
#   ./scripts/demo_errand.sh morning            another routine (config/routines_turtlebot4_house.yaml)
#   ./scripts/demo_errand.sh robot:=turtlebot4
#   ./scripts/demo_errand.sh follow:=camera      # follow by camera instead of UWB
#                                          (the same as demo_camera_*.sh)
# While it runs, send errands yourself too: ./scripts/go_to.sh --return pills
# Opens Gazebo (no RViz, to keep the load down). Logs: log/demo_errand/.
ROUTINE=errand
case "$1" in
    ""|*:=*) ;;
    *) ROUTINE="$1"; shift ;;
esac
source "$(dirname "$0")/demo_uwb_common.sh"   # builds, then env, sim helpers, ROBOT

demo_setup demo_errand
# Robot in the living room facing north, 2.2 m from the person (who stands at (0, 1));
# the map's frame is the world's, so the initial pose is the spawn pose
echo "Starting Gazebo with turtlebot4_house, $ROBOT, localization and Nav2 (log: $LOGS/sim.log)..."
start_sim "$LOGS/sim.log" robot:="$ROBOT" world:=turtlebot4_house rviz:=false \
    localization:=true nav2:=true x:=0.0 y:=-1.2 yaw:=1.5708 || exit 1
echo "Waiting for AMCL..."
for _ in $(seq 1 120); do
    timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null | grep -q '^active' && break
    sleep 1
done
"$SCRIPTS/set_initial_pose.sh" 0.0 -1.2 90 || { echo "Couldn't set the initial pose" >&2; exit 1; }

demo_start_follower

echo "Starting the errand runner..."
ros2 run people_follower errand_runner --ros-args -p use_sim_time:=true \
    -p world:=turtlebot4_house "${ERRAND_ARGS[@]}" > "$LOGS/errands.log" 2>&1 &
DEMO_PIDS+=($!)
for _ in $(seq 1 60); do
    ros2 action list 2>/dev/null | grep -q /errand_runner/go_to_place && break
    sleep 1
done

echo "The person starts routine '$ROUTINE'."
"$SCRIPTS/launch_person.sh" "$ROUTINE" > "$LOGS/person.log" 2>&1 &
DEMO_PIDS+=($!)

demo_watch "$LOGS/errands.log" "$LOGS/person.log"
