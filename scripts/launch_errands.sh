#!/usr/bin/env bash
# Errands in turtlebot4_house: the sim + AMCL + Nav2 on the house map, then errand_runner,
# which drives the robot to named places (config/places_turtlebot4_house.yaml).
# In another terminal:
#   ./scripts/go_to.sh kitchen            (or pills, glass, remote, bedroom, ...)
#   ./scripts/go_to.sh --list
# Extra args pass through to the sim, e.g. robot:=turtlebot4 (TIAGo is the default), or
# x:= y:= yaw:= (radians) to spawn elsewhere: the initial pose is set to match.
# Ctrl+C stops everything. The map is src/people_follower/maps/turtlebot4_house.yaml,
# made with SLAM by scripts/map_house.sh, plus its keepout mask (turtlebot4_house_keepout).
source "$(dirname "$0")/env.sh"
source "$(dirname "$0")/sim_start.sh"

X=0; Y=0; YAW=0
for arg in "$@"; do
    case "$arg" in
        x:=*) X=${arg#x:=} ;;
        y:=*) Y=${arg#y:=} ;;
        yaw:=*) YAW=${arg#yaw:=} ;;
    esac
done
DEG=$(awk -v r="$YAW" 'BEGIN { printf "%f", r * 180 / 3.14159265 }')

LOG="$PROJECT_ROOT/log/errands_launch.log"
stop_sim_on_exit
echo "Simulation + localization + Nav2 starting in turtlebot4_house (output in $LOG)..."
start_sim "$LOG" world:=turtlebot4_house localization:=true nav2:=true "$@" || exit 1

# The TurtleBot 4 starts docked; TIAGo has no dock
if [ "$(detect_robot)" = turtlebot4 ]; then
    echo "Undocking..."
    timeout 60 ros2 action send_goal /undock irobot_create_msgs/action/Undock "{}" >/dev/null 2>&1 \
        || echo "Undock didn't confirm (already undocked?); continuing"
fi

# Nav2 can't finish starting until AMCL has an initial pose (see launch_nav.sh)
echo "Waiting for AMCL..."
for _ in $(seq 1 120); do
    timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null | grep -q '^active' && break
    sleep 1
done
"$PROJECT_ROOT/scripts/set_initial_pose.sh" "$X" "$Y" "$DEG" \
    || echo "Couldn't set the initial pose - use set_initial_pose.sh or RViz" >&2

echo "Starting errand_runner. Send errands with ./scripts/go_to.sh <place>"
ros2 run people_follower errand_runner --ros-args -p use_sim_time:=true -p world:=turtlebot4_house
