#!/usr/bin/env bash
# Follow the person with the camera (YOLO + depth + tracker + the follower uwb_follower
# uses, with the same limits: slow within 6 ft, stop 2 ft away, back away, step aside).
# Needs the YOLO environment and model once: ./scripts/setup_yolo.sh yolo26n.pt
# Start the sim first:
#   ./scripts/launch_sim.sh world:=turtlebot4_house x:=0 y:=-1.2 yaw:=1.5708
#   ./scripts/launch_camera_follow.sh                  # TIAGo, or a TurtleBot 4 (undocks it)
#   ./scripts/launch_human_waypoints.sh house          # third terminal: the person walks
# The TurtleBot 4 starts docked: start it facing away from the dock (yaw:=3.14159) so it
# doesn't drive over it when it turns round to look for the person.
# Extra args pass through, e.g.: ./scripts/launch_camera_follow.sh safety_guard:=false
source "$(dirname "$0")/env.sh"
if [ ! -x "$YOLO_VENV/bin/python3" ]; then
    echo "No YOLO environment at $YOLO_VENV - run ./scripts/setup_yolo.sh yolo26n.pt first" >&2
    exit 1
fi
if [ ! -f "$PROJECT_ROOT/models/yolo26n.pt" ]; then
    echo "No person model at $PROJECT_ROOT/models/yolo26n.pt - run ./scripts/setup_yolo.sh yolo26n.pt" >&2
    exit 1
fi
ROBOT=$(detect_robot)
if [ -z "$ROBOT" ]; then
    echo "No robot found - start the simulation first (launch_sim.sh)" >&2
    exit 1
fi
echo "Robot: $ROBOT"
if [ "$ROBOT" = turtlebot4 ]; then
    echo "Undocking..."
    timeout 60 ros2 action send_goal /undock irobot_create_msgs/action/Undock "{}" >/dev/null 2>&1 \
        || echo "Undock didn't confirm (already undocked?); continuing"
fi
# Stop the robot on exit even if the follower didn't get to send its last command.
trap 'ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped "{}" >/dev/null 2>&1' EXIT
ros2 launch people_follower camera_follow.launch.py robot:="$ROBOT" "$@"
