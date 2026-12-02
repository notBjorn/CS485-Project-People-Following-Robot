#!/usr/bin/env bash
# Demo 3 with the camera: the same walk as demo_uwb_house.sh (the robot follows the
# person by UWB through every room of turtlebot4_house), with YOLO object detection
# running on the robot's camera. A second window shows what the robot sees, with the
# detected objects boxed and labelled. Following still uses only UWB, odometry and the
# LiDAR; the camera doesn't steer the robot.
#
#   ./scripts/demo_uwb_house_camera.sh               # TIAGo (head camera)
#   ./scripts/demo_uwb_house_camera.sh robot:=turtlebot4
#
# Needs the YOLO environment once: ./scripts/setup_yolo.sh
# Opens Gazebo and the camera window. The person stands still for the first few
# seconds while the localizer calibrates the anchors, then starts walking. Runs until
# Ctrl+C, which stops everything. Logs: log/demo_uwb_house_camera/.
# Builds the workspace first (./scripts/build.sh), so there is no separate build step.
source "$(dirname "$0")/demo_uwb_common.sh"
if [ ! -x "$YOLO_VENV/bin/python3" ]; then
    echo "No YOLO environment at $YOLO_VENV - run ./scripts/setup_yolo.sh first" >&2
    exit 1
fi
demo_setup demo_uwb_house_camera
# Robot in the living room, 2.2 m behind the person (who starts at (0, 1) facing north).
demo_start_sim turtlebot4_house 0.0 -1.2 1.5708

echo "Starting object detection on the $ROBOT camera..."
"$SCRIPTS/launch_object_detection.sh" > "$LOGS/detection.log" 2>&1 &
DEMO_PIDS+=($!)
for _ in $(seq 1 60); do grep -q 'object detection started' "$LOGS/detection.log" && break; sleep 1; done
if ! grep -q 'object detection started' "$LOGS/detection.log"; then
    echo "Object detection didn't start; see $LOGS/detection.log" >&2
    exit 1
fi
echo "Opening the camera window (what the robot sees, with detections)..."
ros2 run rqt_image_view rqt_image_view /object_detection/annotated_image \
    > "$LOGS/camera_view.log" 2>&1 &
DEMO_PIDS+=($!)

demo_start_follower

echo "The person starts walking through the five rooms."
"$SCRIPTS/launch_human_waypoints.sh" house > "$LOGS/walk.log" 2>&1 &
DEMO_PIDS+=($!)
demo_watch "$LOGS/walk.log" "$LOGS/detection.log"
