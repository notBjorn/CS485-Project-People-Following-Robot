#!/usr/bin/env bash
# Detect household objects in the robot's camera with YOLO (needs ./scripts/setup_yolo.sh
# once). Start the sim first, e.g. ./scripts/launch_sim.sh world:=turtlebot4_house
# Works with either robot: it checks which one is running and uses its camera.
# Boxes: /object_detection/detections (vision_msgs/Detection2DArray)
# Picture with the boxes drawn:
#   ros2 run rqt_image_view rqt_image_view /object_detection/annotated_image
# Extra args pass through, e.g.: ./scripts/launch_object_detection.sh confidence:=0.3
source "$(dirname "$0")/env.sh"
if [ ! -x "$YOLO_VENV/bin/python3" ]; then
    echo "No YOLO environment at $YOLO_VENV - run ./scripts/setup_yolo.sh first" >&2
    exit 1
fi
ROBOT=$(detect_robot)
if [ -z "$ROBOT" ]; then
    echo "No robot found - start the simulation first (launch_sim.sh)" >&2
    exit 1
fi
echo "Robot: $ROBOT"
ros2 launch people_follower object_detection.launch.py robot:="$ROBOT" "$@"
