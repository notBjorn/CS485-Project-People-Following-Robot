# Object detection (YOLO)

`object_detection` runs a YOLO26n model fine-tuned on household objects
(`src/people_follower/models/homeobjects_pilot_best.pt`) on the robot's camera. Set
it up once (a Python environment with Ultralytics and PyTorch, about 3 GB):

```bash
sudo apt install python3.12-venv
./scripts/setup_yolo.sh
./scripts/build.sh
```

Then, with the sim running:

```bash
./scripts/launch_object_detection.sh               # picks TIAGo's or the TurtleBot 4's camera
ros2 run rqt_image_view rqt_image_view /object_detection/annotated_image
```

Boxes go to `/object_detection/detections` (vision_msgs/Detection2DArray). Extra
args pass through, e.g. `confidence:=0.3`.
