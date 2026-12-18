# CS485: Exploration of Robotics in Elderly Care, a UWB Person-Following Robot

**Demo video:** [Google Drive](https://drive.google.com/file/d/1aeGl3SmRGy0ULm8bHdfKbTnrqQUOp0Ii/view?resourcekey)

A simulated TIAGo robot (ROS 2 Jazzy, Gazebo Harmonic) that follows an older adult
around a five-room house using ultra-wideband (UWB) ranging: four anchors on the robot,
one tag on the person. It also names the room it is in from camera detections, and runs
errands (drives to a named room or object with Nav2, then returns to the person).
**Research question:** can a lightweight UWB follower keep track of the right person in
a home more reliably than an RGB camera follower (YOLO26n + ByteTrack), especially when
a second person is present? We compare both in simulation on the same 54 m house lap.

## System diagram

![System diagram](docs/system_diagram.png)

The UWB follower (blue) and the RGB baseline (orange, dashed) drive the same follower
node; the baseline's commands also pass through a safety guard. Room context (green) and
errands with Nav2 (purple) run alongside. This is Fig. 1 in the paper.

## Requirements

- Ubuntu 24.04, **ROS 2 Jazzy** (desktop install), **Gazebo Harmonic**
- Extra ROS packages (step 1 below; `build.sh` installs the rest with rosdep):
  `turtlebot4_simulator`, `turtlebot4_desktop`, `teleop_twist_keyboard`,
  `easynav_playground_tiago_worlds` (TIAGo's model), Nav2, slam_toolbox
- For the camera baseline and room context: a Python environment with Ultralytics and
  PyTorch, about 3 GB (step 4)
- Internet for setup (Gazebo Fuel models); a GPU is recommended

TIAGo is the Gazebo Harmonic port from the
[EasyNav playgrounds](https://github.com/EasyNavigation/easynav_playgrounds); PAL's own
TIAGo simulation only supports ROS 2 Humble with Gazebo Classic.

## Build and run

```bash
# 1. ROS packages
sudo apt install ros-jazzy-turtlebot4-simulator ros-jazzy-turtlebot4-desktop \
    ros-jazzy-teleop-twist-keyboard ros-jazzy-easynav-playground-tiago-worlds python3.12-venv

# 2. Code
git clone https://github.com/notBjorn/CS485-Project-People-Following-Robot.git CS485-Project
cd CS485-Project

# 3. Build (runs rosdep install, then colcon build)
./scripts/build.sh
#    or by hand:
#    source /opt/ros/jazzy/setup.bash
#    rosdep install --from-paths src --ignore-src -y
#    colcon build --symlink-install && source install/setup.bash

# 4. YOLO environment (camera baseline and room context only)
./scripts/setup_yolo.sh yolo26n.pt
```

If `build.sh` ends with a warning that TIAGo's model is not installed, build it from
source with `./scripts/fetch_tiago_source.sh`.

**Run the UWB follower.** One command opens Gazebo; the person stands still for a few
seconds while the anchors calibrate, then walks the house lap and the robot follows.
Ctrl+C stops everything.

```bash
./scripts/demo_uwb_house.sh
```

Other demos:

```bash
./scripts/demo_house_errand.sh     # follow, then an errand to the kitchen and back to the person
```

```bash
# RGB camera follower (the baseline), in three terminals:
./scripts/launch_sim.sh world:=turtlebot4_house x:=0 y:=-1.2 yaw:=1.5708
./scripts/launch_camera_follow.sh
./scripts/launch_human_waypoints.sh house
```

Add `robot:=turtlebot4` to any launch or demo to use the TurtleBot 4 instead of TIAGo
(see [docs/robots.md](docs/robots.md)). Every script is listed in
[How-To-Run/Master_Script_List.md](How-To-Run/Master_Script_List.md).

## How to run the evaluation

Results go to `results/`. The summary scripts use the YOLO environment's Python.

| Test (paper section) | Run | Summarise |
|---|---|---|
| RGB baseline (IV-A, Table II, Fig. 2) | `./scripts/rgb_baseline.sh` | `.venv-yolo/bin/python3 scripts/analyze_baseline.py` |
| Team test, UWB vs. RGB (IV-C, Table V, Fig. 4) | `FOLLOW=uwb ./scripts/rgb_baseline.sh` | `.venv-yolo/bin/python3 scripts/analyze_team.py` |
| Room context in Worlds 1-3 (IV-B, Table III, Fig. 3) | `./scripts/room_eval.sh` | `.venv-yolo/bin/python3 scripts/analyze_rooms.py` |
| Real-photo benchmark (IV-B, Table IV) | [command] | [command] |
| Costmap for errands (IV-D, Fig. 5) | [command] | [command] |

`rgb_baseline.sh` and `room_eval.sh` run 10 runs per condition or world; add a number
for a quick pilot, e.g. `./scripts/rgb_baseline.sh 1`.

## Team

| Member | Built | Main files |
|---|---|---|
| Julian Contreras | Integration and testing; UWB localiser and follower tuning, collision avoidance; UWB vs. RGB team test | `src/people_follower/people_follower/uwb_localizer.py`, `uwb_follower.py`; `scripts/rgb_baseline.sh`, `scripts/analyze_team.py` |
| Rishav Sharma | Simulated person, errands with Nav2, SLAM house map, keepout mask and personal-space circle; repository and setup | `human_waypoints.py`, `errand_runner.py`, `person_keepout.py`; `src/people_follower/maps/`; `scripts/build.sh` |
| Madalynn Hein | The three Gazebo worlds; room context evaluation | `src/people_follower/worlds/world1_empty.sdf`, `world2_furnished.sdf`, `world3_kitchen.sdf`; [files] |
| Jefferson Pinargote | Room context node, YOLO26n detection and rule scoring; real-photo benchmark | `room_context_node.py`, `object_detection_node.py`; `notebooks/object_detection/`; [files] |

## More

- [TIAGo and the TurtleBot 4](docs/robots.md)
- [Network and ROS_DOMAIN_ID](docs/network.md)
- [Object detection (YOLO) on its own](docs/object_detection.md)
