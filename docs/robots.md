# TIAGo and the TurtleBot 4

Both robots carry UWB anchors 1-4 and look the same to the rest of the project:
drive on `/cmd_vel` (TwistStamped), odometry on `/odom`, laser on `/scan`. On TIAGo,
`tiago_base_relay` connects those to its `mobile_base_controller`. The differences:

| | TIAGo | TurtleBot 4 |
|---|---|---|
| Camera | `/head_front_camera/rgb/image_raw` | `/oakd/rgb/preview/image_raw` |
| UWB anchors | base, 0.30 m apart (`urdf/tiago_uwb.urdf.xacro`) | top plate, 0.17 m apart |
| Follow distance (`launch_follow.sh`) | 0.88 m centre to person: edge stops 2 ft (0.61 m) away; slows within 6 ft | 0.79 m: same 2 ft / 6 ft |
| Top following speed (`max_linear`) | 1.0 m/s (the base's limit) | 0.3 m/s |
| Dock | none: nothing to undock | starts docked; scripts undock it |
| SLAM / Nav2 config | stock Jazzy + `config/tiago/*_overrides.yaml` | TurtleBot 4's own |

`launch_follow.sh`, `auto_map.sh`, `make_map.sh` and `nav_automation_node` check which
robot is running. See `../How-To-Run/Master_Script_List.md` for every script.
