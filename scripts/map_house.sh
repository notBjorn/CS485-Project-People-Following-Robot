#!/usr/bin/env bash
# Map a house with SLAM by driving TIAGo slowly round every place in its places file
# (map_tour), with no Nav2. Then save the map, score it against the world file, and
# rebuild so localization uses it. Watch the map grow in RViz with --rviz.
#   ./scripts/map_house.sh                          turtlebot4_house -> maps/turtlebot4_house
#   ./scripts/map_house.sh turtlebot4_house test    save as maps/test instead
#   ./scripts/map_house.sh --gui --rviz             keep Gazebo's window; open RViz
#   Other name:=value arguments go to sim.launch.py.
# Takes about 15 minutes. Ctrl+C stops without saving.
#
# Why not auto_map.sh (Nav2 exploring): in the houses, Nav2 under load ran fast recovery
# spins, and SLAM laid rooms down twice at different angles (docs/slam_before_after.png).
# What this script does differently, all of which went into the map that worked:
#   - SLAM only: no Nav2, so no recovery spins and much less load.
#   - Gazebo's window is closed once the sim is up (--gui keeps it), RViz too (--rviz).
#   - The person is moved out of the house and SLAM restarted (/slam_toolbox/reset),
#     so they aren't mapped as furniture.
#   - The robot starts at the world origin facing +x, so the map's frame is the world's
#     and the places files (world coordinates) line up with the map.
#   - map_tour drives slowly, turns in place and visits every place, objects included.
# Afterwards, the house's keepout mask (maps/<world>_keepout, from world_to_map.py
# --keepout) still applies: it holds what the lidar can't see, such as table tops.
source "$(dirname "$0")/env.sh"
source "$(dirname "$0")/sim_start.sh"
GUI=false; RVIZ=false; POSITIONAL=(); LAUNCH_ARGS=()
for a in "$@"; do
    case "$a" in
        --gui) GUI=true ;;
        --rviz) RVIZ=true ;;
        robot:=tiago) ;;
        robot:=*) echo "map_house.sh drives TIAGo; for the TurtleBot 4 use ./scripts/auto_map.sh" >&2
                  exit 1 ;;
        *:=*) LAUNCH_ARGS+=("$a") ;;   # extra launch arguments
        *) POSITIONAL+=("$a") ;;
    esac
done
WORLD=${POSITIONAL[0]:-turtlebot4_house}
NAME=${POSITIONAL[1]:-$WORLD}
PLACES="$PROJECT_ROOT/src/people_follower/config/places_$WORLD.yaml"
[ -f "$PLACES" ] || { echo "No places file for $WORLD ($PLACES): use ./scripts/auto_map.sh" >&2; exit 1; }
LOGS="$PROJECT_ROOT/log/map_house"
mkdir -p "$LOGS"
stop_sim_on_exit

echo "Starting Gazebo with $WORLD and SLAM (log: $LOGS/sim.log)..."
start_sim "$LOGS/sim.log" robot:=tiago world:="$WORLD" slam:=true rviz:="$RVIZ" \
    x:=0.0 y:=0.0 yaw:=0.0 "${LAUNCH_ARGS[@]}" || exit 1
if [ "$GUI" = false ]; then
    # The window is a separate client: closing it leaves the simulation running. The [-]
    # stops pkill matching a command line that merely mentions this pattern.
    pkill -f 'gz sim [-]g' && echo "Closed Gazebo's window to keep the load down (--gui keeps it)"
fi
# Move the person (if the world has one) well outside the house
if gz service -s "/world/$WORLD/set_pose" --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
        --timeout 5000 --req 'name: "human", position: {x: 30, y: 30, z: 0}' 2>/dev/null \
        | grep -q true; then
    echo "Moved the person out of the house while mapping"
fi
for _ in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -q '^/map$' && break; sleep 1; done
# SLAM's first scans were taken before the person moved and would leave them on the map
# as a post: start SLAM again from scans without them (the robot hasn't moved yet)
sleep 2
timeout 20 ros2 service call /slam_toolbox/reset slam_toolbox/srv/Reset \
    '{pause_new_measurements: false}' 2>/dev/null | grep -q 'result=0' \
    && echo "Restarted SLAM without the person" \
    || echo "Couldn't restart SLAM: the map may show the person where they stood" >&2
sleep 2

echo "Driving round every place in $(basename "$PLACES") (log: $LOGS/tour.log)..."
ros2 run people_follower map_tour --ros-args -p use_sim_time:=true -p world:="$WORLD" \
    2>&1 | tee "$LOGS/tour.log" | grep --line-buffered -E 'Tour|Mapped|skipping|No route|WARN'
case ${PIPESTATUS[0]} in
    0) echo "Tour complete." ;;
    2) echo "Tour finished with gaps (see above). Saving the map anyway." ;;
    *) echo "The tour stopped early; map not saved."; exit 1 ;;
esac
echo "Saving the map as '$NAME'..."
"$PROJECT_ROOT/scripts/save_map.sh" "$NAME" || { echo "Map save failed"; exit 1; }
stop_sim
"$PROJECT_ROOT/scripts/score_map.py" "$PROJECT_ROOT/src/people_follower/maps/$NAME.yaml" "$WORLD" --min 0.9 \
    || echo "Check the map before using it (it is saved): see docs/slam_before_after.png for what goes wrong."
"$PROJECT_ROOT/scripts/build.sh"
echo "Saved src/people_follower/maps/$NAME.yaml/.pgm - commit them so the team has the map."
