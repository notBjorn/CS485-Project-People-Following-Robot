#!/usr/bin/env bash
# Demo (house tour + errand): the robot follows the person by UWB through every room of
# turtlebot4_house, then runs an errand and finds the person again.
#   1. The person walks the house lap (config/human_waypoints_house.yaml, as in
#      demo_uwb_house.sh): bedroom, dining room, kitchen, bathroom, back to the living
#      room. The robot follows them through the doors.
#   2. Back in the living room, the person sends the robot to the kitchen and walks off to
#      the bedroom to wait (routine "house_errand", config/routines_turtlebot4_house.yaml).
#   3. The robot pauses following, drives to the kitchen with Nav2 on the SLAM map, then
#      drives back to the person (by UWB) in the bedroom and follows them again.
#
#   ./scripts/demo_house_errand.sh                      # TIAGo
#   ./scripts/demo_house_errand.sh robot:=turtlebot4
#   ./scripts/demo_house_errand.sh follow:=camera      # follow by camera instead of UWB
#                                          (the same as demo_camera_*.sh)
#
# Opens Gazebo (no RViz, to keep the load down). Ctrl+C stops everything.
# Logs: log/demo_house_errand/. Builds the workspace first.
source "$(dirname "$0")/demo_uwb_common.sh"   # builds, then env, sim helpers, ROBOT

demo_setup demo_house_errand
# Robot in the living room facing north, 2.2 m behind the person (who starts at (0, 1));
# the map's frame is the world's, so the initial pose is the spawn pose
# Nav2's bringup can stall: a lost lifecycle reply (a DDS response timeout) leaves its
# lifecycle manager waiting forever, and errands then fail with "Nav2 is not running".
# So wait until Nav2 says it is active, and restart the sim if it doesn't.
nav2_up() {
    echo "Starting Gazebo with turtlebot4_house, $ROBOT, localization and Nav2 (log: $LOGS/sim.log)..."
    start_sim "$LOGS/sim.log" robot:="$ROBOT" world:=turtlebot4_house rviz:=false \
        localization:=true nav2:=true x:=0.0 y:=-1.2 yaw:=1.5708 || exit 1
    echo "Waiting for AMCL..."
    for _ in $(seq 1 120); do
        timeout -k 2 5 ros2 lifecycle get /amcl 2>/dev/null | grep -q '^active' && break
        sleep 1
    done
    "$SCRIPTS/set_initial_pose.sh" 0.0 -1.2 90 || { echo "Couldn't set the initial pose" >&2; exit 1; }
    echo "Waiting for Nav2..."
    for _ in $(seq 1 90); do
        # The message is coloured, so match its two halves rather than the whole line
        grep -aF '[lifecycle_manager_navigation]' "$LOGS/sim.log" \
            | grep -qF 'Managed nodes are active' && return 0
        sleep 1
    done
    return 1
}
for attempt in 1 2 3; do
    nav2_up && break
    if [ "$attempt" -eq 3 ]; then
        echo "Nav2 didn't start after 3 attempts; see $LOGS/sim.log.nav2_stalled" >&2
        exit 1
    fi
    echo "Nav2's startup stalled (attempt $attempt of 3); restarting the simulation." \
         "Its log is kept as $LOGS/sim.log.nav2_stalled" >&2
    cp "$LOGS/sim.log" "$LOGS/sim.log.nav2_stalled"
    stop_sim >/dev/null 2>&1
    "$SCRIPTS/kill_sim.sh" >/dev/null 2>&1
done

demo_start_follower

echo "Starting the errand runner..."
ros2 run people_follower errand_runner --ros-args -p use_sim_time:=true \
    -p world:=turtlebot4_house "${ERRAND_ARGS[@]}" > "$LOGS/errands.log" 2>&1 &
DEMO_PIDS+=($!)
for _ in $(seq 1 60); do
    ros2 action list 2>/dev/null | grep -q /errand_runner/go_to_place && break
    sleep 1
done

# The robot's distance from the person in Gazebo (m), or nothing if Gazebo didn't answer.
robot_person_gap() {
    local robot person
    robot=$(timeout 5 gz model -m "$GZ_ROBOT" -p 2>/dev/null | grep -A1 Pose | tail -1)
    person=$(timeout 5 gz model -m human -p 2>/dev/null | grep -A1 Pose | tail -1)
    [ -n "$robot" ] && [ -n "$person" ] || return
    awk -v a="$robot" -v b="$person" 'BEGIN { gsub(/[][]/, "", a); gsub(/[][]/, "", b);
        split(a, p, " "); split(b, q, " ");
        printf "%.1f", sqrt((p[1] - q[1]) ^ 2 + (p[2] - q[2]) ^ 2) }'
}
GZ_ROBOT=$ROBOT
[ "$ROBOT" = turtlebot4 ] && GZ_ROBOT=turtlebot4

# Phase 1 then phase 2, in the background so demo_watch can print events meanwhile.
# The lap's walker stands still at the end; it is stopped before the routine starts, as
# only one node may drive the person.
(
    echo "[0 s] Phase 1: the person walks through every room; the robot follows."
    "$SCRIPTS/launch_human_waypoints.sh" house > "$LOGS/walk.log" 2>&1 &
    walker=$!
    until grep -q 'Last waypoint reached' "$LOGS/walk.log"; do
        kill -0 "$walker" 2>/dev/null || { echo "The walk stopped early; see $LOGS/walk.log"; exit 1; }
        sleep 1
    done
    echo "[$SECONDS s] Back in the living room; waiting for the robot to catch up."
    # Up to 60 s for the robot to be within 2 m of the person (Gazebo's true positions:
    # this only paces the demo). With the camera it may still be looking for them.
    for _ in $(seq 1 60); do
        gap=$(robot_person_gap)
        [ -n "$gap" ] && awk -v g="$gap" 'BEGIN { exit !(g < 2.0) }' && break
        sleep 1
    done
    echo "[$SECONDS s] Robot ${gap:-?} m from the person."
    sleep 3
    # Its ros2 launch is a child of the script: stop that, and the script exits with it.
    # TERM, not INT: a background job of a non-interactive shell ignores SIGINT.
    # The node can outlive its launch and would keep telling the person to stand still.
    pkill -TERM -P "$walker"; wait "$walker"
    for _ in $(seq 1 10); do
        pgrep -f "human_waypoints_house.yaml" >/dev/null || break
        sleep 1
    done
    pkill -KILL -f "human_waypoints_house.yaml"
    echo "[$SECONDS s] Phase 2: the person sends the robot to the kitchen and goes to the bedroom."
    exec "$SCRIPTS/launch_person.sh" house_errand > "$LOGS/person.log" 2>&1
) &
DEMO_PIDS+=($!)

demo_watch "$LOGS/walk.log" "$LOGS/errands.log" "$LOGS/person.log"
