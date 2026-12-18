#!/usr/bin/env bash
# Room context evaluation (paper Sec. III-A): does room_context name the room the robot
# is in? Runs in Worlds 1-3 (worlds/world1_empty, world2_furnished, world3_kitchen) with
# the same robot (TIAGo), camera, spawn pose (world origin, facing +x) and route, and two
# YOLO models side by side on the same frames (room_eval.launch.py): the project's
# household model and COCO-pretrained YOLO26n, each feeding its own room_context.
#
# Each run: start the sim (no RViz, Gazebo's window closed; restarted once if the camera
# sends nothing), start both detectors and room_contexts, wait until both detectors
# publish, then record a ros2 bag (sim time) and drive the route (scripts/route_driver.py)
# while scripts/room_scorer.py samples the true room and both predictions at 2 Hz.
# In World 1 the driver lifts TIAGo over the door thresholds, which its base cannot climb
# (route_driver.py --hop-thresholds; each one is logged as "Threshold hop").
#
#   ./scripts/room_eval.sh                          # 10 runs in each world
#   ./scripts/room_eval.sh 1                        # 1 run in each (a pilot)
#   ./scripts/room_eval.sh 10 "world3_kitchen"      # only some worlds
#
# Output, in results/room_eval/:
#   csv/<world>_run<NN>.csv     2 Hz samples: t, x, y, true_room, household, coco
#   bags/<world>_run<NN>/       the run's ros2 bag
#   logs/<world>_run<NN>/       sim, detection, driver and scorer logs
# Then: .venv-yolo/bin/python3 scripts/analyze_rooms.py
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-47}   # keep these runs apart from any other sim
source "$(dirname "$0")/env.sh"
source "$(dirname "$0")/sim_start.sh"
SCRIPTS="$PROJECT_ROOT/scripts"
RUNS=${1:-10}
WORLDS=${2:-"world1_empty world2_furnished world3_kitchen"}
OUT="$PROJECT_ROOT/results/room_eval"
mkdir -p "$OUT/csv" "$OUT/bags" "$OUT/logs"
BAG_TOPICS=(/clock /room_eval/household/room /room_eval/coco/room
            /room_eval/household/detections /room_eval/coco/detections /odom /cmd_vel /tf /tf_static)

# wait_for_msg <topic> <seconds>: 0 once a message arrives. ros2 topic echo exits at once
# while the topic doesn't exist yet (a detector still loading YOLO), so keep retrying.
wait_for_msg() {
    local end=$((SECONDS + $2))
    while [ $SECONDS -lt $end ]; do
        timeout 15 ros2 topic echo --once --no-arr "$1" > /dev/null 2>&1 && return 0
        sleep 2
    done
    return 1
}

PIDS=()
stop_run() {
    for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null; done
    sleep 3
    for pid in "${PIDS[@]}"; do kill -TERM "$pid" 2>/dev/null; done
    PIDS=()
    stop_sim >/dev/null 2>&1
    "$SCRIPTS/kill_sim.sh" >/dev/null 2>&1
    pkill -f 'people_follower/object_detection' 2>/dev/null
    pkill -f 'people_follower/room_context' 2>/dev/null
    sleep 2
}
trap 'stop_run; exit 130' INT TERM

run_one() {   # world run_number
    local world=$1 n=$2 id logs bag route=house
    [ "$world" = world3_kitchen ] && route=kitchen
    id=$(printf '%s_run%02d' "$world" "$n")
    logs="$OUT/logs/$id"; bag="$OUT/bags/$id"
    rm -rf "$logs" "$bag"; mkdir -p "$logs"
    echo "=== $id (route: $route) ==="
    local attempt camera_ok=0
    for attempt in 1 2; do
        if ! start_sim "$logs/sim.log" world:="$world" rviz:=false x:=0.0 y:=0.0 yaw:=0.0; then
            echo "$id: the simulation didn't start" | tee -a "$OUT/failed_runs.txt"; stop_run; return 1
        fi
        pkill -f 'gz sim [-]g'   # Gazebo's window: not needed, and it costs GPU time
        # The camera has to be publishing before the detectors start.
        if wait_for_msg /head_front_camera/rgb/image_raw 90; then
            camera_ok=1; break
        fi
        echo "$id: no camera images (attempt $attempt), restarting the simulation" | tee -a "$logs/camera.log"
        stop_run
    done
    if [ $camera_ok = 0 ]; then
        echo "$id: the camera never published" | tee -a "$OUT/failed_runs.txt"; stop_run; return 1
    fi

    ros2 launch people_follower room_eval.launch.py > "$logs/detection.log" 2>&1 &
    PIDS+=($!)
    for tag in household coco; do
        if ! wait_for_msg /room_eval/$tag/detections 240; then
            echo "$id: the $tag detector never published" | tee -a "$OUT/failed_runs.txt"; stop_run; return 1
        fi
    done

    ros2 bag record --use-sim-time -o "$bag" "${BAG_TOPICS[@]}" > "$logs/bag.log" 2>&1 &
    PIDS+=($!)
    sleep 2
    local hop=""
    [ "$world" = world1_empty ] && hop=--hop-thresholds   # TIAGo can't climb World 1's thresholds
    python3 "$SCRIPTS/route_driver.py" --world "$world" --route "$route" $hop > "$logs/driver.log" 2>&1 &
    PIDS+=($!)
    python3 "$SCRIPTS/room_scorer.py" --world "$world" --driver-log "$logs/driver.log" \
        --csv "$OUT/csv/$id.csv" > "$logs/scorer.log" 2>&1
    cat "$logs/scorer.log"
    grep -q 'Route finished' "$logs/driver.log" || { echo "$id: $(grep -h 'Route' "$logs/driver.log" | tail -1)" | tee -a "$OUT/failed_runs.txt"; }
    stop_run
}

for world in $WORLDS; do
    for n in $(seq 1 "$RUNS"); do
        run_one "$world" "$n"
    done
done
echo "Done. Samples: $OUT/csv/"
