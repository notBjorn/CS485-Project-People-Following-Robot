#!/usr/bin/env bash
# Following test for the paper: the camera (RGB) follower (the baseline) or the UWB
# follower (the team test), in turtlebot4_house, scored against Gazebo's true poses.
# FOLLOW=camera (default) or FOLLOW=uwb picks the follower; everything else is the same.
# Two conditions:
#   single      the target walks the house lap (54 m, all five rooms) alone
#   two_person  the same, with a second person (human2) standing in the kitchen at
#               (10.4, 0.2): the middle of the target's kitchen loop
# Each run: start the sim (TIAGo, no RViz, Gazebo's window closed), spawn human2 if
# needed, start the follower, wait until it has the person (camera: the tracker has
# picked them; UWB: the localizer has calibrated its anchors while they stand still),
# then start the walk,
# a ros2 bag of the follower's topics (sim time) and scripts/baseline_scorer.py. The run
# ends 8 s after the target's last waypoint, or after 480 s of sim time.
# Robot start poses rotate through A, B, C (all facing the person at (0, 1)).
#
#   ./scripts/rgb_baseline.sh                       # 10 runs of each condition
#   ./scripts/rgb_baseline.sh 1                     # 1 run of each (a pilot)
#   ./scripts/rgb_baseline.sh 10 two_person         # only one condition
#   FOLLOW=uwb ./scripts/rgb_baseline.sh            # the UWB team test
#
# Output, in results/rgb_baseline/ (camera) or results/uwb_team/ (UWB):
#   summary.csv                      one row per run (baseline_scorer.py's metrics)
#   csv/<condition>_start<S>_run<NN>.csv   10 Hz samples of each run
#   bags/<condition>_start<S>_run<NN>/     the run's ros2 bag
#   logs/<condition>_start<S>_run<NN>/     sim, follower, walk and scorer logs
# Then: .venv-yolo/bin/python3 scripts/analyze_baseline.py
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-47}   # keep these runs apart from any other sim
source "$(dirname "$0")/env.sh"
source "$(dirname "$0")/sim_start.sh"
SCRIPTS="$PROJECT_ROOT/scripts"
RUNS=${1:-10}
CONDITIONS=${2:-"single two_person"}
FOLLOW=${FOLLOW:-camera}
case $FOLLOW in
    camera) OUT="$PROJECT_ROOT/results/rgb_baseline"
            LAUNCH="$SCRIPTS/launch_camera_follow.sh"; READY='Following person'
            SCORER_ARGS=(--target-topic /person/target --cost-process people_follower/person_detector)
            BAG_TOPICS=(/clock /person/target /person/target_odom /person/target_velocity /person/tracks
                        /person/detections_3d /odom /cmd_vel /tf /tf_static) ;;
    uwb)    OUT="$PROJECT_ROOT/results/uwb_team"
            LAUNCH="$SCRIPTS/launch_follow.sh"; READY='Calibrated range offsets'
            SCORER_ARGS=(--target-topic /uwb/person --uncertainty-topic /uwb/person_uncertainty
                         --cost-process people_follower/uwb_localizer)
            BAG_TOPICS=(/clock /uwb/person /uwb/person_odom /uwb/person_velocity /uwb/person_uncertainty
                        /uwb/person_truth /odom /cmd_vel /tf /tf_static) ;;
    *) echo "FOLLOW must be camera or uwb, not '$FOLLOW'" >&2; exit 1 ;;
esac
mkdir -p "$OUT/csv" "$OUT/bags" "$OUT/logs"

# name x y yaw: the person starts at (0, 1); each pose faces them.
STARTS=("A 0.0 -1.2 1.5708" "B -0.6 -1.2 1.3045" "C 0.5 -1.2 1.7942")
KITCHEN_X=10.4; KITCHEN_Y=0.2; KITCHEN_YAW=3.14159   # places_turtlebot4_house.yaml: kitchen

PIDS=()
stop_run() {
    for pid in "${PIDS[@]}"; do kill -INT "$pid" 2>/dev/null; done
    sleep 3
    for pid in "${PIDS[@]}"; do kill -TERM "$pid" 2>/dev/null; done
    PIDS=()
    stop_sim >/dev/null 2>&1
    "$SCRIPTS/kill_sim.sh" >/dev/null 2>&1
    pkill -f 'people_follower/person_detector' 2>/dev/null
    pkill -f 'people_follower/uwb_localizer' 2>/dev/null
    sleep 2
}
trap 'stop_run; exit 130' INT TERM

run_one() {   # condition run_number
    local cond=$1 n=$2 start name x y yaw id logs bag
    start=${STARTS[$(( (n - 1) % ${#STARTS[@]} ))]}
    read -r name x y yaw <<<"$start"
    id=$(printf '%s_start%s_run%02d' "$cond" "$name" "$n")
    logs="$OUT/logs/$id"; bag="$OUT/bags/$id"
    rm -rf "$logs" "$bag"; mkdir -p "$logs"
    echo "=== $id: robot at ($x, $y), yaw $yaw ==="

    if ! start_sim "$logs/sim.log" world:=turtlebot4_house rviz:=false x:=$x y:=$y yaw:=$yaw; then
        echo "$id: the simulation didn't start" | tee -a "$OUT/failed_runs.txt"; stop_run; return 1
    fi
    pkill -f 'gz sim [-]g'   # Gazebo's window: not needed, and it costs GPU time
    if [ "$cond" = two_person ]; then
        "$SCRIPTS/spawn_person.sh" human2 $KITCHEN_X $KITCHEN_Y $KITCHEN_YAW > "$logs/spawn.log" 2>&1 \
            || { echo "$id: spawning human2 failed" | tee -a "$OUT/failed_runs.txt"; stop_run; return 1; }
    fi

    "$LAUNCH" > "$logs/follow.log" 2>&1 &
    PIDS+=($!)
    for _ in $(seq 1 180); do grep -q "$READY" "$logs/follow.log" && break; sleep 1; done
    if ! grep -q "$READY" "$logs/follow.log"; then
        echo "$id: the follower never found the person" | tee -a "$OUT/failed_runs.txt"; stop_run; return 1
    fi

    ros2 bag record --use-sim-time -o "$bag" "${BAG_TOPICS[@]}" > "$logs/bag.log" 2>&1 &
    PIDS+=($!)
    sleep 2
    "$SCRIPTS/launch_human_waypoints.sh" house > "$logs/walk.log" 2>&1 &
    PIDS+=($!)
    local other=""
    [ "$cond" = two_person ] && other=human2
    python3 "$SCRIPTS/baseline_scorer.py" --condition "$cond" --run "$n" --start-name "$name" \
        --other "$other" --walk-log "$logs/walk.log" --follow-log "$logs/follow.log" \
        --csv "$OUT/csv/$id.csv" --summary "$OUT/summary.csv" --bag "bags/$id" "${SCORER_ARGS[@]}" \
        > "$logs/scorer.log" 2>&1
    tail -n +1 "$logs/scorer.log" | grep -E '^(duration_s|losses|wrong_switches|dist_mean_m|success):'
    stop_run
}

for cond in $CONDITIONS; do
    for n in $(seq 1 "$RUNS"); do
        run_one "$cond" "$n"
    done
done
echo "Done. Summary: $OUT/summary.csv"
