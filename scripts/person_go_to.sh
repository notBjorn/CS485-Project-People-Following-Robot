#!/usr/bin/env bash
# Tell the person (running ./scripts/launch_person.sh) what to do next:
#   ./scripts/person_go_to.sh kitchen             walk there and stand (stops any routine)
#   ./scripts/person_go_to.sh --routine morning   start a routine
#   ./scripts/person_go_to.sh --routine stop      stand still
# Watch what the person does: ros2 topic echo /human_waypoints/status
source "$(dirname "$0")/env.sh"
TOPIC=/human_waypoints/go_to
if [ "$1" = "--routine" ]; then
    TOPIC=/human_waypoints/routine; shift
fi
if [ $# -eq 0 ]; then
    echo "Usage: $0 <place> | --routine <name|stop>   (places: ./scripts/go_to.sh --list)"
    exit 1
fi
DATA=$(python3 -c 'import json, sys; print(json.dumps({"data": " ".join(sys.argv[1:])}))' "$@")
# -w 1: wait until the person's node is listening, or the one message can be lost
timeout 15 ros2 topic pub -w 1 --once "$TOPIC" std_msgs/msg/String "$DATA" > /dev/null \
    && echo "Sent '$*' to $TOPIC" \
    || { echo "The person isn't listening on $TOPIC - is launch_person.sh running?" >&2; exit 1; }
