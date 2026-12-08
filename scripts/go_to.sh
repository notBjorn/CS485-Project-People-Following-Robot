#!/usr/bin/env bash
# Send the robot on an errand to a named place (needs ./scripts/launch_errands.sh or
# ./scripts/demo_errand.sh running; --return needs the demo, which also runs the UWB
# localizer and follower).
#   ./scripts/go_to.sh kitchen
#   ./scripts/go_to.sh the pill bottle          (names and aliases, any case)
#   ./scripts/go_to.sh --return kitchen         then back to the person, and follow them
#   ./scripts/go_to.sh --return --stay 10 pills stay 10 s at the place first
#   ./scripts/go_to.sh --list                   (every place, its room and aliases)
# Prints Nav2's distance left while driving; Ctrl+C cancels the errand.
source "$(dirname "$0")/env.sh"
PLACES="$(ros2 pkg prefix people_follower)/share/people_follower/config/places_turtlebot4_house.yaml"
RETURN=false; STAY=0
while [ $# -gt 0 ]; do
    case "$1" in
        --list) set -- ; LIST=1; break ;;
        --return) RETURN=true; shift ;;
        --stay) STAY=$2; shift 2 ;;
        *) break ;;
    esac
done
if [ -n "$LIST" ] || [ $# -eq 0 ]; then
    python3 - "$PLACES" <<'PY'
import sys
from people_follower.places import Places
places = Places.from_file(sys.argv[1])
for name in places.names():
    p = places.places[name]
    kind = 'object' if p.is_object else 'room'
    print(f"  {name:13s} {kind:6s} in {p.room:12s} aliases: {', '.join(p.aliases) or '-'}")
PY
    [ -z "$LIST" ] && echo "Usage: $0 [--return] [--stay <s>] <place> | --list"
    exit 0
fi
# JSON is valid YAML, and json.dumps quotes the place safely
GOAL=$(python3 -c 'import json, sys
print(json.dumps({"place": " ".join(sys.argv[3:]), "return_to_person": sys.argv[1] == "true",
                  "stay_s": float(sys.argv[2])}))' "$RETURN" "$STAY" "$@")
ros2 action send_goal --feedback /errand_runner/go_to_place \
    people_follower_interfaces/action/GoToPlace "$GOAL"
