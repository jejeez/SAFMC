#!/bin/bash
# Exploration test flight: sends "start" to the explorer, then stops and LANDS the drone when
# 95 % of the arena is covered, 5 minutes after "start", or on low battery / a dead planner.
# Run after takeoff.sh, with the drone hovering and the command switch HIGH.
#   explore_test.sh            95 % / 5 min / 21.0 V
#   explore_test.sh --check    checks only, sends nothing
#   options: --minutes M  --coverage PERCENT  --min-volt V
# Records every tag the detector reads in rosbag/explore_d<id>_<time>_tags.csv; the whole-flight bag
# is utils/record.sh (own terminal, before takeoff.sh).
# Stop by hand: command switch down (the pilot flies; nothing lands for you), or Ctrl+C here (stops
# exploring, the drone hovers; land.sh when ready).
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
need_master explore_test || exit 1
exec python3 "$U/explore_test.py" --drone-id "$DRONE_ID" --out-dir "$WS/rosbag" "$@"
