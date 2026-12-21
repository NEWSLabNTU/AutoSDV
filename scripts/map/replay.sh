#!/usr/bin/env bash
# `just map replay VEHICLE_ID MAP_DIR BAG [KEY:=VALUE ...]`: a recorded drive against a map.
#
# Brings up the logging simulation (no drivers, no vehicle interface, the bag's clock) on
# MAP_DIR with localization_preset:=indoor, pose_source:=ndt (what the car runs indoors)
# and the car's sensor suite, seeds the initial
# pose, plays BAG's sensor inputs (autosdv_map_tools config/record/replay_topics.txt, the
# LiDAR topic swapped for the car's), records the localization output
# (localization_topics.txt) beside BAG, stops the stack and writes the localization
# report (localization_report) into that recording.
#
# KEY:=VALUE arguments go to the launch and win over the settings here (e.g.
# pose_source:=cuda_ndt, localization_preset:=default).
#
# Environment:
#   SEED_POSE  "x y yaw" in the map frame (default "0 0 0": a GLIM map's origin is the
#              car's pose when the mapping bag began); "none" to set it in RViz yourself
#   RATE       playback rate (default 1.0)
#   RVIZ       true|false (default: true when DISPLAY is set)
#   KEEP_UP    true leaves the stack running after the report (default false)
#   DRY_RUN    1 prints the commands and exits without launching anything
#
# Everything started here runs in its own process group and is stopped by PGID.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO"

usage() { echo "usage: just map replay VEHICLE_ID MAP_DIR BAG [KEY:=VALUE ...]" >&2; exit 2; }
[ $# -ge 3 ] || usage
VID=$1; MAP=$2; BAG=$3; shift 3

SEED_POSE="${SEED_POSE:-0 0 0}"
RATE="${RATE:-1.0}"
RVIZ="${RVIZ:-$([[ -n "${DISPLAY:-}" ]] && echo true || echo false)}"
KEEP_UP="${KEEP_UP:-false}"
DRY_RUN="${DRY_RUN:-0}"
MAP_LOAD_WAIT_MAX=240
MAP_SETTLE=25
SEED_DELAY=8

say() { printf '\033[1;36m[replay]\033[0m %s\n' "$*"; }
die() { echo "error: $*" >&2; exit 2; }

# ---- inputs -------------------------------------------------------------------
[ -d "$MAP" ] || die "no map folder $MAP"
MAP=$(realpath "$MAP")
for f in pointcloud_map.pcd lanelet2_map.osm; do
    [ -f "$MAP/$f" ] || die "$MAP has no $f"
done
[ -f "$BAG/metadata.yaml" ] || die "$BAG has no metadata.yaml (not a closed rosbag2 folder)"
BAG=$(realpath "$BAG")

preset="src/param/autoware_individual_params/individual_params/config/$VID/autosdv.preset.yaml"
[ -f "$preset" ] || die "no preset for vehicle_id $VID ($preset)"
suite=$(python3 -c 'import sys, yaml
for item in yaml.safe_load(open(sys.argv[1]))["launch"]:
    a = item.get("arg", {})
    if a.get("name") == "sensor_suite":
        print(a.get("default", ""))' "$preset")
# a sensor_suite:= argument (a bag recorded with another suite) wins over the preset
for a in "$@"; do
    case "$a" in sensor_suite:=*) suite=${a#sensor_suite:=} ;; esac
done
case "$suite" in
    vlp*) lidar=/sensing/lidar/velodyne_points ;;
    robin*) lidar=/sensing/lidar/iv_points ;;
    *) die "sensor_suite '$suite' has no LiDAR this replay is set up for (vlp16, vlp32c, robin)" ;;
esac

RECORD_CFG="$REPO/src/map/autosdv_map_tools/config/record"
# the sensor inputs, with the car's LiDAR, and only those the bag holds
topics=()
while read -r t; do
    [ -n "$t" ] || continue
    [ "$t" = /sensing/lidar/iv_points ] && t=$lidar
    if grep -q "name: $t\$" "$BAG/metadata.yaml"; then
        topics+=("$t")
    else
        say "the bag has no $t; playing without it"
    fi
done < "$RECORD_CFG/replay_topics.txt"
printf '%s\n' "${topics[@]}" | grep -qx "$lidar" || die "$BAG has no $lidar, the LiDAR of $VID"
mapfile -t rec_topics < "$RECORD_CFG/localization_topics.txt"

pose_source=ndt
for a in "$@"; do
    case "$a" in pose_source:=*) pose_source=${a#pose_source:=} ;; esac
done

OUT="${BAG%/}_replay_$(date +%Y%m%d_%H%M%S)"
# the settings here, each dropped when an argument names the same key
defaults=("vehicle_id:=$VID" "map_path:=$MAP" "sensor_suite:=$suite"
          localization_preset:=indoor pose_source:=ndt use_gnss:=false planning_profile:=rc
          "rviz:=$RVIZ")
launch=(play_launch launch --web-addr "${REPLAY_WEB_ADDR:-0.0.0.0:8081}"
        autosdv_launch logging_simulation.launch.yaml)
for d in "${defaults[@]}"; do
    overridden=false
    for a in "$@"; do [ "${a%%:=*}" = "${d%%:=*}" ] && overridden=true; done
    $overridden || launch+=("$d")
done
launch+=("$@")
record=(ros2 bag record -o "$OUT" "${rec_topics[@]}")
play=(ros2 bag play "$BAG" --clock -r "$RATE" --topics "${topics[@]}")
report=(ros2 run autosdv_map_tools localization_report "$OUT" --map "$MAP/pointcloud_map.pcd")

say "vehicle $VID ($suite), map $MAP, bag $BAG"
say "launch:  ${launch[*]}"
say "record:  ${record[*]}"
[ "$SEED_POSE" = none ] && say "seed:    none (2D Pose Estimate in RViz)" || say "seed:    x y yaw = $SEED_POSE"
say "play:    ${play[*]}"
say "report:  ${report[*]}"
if [ "$DRY_RUN" = 1 ]; then
    say "DRY_RUN=1: nothing launched"
    exit 0
fi

# ---- teardown -----------------------------------------------------------------
STACK_PGID=""; REC_PGID=""; SEED_PGID=""
pgid_of() { ps -o pgid= -p "$1" 2>/dev/null | tr -d ' '; }
kill_pgid() { [ -n "${1:-}" ] && kill "-${2:-TERM}" -- "-$1" 2>/dev/null; return 0; }
stop_stack() {
    [ -n "$STACK_PGID" ] || return 0
    kill_pgid "$STACK_PGID" INT; sleep 10
    kill_pgid "$STACK_PGID" TERM; sleep 5
    kill_pgid "$STACK_PGID" KILL
    left=$(ps -o pid= -g "$STACK_PGID" 2>/dev/null | wc -l)
    [ "$left" -eq 0 ] || say "warning: $left processes of group $STACK_PGID survive; check ros2 node list"
    STACK_PGID=""
}
stop_helpers() {
    kill_pgid "$SEED_PGID" TERM
    if [ -n "$REC_PGID" ]; then kill_pgid "$REC_PGID" INT; sleep 5; kill_pgid "$REC_PGID" KILL; REC_PGID=""; fi
}
on_interrupt() { trap '' INT TERM; echo; say "interrupted, tearing down"; stop_helpers; stop_stack; exit 130; }
trap on_interrupt INT TERM
trap 'stop_helpers; [ "$KEEP_UP" = true ] || stop_stack' EXIT

source "$REPO/scripts/env.sh"

# ---- 1. the stack -------------------------------------------------------------
PREV_LOG_DIR="$(readlink -f "$REPO/play_log/latest" 2>/dev/null || true)"
mkdir -p "$REPO/tmp"
LAUNCH_LOG="$REPO/tmp/map-replay-launch.log"
setsid "${launch[@]}" > "$LAUNCH_LOG" 2>&1 &
sleep 3
STACK_PGID=$(pgid_of $!)
[ -n "$STACK_PGID" ] || die "play_launch did not start; see $LAUNCH_LOG"
say "stack pgid $STACK_PGID, log $LAUNCH_LOG"

this_run_log() {
    local d
    d="$(readlink -f "$REPO/play_log/latest" 2>/dev/null || true)"
    [[ -n "$d" && "$d" != "$PREV_LOG_DIR" ]] || return 1
    printf '%s/node/ndt_scan_matcher/err' "$d"
}
ready=false
for _ in $(seq 1 "$MAP_LOAD_WAIT_MAX"); do
    kill -0 -- "-$STACK_PGID" 2>/dev/null || die "the stack exited; see $LAUNCH_LOG"
    if log="$(this_run_log)"; then
        if [ "$pose_source" != cuda_ndt ]; then ready=true; break; fi
        if [ -f "$log" ] && grep -q "NDT target updated with map" "$log"; then ready=true; break; fi
    fi
    sleep 1
done
$ready || die "NDT never loaded the map in ${MAP_LOAD_WAIT_MAX}s; see play_log/latest"
if [ "$pose_source" != cuda_ndt ]; then
    say "pose_source=$pose_source announces no map load: settling ${MAP_SETTLE}s"
    sleep "$MAP_SETTLE"
fi
say "the stack is up"

# ---- 2. record, seed, play ----------------------------------------------------
setsid "${record[@]}" > "$REPO/tmp/map-replay-record.log" 2>&1 &
sleep 1; REC_PGID=$(pgid_of $!)
sleep 2
if [ "$SEED_POSE" != none ]; then
    read -r sx sy syaw <<< "$SEED_POSE"
    setsid bash -c "sleep $SEED_DELAY; exec python3 '$REPO/demo/scripts/seed_initialpose.py' \
        --x $sx --y $sy --yaw $syaw" > "$REPO/tmp/map-replay-seed.log" 2>&1 &
    sleep 1; SEED_PGID=$(pgid_of $!)
fi
say "playing $BAG"
"${play[@]}"
sleep 3
stop_helpers

# ---- 3. the report ------------------------------------------------------------
[ "$KEEP_UP" = true ] || stop_stack
[ -d "$OUT" ] || die "nothing was recorded (see tmp/map-replay-record.log)"
"${report[@]}"
status=$?
[ "$KEEP_UP" = true ] && say "the stack still runs: kill -- -$STACK_PGID"
exit $status
