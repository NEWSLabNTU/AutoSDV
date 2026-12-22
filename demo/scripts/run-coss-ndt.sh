#!/usr/bin/env bash
# Drive the whole COSS NDT replay demo: bring the stack up, seed the initial
# pose, replay the bag, record diagnostics, and leave the stack running so the
# result can be inspected in RViz.
#
# Normally invoked as `just demo run`; runnable directly for debugging.
#
# Environment:
#   LABEL       run label, becomes part of the output directory name
#   RVIZ        true|false (default: true when DISPLAY is set)
#   SCALE       wheel-speed correction, "" disables the scaler (default 0.5)
#   SEED_POSE   true|false, publish the recorded initial pose (default true)
#   KEEP_UP     true|false, leave the stack running at the end (default true)
#   RATE        rosbag playback rate (default 1.0)
#   POSE_SOURCE cuda_ndt (default) or ndt, Autoware's OpenMP CPU matcher
#   NDT_USE_GPU 1 (default) or 0 to run cuda_ndt's own CPU path; exported to
#               the stack, so the matcher picks it up
#   NDT_DEBUG_FILE  where cuda_ndt writes per-iteration JSONL, if it was built
#               with --features debug-output. Unset means no such logging at
#               all, which is the default: the always-on topic diagnostics
#               already carry exe_time, iterations and scores.
#
# Interrupting the demo (Ctrl-C) always tears everything down, KEEP_UP or not.
# The children are deliberately setsid'd so the stack can outlive a *successful*
# run; that also means no signal reaches them by way of the terminal, so this
# script has to kill them itself. Everything it starts is registered in
# CLEANUP_PGIDS as it goes.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO"

LABEL="${LABEL:-coss-ndt}"
RVIZ="${RVIZ:-$([[ -n "${DISPLAY:-}" ]] && echo true || echo false)}"
SCALE="${SCALE-0.5}"
SEED_POSE="${SEED_POSE:-true}"
KEEP_UP="${KEEP_UP:-true}"
RATE="${RATE:-1.0}"
POSE_SOURCE="${POSE_SOURCE:-cuda_ndt}"
export NDT_USE_GPU="${NDT_USE_GPU:-1}"
[[ -n "${NDT_DEBUG_FILE:-}" ]] && export NDT_DEBUG=1 NDT_DEBUG_FILE

BAG="$REPO/data/rosbags/outdoor_20251226_153115"
MAP="$REPO/data/COSS-map-planning"
OUT="$REPO/tmp/demo-runs/${LABEL}_$(date +%Y%m%d_%H%M%S)"
DEMO="$REPO/demo/scripts"

BAG_DURATION=157      # the recording is 157 s: parked 115.7 s, then a 41 s drive
MAP_LOAD_WAIT_MAX=240 # ceiling on the wait for the 4.9 M-point PCD
MAP_SETTLE=25         # fallback settle time for matchers that announce nothing

say() { printf '\033[1;36m[demo]\033[0m %s\n' "$*"; }

# ---- teardown ------------------------------------------------------------
STACK_PGID=""          # the launch, kept alive on a clean finish if KEEP_UP
CLEANUP_PGIDS=()       # helpers, never outlive this script
COMPLETED=false

register() { [[ -n "${1:-}" ]] && CLEANUP_PGIDS+=("$1"); }

pgid_of() { ps -o pgid= -p "$1" 2>/dev/null | tr -d ' '; }

kill_pgid() {
    local pgid="$1" sig="${2:-TERM}"
    [[ -n "$pgid" ]] && kill "-$sig" -- "-$pgid" 2>/dev/null
    return 0
}

stop_helpers() {
    for pgid in "${CLEANUP_PGIDS[@]:-}"; do kill_pgid "$pgid" INT; done
    sleep 2
    for pgid in "${CLEANUP_PGIDS[@]:-}"; do kill_pgid "$pgid" KILL; done
    # The tegrastats sampler is tracked by PID, not PGID: see the note where it
    # is started. Its window must close with this run or the power figures
    # silently average over whatever ran next.
    [[ -n "${TEGRA_PID:-}" ]] && kill "$TEGRA_PID" 2>/dev/null
    command -v tegrastats >/dev/null && { tegrastats --stop >/dev/null 2>&1 || true; }
    return 0
}

# Only what this run started: the stack is its own session (setsid), so its id
# names every process in it, including a child that moved to its own process
# group. Never a pattern match: `pkill -f component_container` also killed other
# users' stacks and other checkouts' runs on a shared host.
stop_stack() {
    [[ -z "$STACK_PGID" ]] && return 0
    kill_pgid "$STACK_PGID" TERM
    for _ in 1 2 3 4 5; do pgrep -s "$STACK_PGID" >/dev/null || break; sleep 1; done
    kill_pgid "$STACK_PGID" KILL
    pkill -KILL -s "$STACK_PGID" 2>/dev/null
    return 0
}

on_interrupt() {
    trap '' INT TERM      # a second Ctrl-C must not cut the teardown short
    echo
    say "interrupted, tearing down"
    stop_helpers
    stop_stack
    say "stopped"
    exit 130
}

on_exit() {
    $COMPLETED && return 0
    stop_helpers
    stop_stack
}

trap on_interrupt INT TERM
trap on_exit EXIT

mkdir -p "$OUT"

# Autoware first, then the workspace. Sourcing ROS and the workspace alone
# leaves RMW_IMPLEMENTATION unset, which means rmw_fastrtps_cpp -- a different
# middleware from the one Autoware's setup.bash selects. Everything then starts
# cleanly and sees nothing: the pose seeder waits 60 s for a /clock that is
# being published on the other middleware, and the recorder writes an empty
# bag. See scripts/env.sh and defect 5 in docs/known-config-defects.md.
source "$REPO/scripts/env.sh"

# ---- a previous demo would fight this one for topics ---------------------
# Stop the stack the last run of this checkout left up (its session id is in
# tmp/demo-runs/PGID, as for `just demo stop`), and nothing else. Another
# logging simulation on this ROS domain is someone else's: name it and go on.
PREV_PGID="$(cat "$REPO/tmp/demo-runs/PGID" 2>/dev/null || true)"
if [[ -n "$PREV_PGID" ]] && pgrep -s "$PREV_PGID" >/dev/null; then
    say "stopping the previous demo stack (session $PREV_PGID)"
    STACK_PGID="$PREV_PGID" stop_stack
fi
others="$(pgrep -af "play_launch.*logging_simulator" 2>/dev/null || true)"
if [[ -n "$others" ]]; then
    say "warning: another logging simulation is running (not stopped; on the same ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} it shares topics):"
    printf '%s\n' "$others" | sed 's/^/[demo]   /'
fi

say "output   $OUT"
say "pose_source=$POSE_SOURCE  use_gpu=$NDT_USE_GPU  rviz=$RVIZ  scale=${SCALE:-off}  seed_pose=$SEED_POSE  rate=$RATE"
cat > "$OUT/config.json" <<JSON
{"pose_source": "$POSE_SOURCE", "ndt_use_gpu": "$NDT_USE_GPU", "scale": "${SCALE:-}",
 "seed_pose": "$SEED_POSE", "rate": "$RATE", "rviz": "$RVIZ",
 "debug_file": "${NDT_DEBUG_FILE:-}"}
JSON
command -v nvidia-smi >/dev/null && \
    nvidia-smi --query-gpu=memory.total,memory.free --format=csv > "$OUT/gpu_before.txt"

# ---- 1. stack ------------------------------------------------------------
# Remember where play_log/latest points *before* launching. play_launch only
# repoints it once it has created this run's directory, some tens of seconds
# in, and until then it still names the previous run -- whose ndt log already
# contains the "NDT target updated with map" marker the gate below waits for.
# Grepping it blind let the gate pass in about a second, so the pose was seeded
# roughly 50 s before NDT existed, NDT was never activated, and the run
# recorded n=0 for every metric while looking like it had succeeded.
PREV_LOG_DIR="$(readlink -f "$REPO/play_log/latest" 2>/dev/null || true)"

# use_gnss:=false because this bag's fix is single point with ~20 m of scatter;
# letting it auto-initialise puts the vehicle somewhere different every run.
setsid bash -c "play_launch launch --web-addr 0.0.0.0:8081 \
    autosdv_launch logging_simulator.launch.yaml \
    pose_source:=$POSE_SOURCE \
    map_path:=$MAP \
    use_gnss:=false \
    rviz:=$RVIZ" > "$OUT/launch.log" 2>&1 &
# A background job of a script is not a group leader, so setsid runs in place:
# $! is the new session's leader, and its pid is the session and group id.
STACK_PGID=$!
sleep 5
if ! kill -0 "$STACK_PGID" 2>/dev/null; then
    say "play_launch did not start; see $OUT/launch.log"
    exit 1
fi
echo "$STACK_PGID" > "$OUT/pgid.txt"
echo "$STACK_PGID" > "$REPO/tmp/demo-runs/PGID"
say "stack pgid=$STACK_PGID  (just demo stop)"

# Readiness comes from the matcher's own log, not from `ros2 node list`: with
# 120+ nodes the daemon's discovery is slow and partial, and it reported 24 of
# them while the stack was perfectly healthy.
#
# Only cuda_ndt announces when it has voxelised the map. Autoware's matcher
# fetches the PCD by service once it receives an initial pose and logs nothing
# at startup, so there is no equivalent condition to wait for and a fixed
# settle time is the honest fallback.

# This run's log directory, not the previous one. Anything read before latest
# moves off PREV_LOG_DIR belongs to an earlier run and must not satisfy a gate.
this_run_log() {
    local d
    d="$(readlink -f "$REPO/play_log/latest" 2>/dev/null || true)"
    [[ -n "$d" && "$d" != "$PREV_LOG_DIR" ]] || return 1
    printf '%s/node/ndt_scan_matcher/err' "$d"
}

if [[ "$POSE_SOURCE" == "cuda_ndt" ]]; then
    say "waiting for NDT to load the map (up to ${MAP_LOAD_WAIT_MAX}s)"
    NDT_LOG=""
    for _ in $(seq 1 "$MAP_LOAD_WAIT_MAX"); do
        if candidate="$(this_run_log)" && [[ -f "$candidate" ]] &&
           grep -q "NDT target updated with map" "$candidate"; then
            NDT_LOG="$candidate"
            break
        fi
        sleep 1
    done
    if [[ -z "$NDT_LOG" ]]; then
        say "NDT never loaded the map; see $REPO/play_log/latest and $OUT/launch.log"
        exit 1
    fi
    grep -m1 "Target grid created" "$NDT_LOG" | sed 's/^/[demo] /'
else
    # Autoware's matcher logs nothing at startup, so there is no marker to wait
    # for and a fixed settle is the honest fallback -- but still wait for
    # play_log/latest to name this run first, so the settle is measured from
    # the stack actually existing and the log copied at the end is ours.
    for _ in $(seq 1 "$MAP_LOAD_WAIT_MAX"); do
        this_run_log >/dev/null && break
        sleep 1
    done
    say "pose_source=$POSE_SOURCE: no map-load marker to wait for, settling ${MAP_SETTLE}s"
    sleep "$MAP_SETTLE"
fi
ros2 node list > "$OUT/nodes.txt" 2>&1 || true   # a snapshot for the record, not a gate
sleep 3

# ---- 2. helpers ----------------------------------------------------------
PLAY_REMAP=()
if [[ -n "$SCALE" ]]; then
    SCALE="$SCALE" setsid python3 "$DEMO/velocity_scaler.py" > "$OUT/scaler.log" 2>&1 &
    register "$!"
    PLAY_REMAP=(--remap /vehicle/status/velocity_status:=/vehicle/status/velocity_status_raw)
    sleep 2
fi

setsid ros2 bag record -o "$OUT/bag" \
    --regex "(/localization/.*|/initialpose.*|/vehicle/status/.*|/diagnostics|/tf|/tf_static)" \
    > "$OUT/record.log" 2>&1 &
REC_PGID=$!
register "$REC_PGID"

# On Tegra, play_launch's per-node gpu_utilization_percent and
# gpu_power_milliwatts come back nan: they are read through NVML, which Jetson
# does not implement. tegrastats is the only source for GPU busy and rail
# power here, and on this platform power is not a footnote -- the point of
# moving NDT to the GPU is to free CPU within a fixed power envelope.
if [[ -e /etc/nv_tegra_release ]] && command -v tegrastats >/dev/null; then
    # Deliberately not setsid: it forks and its parent exits at once, so
    # `pgid_of $!` races and usually comes back empty. The sampler then never
    # got registered for teardown and outlived its own run -- the first run of
    # a matrix kept sampling through every later run, so each log covered a
    # different mixture of configurations and the power means were worthless.
    # Run it as a direct child instead, and stop it by PID and by tegrastats'
    # own --stop, which also clears an instance left over from a killed run.
    tegrastats --stop >/dev/null 2>&1 || true
    tegrastats --interval 1000 > "$OUT/tegrastats.log" 2>&1 &
    TEGRA_PID=$!
fi
sleep 3

if [[ "$SEED_POSE" == "true" ]]; then
    # It waits for /clock and NDT's first input cloud itself, then publishes
    # until the localization is INITIALIZED: no fixed delay to lose a race with.
    setsid python3 "$DEMO/seed_initialpose.py" > "$OUT/seed.log" 2>&1 &
    register "$!"
    say "initial pose will be seeded once NDT has a cloud"
else
    say "no pose seeding: set it yourself with RViz's 2D Pose Estimate"
fi

# ---- 3. replay -----------------------------------------------------------
# Foreground, so Ctrl-C reaches it directly and the traps above do the rest.
say "replaying ${BAG_DURATION}s: parked ~115s, then a 41s drive"
# A deep read-ahead queue: with the default (1000 messages) the player starved
# ("Message queue starved") on a shared, nearly full disk, delayed the drive's
# scans, and NDT lost track mid-drive (track NVTL ~2.0 instead of 2.78). The
# whole recording is 2.8 GB, so queueing all of it is the memory ceiling.
ros2 bag play "$BAG" --clock -r "$RATE" --read-ahead-queue-size 100000 "${PLAY_REMAP[@]}" > "$OUT/play.log" 2>&1

sleep 3
kill_pgid "$REC_PGID" INT       # let rosbag2 close the file cleanly
sleep 6
stop_helpers

command -v nvidia-smi >/dev/null && \
    nvidia-smi --query-gpu=memory.total,memory.free --format=csv > "$OUT/gpu_after.txt"

# play_launch samples per-node cpu/rss/gpu into play_log; keep the matcher's
# alongside the run so a benchmark does not depend on play_log/latest moving on.
for d in "$REPO"/play_log/latest/node/ndt_scan_matcher "$REPO"/play_log/latest/node/*ndt_scan_matcher*; do
    [[ -f "$d/metrics.csv" ]] || continue
    cp "$d/metrics.csv" "$OUT/matcher_metrics.csv"
    cp "$d/err" "$OUT/matcher.log" 2>/dev/null
    break
done

# ---- 4. verdict ----------------------------------------------------------
IMU_ERRS=$(grep -c "Please publish TF" play_log/latest/node/imu_corrector_node/err 2>/dev/null || echo 0)
say "imu_corrector TF errors: $IMU_ERRS  (must be 0)"
say "run: $OUT"

python3 "$REPO/scripts/testing/localization/summarize_ndt_run.py" "$OUT" \
    2>/dev/null | tee "$OUT/summary.txt" | grep -vE "^\[INFO|^\[WARN" || true

# Only now, with a recording on disk, is this run worth pointing LATEST at.
echo "$OUT" > "$REPO/tmp/demo-runs/LATEST"
COMPLETED=true
if [[ "$KEEP_UP" == "true" ]]; then
    say "stack still running (pgid=$STACK_PGID) -- inspect in RViz, then: just demo stop"
else
    stop_stack
    say "stack stopped"
fi
