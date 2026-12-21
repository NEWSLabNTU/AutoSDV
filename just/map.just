# Map directory validation and occupancy-grid construction.
#
# Recipes here run from the REPO ROOT; see the note in just/tool.just.
set working-directory := '..'

# `just <module>` runs the module's FIRST recipe, so it has to be harmless.
[private]
default:
    @just --list map

# Check a map directory is usable for a given pose_source (default: cuda_ndt).
# Verifies lanelet2/projector/PCD/grid presence, and -- the point of the
# whole check -- that the occupancy grid's frame matches the lanelet2 map's,
# which catches the "grid built in the wrong frame" failure class.
# Further flags pass through, e.g. --grid-yaml NAME to check a grid variant
# other than occupancy_grid.yaml, or --autoware-setup PATH.
# just --list shows only the LAST comment line, so the description goes here.
# Validate a map directory for a pose_source (default: cuda_ndt)
check MAP_DIR POSE_SOURCE="cuda_ndt" *FLAGS:
    python3 ./scripts/map/check_map.py "{{MAP_DIR}}" --pose-source "{{POSE_SOURCE}}" {{FLAGS}}

# Build MAP_DIR/occupancy_grid.{pgm,yaml} by slicing a height band out of the
# PCD map already in MAP_DIR, record how it was built in autosdv_map.yaml, then
# validate the result for pose_source:=mcl.
#
# The z band is the one judgement you have to make, and it is not forgiving:
# a wrong band yields a valid-looking grid that localizes badly rather than an
# error. Run without FLAGS to see the height distribution, the estimated ground
# level and a suggested band, then re-run with them:
#
#   just map grid-from-pcd data/COSS-map-planning
#   just map grid-from-pcd data/COSS-map-planning --z-min 9.1 --z-max 9.4
#
# Further flags pass straight through: --resolution (default 0.05 m/px), and
# --min-points (points needed in the band before a cell counts as occupied).
# just --list shows only the LAST comment line, so the description goes here.
# Build an occupancy grid by slicing a height band out of the PCD map
grid-from-pcd MAP_DIR *FLAGS:
    #!/usr/bin/env bash
    set -euo pipefail
    PCD="{{MAP_DIR}}/pointcloud_map.pcd"
    if [ ! -f "$PCD" ]; then
        echo "no $PCD -- this recipe slices an existing PCD map." >&2
        echo "For a site with no PCD, build the grid from a recorded drive:" >&2
        echo "  just map grid-from-bag <bag> {{MAP_DIR}}" >&2
        exit 1
    fi
    python3 ./scripts/map/pcd_to_pgm.py "$PCD" "{{MAP_DIR}}/occupancy_grid" \
        --sidecar {{FLAGS}}
    echo
    # Addressed through the module, because `just` here resolves against the
    # root justfile (the cwd), where `check` does not exist.
    just map check "{{MAP_DIR}}" mcl

# Build MAP_DIR/occupancy_grid.{pgm,yaml} by accumulating 2-D scans from a
# recorded drive (BAG) at their ground-truth poses, for a site with no PCD map.
# Records provenance in autosdv_map.yaml, then validates for pose_source:=mcl.
#
# The band here is relative to the scan plane rather than to site ground level,
# so its defaults (-0.15..0.15 m) are meaningful; override them, and
# --resolution (default 0.1) / --min-hits (default 3), by passing them through.
# just --list shows only the LAST comment line, so the description goes here.
# Build an occupancy grid by accumulating 2-D scans from a recorded drive
grid-from-bag BAG MAP_DIR *FLAGS:
    #!/usr/bin/env bash
    set -euo pipefail
    python3 ./scripts/2dlidar/scan_accumulate_grid.py "{{BAG}}" \
        "{{MAP_DIR}}/occupancy_grid" --sidecar {{FLAGS}}
    echo
    just map check "{{MAP_DIR}}" mcl

# ---- building a map: record, GLIM, downsample, lanelet2, replay ---------------
#
#   just map stack car_b                         sensors + dry-run actuator, no map
#   just map record --vehicle-id car_b           the mapping bag, checked on Ctrl-C
#   just map glim BAG                            GLIM headless -> BAG_glim/raw_map.pcd
#   just map downsample BAG_glim/raw_map.pcd MAP_DIR --voxel 0.1
#   just map check-lanelet MAP_DIR               loop, direction, speed limits
#   just sim rc map:=MAP_DIR planning_profile:=rc    drive the loop in the RC simulator
#   just map replay car_b MAP_DIR BAG            the bag against the map, then the report
#
# On the car, the indoor stack (archived lab3/run.sh's settings):
#   just launch "vehicle_id:=car_b map_path:=MAP_DIR localization_preset:=indoor pose_source:=ndt use_ntrip:=false"

map_web_addr := env_var_or_default('MAP_WEB_ADDR', '0.0.0.0:8081')

#   just map stack car_b
# The car's sensors-only mapping stack (no map, no localization; actuator dry run)
[positional-arguments]
stack VEHICLE_ID *ARGS:
    #!/usr/bin/env bash
    vid=$1; shift
    preset="src/param/autoware_individual_params/individual_params/config/$vid/autosdv.preset.yaml"
    [ -f "$preset" ] || { echo "usage: just map stack VEHICLE_ID [KEY:=VALUE ...]: no $preset" >&2; exit 2; }
    # The ZED never gets a DISPLAY (camera_display.sh says why)
    source scripts/camera_display.sh
    camera_display
    cmd=(play_launch launch --web-addr '{{ map_web_addr }}' autosdv_launch mapping.launch.xml
         "vehicle_id:=$vid" "$@")
    printf '\033[2m%s\033[0m\n' "${cmd[*]}"
    source scripts/env.sh
    exec "${cmd[@]}"

#   just map record --vehicle-id car_b                       a mapping bag in rosbags/
#   just map record --vehicle-id car_b --kind run --map MAP_DIR
# Record a mapping (or run) bag beside the running stack, topics from config/record/
[positional-arguments]
record *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_map_tools record "$@"

#   just map check-bag rosbags/map_20261221_101500
# Can GLIM use this mapping bag? PASS/FAIL per requirement
[positional-arguments]
check-bag BAG *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_map_tools check_bag "$@"

#   just map glim BAG                  writes BAG_glim/raw_map.pcd and glim_report.yaml
#   just map glim BAG -o DIR --cpu
# Build the raw point cloud map of a bag with GLIM (headless, the bag's own TF)
[positional-arguments]
glim BAG *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_map_tools glim "$@"

#   just map downsample RAW_CLOUD MAP_DIR --voxel 0.1 [--max-mb 50]
# Downsample a raw cloud (.pcd, or GLIM's exported .ply) into MAP_DIR/pointcloud_map.pcd
[positional-arguments]
downsample CLOUD MAP_DIR *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_map_tools downsample "$@"

#   just map check-lanelet MAP_DIR
#   just map check-lanelet MAP_DIR --direction cw --start-boundary 0.4,0.6
# Check the lanelet2 loop: closed, speed limits; direction and start boundary on request
[positional-arguments]
check-lanelet MAP_DIR *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_map_tools check_lanelet "$@"

#   just map lanelet-speed MAP_DIR                  list each lanelet's limit
#   just map lanelet-speed MAP_DIR --corners 4 --straights 8
# List or set the per-lanelet speed limits (restart the stack to load them)
[positional-arguments]
lanelet-speed MAP_DIR *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_map_tools lanelet_speed "$@"

#   just map replay car_b MAP_DIR BAG                    pose_source:=ndt, pose seeded at the map origin
#   SEED_POSE="1.0 -0.5 3.14" just map replay car_b MAP_DIR BAG pose_source:=cuda_ndt
#   DRY_RUN=1 just map replay car_b MAP_DIR BAG          print the commands only
# Replay a bag on the logging simulator with the indoor localization preset, then report
[positional-arguments]
replay VEHICLE_ID MAP_DIR BAG *ARGS:
    ./scripts/map/replay.sh "$@"
