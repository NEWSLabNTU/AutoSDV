# The three-camera tracker (rig_localization's rigloc_localizer) on the car.
# Guide: docs/guides/rig-compare.md.
#
# Recipes here run from the REPO ROOT; see the note in just/tool.just.
set working-directory := '..'

# The web UI address: RIG_WEB_ADDR=127.0.0.1:8091 just rig compare ...
rig_web_addr := env_var_or_default('RIG_WEB_ADDR', '0.0.0.0:8081')

# `just <module>` runs the module's FIRST recipe, so it has to be harmless.
[private]
default:
    @just --list rig

#   just rig compare car_c ~/maps/corridor ~/rig.param.yaml
#   just rig compare car_c ~/maps/corridor ~/rig.param.yaml images_hz:=0 out_dir:=$PWD/tmp/run1
# RIG_PARAMS is the car's rigloc_localizer parameter file (cameras, mounting, resolution); further
# arguments go to rig_compare.launch.xml. Nothing drives the car: use the transmitter.
# The camera tracker's path beside NDT's, live, in RViz
[positional-arguments]
compare VEHICLE_ID MAP_DIR RIG_PARAMS *ARGS:
    #!/usr/bin/env bash
    case "$1$2$3" in *:=*) echo "usage: just rig compare VEHICLE_ID MAP_DIR RIG_PARAMS [KEY:=VALUE ...]" >&2; exit 2 ;; esac
    vid=$1; map=$(realpath -- "$2"); params=$(realpath -- "$3"); shift 3
    [ -f "$map/pointcloud_map.pcd" ] || { echo "error: no $map/pointcloud_map.pcd" >&2; exit 2; }
    [ -f "$params" ] || { echo "error: no parameter file $params" >&2; exit 2; }
    # The cameras never get a DISPLAY (camera_display.sh says why); RViz gets it back.
    source scripts/camera_display.sh
    camera_display
    rviz=false; [ -n "$VIEWER_DISPLAY" ] && rviz=true
    source scripts/env.sh
    ros2 pkg prefix rigloc_localizer >/dev/null 2>&1 && [ -x "$(ros2 pkg prefix rigloc_localizer)/lib/rigloc_localizer/rigloc_localizer_node" ] || {
        echo "error: the tracker is not built (docs/guides/rig-compare.md, Build)" >&2; exit 2; }
    cmd=(play_launch launch --web-addr '{{ rig_web_addr }}' autosdv_launch rig_compare.launch.xml
         "vehicle_id:=$vid" "map_path:=$map" "rig_params:=$params" "rviz:=$rviz" "viewer_display:=$VIEWER_DISPLAY" "$@")
    printf '\033[2m%s\033[0m\n' "${cmd[*]}"
    exec "${cmd[@]}"
