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

#   just rig compare                                      # this machine's rig.local.env
#   just rig compare map_path:=$HOME/maps/hall images_hz:=0    # with something else for this run
#   just rig compare car_c ~/maps/corridor ~/rig.param.yaml    # all three by hand
# rig.local.env in the repo root (git-ignored; rig.local.env.example) holds this machine's vehicle_id,
# map_path and rig_params (the car's rigloc_localizer parameter file: cameras, mounting, resolution),
# and runs_dir: each run's tracker logs go to a new dated folder in it (out_dir:=DIR: there; out_dir:= : none).
# A car id may be a default here because this launch has no actuator: nothing in it drives the car, use
# the transmitter. Further arguments go to rig_compare.launch.xml.
# The camera tracker's path beside NDT's, live, in RViz
[positional-arguments]
compare *ARGS:
    #!/usr/bin/env bash
    usage() { echo "error: $1" >&2; echo "usage: just rig compare [VEHICLE_ID MAP_DIR RIG_PARAMS] [NAME:=VALUE ...]; defaults: rig.local.env (see rig.local.env.example)" >&2; exit 2; }
    vehicle_id= map_path= rig_params= runs_dir=
    [ -f rig.local.env ] && source ./rig.local.env
    if [ $# -gt 0 ] && [[ $1 != *:=* ]]; then
        { [ $# -ge 3 ] && [[ $2$3 != *:=* ]]; } || usage "without a name, give all three: VEHICLE_ID MAP_DIR RIG_PARAMS"
        vehicle_id=$1 map_path=$2 rig_params=$3; shift 3
    fi
    out_dir=${runs_dir:+$runs_dir/$(date +%Y-%m-%d_%H-%M-%S)}
    rest=()
    for a in "$@"; do case "$a" in
        vehicle_id:=*) vehicle_id=${a#*:=} ;;
        map_path:=*) map_path=${a#*:=} ;;
        rig_params:=*) rig_params=${a#*:=} ;;
        out_dir:=*) out_dir=${a#*:=} ;;
        *:=*) rest+=("$a") ;;
        *) usage "not NAME:=VALUE: $a" ;;
    esac; done
    for n in vehicle_id map_path rig_params; do [ -n "${!n}" ] || usage "no $n"; done
    vid=$vehicle_id; map=$(realpath -m -- "${map_path/#\~\//$HOME/}"); params=$(realpath -m -- "${rig_params/#\~\//$HOME/}")
    [ -f "$map/pointcloud_map.pcd" ] || { echo "error: no $map/pointcloud_map.pcd" >&2; exit 2; }
    [ -f "$params" ] || { echo "error: no parameter file $params" >&2; exit 2; }
    if [ -n "$out_dir" ]; then
        out_dir=$(realpath -m -- "${out_dir/#\~\//$HOME/}"); rest+=("out_dir:=$out_dir")
        echo "the tracker's logs: $out_dir"
    else
        echo "the tracker's logs are not saved (no runs_dir in rig.local.env, no out_dir:=)"
    fi
    # The cameras never get a DISPLAY (camera_display.sh says why); RViz gets it back.
    source scripts/camera_display.sh
    camera_display
    rviz=false; [ -n "$VIEWER_DISPLAY" ] && rviz=true
    source scripts/env.sh
    ros2 pkg prefix rigloc_localizer >/dev/null 2>&1 && [ -x "$(ros2 pkg prefix rigloc_localizer)/lib/rigloc_localizer/rigloc_localizer_node" ] || {
        echo "error: the tracker is not built (docs/guides/rig-compare.md, Build)" >&2; exit 2; }
    cmd=(play_launch launch --web-addr '{{ rig_web_addr }}' autosdv_launch rig_compare.launch.xml
         "vehicle_id:=$vid" "map_path:=$map" "rig_params:=$params" "rviz:=$rviz" "viewer_display:=$VIEWER_DISPLAY" "${rest[@]}")
    printf '\033[2m%s\033[0m\n' "${cmd[*]}"
    exec "${cmd[@]}"
