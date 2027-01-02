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
# and runs_dir: each run is recorded into a new dated folder in it (out_dir:=DIR: there; out_dir:= : nothing is saved).
# That is about 2.5 GB a minute. record:=false saves only the logs and both paths, without the cameras' video and
# the raw lidar, which `just rig replay` needs.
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
    rest=() record=true
    for a in "$@"; do case "$a" in
        record:=true|record:=false) record=${a#*:=}; rest+=("$a") ;;
        record:=*) usage "record is true or false: $a" ;;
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
        [ ! -e "$out_dir/lidar" ] || { echo "error: $out_dir holds a run already" >&2; exit 2; }
        # what a replay needs to know of this run
        mkdir -p "$out_dir/config" && cp -- "$params" "$out_dir/config/rig.param.yaml" || exit 2
        printf '%s=%q\n' vehicle_id "$vid" map_path "$map" autosdv "$(git describe --always --dirty)" \
            rig_localization "$(git -C src/localization/external/rig_localization describe --always --dirty)" > "$out_dir/config/run.env"
        echo "this run is saved in: $out_dir"
        if [ "$record" = false ]; then echo "without video and raw lidar: just rig replay can't use this run"
        else df -BG --output=avail "$out_dir" | awk 'NR==2 {m = ($1 - 10) / 2.5; if (m < 0) m = 0
            printf "with video and lidar: room for about %d minutes, then the recording ends by itself (10 GB stay free)\n", m}'; fi
    else
        [[ " ${rest[*]} " != *" record:=true "* ]] || { echo "error: record:=true needs a folder (runs_dir in rig.local.env, or out_dir:=)" >&2; exit 2; }
        echo "this run is not saved (no runs_dir in rig.local.env, no out_dir:=)"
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

#   just rig replay                                     # the newest recorded run in runs_dir
#   just rig replay RUN_DIR rig_params:=my.param.yaml   # the tracker with other settings
#   just rig replay together:=true                      # tracker and NDT at once, with the cameras' pictures, as in the car
#   just rig replay RUN_DIR tracker:=live cuda_ndt_param_file:=FILE   # only NDT again
# First the camera tracker runs on the recorded video (as it is built now), then NDT runs on the recorded lidar,
# live in RViz beside the tracker's new path. The results go to RUN_DIR/replays/DATE: paths.png, summary.json.
# together:=true runs the tracker beside NDT instead, at the drive's speed: no wait, but a busy computer can drop images.
# tracker:=live takes the poses of the drive, tracker:=DIR those of an earlier replay: no video is read.
# Defaults: the map, the car and the camera file of the recording. rate:=2 plays faster, rviz:=false without a window.
# A run recorded with `just rig compare` again, through the code as it is now
[positional-arguments]
replay *ARGS:
    #!/usr/bin/env bash
    runs_dir= run= tracker= rviz= together=false rest=()
    [ -f rig.local.env ] && source ./rig.local.env
    if [ $# -gt 0 ] && [[ $1 != *:=* ]]; then run=$1; shift; fi
    [ -n "$run" ] || { run=$(ls -d "$runs_dir"/*/cameras 2>/dev/null | xargs -rd '\n' ls -dt | head -1); run=${run%/cameras}; }
    [ -n "$run" ] || { echo "error: no run with video in runs_dir; usage: just rig replay [RUN_DIR] [NAME:=VALUE ...]" >&2; exit 2; }
    run=$(realpath -m -- "${run/#\~\//$HOME/}")
    [ -f "$run/config/run.env" ] && [ -d "$run/lidar" ] || { echo "error: $run is not a run of just rig compare" >&2; exit 2; }
    source "$run/config/run.env"
    params=$run/config/rig.param.yaml
    for a in "$@"; do case "$a" in
        vehicle_id:=*) vehicle_id=${a#*:=} ;;
        map_path:=*) map_path=${a#*:=} ;;
        rig_params:=*) params=${a#*:=} ;;
        tracker:=*) tracker=${a#*:=} ;;
        rviz:=*) rviz=${a#*:=} ;;
        together:=true|together:=false) together=${a#*:=} ;;
        together:=*) echo "error: together is true or false: $a" >&2; exit 2 ;;
        *:=*) rest+=("$a") ;;
        *) echo "error: not NAME:=VALUE: $a" >&2; exit 2 ;;
    esac; done
    map=$(realpath -m -- "${map_path/#\~\//$HOME/}"); params=$(realpath -m -- "${params/#\~\//$HOME/}")
    [ -f "$map/pointcloud_map.pcd" ] || { echo "error: no $map/pointcloud_map.pcd" >&2; exit 2; }
    [ -f "$params" ] || { echo "error: no parameter file $params" >&2; exit 2; }
    [ $together = false ] || [ -z "$tracker" ] || { echo "error: together:=true runs the tracker: not with tracker:=" >&2; exit 2; }
    out=$run/replays/$(date +%Y-%m-%d_%H-%M-%S)
    source scripts/camera_display.sh
    camera_display
    [ -n "$rviz" ] || { rviz=false; [ -n "$VIEWER_DISPLAY" ] && rviz=true; }
    source scripts/env.sh
    [ -f "$run/lidar/metadata.yaml" ] || { echo "the bag was cut off: making its index"; ros2 bag reindex -s mcap "$run/lidar" || exit 1; }
    mkdir -p "$out"
    case "$tracker" in
        live) csv= ;;
        "") [ -d "$run/cameras" ] || { echo "error: no video in $run (record:=false?); tracker:=live replays NDT alone, if the lidar is there" >&2; exit 2; }
          if [ $together = true ]; then
            csv=; python3 src/localization/external/rig_localization/scripts/rig_replay.py "$run" "$out/wheel.csv" --wheel-only || exit 1
          else
            echo "the camera tracker on the recorded video (about as long as the drive) ..."
            python3 src/localization/external/rig_localization/scripts/rig_replay.py "$run" "$out/tracker" --svo2 "$run/cameras" --params "$params" > "$out/tracker.log" 2>&1 \
                || { tail -n 15 "$out/tracker.log" >&2; echo "error: the tracker's replay failed: $out/tracker.log" >&2; exit 1; }
            csv=$out/tracker/estimates.csv
          fi ;;
        *) csv=$(realpath -m -- "${tracker/#\~\//$HOME/}"); [ -f "$csv/tracker/estimates.csv" ] && csv=$csv/tracker; csv=$csv/estimates.csv
           [ -f "$csv" ] || { echo "error: no $csv" >&2; exit 2; } ;;
    esac
    echo "the results: $out"
    cmd=(play_launch launch --web-addr '{{ rig_web_addr }}' autosdv_launch rig_compare.launch.xml
         "vehicle_id:=$vehicle_id" "map_path:=$map" "replay:=$run" "rig_params:=$params" "together:=$together" "tracker_csv:=$csv" "out_dir:=$out"
         "rviz:=$rviz" "viewer_display:=$VIEWER_DISPLAY" "${rest[@]}")
    printf '\033[2m%s\033[0m\n' "${cmd[*]}"
    # play_launch keeps the nodes' output in play_log: show the result here when it is there
    ( while kill -0 $$ 2>/dev/null; do [ -f "$out/summary.txt" ] && { cat "$out/summary.txt"; break; }; sleep 1; done ) &
    exec "${cmd[@]}"
