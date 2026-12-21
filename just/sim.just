# Simulation: the planning simulator, rosbag replay, and full scenarios.
#
# Recipes here run from the REPO ROOT; see the note in just/tool.just.
set working-directory := '..'

# `just <module>` runs the module's FIRST recipe, so it has to be harmless.
[private]
default:
    @just --list sim

# The planning simulator (autosdv_launch's fork of autoware_launch's): no sensors, no
# localization, no GPU, no rosbag. It runs vehicle_model:=autosdv_vehicle, so the RC car's
# planning files apply (autosdv_vehicle_description/config/planning/). The map defaults to
# COSS Park; name another with map_path:=DIR. To drive a small loop on the RC car's
# vehicle interface and plant use `just sim rc map:=DIR` instead.
# Further KEY:=VALUE arguments go to autosdv_launch's planning_simulator.launch.xml.
#
#   just sim planning
#   just sim planning map_path:=~/maps/indoor
#
# just --list shows only the LAST comment line, so the description goes here.
# Autoware planning simulator (map_path:=DIR, default COSS Park)
[positional-arguments]
planning *ARGS:
    #!/usr/bin/env bash
    map=data/COSS-map-planning
    args=()
    for a in "$@"; do
        case "$a" in
            map_path:=*) v=${a#map_path:=}; [ "${v:0:2}" = "~/" ] && v="$HOME/${v:2}"; map=$v ;;
            *) args+=("$a") ;;
        esac
    done
    [ -f "$map/lanelet2_map.osm" ] || { echo "error: $map has no lanelet2_map.osm" >&2; exit 2; }
    # play_launch supervises rviz2: headless, a crash on startup is a restart loop
    [ -n "${DISPLAY:-}" ] || args+=(rviz:=false)
    cmd=(play_launch launch --web-addr 0.0.0.0:8081
         autosdv_launch planning_simulator.launch.xml
         "map_path:=$(realpath "$map")"
         vehicle_model:=autosdv_vehicle
         sensor_model:=autosdv_sensor_kit "${args[@]}")
    printf '\033[2m%s\033[0m\n' "${cmd[*]}"
    source scripts/env.sh
    exec "${cmd[@]}"

# ARGS is still honoured, because scripts and roadmaps pass it.
# just --list shows only the LAST comment line, so the description goes here.
# Deprecated: use `just coss logging-sim`
logging ARGS="":
    #!/usr/bin/env bash
    echo 'just sim logging -> just coss logging-sim (it replays the COSS drive).'
    # `just launch ARGS="x:=y"` is a spelling this project documented for years
    # and which silently does nothing: in just, ARGS="..." AFTER a recipe name
    # is a positional value, not a variable assignment, so this parameter
    # receives the literal text `ARGS=x:=y` and hands it to play_launch, which
    # cannot use it. The launch then runs with DEFAULT arguments.
    #
    # That is invisible on a machine with an NVIDIA driver -- the default
    # pose_source:=cuda_ndt loads and works -- and fatal on one without, where
    # it panics with no CUDA library to load. Fail loudly instead.
    case "{{ARGS}}" in
        ARGS=*)
            echo "error: write the arguments positionally, without 'ARGS='." >&2
            echo >&2
            echo "    just RECIPE \"pose_source:=ndt launch_perception:=false\"" >&2
            echo >&2
            echo "ARGS= after the recipe name is passed through as a literal" >&2
            echo "launch argument, and the launch silently uses its defaults." >&2
            exit 2
            ;;
    esac
    if [ -z '{{ARGS}}' ]; then
        exec just coss logging-sim
    fi
    source scripts/env.sh
    args=({{ARGS}})
    [ -n "${DISPLAY:-}" ] || args+=(rviz:=false)
    exec play_launch launch --web-addr 0.0.0.0:8081 \
        autosdv_launch logging_simulator.launch.yaml "${args[@]}"

# Requires the COSS recording; get it with `just coss download-rosbag`.
# just --list shows only the LAST comment line, so the description goes here.
# Run the COSS Park scenario: logging sim + rosbag feed + localization recording
coss-park:
    #!/usr/bin/env bash
    source scripts/env.sh && \
    parallel --line-buffer ::: \
        "just coss logging-sim" \
        "sleep 40 && ros2 bag play data/rosbags/outdoor_20251226_153115/ --clock -l -r 1.0" \
        "sleep 45 && ./scripts/rosbag/record_localization.sh"

# The web UI address. Override for a shared host: RC_SIM_WEB_ADDR=127.0.0.1:8092 just sim rc
web_addr := env_var_or_default('RC_SIM_WEB_ADDR', '0.0.0.0:8081')

#   just sim rc                                       the default straight, production coefficients
#   just sim rc track:=tmp/rc_sim/tracks/mine rviz:=false
# In RViz: 2D Goal Pose at the stop line, then Engage (or run scripts/testing/rc_sim/smoke.py).
# Interactive RC simulator: Autoware planning-simulator mode + the real vehicle interface + the plant
[positional-arguments]
rc *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    args=()
    for a in "$@"; do
        v="${a#*:=}"   # no shell expands a ~ after name:=, so do it here: ~, ~/x, ~user/x
        case "$v" in
            "~" | "~/"*) v="$HOME${v#\~}" ;;
            "~"*) u="${v%%/*}"; u="${u#\~}"; h=$(getent passwd "$u" | cut -d: -f6)
                  [ -z "$h" ] || v="$h${v#\~"$u"}" ;;
        esac
        case "$a" in
            track:=*|map:=*) args+=("track_dir:=$(realpath "$v")") ;;
            *) args+=("$a") ;;
        esac
    done
    [ -n "${DISPLAY:-}" ] || args+=(rviz:=false)
    cmd=(play_launch launch --web-addr '{{ web_addr }}' autosdv_rc_sim rc_sim.launch.xml "${args[@]}")
    printf '\033[2m%s\033[0m\n' "${cmd[*]}"
    exec "${cmd[@]}"

# CSV columns t,v from a coast-down at neutral on the flat (e.g. exported from a bag's velocity_status)
# Refit the RC simulator's rolling resistance and drag from a coast-down
[positional-arguments]
fit-coastdown CSV *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_rc_sim rc_sim_fit coastdown "$@"
