# The waypoint follower (autosdv_waypoint_follower): a route as /planning/trajectory,
# a path tracker (pure pursuit by default) and ArUco localization, on the car or on
# the vehicle bench. The launch files are autosdv_launch's waypoint_follow.launch.xml
# (the car) and waypoint_follow_bench.launch.xml (the bench).
#
#   just waypoint stack car_b                 on the car: hall_demo, pure pursuit
#   just waypoint bench                       the same stack on this PC, a plant for the car
#   just waypoint preflight                   second terminal: ready to engage?
#   just waypoint engage                      the car starts the route
#
# A route is a directory holding route.yaml, path.csv and the marker map generated
# from them; route:=NAME picks one under autosdv_waypoint_follower/config/routes,
# route_dir:=DIR any other. make-uturn and make-straight generate one.
#
# Recipes here run from the REPO ROOT; see the note in just/tool.just.
set working-directory := '..'

# The web UI address. Override for a shared host:
#   WAYPOINT_WEB_ADDR=127.0.0.1:8091 just waypoint bench
web_addr := env_var_or_default('WAYPOINT_WEB_ADDR', '0.0.0.0:8081')

hall_demo := 'src/planning/autosdv_waypoint_follower/config/routes/hall_demo'

# `just <module>` runs the module's FIRST recipe, so it has to be harmless.
[private]
default:
    @just --list waypoint

#   just waypoint stack car_b                                hall_demo, pure pursuit
#   just waypoint stack car_a sensor_suite:=vlp16_zed        any preset value overridden
#   just waypoint stack car_b route_dir:=$PWD/routes/uturn rviz:=false   any waypoint_follow.launch.xml argument
#   just waypoint stack car_b tracker_class:=my_pkg.my_tracker:MyTracker
# VEHICLE_ID picks individual_params/config/<id>/ (calibration, actuator PWM, preset);
# vehicle_model:= runs another model. The ZED gets no DISPLAY (scripts/camera_display.sh);
# RViz opens on it when it answers (rviz:= to force).
# On the car: the waypoint stack (ArUco localization, route, path tracker) on VEHICLE_ID
[positional-arguments]
stack VEHICLE_ID *ARGS:
    #!/usr/bin/env bash
    vid=$1; shift
    case "$vid" in *:=*|-*) echo "usage: just waypoint stack VEHICLE_ID [KEY:=VALUE ...] (car_a, car_b, car_c)" >&2; exit 2 ;; esac
    for a in "$@"; do
        case "$a" in vehicle_id:=*) echo "error: the vehicle_id is the first argument, not $a" >&2; exit 2 ;; esac
    done
    # The ZED never gets a DISPLAY (camera_display.sh says why); viewers get it back.
    source scripts/camera_display.sh
    camera_display
    rviz=false; [ -n "$VIEWER_DISPLAY" ] && rviz=true
    cmd=(play_launch launch --web-addr '{{ web_addr }}' autosdv_launch waypoint_follow.launch.xml
         "vehicle_id:=$vid" "rviz:=$rviz" "viewer_display:=$VIEWER_DISPLAY" "$@")
    printf '\033[2m%s\033[0m\n' "${cmd[*]}"
    source scripts/env.sh
    exec "${cmd[@]}"

#   just waypoint bench                                  hall_demo, vehicle_id sim (the nominal car)
#   just waypoint bench vehicle_id:=car_b camera:=mock   car B's PWM; boards rendered into the real localizer
#   just waypoint bench dropout:=0.4 gyro_bias_error_z:=0.01
# The vehicle interface (actuator as a dry run), the EKF, the tracker and the MRM path all
# run; the ZED, the AR-tag localizer, velocity_report and the PCA9685 are replaced
# (vehicle_bench_plant, virtual_marker_localizer). Nothing drives a motor.
# Vehicle bench: the real waypoint stack on this PC, a plant model for the car
[positional-arguments]
bench *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    cmd=(play_launch launch --web-addr '{{ web_addr }}'
         autosdv_launch waypoint_follow_bench.launch.xml "$@")
    printf '\033[2m%s\033[0m\n' "${cmd[*]}"
    exec "${cmd[@]}"

# Before engaging: nodes, rates, marker fixes, start box, TF, availability, MRM, mode, graph
[positional-arguments]
preflight *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec python3 scripts/testing/drive/waypoint_preflight.py "$@"

#   just waypoint health                     beside the stack, in a second terminal; Ctrl-C ends it
#   just waypoint health --duration 120      two minutes
#   just waypoint health --kernel            also one kernel_cpu_report.sh snapshot at the end
# Writes rosbags/health/<date>_<time>/summary.txt + summary.json (and gpu.csv, tegrastats.log on the car).
# Stack health: topic rates and gaps, CPU per core, memory, GPU, temperatures, throttling; OK/WARN/FAIL
[positional-arguments]
health *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec python3 scripts/testing/drive/health.py "$@"

# Engage autonomous mode (the car starts the route)
engage:
    #!/usr/bin/env bash
    source scripts/env.sh
    ros2 service call /api/operation_mode/change_to_autonomous \
        autoware_adapi_v1_msgs/srv/ChangeOperationMode {}

# Leave autonomous mode (the car stops under Autoware's stop mode)
disengage:
    #!/usr/bin/env bash
    source scripts/env.sh
    ros2 service call /api/operation_mode/change_to_stop \
        autoware_adapi_v1_msgs/srv/ChangeOperationMode {}

# Start a new run from where the car is (resets laps), without relaunching
restart-run:
    #!/usr/bin/env bash
    source scripts/env.sh
    ros2 service call /planning/waypoint_path_publisher/restart std_srvs/srv/Trigger {}

# Re-seed the EKF at the start box (car put back in the box)
reinit:
    #!/usr/bin/env bash
    source scripts/env.sh
    ros2 service call /localization/pose_twist_fusion_filter/start_pose_init/reinit \
        std_srvs/srv/Trigger {}

#   just waypoint camera-check                      the shipped hall_demo route directory
#   just waypoint camera-check surveys/latest 30    any route or survey directory, 30 s
# Car in the start box, stack up, not engaged: fix quality and per-marker survey check
camera-check ROUTE_DIR=hall_demo SECONDS="20":
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_aruco_localization aruco_camera_check '{{ ROUTE_DIR }}' --duration '{{ SECONDS }}'

#   just waypoint loc-check                         surveys/latest, vehicle_id sim (nothing drives)
#   just waypoint loc-check routes/my_hall vehicle_id:=car_b rviz:=false
# `just aruco-map check` on a route directory: its path is drawn beside the trail.
# Nothing here can drive the car (the actuator is a dry run).
# Localization check: car in the start box, drive the route BY HAND, watch RViz
[positional-arguments]
loc-check *ARGS:
    #!/usr/bin/env bash
    exec scripts/aruco_map/aruco_map.sh check "$@"

#   just waypoint route-map                       every route under autosdv_waypoint_follower/config/routes
#   just waypoint route-map routes/my_hall
# Regenerate a route's lanelet2_map.osm and ar_tag.param.yaml from its route.yaml; prints marker coverage
[positional-arguments]
route-map *DIRS:
    #!/usr/bin/env bash
    source scripts/env.sh
    [ $# -gt 0 ] || set -- src/planning/autosdv_waypoint_follower/config/routes/*/
    exec ros2 run autosdv_waypoint_follower make_route_map "$@"

#   just waypoint make-uturn 1.1                     summary, the board table, a diff against routes/uturn
#   just waypoint make-uturn 2.0 --leg 8 --write     a new radius and legs: path, boards, map, header
#   just waypoint make-uturn 1.1 --out routes/hall_uturn --write
# The boards come from a coverage search; a layout that misses a goal is not written.
# Generate a U-turn route from its radius and leg length into a route dir (dry run without --write)
[positional-arguments]
make-uturn RADIUS *ARGS:
    #!/usr/bin/env bash
    shift
    source scripts/env.sh
    exec ros2 run autosdv_waypoint_follower make_uturn_route --radius '{{ RADIUS }}' "$@"

#   just waypoint make-straight 3                    summary with the marker coverage, a diff
#   just waypoint make-straight 3 --write            routes/straight_3m, on routes/uturn's field
#   just waypoint make-straight 2.5 --speed 0.6 --name straight_slow --field routes/hall_uturn --write
# A straight driving +x along a U-turn route's first leg, on its start box and boards.
# Generate a straight test route on a U-turn route's field into a route dir (dry run without --write)
[positional-arguments]
make-straight LENGTH *ARGS:
    #!/usr/bin/env bash
    shift
    source scripts/env.sh
    exec ros2 run autosdv_waypoint_follower make_straight_route '{{ LENGTH }}' "$@"

# --- Steering calibration: hold a servo offset, fit the ratio from the circles ----
#   just control basic vehicle_id:=car_b     terminal 1: actuator on this car's PWM; no gate, spotter stops
#   just waypoint steer-hold -25             terminal 2: steer PWM held at init_steer-25, 0.4 m/s
#   (drive a full circle, measure its radius, Ctrl-C, repeat for +-10 +-25 and the window edge)
#   just waypoint steer-fit --vehicle-id car_b -45:+0.9 -25:+1.7 -10:+4.2 10:-4.2 25:-1.7 45:-0.9
# Radius: positive = left turn. steer-hold reads init_steer, min/max_steer and the ratio from
# the running /autosdv/actuator_node, and refuses offsets the servo window would clamp.

# Hold the steering servo at the running actuator's init_steer + OFFSET (Ctrl-C stops)
[positional-arguments]
steer-hold OFFSET *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_waypoint_follower steer_cal hold "$@"

# Fit tire_angle_to_steer_ratio and the steering lock: --vehicle-id car_X OFFSET:RADIUS ...
[positional-arguments]
steer-fit *PAIRS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_waypoint_follower steer_cal fit "$@"
