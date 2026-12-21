# Field calibration of the vehicle's motor and stopping, plus the detector
# report: record a speed-step bag, fit the motor plant, export it, report.
# Arguments after the recipe name go to the tool.
#
# Recipes here run from the REPO ROOT; see the note in just/tool.just.
set working-directory := '..'

# `just <module>` runs the module's FIRST recipe, so it has to be harmless.
[private]
default:
    @just --list coach

# --- Field calibration (docs/guides/lab2-field-calibration.md) ---------------

# With the vehicle stack running, `just coach record-cal` in one terminal, then this recipe.
#   just coach speed-steps                         0,0.3,0.6,0 m/s, 4 s each: about 2 m
#   just coach speed-steps 0,0.5,1.0,0.5,1.5,0 4 25  steps, hold [s], max distance [m]
# The default fits a 2-3 m straight and still identifies deadband, gain and
# time constant (checked with `lab2_fit_motor --synthesize`).
#
# Speed step test: scripted target speeds through the normal command path
speed-steps STEPS="0,0.3,0.6,0" HOLD="4.0" MAX_DISTANCE="2.5":
    #!/usr/bin/env bash
    source scripts/env.sh
    steps="[$(python3 -c "print(', '.join(str(float(x)) for x in '{{ STEPS }}'.split(',') if x.strip()))")]"
    # ROS rejects an integer for a double parameter, so `5` becomes `5.0`
    hold=$(python3 -c "print(float('{{ HOLD }}'))")
    max_distance=$(python3 -c "print(float('{{ MAX_DISTANCE }}'))")
    exec ros2 run autosdv_coach_lab speed_step_planner --ros-args \
        -p "steps:=$steps" -p "hold:=$hold" -p "max_distance:=$max_distance"

# Saves the running actuator's parameters (init_pwm, brake_pwm, min/max_pwm,
# vehicle_id) as BAG/actuator_params.yaml first, which fit-motor measures the
# deadband and gain from; refuses to record when /autosdv/actuator_node is not
# up within RECORD_CAL_WAIT seconds (default 30).
#
# Record what the motor fit and the braking report read, to rosbags/lab2cal_<time>
record-cal NAME="":
    #!/usr/bin/env bash
    set -o pipefail
    source scripts/env.sh
    name='{{ NAME }}'
    out="rosbags/lab2cal_${name:-$(date +%Y%m%d_%H%M%S)}"
    [ ! -e "$out" ] || { echo "$out exists: pick another NAME" >&2; exit 2; }
    mkdir -p rosbags tmp
    # ros2 bag record refuses an existing directory, so the dump waits in
    # tmp/ and moves in once the recorder has created $out.
    params=$(mktemp tmp/actuator_params.XXXXXX.yaml)
    node=/autosdv/actuator_node
    wait_s="${RECORD_CAL_WAIT:-30}"
    deadline=$((SECONDS + wait_s))
    until ros2 param dump "$node" > "$params" 2>/dev/null && grep -q '^ *init_pwm:' "$params"; do
        if [ "$SECONDS" -ge "$deadline" ]; then
            rm -f "$params"
            echo "record-cal: $node is not up after ${wait_s} s: start the vehicle stack" \
                 "(vehicle_id:=car_X) first. Not recording: fit-motor needs" \
                 "its init_pwm." >&2
            exit 1
        fi
        sleep 1
    done
    for k in init_pwm brake_pwm min_pwm max_pwm vehicle_id; do
        grep -q "^ *$k:" "$params" || { echo "record-cal: $node has no $k parameter ($params)" >&2; exit 1; }
    done
    echo "actuator: $(grep -E '^ *(vehicle_id|init_pwm|brake_pwm|min_pwm|max_pwm):' "$params" | tr -s ' ' | tr '\n' ' ')"
    (
        for _ in $(seq 300); do
            if [ -d "$out" ]; then mv "$params" "$out/actuator_params.yaml" && exit 0; fi
            sleep 0.1
        done
        echo "record-cal: $out never appeared; the actuator parameters are left in $params" >&2
    ) &
    topics=(
        /autosdv/actuator_node/debug/pwm_values /autosdv/actuator_node/debug/pid_values
        /autosdv/actuator_node/debug/control_values /autosdv/actuator_node/debug/mode
        /vehicle/status/velocity_status /vehicle/status/steering_status
        /control/command/control_cmd /control/trajectory_follower/control_cmd
        /control/command/emergency_cmd /system/fail_safe/mrm_state
        /api/operation_mode/state /planning/trajectory /planning/coach_pursuit/debug
        /perception/coach/board /perception/coach/state /virtual_coach/truth
        /localization/kinematic_state /localization/acceleration /sensing/imu/imu_data
        /tf /tf_static
    )
    echo "recording to $out"
    exec ros2 bag record -o "$out" "${topics[@]}"

# The neutral the fit measures from is the bag's actuator_params.yaml (record-cal);
# an older bag needs --vehicle-id car_a|car_b|car_c, and --prior '{init_pwm: N}' wins.
#   just coach fit-motor rosbags/lab2cal_steps1 -o tmp/motor_plant.yaml
#   just coach fit-motor rosbags/lab2cal_old --vehicle-id car_b
#
# Fit the motor plant (MotorPlantParams) to a speed-step bag; -o FILE writes the YAML
[positional-arguments]
fit-motor BAG *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_coach_lab lab2_fit_motor "$@"

# Export a speed-step bag as t,pwm,measured_speed -- the CSV the Lab 2 students fit their
# feed-forward from (course repo: ta/cars/car_tool.py install-fit ships it to the handout)
[positional-arguments]
export-speed-csv BAG *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_coach_lab lab2_export_speed_csv "$@"

# Reaction time and deceleration per stop, and the envelope they support
[positional-arguments]
braking-report BAG *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    exec ros2 run autosdv_coach_lab lab2_braking_report "$@"

# Detection rate per range, time per scan, intensity threshold, board height
[positional-arguments]
detector-report BAG LIDAR *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh
    bag="$1" lidar="$2"; shift 2
    exec ros2 run reflective_pose_ros board_tracking_report "$bag" --lidar "$lidar" "$@"
