# Control system testing.
#
# Recipes here run from the REPO ROOT; see the note in just/tool.just.
set working-directory := '..'

# `just <module>` runs the module's FIRST recipe, so it has to be harmless.
[private]
default:
    @just --list control

# Launch vehicle control test (basic_control.launch.xml); name the car:
#   just control basic vehicle_id:=car_b
[positional-arguments]
basic *ARGS:
    #!/usr/bin/env bash
    source scripts/env.sh && \
    play_launch launch control_test basic_control.launch.xml "$@"

# Open-loop replay onto /control/command/control_cmd: nothing in the stack limits
# it, so the files keep it slow (0.8 m/s straight, 0.6 m/s circle) and end in a
# held stop. Run `just control basic vehicle_id:=...` first; lift the wheels for a
# first try.
# Drive about 10 m straight at 0.8 m/s, then stop (straight_10m.yaml)
straight:
    #!/usr/bin/env bash
    source scripts/env.sh && \
    ros2 run control_test trajectory_player --ros-args -p trajectory_file:=straight_10m.yaml

# Drive about one 15-degree circle at 0.6 m/s, then stop (circle.yaml)
circle:
    #!/usr/bin/env bash
    source scripts/env.sh && \
    ros2 run control_test trajectory_player --ros-args -p trajectory_file:=circle.yaml
