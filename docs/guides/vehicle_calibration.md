# Vehicle Interface Calibration

This guide covers motor and steering PWM calibration for the AutoSDV vehicle.

## Motor PWM Control

| State | PWM Value | Description |
|-------|-----------|-------------|
| Stop | `init_pwm` | Neutral position: 380 on car A, 390 on car B, 385 on car C |
| Forward | > `init_pwm` | The wheels start at `forward_start_pwm`: 385, 395, 400 |
| Reverse | < `init_pwm` | Only after the brake sequence below; starts at `reverse_start_pwm` |
| Brake | `brake_pwm` | Stops the car without arming reverse: 360, 365, 375 |

The values are each car's own, in
`individual_params/config/<vehicle_id>/autosdv_vehicle/actuator.param.yaml`.
Read them there: these are the values of 2026-12-21.

### Brake Sequence for Reverse

When transitioning from forward to reverse:
1. If moving forward, go down to `reverse_arm_pwm` (345 on car A, 355 on car B, 340 on car C) to brake and arm reverse
2. Return to `init_pwm` (stop position)
3. Then decrease below `init_pwm` for reverse motion

## Steering PWM Control

| Position | PWM Value |
|----------|-----------|
| Center | 400 |
| Left limit | 350 |
| Right limit | 450 |

- **Range**: Symmetrical ±50 PWM units from center

**Known Issue**: Steering direction is reversed (left/right inverted)

## Testing Tools

| Tool | Purpose |
|------|---------|
| `motor_pwm_interactive.py --vehicle-id <car>` | Interactive PWM control |
| `stop_motor.py --vehicle-id <car>` | Emergency stop (PWM = the car's neutral: 380 car A, 390 car B, 385 car C) |
| `test_steering_pwm.py --vehicle-id <car>` | Steering calibration |
| `scripts/control/gpio_speed.py` | Non-ROS GPIO speed measurement |
| `scripts/control/gpio_read.py` | GPIO pin state monitor |

## Control System Testing

See `docs/guides/control_testing.md` for comprehensive procedures.

### Quick Start

```bash
make test-control   # PID controller + speedometer + monitor (tmux)
make plot-test      # Launch PlotJuggler for visualization
make controller     # Keyboard manual control (requires RViz "Local" mode)
```

### Debug Topics

- `/autosdv/actuator_node/debug/{control_values,pwm_values,pid_values}`
- `/pid_speed_control_node/debug/{control_values,pwm_values,pid_values}`

### PlotJuggler Workflow

1. Terminal 1: `make test-control`
2. Terminal 2: `make plot-test`
3. In PlotJuggler: Click "Start" to stream topics
4. Use `w/s` keys to change target speed
5. Tune PID: `ros2 launch control_test pid_tuning.launch.xml kp:=10.0 ki:=0.2 kd:=0.5`

### PID Tuning Guidelines

| Symptom | Action |
|---------|--------|
| Slow response | Increase Kp |
| Oscillation | Decrease Kp, increase Kd |
| Steady-state error | Increase Ki |
| Noisy control | Decrease all gains, increase speed filter |
| Derivative noise | Enable differential_on_measurement, increase speed_filter_size |

## Manual vs Autonomous Control

- **Manual control**: Set "Local" mode in RViz, use keyboard controller
- **Autonomous**: Set "Remote" mode in RViz, set pose and goal in RViz

## Field calibration

Numbers the vehicle stack ships as guesses, and how to measure them on the car.
There are four measurements: the steering ratio and lock, a speed step test that
feeds the motor plant fit, braking and reaction, and the reflective-board
detector. The steering recipes are in `just waypoint`; the rest are in
`just calibration`. Bags go to `rosbags/`.

| Measurement | Record | Analyse | The result goes into |
|---|---|---|---|
| Steering ratio and lock | `just waypoint steer-hold` circles | `just waypoint steer-fit` | the car's `actuator.param.yaml`, `vehicle_info.param.yaml` |
| Motor plant | `just calibration record` during `speed-steps` | `just calibration fit-motor` | `MotorPlantParams` in `motor_plant.py` |
| Braking and reaction | `just calibration record` around stops | `just calibration braking-report` | a planner's stopping envelope (`envelope_decel`, `reaction_time`) |
| Detector | a bag with the board held still | `just calibration detector-report` | the `autosdv_vlp16` / `autosdv_robin_w` profiles in `reflector_pose_init` |

Field safety comes first: a spotter with the kill switch, a speed cap, cones, the
actuator watchdog in place, and a clear straight of a few metres (25 m for the
longer schedules).

Two software checks come before the car. On a workstation, every recipe below
works against `just waypoint bench` (the real vehicle stack with a plant model in
place of the car) the same way it does against `just calibration vehicle`. On the
car, `just waypoint preflight` after bring-up says whether the stack is ready to
engage, and which diagnostic blocks it if not.

### Steering ratio and lock (`steer_cal`)

**Why.** `tire_angle_to_steer_ratio` converts a tire angle to servo counts
(`pwm = init_steer + int(average_angle * ratio)`), and nothing on the car measures the
angle: no sensor, and `steering_status` republishes the command
(`known-config-defects.md` section 8). The waypoint launch loads a stand-in of
-143 (`autosdv_waypoint_follower/config/actuator_steering.param.yaml`) and
`vehicle_info.param.yaml` claims 0.349 rad of lock; neither is measured. A U-turn
of radius R needs `atan(0.319 / R)`: **0.282 rad at R 1.1 m**, the default of
`just waypoint make-uturn`. The gate is a radius: the car's measured minimum turning
radius must be at most 0.2 m inside the U-turn's, so **at most 0.9 m** for R 1.1 m.
In angle terms that is a lock of at least 0.340 rad; the claimed 0.349 rad turns the
car on 0.88 m and the -143 stand-in's 0.350 rad on 0.87 m, and both PASS. Measure
per car, once, and again after the servo, linkage or horn is touched.

**Holding a fixed steer PWM.** The offset is the independent variable, so the
tool commands the tire angle that makes the actuator write exactly
`init_steer + offset`, whichever car (vehicle_id) is loaded (it inverts the
actuator's Ackermann averaging):

```bash
just control basic vehicle_id:=car_b   # terminal 1: actuator on the car's PWM, no gate; the spotter is the stop
just waypoint steer-hold -25           # terminal 2: PWM held at init_steer-25 (car B: 375), 0.4 m/s; Ctrl-C stops it
```

`steer-hold` reads `init_steer`, `min_steer`, `max_steer`,
`tire_angle_to_steer_ratio`, `max_steer_angle` and the wheel geometry from the
running `/autosdv/actuator_node` (`--node` to name another), so it always
matches the car (vehicle_id) that drives the servo, and prints them with the PWM it
holds. No actuator within 3 s (`--timeout`) is an error naming the node.
Offsets outside the servo window (`min_steer - init_steer .. max_steer -
init_steer`: car A +-50, car B +-45) or beyond the `max_steer_angle` clamp are
refused with a message, never silently clamped.

**Procedure** (car on the floor, 2 m clear radius around it, spotter with the
transmitter):

1. For each offset in -10, -25, the window edge (car B -45) and the same to the
   left: `steer-hold`, gear DRIVE
   (`just tool controller`, `x`), let it run one full slow circle, and mark the
   path (chalk dot under the rear axle centre every quarter turn, or the track
   of the inner rear tyre).
2. Measure the circle's radius from the marks: **R** for the axle centre, or
   for the inside or outside rear tyre track (pass `--measured inner|outer`).
   Note the direction: **positive radius = left turn** (counter-clockwise from
   above), negative = right.
3. Fit:

```bash
just waypoint steer-fit --vehicle-id car_b -45:+0.9 -25:+1.7 -10:+4.2 10:-4.2 25:-1.7 45:-0.9   # example numbers
```

`steer-fit` is offline: `--vehicle-id` (required) supplies the centre, window
and current ratio from `individual_params/config/<vehicle_id>/autosdv_vehicle/actuator.param.yaml`, and offsets outside that
window are refused (they were clamped while held). It prints the ratio
(counts/rad, with sign), the centre error (counts away from `init_steer` that
mean straight), the fit residual, the true lock (`delta` at the nearer servo
limit: car A +-50 counts, car B +-45) and the smallest radius, and says PASS
when that radius is at most 0.2 m inside the U-turn's (0.9 m for R 1.1 m). It
also prints the share of the lock the U-turn uses, for information. Exit code 0
is PASS, 1 is FAIL, 2 is bad input. A positive ratio
means this servo turns left above `init_steer`, opposite to the shipped sign: that is
part of the value, not an error.

**Where the values go:**

| Value | File | Scope |
|---|---|---|
| `tire_angle_to_steer_ratio` (with sign) | the car's actuator file, `src/param/autoware_individual_params/individual_params/config/<vehicle_id>/autosdv_vehicle/actuator.param.yaml` (the fit's last lines name the file) | per car |
| `max_steer_angle` (the fitted lock, rounded down) | `vehicle_info.param.yaml`; it is what the planner and the path tracker clamp to. Use the smallest of the fleet's cars; the same key may be added to a car's override file for the actuator alone | all cars |

Re-run `steer-hold` once at the window edge with the new ratio loaded (restart
`just control basic` so the actuator reads the edited actuator file): the circle must match the first fit's radius within
10 %. Then drive the R 1.1 m U-turn by hand and check the tracker's
commanded angle stays below `max_steer_angle`, with nothing at the clamp. A car
that fails the gate cannot drive an R 1.1 m U-turn reliably: widen the route
(`just waypoint make-uturn` with a larger radius, if the floor allows), not the
check.

### Speed step test and motor plant fit

**Why.** The speed-loop bench (`speed_bench`) runs a speed controller against
`MotorPlantParams`, and those parameters are provisional guesses.

**Run.** The speed step planner is the only trajectory publisher, so start the
stack without a planner:

```bash
just calibration vehicle car_b      # terminal 1 (Robin-W, ZED IMU)
just calibration record steps1      # terminal 2
just calibration speed-steps        # terminal 3: 0,0.3,0.6,0 m/s, 4 s each (about 2 m)
just waypoint engage                # terminal 4: starts the schedule
```

`record` first saves the running actuator's parameters
(`ros2 param dump /autosdv/actuator_node`: `init_pwm`, `brake_pwm`,
`min_pwm`/`max_pwm`, `vehicle_id`) as `BAG/actuator_params.yaml`, and refuses
to record if the actuator is not up within 30 s (`RECORD_CAL_WAIT`). The fit
reads the car's neutral from that file.

The schedule starts on engage and ends stopped. It also stops early with a
braking ramp after `max_distance` metres (2.5 m by default, so give it about
3 m of clear straight), and disengaging aborts it. The default is sized for a
small floor and still identifies deadband, gain and time constant. With a
longer straight, pass steps, hold time and distance:
`just calibration speed-steps 0,0.5,1.0,0.5,1.5,0 4 25`. A schedule with
**several stops from different speeds** gives the brake more data (see below).

It drives through the normal command path: a trajectory goes to the path
tracker, then `vehicle_cmd_gate`, then the actuator. The operation
mode, MRM and the actuator's watchdog and stop modes all stay live. It does not
publish `control_cmd` directly; that would bypass the gate.

**Fit.**

```bash
just calibration fit-motor rosbags/calibration_steps1 -o tmp/motor_plant.yaml
```

The deadband and the gain are measured from the car's neutral `init_pwm`
(car A 380, car B 390, car C 385), which the fit takes from `BAG/actuator_params.yaml`.
A bag recorded before `record` saved it, or a CSV, needs the car named:
`just calibration fit-motor rosbags/calibration_old --vehicle-id car_b`; without one
the fit refuses. `--prior '{init_pwm: N}'` overrides both. (Fitted from the
wrong neutral, a car B bag puts the offset into the deadband, which
pins at `--deadband-max` -- counts beyond `init_pwm`, default 15 -- and the
gain comes out a third of the truth.)

The fit replays the recorded PWM (`/autosdv/actuator_node/debug/pwm_values`)
through `MotorPlant` and through `HallSpeedSensor`, the model of
`velocity_report`'s 12-marker EMA at 20 Hz. It then compares the simulated
sensor output with `/vehicle/status/velocity_status`. Because the sensor model
is in the loop, its lag and quantisation are not absorbed into the parameters.

The output is a parameter table that gives, per parameter, the range over
which the residual RMSE rises by at most 5 %. That range shows how tightly the
recording pins the parameter down. You also get the residual RMSE, overall and
per regime, and a YAML block.

- `deadband`, `gain` and `time_constant` come out tightly from the step test.
- `brake_decel` is usually marked **weak**. A stop from 1.5 m/s lasts a handful
  of 20 Hz reports, so the hall sensor barely sees it. Cross-check it against
  `a_hinge` from the braking report.
- `coast_time_constant` is **not identified**. The actuator's speed loop never
  leaves the motor in the deadband while the car is moving, so the parameter
  is held at its prior. That is harmless for the bench, which never coasts
  either.

**Where it goes.** Test the YAML first with
`ros2 run autosdv_vehicle_interface speed_bench --plant "$(cat tmp/motor_plant.yaml)"`.
Then write the values into the `MotorPlantParams` defaults in
`src/vehicle/autosdv_vehicle_launch/autosdv_vehicle_interface/autosdv_vehicle_interface/motor_plant.py`,
together with the date, the car and the bag name, and remove the PROVISIONAL
note. Any vendored copy of `motor_plant.py` elsewhere must be updated to match.

### Braking and reaction

**Why.** A planner with a stopping envelope lets the car go no faster than the
speed it can stop from inside the gap to its standoff floor:
`gap = v * reaction_time + v^2 / (2 * envelope_decel)`. Typical shipped values
(0.5 s and 0.6 m/s²) are guesses.

**Record.** Drive at a steady speed, then stop the car, with
`just calibration record` running. Each kind of stop is a trigger:

| Trigger | How to make it | What it measures |
|---|---|---|
| `board_stop` | the person walking a reflective board stops dead | the whole chain of a board-following planner: detector, tracker, headway law, control |
| `board_drop` | that person drops the board or hides it | loss handling, including the tracker's 0.5 s timeout |
| `disengage` | `just waypoint disengage` | Autoware's stop mode on this car |
| `emergency` | MRM, or an emergency command | the emergency path |

Do at least three of each at 0.8 to 1.0 m/s.

The board triggers read the board stack's topics: `--board-topic` (default
`/board_tracking/board`), `--board-state-topic` and `--board-truth-topic` (both off by
default). A bag recorded under other topic names, older bags included, needs those flags
or it shows no board triggers.

**Analyse.**

```bash
just calibration braking-report rosbags/calibration_run1 rosbags/calibration_run2 ...
```

For each stop the report gives the steady speed `v0` and the reaction, which
runs from the trigger to the onset of deceleration (from a hinge fit). It also
gives the deceleration three ways (hinge, mean from 90 % to 20 % of `v0`, and
peak), the stopping distance, and `a_eff`. `a_eff` is the deceleration that
makes the envelope formula reproduce the measured distance with the measured
reaction. Read `reaction` and `a_eff` together, as the envelope does. The hall
sensor's lag can move the hinge onset earlier while flattening its slope, but
the pair always predicts at least the true stopping distance.

The recommendation is conservative by a stated margin:

- `reaction_time` is the worst reaction over every stop plus 0.2 s
  (`--reaction-margin`).
- `envelope_decel` is the worst `a_eff` times 0.75 (`--decel-margin`). It
  counts only commanded stops (drop, disengage, emergency), because after a
  board stop the headway law chooses how hard to brake.

The report also prints the resulting speed cap at a 2 m range and the range
from which `v_max` is allowed.

On the car, a board stop is found from the detections themselves: the board's
position in the odometry frame at each scan's stamp. This needs the LiDAR
clock synced to the host. If it is not, use `--board-time receive`, and the
reaction then reads short by the detector latency.

**Where it goes.** Into the planner's `envelope_decel` and `reaction_time`
parameters, with any speed-cap figures in that file's comments updated.

**Planning simulator, for reference** (2026-10-11, a board-following reference controller):

| Bag | Trigger | v0 | Reaction | a_eff |
|---|---|---|---|---|
| hardstop | board_stop (dead stop) | 0.74 | 0.77 s | 0.52 |
| dropout | board_stop | 0.84 | 0.45 s | 0.68 |
| dropout | board_drop | 0.80 | 0.55 s | 0.58 |
| speed steps | disengage | 1.62 | 0.08 s | 1.40 |

Combined, the recommendation is `reaction_time` 1.00 s and `envelope_decel`
0.40 m/s². That caps the car at 0.58 m/s at a 2 m range, against 0.84 m/s with
the guessed values. Even in simulation the guessed pair is optimistic for an
instant board stop. After a board drop the vehicle reaches only about
0.6 m/s², although the trajectory plans 1.0. Measure the car before relying on
either number.

### Reflective-board detector

**Why.** The intensity threshold in both detector profiles is unmeasured. On a
Robin-W car the `autosdv_robin_w` profile is the one to calibrate; a VLP-16 car
sees a chest-height board only from about 3 m.

**Record.** Park the car. Someone holds the board still, facing the car, at 2, 4,
6 and 8 m (add 1.5 and 10 m if there is room), for about 5 s at each, and
walks between the positions, at chest height (centre about 1.0 m). Record the
LiDAR cloud and the TF with the stack, or at least the LiDAR driver and the TF,
running.

**Analyse.**

```bash
just calibration detector-report rosbags/<board bag> robin-w
```

The report replays every scan through `board_tracking_node`'s detector and its
publish rule, offline, and gives:

- the detection rate per range bin, with the gate that rejected each miss;
- the detection time per scan;
- the board's intensity distribution against the background (everything else
  in the range gate), with a suggested `intensity_threshold` in the middle of
  the gap between the two;
- the detected board-centre height against the profile's gate.

Misses take the range of the nearest detection in time. A position where the
board was never detected shows as `unassigned`.

**Where it goes.** The profiles are in reflector_pose_init, under
`packages/reflective_pose_core/reflective_pose_core/data/autosdv_vlp16.yaml`
and `autosdv_robin_w.yaml`:

- `intensity_threshold`;
- the centre-height gate (`board_centre_height`, `centre_height_tolerance`),
  set from the measured heights;
- `base_link_height_above_ground`, if the measured heights are offset by a
  constant.

Commit the profile change upstream first, then move the submodule pin.

**Synthetic, for reference** (reflective_pose_sim, 20 scans per position):

- **VLP-16, knee height:** detected at every scan from 1.5 to 8 m; missed at
  10 m (`not_vertical`). Centre height 0.57 m (truth 0.55).
- **VLP-16, chest height:** missed at 2 m (`bad_width`); detected at every
  scan from 3 to 8 m.
- **Robin-W, chest height:** detected at every scan from 1.5 to 10 m.

Detection time is about 1 ms per scan on a VLP-16 and 6 ms on a Robin-W, on a
desktop core. The suggested threshold is about 160, in the simulator's gap
between 100 and 220. The simulator's intensity model is invented, so the real
value must come from a bag.
