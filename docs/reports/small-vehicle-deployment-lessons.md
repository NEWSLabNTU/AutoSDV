# Lessons from running a small-vehicle fleet on Autoware 1.5.0

AutoSDV ran three 1/10-scale cars (car A: VLP-16 + ZED; cars B and C: Robin-W +
ZED; AGX Orin, JetPack 6.2) on Autoware 1.5.0 for a semester-long deployment,
September to December 2026, with many operators sharing the cars. This report keeps what
that taught us about the platform, by component. Every item names its evidence
(a commit on `develop`, a report, or an entry in
[`docs/known-config-defects.md`](../known-config-defects.md), cited as "defect §N")
and its status as of 2026-12-21:

- **fixed**: the repository now does the right thing by default;
- **workaround**: it works, but by a setting or procedure, not by removing the cause;
- **open**: known, not resolved.

Two patterns recur through all sections and are worth stating once:

1. **Autoware's defaults assume a full-size car outdoors.** Distances (resampling
   intervals, stop margins, NDT's required range), heights (obstacle crop) and
   timing assumptions are sized for a full-size car on a street. On a 0.32 m
   wheelbase in a corridor several of them do not degrade gracefully: they stop
   the car outright.
2. **Most failures were silent.** A stack that looks localized while NDT
   publishes nothing, a DDS graph that half-works, a cache rebuilt on every
   launch, a pin rewound by a stale checkout. Where we fixed something, the fix
   usually included making the failure say so.

---

## 1. Vehicle interface, ESC and servo

| Lesson | Evidence | Status |
|---|---|---|
| The hobby ESC is a state machine, not a linear throttle: forward has hysteresis (start from rest above hold), reverse arms only after a pull to a car-specific point and a return, and the neutral differs per car (stop PWM A 380, B 390, C 385). A stopping brake below the arming point turns every stop into armed reverse. The interface now models the states, refuses a profile whose brake could arm reverse, and publishes its tracked state. | `974552d`, `78ebc53`, `docs/design/esc-pwm-model.md` | fixed; the per-car brake points are provisional (braking without arming not yet tested) |
| The vehicle interface kept its own wheelbase, track and steering limit (0.340 m, 0.24 m, 0.5 rad) beside `vehicle_info.param.yaml` (0.319 m, 0.263 m, 0.349 rad), unmeasured. Deleting the copy, not correcting it, is what stops it drifting again. | `1a97718`, defect §7 | fixed |
| A dead Orin keeps driving: the PCA9685 holds its last pulse and the actuator never checks command age. A hardware arbiter between the Orin and the RC receiver (auto switch, heartbeat on a spare channel, joystick override latches manual) is designed and its firmware passes host tests. | `ed5513a`, `4420dd5`, `docs/design/rc-override-arbiter.md` | open (not fitted to a car) |
| Launch configurations leak into included files, and a default applies only to an unset configuration: a caller's empty `speed_controller_class` silently beat the vehicle model's own default, so the actuator ran the built-in controller. Scoped groups that unset the argument are needed when a model owns a default. | `25cdc97` | fixed for that launch; the general behaviour is Autoware's/ROS's |

## 2. Wheel speed

| Lesson | Evidence | Status |
|---|---|---|
| The KY-003 hall sensor produces an edge burst per magnet; counting rising edges read about twice the true speed on cars A and B. The reader now counts one burst per magnet, timed by the kernel. | `68f4da3` | fixed |
| Timing a single gap between edges spikes as the car pulls away slowly (7-18 km/h read at walking pace; a recorded lap showed a peak of 18.8 km/h). An edge count over a 0.3 s window reads what the bench tool reads. | `aaacd0f` | fixed; an autonomous lap on the new estimator was not recorded at the time of the commit |
| A single late edge timestamp, through the estimator's smoothing, lasts about two reports; a guard on one report aborts good runs. Guards on wheel speed need a run of consecutive reports. | `6de3116` | workaround (consecutive-report guard in the step test) |
| A dead wheel-speed sensor makes the speed loop drive at full demand: a car with its sensor on the wrong pin crashed. The actuator now latches a motor stop when it drives above start PWM + 10 for a set time while the wheel speed reads zero. With 12 magnets on a 10.5 cm wheel the resolution is one marker per 2.7 cm, so a creep below about 0.055 m/s reads zero; car B, which creeps off the line, needs 3 s instead of 1 s. | `07931d0`, `c5c9dcd` | fixed (per-car check time) |
| One Orin header pin delivered no edges while the sensor's LED lit; the same sensor on the next pin worked. All cars are now wired to BOARD pin 16. Bench scripts must share the interface's pin, edge and wheel constants: one used a 20 cm wheel with 20 markers and read 2.2x fast, and Jetson.GPIO 2.1 invalidates a polled handle once an event line is requested. | `2116e9f`, `cc04b3b` | fixed |

## 3. Steering ratio

| Lesson | Evidence | Status |
|---|---|---|
| The shipped `tire_angle_to_steer_ratio` of -1000 counts/rad saturates the servo at 0.05 rad (2.9 deg): every command beyond that is full lock, and nothing reports it, because there is no steering sensor (see §5). | defect §8, `1a97718` | workaround: cars A and B carry measured ratios (-249, -166) in `individual_params`; the -1000 default is unchanged |
| Measure the ratio from a held-PWM circle, with two conventions fixed: the radius at the rear axle (`base_link`, the point the tracker steers), not the vehicle centre, and the Ackermann *average* wheel angle, which is what the actuator multiplies. Changing only the convention moved car A from -254 to -249 and car B from -170 to -166. | `f9d572a`, `68c399d`, `ef40b9f`, `3a3e8e7`, `22bcfe6` | fixed |
| Servo ends and signs are per car. Ends copied between cars left a third to a half of the lock unused (car A 489 +/- 50 -> +/- 95; car B 355..445 -> 330..470; car C 355..445 -> 320..480), which made a 1.1 m-radius turn impossible. Car C turns the opposite way for the same PWM change, so its ratio is positive. | `562278a`, `0c3b530`, `e8beac7`, `06ec0f7` | fixed (car C's magnitude is still car B's, provisional) |
| Car C's servo has a dead band (about 385-412): small tracker corrections did nothing, the error grew, then a large one snaked the car. An optional per-car `steer_deadband` starts a command at the band's edge. | `06ec0f7` | workaround |
| Car B's two sides differ (166 counts/rad to the left, about 205 to the right), so one ratio cannot serve both directions on a tight route. | `src/param/autoware_individual_params/individual_params/config/car_b/autosdv_vehicle/actuator.param.yaml` | open |

## 4. Indoor localization

| Lesson | Evidence | Status |
|---|---|---|
| The EKF hides a dead NDT: with `max_iterations` halved to 15, NDT hit its cap on every frame and published zero poses on the COSS replay, while the EKF kept publishing on odometry and IMU. Restoring Autoware's 30 also made NDT faster (4.6 ms vs 12.4 ms mean), because only the first frames need more iterations. Check `pose_with_covariance`, not `kinematic_state`. | `43c4d62` | fixed |
| Stock NDT `required_distance` 10 m skips every scan in a corridor whose farthest return is under 5 m. Indoors it is 3 m. NVTL also scales with the NDT resolution, so an indoor gate (1.3 at 1.0 m) is not comparable with the outdoor ~2. | `7b3b2f8`, `3527790`, `c5b7e9c` | workaround (indoor NDT parameter file) |
| A 120-deg Robin-W is not a spinner: Laplace covariance estimation and a denser NDT input helped in simulation, but CUDA NDT oscillated to its iteration cap on that file and built-in NDT took 1-1.5 s per match. Built-in NDT on Autoware's defaults plus `required_distance` 3 m matched at 10 Hz. Both matchers now read the same indoor file. | `e3e6308`, `3527790`, `4b43e1b` | workaround |
| CUDA NDT's initial-pose search let an off-map particle win, after which every scan scored NVTL 0. Particles are now ranked by NVTL and reliability is judged against the configured gate. | `41746ef`, `73ff004` | fixed |
| Autoware's dynamic map loader, built for city maps, threw `std::out_of_range` on a small indoor map and took the point-cloud container down. The compare-map filter loads such a map whole. | `7b3b2f8`, `c5b7e9c` | workaround |
| Sensor time breaks mapping silently. Under `Requires=` a failed first `ptp4l` start left `phc2sys` dead, the PHC ran on UTC while PTP is TAI, and every Robin-W cloud was stamped 37 s in the past; GLIM then aborted. Some Robin-W units also hold a PTP config their own `ptp4l` rejects, and only the vendor's upload path survives a reboot. | `6b80843`, `f0e5305`, `docs/guides/robin_w_ptp.md` | fixed |
| The ZED driver publishes its camera-to-IMU extrinsic on `/tf` only, so a bag's `/tf_static` alone splits the tree and a mapper falls back to an identity LiDAR-IMU transform. | `18e149a` | fixed (map tools read missing frames from `/tf`) |
| A recorded indoor lap replays faithfully: `just map replay` of a real Robin-W lap localized 99.0-99.5% of scans with NVTL median 3.156, against 3.17 on the car. Replay is a usable stand-in for car time when tuning indoor localization. | `8056702`, `docs/superpowers/plans/2026-12-21-platform-tidy.md` | fixed (tool in place) |

## 5. Planning and control on a 0.32 m wheelbase

| Lesson | Evidence | Status |
|---|---|---|
| The velocity smoother resamples the far path every 4.0 m. On a 0.9 m-radius U-turn those chords meet at an angle above the planning validator's 2.0 rad, so the MRM stopped the car before the turn. 0.5 m keeps the arc. | `def8aca` | fixed |
| Stock behaviour planning assumes a car that can reverse and park: the start planner planned a back-out the car cannot drive and held it at a stop; a single goal just behind the start "arrived" at once (2.0 m overshoot) and the path behind the car was cut at the goal; the path optimizer misjudged a path wrapping a loop as outside the drivable area. The RC parameter set (start planner off, no reversing, overshoot 0.2 m, backward path 0.2 m) now follows `vehicle_model`, so every car, the simulators and the twin load it and `sample_vehicle` stays stock. | `2cf5ae5`, `21030ff`, `8056702` | fixed |
| The longitudinal controller's `enable_keep_stopped_until_steer_convergence` held the car for minutes after a stop: MPC re-solving on millimetres of NDT noise never varies less than 0.01 rad per second, and on a car with no steering sensor the wait measures nothing. Off in our control file. | `462e5c6` | fixed |
| `steering_status` republishes the command, so MPC's lateral loop is closed on its own output: servo lag, dead band and saturation are invisible to it, and every manually driven bag reads 0. | `docs/reports/steering-status-has-no-feedback.md` | open (needs a sensor) |
| Obstacle segmentation kept a 6 cm band (crop at `vehicle_height` 0.262 m, ground filter at 0.20 m), and in LiDAR mode the tracker read only CenterPoint, trained on roof LiDARs, so a 1.7 m box on the route was never an object. Our ground-segmentation file (obstacles to 1.26 m, ground threshold 0.10 m) and the LiDAR merger fix it. | `dd4d666`, defect §11 | fixed on the twin; not yet run on a car (watch for false stops on kerbs) |
| Stop and slow-down margins are full-size: `obstacle_stop`'s `stop_margin` is 5.0 m, nearly a whole corridor leg, and a wall the map holds roughly can become an object the car stops for. | `docs/guides/planning-rc-tuning.md` | open (stock values kept) |
| Calibrating speed steps under a tracker that commands the speed at the car's projection with no acceleration needs a flat velocity profile: the profile's ramps from the ego speed made every step-down and stop coast. | `99886f3` | fixed |

## 6. Speed limit and MRM

| Lesson | Evidence | Status |
|---|---|---|
| A fleet run by many operators needs a speed cap that is on by default. `autosdv_speed_limit` publishes the external velocity limit from a file (3 km/h as shipped, at most 10, applied within a second of an edit) and adopts a value set from RViz instead of overwriting it. | `c5b7e9c`, `3621a99`, `37a0bd9` | fixed |
| That cap acts on planning. Anything that publishes `control_cmd` directly bypasses it: the shipped straight-line test ramped to 2.0 m/s (about 14 m at 7 km/h) open loop. The control test profiles are now slow and end in a stop. | `6b7b66c` | workaround |
| The AD API publishes its states every 1.0 s and the diagnostic graph marks a leaf stale at 1.0 s, so an aggregator tick between deliveries dropped autonomous availability and the MRM braked the car, hundreds of times a run; under a loaded host the same race raised single MRMs. The car's AD API period is now 0.5 s (emergency stops 423 -> 12-19 per run in simulation). On a stepped simulation clock the phases lock, so the RC simulator also uses 3 s timeouts. | `462e5c6`, `5d50015`, `8d58511`, `docs/reports/rc-sim-interactive-fixes.md` | fixed |
| In Autoware 1.5.0 the lane departure checker's route subscription is volatile and the route is published once; a checker constructed after the route is set checks nothing, and its slow diagnostic flaps autonomous mode. | `5c400f3`, `docs/reports/rc-sim-interactive-fixes.md` | workaround in the RC simulator (initialization waits for the subscriber); not addressed on the car |
| Two `ros2 bag record` processes are both `/rosbag2_recorder`; Autoware's duplicated-node check then blocks autonomous mode. Record with one recorder. | `7b3b2f8` | workaround |

## 7. Simulation fidelity

| Lesson | Evidence | Status |
|---|---|---|
| Simulators must model a named instance, not a measured car. Once car A's file held its measured ESC points (stop 380), simulators that pinned `car_a` disagreed with a plant that modelled `actuator.yaml` (370). The `sim` instance restates `actuator.yaml`, and the simulated ESC uses the interface's own state tracker, so plant and actuator cannot diverge. | `439b2c8`, `03516da` | fixed |
| A stepped clock creates artefacts of its own. Publishing `/clock` before the batch's hall edges capped the estimated speed near 8 m/s, so the car overshot its stop by 8-28 m; friction in the stick band opposing torque rather than rotation made a stopped car creep at 0.1 m/s. | `f67e752`, `14bf6cb` | fixed |
| Most of the RC plant is a guess until measured (mass, coast-down, grip, motor; regenerative braking is an unmeasured 2.5 A), and the twin's sensor mounts (from photos), mass, motor and drivetrain are estimated, not measured. | `docs/guides/rc-sim.md`, `14bf6cb`, `docs/guides/isaac-twin.md` | open |
| Controller gains tuned in the RC simulator do not transfer to the car's launch: the simulator runs the speed controller with `dt_source: loop`, the car with `velocity_report`, where the effective `ki` is about three times larger. | `docs/guides/rc-sim.md` | open |
| A twin finds configuration defects every car carries: car A's Isaac twin found that `cuda_ndt` never made autonomous mode available (defect §9) and that perception never reported an obstacle (defect §11). | `47370cb`, `dd4d666` | fixed |
| The COSS NDT replay baseline depends on host load: the same tree gave track NVTL 2.011 (and runs with 0 poses) on a loaded host, 2.775 idle. Regression gates on it need an idle host or a rerun rule. | `1da2e56`, `43df7ba`, `docs/superpowers/plans/2026-12-21-platform-tidy.md` | workaround |

## 8. CUDA and toolchain

| Lesson | Evidence | Status |
|---|---|---|
| A CUDA toolkit newer than the driver builds (or fails on a dropped architecture) but its PTX is refused at run time with `cudaErrorUnsupportedPtxVersion`. `scripts/cuda-home.sh` picks a toolkit the driver can run and that knows the GPU, and stale CMake caches with another nvcc are cleared. | `dfc31db` | fixed |
| On amd64 the TensorRT runtime must match Autoware's build to the patch, or all five perception engines rebuild on every launch (~9 min); `Depends: libnvinfer10` cannot express this. A pin read through PyYAML silently degraded to bare package names on a machine without PyYAML. | `cabb9fe`, `0475f4c` | workaround (`tensorrt-runtime` step; pin fixed) |
| A host driver too old for a container's CUDA runtime fails inside composable-node constructors after "Startup complete", which reads as an Autoware bug. | `faca5aa` | workaround (launcher warns) |
| GLIM publishes Humble builds per CUDA version; a hard-coded 12.6 paired workstations with a mismatched `gtsam_points`. | `3d94e72` | fixed (installed build follows the toolkit) |
| CMake 4 on the Jetsons rejected the Seyond SDK, which blocks every package that depends on the Robin-W driver from a fresh clone. | `c21378c` | fixed |
| The Autoware 1.5.0 Debian exports include paths from its build container (`/output/workspace/...`), which breaks out-of-tree builds against four packages. | defect §6 | open (belongs in the Debian packaging) |
| `cuda_ndt` named its diagnostic differently from Autoware's NDT, so with the default `pose_source` autonomous mode was never available; the pin had been nine commits behind upstream's fix. | `47370cb`, defect §9 | fixed |

## 9. Fleet operations

| Lesson | Evidence | Status |
|---|---|---|
| Per-car values belong in Autoware's instance layer (`individual_params/config/<vehicle_id>/`), and `vehicle_id` must be required with no default: the cars' stop PWMs differ, and the wrong file drives instead of stopping. | `3f1ce27` | fixed |
| The Autoware 1.5.0 Debian exports no RMW. A car whose shell lacked the RMW lines ran Fast DDS on every interface, in domain 0, on the Wi-Fi all cars share. `.envrc` now defaults to CycloneDDS pinned to loopback. Fast DDS also runs out of participants around 120 per host, below a full stack's count, so late joiners see nothing. | `9937b46`, `4d462bd`, `3d5d63f`, defect §5 | fixed |
| Committing a pin over a stale submodule checkout rewinds it silently; it happened twice. `git submodule status --recursive \| grep '^+'` before committing a pin catches it. | `e4a09a6`, `de8c24e` | workaround (documented check) |
| Under `--symlink-install` a moved source file leaves a dangling symlink and the next build of that package fails. `just build` now clears exactly the affected packages. | `2521e07` | fixed |
| Remote desktops on the cars: a Wayland session on the car's display leaks into a VNC session and breaks it, and without VirtualGL's EGL back end RViz falls back to llvmpipe (4.2 cores vs 0.48 on the GPU). The ZED's Argus fails on any X display but the car's own with a monitor, so the camera container runs without `DISPLAY` and only viewers get it. | `fdc1131`, `95c0adf`, `9ed500e`, `be2e8d4` | fixed |
| Stock `system_monitor` assumes a desktop: on the AGX Orin it raised 11 platform ERRORs on every car (down interfaces, no NVML, no `hdd_reader`, no CMOS battery). A permanently red graph trains operators to ignore it. | `54cbbd4`, defect §3 | fixed; "CPU Thermal Throttling" stays ERROR |
| "Why won't it engage" needs an answer in ladder order (nodes, localization, route, operation mode, MRM, trajectory, speed limit). `just tool preflight` checks a running stack read-only in about 5 s. | `16a7f37` | fixed |
| `speed_controller_params:=` does not reach the car on `just launch`; nothing on that path forwards it. On the car, the per-car `speed_controller.param.yaml` is what to edit. | `6647034` | workaround (documented) |
