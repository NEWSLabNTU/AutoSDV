# Phase 2: launch layer

**Status:** done on the workstation (2026-11-18), play_launch 0.38.0 (Rust parser).

## Mechanism

- **`autosdv_launch` is one fork.** `config/` and `launch/` are the fork of `autoware_launch`
  1.5.0, at upstream's paths, and stay where they are for both versions. A 1.5.0 build
  installs them and nothing else.
- **An overlay per other version.** A file that must differ on 2.1.0 lives at the same
  relative path under `<package>/autoware/2.1.0/`. `autosdv_cmake`'s
  `autosdv_install_autoware_overlay()`, called after the base tree is installed, installs it
  over the base file when `AUTOWARE_VERSION` is 2.1.0 (each version has its own workspace).
  It fails the configure step on a version with no overlay. Used by `autosdv_launch`,
  `autosdv_vehicle_description`, `autosdv_sensor_kit_launch` and `tier4_localization_launch`.
- **Overlay files are 2.1.0's.** Each is the file the installed 2.1.0 ships (`autoware_launch`
  or `autoware_<area>_config`) with AutoSDV's change applied, and its header names it:
  `# autoware_control_config config/... (2.1.0), AutoSDV: ...`. A file AutoSDV does not change
  is a byte copy. Files whose keys and values are the same in both versions have no overlay.
- **The check.** `scripts/launch/diff-autoware-launch.sh --check-headers` compares the base with
  1.5.0 and each overlay with its version: it fails on a modified file without a header, an
  overlay file that changes nothing, and a base file that differs in 2.1.0 and has no overlay.
- **RC planning values** follow `vehicle_model` through `vehicle_param.py` on both versions.
  Five of `autosdv_vehicle_description`'s files gained keys in 2.1.0 and have an overlay there.
- **Dependencies by version:** `package.xml` conditions, e.g.
  `<exec_depend condition="$AUTOWARE_VERSION == '2.1.0'">`.

## What changed for 2.1.0

| where | 1.5.0 | 2.1.0 |
|---|---|---|
| sensing | `tier4_sensing_component` | from `component_sensing`, which includes the kit's `sensing.launch.xml` directly |
| perception | `tier4_perception_component` | from `component_perception` (LiDAR only; parameters from `autoware_perception_config`, phase 3) |
| planning | `tier4_planning_component` | from `component_planning`, passing every rule-based parameter path from this package or the vehicle's |
| control | `tier4_control_component` | from `component_control`, passing every parameter path from this package |
| simulator | `tier4_simulator_component` | same arguments; includes `perception_simulation.launch.xml` (phase 3); `launch_fault_injection` defaults to `true`, as 1.5.0 always ran it |
| system, API, map, localization components, top-level launches | `launch/` | the same files |
| pose initializer | `autoware_automatic_pose_initializer` | `autoware_pose_initialization_requester` |
| Velodyne (car A) | `nebula_ros`, `nebula_decoders/calibration/velodyne/` | `nebula_velodyne`, `nebula_velodyne_decoders/calibration/` |
| diagnostics graphs | `/autoware/debug/tools` | gone from 2.1.0's graphs and from the MCL overlay; the RC simulator's one copy drops it for both (no mode links it) |

The files keep develop's names (`tier4_*_component.launch.xml`), so the shared launch files
include the same path on either version.

## Result (2026-11-18)

- `play_launch dump` on both versions: `autosdv.launch.yaml` (car A and car B), the logging
  simulation, the planning simulation, the RC simulator, and
  every launch file in `autosdv_launch` that resolves on 1.5.0 resolves on 2.1.0.
- Runtime, 90 s on 2.1.0 (domain 87, perception off, no bag): logging simulation 50/50
  nodes and composables, planning simulation 48/48 and 41/41.
- Tests of the changed packages: no failure beyond phase 1's baseline.

## Open (later phases)

- play_launch 0.39.0 or newer: older ones drop 2.1.0's `<autoware_node>` (#0095, three
  perception nodes).
- **Perception parity:** `config/perception/` is 1.5.0's and is not read on 2.1.0, except the
  overlay's ground filter and mapless CenterPoint files; an edit there has no effect on 2.1.0.
  Reading ours needs a perception config package. Camera and fusion modes, detection by
  tracker, traffic lights, the image-segmentation filter and our map filter's parameters have
  no 2.1.0 pipeline here.
- **localrepo:** 2.1.0's launch files default `data_path` to `~/autoware_data/ml_models`,
  its model downloader writes into `~/autoware_data/`. AutoSDV passes `data_path`, so
  unaffected; reported.
- Hardware launches (sensors, vehicle interface) are resolved, not run: phase 5.
- `radar_object_tracker.param.yaml` names `autoware_launch/config/.../radar_object_tracker/tracking/`,
  which exists in neither version (radar unused).
