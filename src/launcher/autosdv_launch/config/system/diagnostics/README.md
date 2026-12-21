# Diagnostic graph configs

The diagnostic graph decides whether `/autoware/modes/autonomous` is
*available*. If any branch is ERROR or STALE, `change_to_autonomous` is refused
with "The target mode is not available", no matter how good localization is.

## Which files in this directory are loaded

`autosdv_launch/config/` is a fork of `autoware_launch/config/` at the same paths, so
the stock graph files here (`autoware-main.yaml`, `autoware-awsim.yaml`,
`autoware-carla.yaml`, `control.yaml`, `hardware.yaml`, `localization.yaml`,
`map.yaml`, `perception.yaml`, `planning.yaml`, `system.yaml`, `vehicle.yaml`) are
Autoware 1.5.0's, unchanged, and are what the stack loads:
`autoware.launch.xml` resolves the graph from `pose_source`.

| File | Loaded when |
|---|---|
| `autoware-main.yaml` (and the stock files it includes) | every pose source but `mcl`; the planning and logging simulators |
| `autoware-awsim.yaml`, `autoware-carla.yaml` | `e2e_simulator.launch.xml`, by `simulator_type` |
| `mcl-main.yaml` | `pose_source:=mcl` (top-level graph) |
| `map-mcl.yaml`, `localization-mcl.yaml` | included by `mcl-main.yaml` |

The waypoint stack (`waypoint_follow.launch.xml`) selects its own graph,
`waypoint-follower-main.yaml` and the `*-waypoint.yaml` files it includes;
`just calibration vehicle` selects `waypoint-follower-ground-truth.yaml`.
A parent launch can name any graph with `diagnostic_graph_aggregator_graph_path:=`.

Re-copy the stock files after an Autoware upgrade.

## Why `mcl` needs its own graph

The stock graph encodes "localization means NDT against a PCD map":

- `map.yaml` requires `/map/pointcloud_map`. Under `mcl` there is no PCD —
  `tier4_map_component` deliberately does not start `pointcloud_map_loader` —
  so the check can never pass.
- `localization.yaml` sources `scan_matching_status` from `ndt_scan_matcher`,
  which does not exist under `mcl`, so it stays STALE forever.

Measured before the fix, on the sample site with an otherwise healthy stack
(localization INITIALIZED, route SET): `change_to_autonomous` refused, with
both of the above named among the aggregator's reasons. After the fix, neither
`/autoware/map` nor any NDT-specific localization check appears in the reason
list.

`map-mcl.yaml` requires the 2-D occupancy grid instead, monitored via
`../component_state_monitor/topics-mcl.yaml` (topic `/map`, latched, so it is a
presence check exactly like the stock map entries).

## Known gap

Under `mcl` the graph has **no estimator-health signal**. The NDT check was
dropped rather than faked, because `particle_filter` publishes no ROS
diagnostic today — its `diagnostics.py` writes a JSONL trace, not
`diagnostic_msgs`. A silently diverging filter will not raise a diagnostic
here. Closing this means publishing a real health diagnostic (effective sample
size and mean particle weight are already computed per update) and adding it to
`localization-mcl.yaml`.
