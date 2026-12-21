# AutoSDV Launch Package

This package provides the main launch system for AutoSDV, including launch files and Autoware configuration files with AutoSDV-specific customizations.

## Package Structure

```
autosdv_launch/
├── launch/             # Launch files for AutoSDV system
│   ├── autosdv.launch.yaml          # Main entry point
│   ├── sensing.launch.xml           # Sensor suite configuration
│   ├── localization.launch.xml      # Localization (NDT, EKF, MCL)
│   ├── planning.launch.xml          # Path and motion planning
│   └── ...
├── config/             # Autoware configuration files
│   ├── localization/   # NDT, EKF parameters
│   ├── system/         # Diagnostics, MRM configuration
│   ├── planning/       # Planning parameters
│   ├── perception/     # Perception parameters
│   └── ...
├── rviz/              # RViz configuration files
└── autosdv_launch/    # Python package (if needed)
```

## Field RViz layouts

Use these optional top-down views to compare the orange downsampled LiDAR scan
with the white point cloud map. Both start at the map origin, show the Lanelet2
boundaries and vehicle axes, and request 12 frames per second. The grid spacing
is 2 m. Pan and zoom to the test area if it is away from the origin.

| Layout | When to use it | Tools and panels |
| --- | --- | --- |
| [field_localization.rviz](rviz/field_localization.rviz) | Check scan alignment before planning | 2D Pose Estimate, standard RViz plugins only |
| [field_driving.rviz](rviz/field_driving.rviz) | Inspect a planned route | Also shows the route, trajectory, 2D Goal Pose and Autoware state panel |

To start one viewer alongside a running stack, source the built workspace and run

```bash
layouts="$(ros2 pkg prefix --share autosdv_launch)/rviz"
rviz2 -d "$layouts/field_localization.rviz"
```

For a replay, append `--ros-args -p use_sim_time:=true` when the player publishes
`/clock`. To use the driving layout in the RViz window opened by
`autosdv.launch.yaml`, append these arguments to your existing launch command

```bash
rviz:=true rviz_config:="$(ros2 pkg prefix --share autosdv_launch)/rviz/field_driving.rviz"
```

The map can appear before initialization. The vehicle axes and live scan need
a transform from the vehicle to `map`. Planning-only simulations may have no
live scan. Both layouts render the full static point cloud, which can dominate
rendering time on large maps. For a view with that display off by default,
use [lightweight.rviz](rviz/lightweight.rviz).

## A fork of autoware_launch

`config/` and `launch/` mirror `autoware_launch` 1.5.0
(`/opt/autoware/1.5.0/share/autoware_launch`) path for path, so nothing here
needs `autoware_launch` at run time. Every file it ships is present: unchanged
copies byte for byte, and each edited file carries a first-line header naming
the upstream file and what AutoSDV changed. AutoSDV-only files sit beside them
under descriptive names. `scripts/launch/diff-autoware-launch.sh --check-headers`
lists IDENTICAL / MODIFIED / MISSING / AUTOSDV-ONLY files and fails on a
missing upstream file or a modified file without its header.

Two pairs of names are easy to confuse: `launch/logging_simulator.launch.xml` and
`launch/planning_simulator.launch.xml` are the upstream copies, while
`launch/logging_simulator.launch.yaml` is AutoSDV's own replay entry point (what
`just coss logging-sim` and the demo run). Edit the `.yaml` for AutoSDV behaviour; the `.xml`
stays a fork of upstream's.

## Configuration Customizations

All configuration files are in the `config/` directory. Below are AutoSDV-specific modifications from the Autoware defaults.

### Localization (config/localization/)

- **ekf_localizer.param.yaml**: EKF tuning for pose/twist fusion
  - Custom process noise parameters for better fusion
  - Pose smoothing for AR tag corrections
  - Optimized for indoor/GPS-denied environments
  - Last modified: 2025-12-25

- **ndt_scan_matcher/ndt_scan_matcher.param.yaml**: Tuned for low-mounted LiDAR (30cm height)
  - Ground removal enabled (`no_ground_points.enable: true`)
  - Z-margin set to 0.2m for balanced ground filtering (empirically tuned)
  - Finer resolution (1.5m vs 2.0m default) for better yaw estimation
  - Increased max iterations (50 vs 30) for convergence
  - Lowered score threshold (1.8 vs 2.3) to allow more poses through
  - **Tuning history**: 0.4m (too permissive) → 0.0m (too aggressive, 2.5k pts) → 0.2m (balanced)
  - Last modified: 2025-12-28

- **ndt_scan_matcher/pointcloud_preprocessor/crop_box_filter_measurement_range.param.yaml**: Tuned for low-mounted LiDAR
  - Balanced Z-range filtering (min: -0.25m, max: 10.0m)
  - Ground points at ~-0.3m, keeping points above -0.25m ensures sufficient points
  - **Tuning history**: -0.5m (too permissive) → -0.1m (too aggressive) → -0.25m (balanced)
  - Target: >5000 points/scan for reliable NDT convergence
  - Last modified: 2025-12-28

### System Diagnostics & MRM (config/system/)

- **diagnostics/**: the stock graphs (autoware_launch 1.5.0's, copied unchanged) plus
  AutoSDV's own; `diagnostics/README.md` says which file is loaded when
  - `mcl-main.yaml`, `localization-mcl.yaml` and `map-mcl.yaml` are used
    when `pose_source:=mcl`; every other pose source reads the stock graphs.
  - The repository once carried edited copies of the stock graphs, including a
    `localization.yaml` with the accuracy check commented out. **Nothing loaded
    them**, so the accuracy check was live throughout; they were deleted on
    2026-09-22. See `docs/guides/mrm_configuration.md`.

- **control/**: Vehicle control parameters (trajectory following, cmd gate, etc.)
- **localization/**: Localization parameters (NDT, EKF, pose initializer, etc.)
- **map/**: Map loading and projection parameters
- **perception/**: Object detection and tracking parameters
- **planning/**: Path and motion planning parameters
- **system/**: System monitoring and diagnostics
- **vehicle/**: Raw vehicle command converter parameters
- **simulator/**: Simulation-specific parameters

## Updating Configurations

When the Autoware base version changes, run
`scripts/launch/diff-autoware-launch.sh --check-headers` against the new
installed `autoware_launch`: copy new upstream files in, re-apply each MODIFIED
file's change (its header says what) to the new upstream copy, and replace
IDENTICAL files outright.

## Related Documentation

- **MRM Configuration Guide**: `docs/guides/mrm_configuration.md` - Detailed MRM system documentation
- **NDT Parameter Tuning**: `docs/research/localization/ndt_parameter_tuning_coss_map.md` - Empirical tuning results
- **Control Testing**: `docs/guides/control_testing.md` - Control system testing procedures
