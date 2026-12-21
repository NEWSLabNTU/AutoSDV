# Localization Presets

Localization presets define the localization configuration for AutoSDV. They control which twist estimation method is used.

## Available Presets

### `default` (Default)
Default localization preset using gyro odometry for twist estimation.

**Configuration**:
- `twist_source`: `gyro_odom`

**Use cases**:
- Standard operation with IMU
- Most outdoor and indoor scenarios
- When Eagleye is not needed

**Requirements**:
- IMU sensor (MPU9250 or ZED IMU)

**Launch**:
```bash
just launch "localization_preset:=default"
# Or omit (it's the default)
just launch
```

### `eagleye`
Uses Eagleye for twist estimation. Eagleye provides GNSS-based odometry.

**Configuration**:
- `twist_source`: `eagleye`

**Use cases**:
- When high-accuracy GNSS-based odometry is needed
- Outdoor environments with good GNSS reception
- Research on GNSS-IMU fusion

**Requirements**:
- GNSS receiver (u-blox, Septentrio, or Garmin)
- IMU sensor
- Good GNSS satellite visibility
- `use_gnss:=true` must be set

**Launch**:
```bash
just launch "localization_preset:=eagleye use_gnss:=true gnss_receiver:=ublox"
```

### `indoor`
NDT tuned for a small indoor site mapped with GLIM (`just map glim`), with gyro odometry.

**Configuration** (files in `config/localization/indoor/`):
- `twist_source`: `gyro_odom`
- `ndt_param_file`, `cuda_ndt_param_file`: `ndt_scan_matcher_builtin.param.yaml`
  (the stock NDT file with `required_distance` 10 → 3 m)
- `ndt_voxel_grid_param_file`: `voxel_grid_robin_w.param.yaml` (0.2 m voxels)
- `ndt_random_downsample_param_file`: `random_downsample_robin_w.param.yaml` (3000 points)
- `pointcloud_map_filter_param_path`: `pointcloud_map_filter.param.yaml`
  (the map loaded whole, not dynamically)

The preset is included before `autosdv.launch.yaml` declares the NDT file arguments, so
its defaults win over theirs and the command line still wins over both. It cannot turn
GNSS off (the car's preset is included first), so pass `use_gnss:=false`.

The preset cannot set `pose_source` either (it is declared before the preset is
included). The indoor files were measured with the built-in NDT, so the car launch
names it:

**Launch**:
```bash
just launch "vehicle_id:=car_b map_path:=MAP_DIR localization_preset:=indoor pose_source:=ndt use_ntrip:=false"
just map replay car_b MAP_DIR BAG     # the same pose_source:=ndt, on a recorded drive, then the report
just sim rc map:=MAP_DIR planning_profile:=rc   # drive the map's loop in the RC simulator
```

## Usage

Specify the preset when launching AutoSDV:

```bash
# Real hardware mode
just launch "localization_preset:=<preset_name>"

# Logging simulation mode
ros2 launch autosdv_launch logging_simulation.launch.yaml localization_preset:=<preset_name>
```

## Twist Source Comparison

| Twist Source | Input Sensors | Accuracy | Latency | Use Case |
|--------------|---------------|----------|---------|----------|
| `gyro_odom` | IMU | Medium | Low | Standard operation |
| `eagleye` | GNSS + IMU | High (outdoor) | Medium | GNSS-based odometry |

## Creating Custom Presets

To create a custom preset:

1. Copy an existing preset file (e.g., `default.yaml`)
2. Rename it (e.g., `custom.yaml`)
3. Modify the `twist_source` parameter
4. Add conditional logic in `autosdv.launch.yaml` to support the new preset
5. Update this README with the new preset documentation

## Parameter Reference

| Parameter | Type | Options | Description |
|-----------|------|---------|-------------|
| `twist_source` | string | `gyro_odom`, `eagleye` (`indoor` also sets the NDT files) | Twist (velocity + angular rate) estimation source |

## Relationship with Other Parameters

Localization presets work together with other localization parameters:

- **`pose_source`**: Selects pose estimation method (`cuda_ndt`, `ndt`, `mcl`)
  - `cuda_ndt`: CUDA-accelerated NDT scan matching (default, 1.3-1.6x faster)
  - `ndt`: Autoware NDT scan matching (OpenMP CPU, fallback)

- **`use_gnss`**: Enables GNSS subsystem
  - Required for `eagleye` twist source
  - Optional for `gyro_odom`

- **`use_ntrip`**: Enables RTK corrections for GNSS
  - Improves GNSS accuracy
  - Only works with u-blox receivers

- **`use_mapless_mode`**: Disables localization for indoor operation
  - Overrides pose/twist estimation
  - Uses odometry only

## Example Configurations

### Outdoor with RTK
```bash
just launch "localization_preset:=default use_gnss:=true use_ntrip:=true"
```

### Indoor without GNSS
```bash
just launch "localization_preset:=default use_gnss:=false use_mapless_mode:=true"
```

### Visual SLAM
```bash
just launch "localization_preset:=default pose_source:=ndt use_gnss:=false"
```

### Eagleye with GNSS
```bash
just launch "localization_preset:=eagleye use_gnss:=true use_ntrip:=true"
```

## Notes

- Localization presets are independent of sensor suite configuration
- The `twist_source` parameter is passed to the localization component
- Eagleye requires proper GNSS configuration (see `docs/guides/sensor-integration/gnss.md`)
- For mapless operation, consider using `use_mapless_mode:=true` instead of changing localization preset
