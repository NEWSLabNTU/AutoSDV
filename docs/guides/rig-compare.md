# The camera tracker beside NDT

`just rig compare` shows two localizations of the car at the same time, in one RViz window: the
three-camera tracker's path (green) and CUDA NDT's (red), on the map. Nothing in it moves the
car: drive with the transmitter.

## Build

The tracker is the submodule `src/localization/external/rig_localization` (private). It needs the
ZED SDK, a CUDA toolkit and NVIDIA's cuVSLAM library:

```bash
git submodule update --init src/localization/external/rig_localization
src/localization/external/rig_localization/scripts/fetch_cuvslam.sh   # once per checkout
just build
```

Without cuVSLAM the packages skip themselves, and `just rig compare` says that the tracker is not built.

## Run

```bash
cp rig.local.env.example rig.local.env      # once: then set the car, the map, the camera file and runs_dir in it
just rig compare                            # records the run too, about 2.5 GB a minute
just rig compare record:=false              # only the logs and both paths; such a run can't be replayed
just rig compare out_dir:=$PWD/tmp/run1     # save the run there
just rig compare map_path:=OTHER_MAP_DIR    # something else for this run
just rig compare car_c MAP_DIR RIG_PARAMS   # all three by hand
```

`rig.local.env` is git-ignored: the map and the camera file are one site's and one car's, and stay
outside the repository. A default car is allowed here only because nothing in this launch drives.
`MAP_DIR` holds `pointcloud_map.pcd`, `lanelet2_map.osm` and the projector file. `RIG_PARAMS` is the
car's parameter file for `rigloc_localizer`: its cameras and their mounting, the resolution, whose
IMU to use (the submodule's `docs/rig-car-manual.md`, sections 2, 4 and 6).

1. Start it with the car **standing**. The tracker begins after about 10 s, 2 s of them standing still.
2. In RViz, "2D Pose Estimate": click the car's position and drag in its direction. It is refused
   while the car moves, or before the tracker has begun.
3. When the red arrow lies right on the map, drive. The text above the car gives the gap between the
   two, with `(aligning)` until the car is 8 m from its start: the tracker does not know the map, so
   its path is laid onto NDT's over the first 8 m, and the gap means something only after that.

A wrong start pose: stop and give it again. Both paths start over.

The gap is not the tracker's error: NDT has its own, and on a map with long plain walls it can stand
some decimetres off along the corridor until the car moves.

## Record a drive, change something, replay it

![Record once, replay as often as you like](../design/assets/rig-image-pipeline/compare-replay.svg)

```bash
just rig compare                            # drive; Ctrl+C, and wait until it has ended
just rig replay                             # the newest recorded run, through the code as it is built now
just rig replay together:=true              # tracker and NDT at once, with the cameras' pictures, as in the car
just rig replay RUN_DIR rig_params:=my_rig.param.yaml                  # the tracker with other settings
just rig replay RUN_DIR tracker:=live cuda_ndt_param_file:=my_ndt.yaml # NDT with other settings; no video is read
just rig replay RUN_DIR tracker:=RUN_DIR/replays/DATE                  # the tracker's poses of an earlier replay
```

A recorded path is a result; to see what a change does, the sensors' data has to go through the changed code
again. So `just rig compare` saves the cameras' video, the raw lidar, the wheel speed and the IMU, unless
you give `record:=false`. After a change
in C++ code run `just build` first.

There are two ways to replay:

| | `just rig replay` | `just rig replay together:=true` |
|---|---|---|
| The tracker | first, alone, then NDT | beside NDT, as in the car |
| RViz opens | after the tracker has finished | at once |
| The cameras' pictures | no | yes (`images_hz:=0`: no) |
| Images dropped | none | when the computer is too busy; the end says how many |
| Best for | did the change help? | watching, and the load of both together |

`just rig replay` runs the tracker on the video first (a little faster than the drive was), and then, with RViz and at
the drive's speed, NDT on the lidar beside the tracker's new path. At the end it prints, in metres:

| Line | Tells |
|---|---|
| tracker - NDT, the drive | the gap as it was live |
| tracker - NDT, this replay | the gap now: did the change help? |
| tracker, this replay - the drive | what the change did to the tracker |
| NDT, this replay - the drive | what it did to NDT |

`RUN_DIR/replays/DATE` has the same as `summary.txt` and `summary.json`, `paths.png` (both paths and the gap over time, the
drive pale, the replay dark) and the poses as CSV files.

- **A replay without any change is not exactly the drive.** Live, the tracker drops image sets when it is late; a
  replay drops none. Car standing, 45 s, two replays (2027-01-02): the tracker 1 mm off, NDT 6 mm at most. Replay
  once without a change, and take that as the noise. Not yet tried with a drive that has video.
- **NDT starts where the drive's NDT started,** at the last start pose, without its search. The search draws random samples: one
  of three replays of the same recording landed 8.4 m away. So a replay doesn't test the start search.
- **`together:=true`, car standing, 37 s (2027-01-02):** 10 of 2,335 image sets dropped (live: 66), nearly all before the
  tracker had begun; its poses came 0.01 s after their images' time (median), 0.05 s at most. NDT's IMU is the recorded one, also here.
- **The map, the car and the camera file** are the recorded run's (`RUN_DIR/config`), unless you give others. The
  estimator's settings are read from the file that `config_file` names, as it is now.
- **Disk:** about 2.5 GB a minute. `just rig compare` says how many minutes there is room for; with less than 10 GB left the
  recordings end, and the rest goes on.
- **After a power cut** the bag is good up to the last seconds, and `just rig replay` makes its index. The tracker's own
  logs are written only when it ends. Whether the video can still be read then is not tested.

## What runs

`rig_compare.launch.xml` is `autosdv.launch.yaml` with the map and the indoor localization, without
planning, control, actuator and the sensor kit. The kit opens a ZED, for its pictures or for its IMU alone,
and only one program can have a camera open. So the launch starts the lidar and the wheel speed
itself, and the tracker passes one camera's IMU on to Autoware, with the gyro's bias taken off as
measured at that start. The tracker's own motion estimate does not go to Autoware: NDT and the
tracker share the IMU and the wheel speed, nothing else.

| Argument | Default | |
|---|---|---|
| `images_hz` | 2.0 | the cameras' pictures in RViz, per second; 0 saves the copies |
| `out_dir` | a new dated folder in `runs_dir` | the tracker's logs, and both paths, the wheel speed and the IMU as a bag (`lidar/`); `out_dir:=` saves none |
| `record` | true | also the cameras' video (`cameras/`) and the raw lidar; false: a small folder, no replay |
| `lidar_model` | robin-w | |
| `rviz`, `viewer_display` | set by the recipe | RViz opens where the terminal's `DISPLAY` is |
| `viewer_prefix` | none | `"viewer_prefix:=vglrun -d egl"` on a VNC desktop |

## Settings

![The settings and where to change them](../design/assets/rig-image-pipeline/compare-settings.svg)

The values in bold are car C's setup of 2027-01-01. An example, with a copy of the camera file and no
pictures in RViz:

```bash
cp RIG_PARAMS my_rig.param.yaml      # then edit zed_resolution, multicam, ...
just rig compare rig_params:=my_rig.param.yaml images_hz:=0
```

`zed_fps` and `"every"` in the file that `config_file` names go together: `zed_fps` divided by `every` is the
tracker's poses per second, and the setup is made for 10. RViz opens without its display list: Panels > Add New
Panel > Displays.

## When it does not work

| | |
|---|---|
| The start pose is refused | the car moved, or there is no wheel speed (`ros2 topic hz /vehicle/status/velocity_status`) |
| Only "rig: no NDT" | no start pose yet, or no lidar |
| No green path | `/diagnostics`, `rigloc_localizer`: a camera that does not open (it is tried again every few seconds), or a standstill that is not seen |
| The cameras do not open | another program has them: a recording, `just tool zed`, another launch |
