# The camera rig's image pipeline

2026-12-28. **The agreed design.** How the six images of the three ZED X Minis get from the
cameras to the localizer, recorded and live, and in what order to build what is missing. Most of it
exists; section 2 says what doesn't, and section 10 what is still open.
The charts are in [`assets/rig-image-pipeline/charts.typ`](assets/rig-image-pipeline/charts.typ), the two pipeline drawings in
sections 3 and 4 in [`pipelines.py`](assets/rig-image-pipeline/pipelines.py) (the build commands are in their first lines).

The code is in [rig_localization](https://github.com/NEWSLabNTU/rig_localization), planned as a submodule of this repository; class and
program names below are from there. Drives and checks: [roadmap 17](../roadmap/17-rig-localization.md).

**The design in four sentences:**
- The cameras always run at 60 fps, and all of it is recorded.
- The localizer takes every frame set (60 fps) or every second one (30 fps).
- One program holds the cameras, rectifies, tracks and records; the images stay in GPU memory and
  never go through a ROS topic.
- A replay is the same program with files in place of cameras.

**Target:** localization at 3 m/s or more, live, with CUDA NDT as the reference.

**Resolution is deferred (2026-12-28):** the capture card (ZED Link Quad) will be changed first, to support
higher resolution. Until then everything runs at SVGA (960x600). The computer and the cameras stay, so the
GPU and tracking times here remain valid ([section 7](#7-resolution-deferred)).

## 1. Principles

| | Principle | What follows from it |
|---|---|---|
| 1 | **Move results, not pixels.** Six grey images at 60 fps are 207 MB/s, 829 MB/s in colour; a pose is a few hundred bytes | Between programs go poses, speeds and compressed video, never raw images |
| 2 | **One owner per device.** A ZED camera can be opened by one program only | The localizer also records |
| 3 | **The unit is the frame set:** six images of one instant | Matching, dropping and tracking work on whole sets, never on single images |
| 4 | **Time is the sensor's stamp,** not the arrival time | Order, matching and the choice of 30 fps depend on stamps only, so a replay repeats them |
| 5 | **Record next to the sensor.** What is computed can be computed again | The bag holds the unrectified video with its calibration, the raw lidar scans and the wheel speed |
| 6 | **Live and replay differ in two places only:** the source, and what a full queue does | A problem on the car can be studied from its recording |
| 7 | **Fixed hardware, then the GPU, then the CPU** | Video encoder and decoder for video, GPU for pixels, CPU for stamps, IMU and the estimator |
| 8 | **The reference shares as little as possible with what it checks** | NDT gets its speed from wheel and gyro, not from the rig |
| 9 | **Use what exists:** ZED SDK, SVO2 files, ZED wrapper, Autoware | New code only for picking, matching and packing |

**Compressed images don't replace GPU images.** cuVSLAM needs pixels. Encoding and decoding between
a live camera and the tracker would add delay and lose detail, and save nothing, since both are on
the same chip. Compressed video is for storage, and for sending to another computer.

**On the Jetson the CPU and the GPU share the same memory chips.** A copy between them doesn't cross
a bus as on a desktop PC, but it still takes memory bandwidth and time. So the rule stays: no
whole-image copies.

## 2. Building blocks

| Block | What it does | Today |
|---|---|---|
| **Image** | A GPU buffer, handed on as a pointer. It goes back to its pool when the last user is done | exists (`DeviceImage`, `gpu.hpp`) |
| **Frame set** | Six images within 1 ms, one stamp | exists (`RigFrame`, `rig_source.hpp`) |
| **Sample** | One IMU or wheel value with its stamp | exists |
| **Source** | Gives frame sets and samples in stamp order | exists: cameras (`ZedRigSource`), SVO2 files (`SvoRigSource`), simulation (`RunDirSource`) |
| **Pick** | Takes every set or every second one | **missing** |
| **Match** | Puts the images of one instant together | exists (`FrameAssembler`; `SvoRigSource` has its own) |
| **Queue** | Between two threads. When full: drop the oldest and count it (live), or wait (replay) | exists (`BoundedQueue`) |
| **Track, estimate** | cuVSLAM, then the estimator with IMU and wheel speed | exists |
| **Record** | The cameras' video to SVO2, on the video encoder | exists as its own program (`rigloc_zed_record`); **missing in the localizer** |
| **Pack** | SVO2 files into the bag and back, unchanged | exists (`rig_bag.py`) |

![One pipeline, two sources](assets/rig-image-pipeline/chart-1.svg)

**How Pick chooses.** Each camera counts its frames from the stamps: the step from the previous
frame, divided by 1/60 s and rounded, is added to the count. Even counts are taken.
- A lost frame advances the count by two, so the choice stays regular.
- The count starts at the first matched set, so all three cameras take the same instants.
- Frames that are not taken are never rectified. At replay they still have to be decoded, because
  the video codec needs them for the following ones.
- IMU and wheel samples are never skipped.

## 3. Record

**As it runs today,** one lane per device, every transfer numbered:

![Recording: devices and transfers](assets/rig-image-pipeline/record.svg)

1. The ZED SDK writes one SVO2 file per camera: H.265, both lenses in one picture, IMU at 200 Hz,
   calibration. About 16 MB/s together.
2. `ros2 bag` writes the lidar, the wheel speed and the car's reports. No image passes through ROS.
3. After the stop, `rig_bag.py` copies the SVO2 records unchanged into the bag. An SVO2 file is an
   MCAP file itself, so nothing is converted.

**The SVO2 files are merged into the bag after the stop.** One file per drive is easier to
keep complete. It took 7.3 s for a 66 s recording, and the files come back with the same SHA-256.
Merging during the recording would add load exactly when it matters.

**Limit the exposure time.** Nothing sets it today. At 3 m/s the car moves 1.5 cm in 5 ms. The SDK can
cap the automatic exposure (`AUTO_EXPOSURE_TIME_RANGE`); 5 ms is a starting value to try in the
corridor's light.

## 4. Replay

**As it runs today,** from the packed file to the position:

![Replay: devices and transfers](assets/rig-image-pipeline/replay.svg)

- **For localization:** the bag's SVO2 files, through the SDK, in the localizer. The SDK decodes on the
  video decoder and rectifies on the GPU, as it does live.
- **For viewing:** the unmodified ZED ROS 2 wrapper plays the same files (`rig_play.py`). In our test
  7 % of its images did not reach a listener, so no measurement uses it.

**It is fast enough (2026-12-25, standing car):** the SDK alone decoded and rectified all three files at
152-161 fps. With tracking, 64 s of video took 51 s, so about 1.25 times real time at 60 fps.

**Why not the wrapper's topics or NITROS for localization:**

| Route | Copies of each image on the way to the tracker | Verdict |
|---|---|---|
| **SDK in the localizer** | none | chosen |
| Wrapper, separate programs | several, through CPU memory | viewing only |
| Wrapper, same process | two: the wrapper takes CPU images and clones them, then back up to the GPU | no gain |
| Wrapper with NITROS | one, on the GPU | needs Isaac ROS 3.2, not installed here; [Isaac ROS 5 removed NITROS](https://docs.stereolabs.com/docs/integrations/isaac-ros/) |

If another GPU program needs the images one day, Autoware's `cuda_blackboard` is the first thing to
try: it is installed, has an image type, and our lidar filters use it already. Like NITROS, it
only works inside one process.

## 5. Live

![Live run: who holds what](assets/rig-image-pipeline/chart-2.svg)

- **The rig localizer** holds the cameras, so AutoSDV's own ZED launch stays off.
- **The recording** always has all 60 frames per second, also when the localizer uses 30. Every live run
  can then be replayed at both rates.
- **NDT** runs beside it with its own speed input (`gyro_odom`: wheel speed and gyro). Both share the
  wheel and the gyro, so tape marks on the floor stay the independent check.
- **Live and replay will not give exactly the same numbers.** The recorded video is compressed with
  loss, live runs can drop sets, and a wheel speed can arrive late. How much this changes is to be
  measured, by replaying a live run.

### Live beside NDT (`just rig compare`)

![What just rig compare runs](assets/rig-image-pipeline/compare.svg)

One launch file, `rig_compare.launch.xml`, runs the tracker and NDT at the same time and draws both paths
in one RViz (2027-01-01, HD1080 at 60 fps; so far with the car standing, not yet driven).

- **What the two share:** the rear camera's gyro and the wheel speed, nothing else. The tracker doesn't use
  the map, and its motion estimate doesn't go to Autoware. An error in the gyro or the wheel speed moves
  both paths, so the gap between them may not show it.
- **Why the tracker passes the IMU on:** it holds the cameras (principle 2), so Autoware can't open one.
- **Recorded:** the tracker's logs, both paths, the cameras' video and the raw lidar (`record:=false`: without the last two).
  `just rig replay` runs such a drive through the code as it is now, and compares the result with the drive:

![Record once, replay as often as you like](assets/rig-image-pipeline/compare-replay.svg)

How to run it and every setting: [the guide](../guides/rig-compare.md). The drawings are made by
[`compare.py`](assets/rig-image-pipeline/compare.py).

## 6. Which rate for 3 m/s

![Distance between two frame sets at 3 m/s](assets/rig-image-pipeline/chart-3.svg)

Tracking breaks when the near road moves too far between two sets. **30 fps should be enough for 3 m/s
by distance:** 10 cm per set, less than the 13.9 cm that works in simulation. 60 fps halves it. Both
are calculations; drives decide (M3).

**The GPU favours 30 fps:**

![GPU load, upper estimate](assets/rig-image-pipeline/chart-4.svg)

- **Measured at 60 fps** beside the lidar filters, without NDT: half of the sets took under 8 ms, but
  5 % took over 17 ms, with 16.7 ms available.
- **At 30 fps** there are 33 ms. So live starts at 30, and moves to 60 only if M3 shows that 3 m/s needs it.

## 7. Resolution (deferred)

**Which resolution is enough for 3 m/s is not known.** The test waits for the change
of the capture card (ZED Link Quad).

**The camera's own modes** (asked from the SDK for the ZED X Mini): SVGA 960x600 at 15, 30, 60 or
120 fps; HD1080 (1920x1080) and HD1200 (1920x1200) at 15, 30 or 60 fps. Only these are considered.

| At 3 m/s | SVGA | HD1080 / HD1200 |
|---|---|---|
| Road 1 m away, motion between two sets at 60 / 30 fps | 15 / 29 pixels | 29 / 58 pixels |
| The same road, blur at 5 ms exposure | 4.4 pixels | 8.7 pixels |
| Stereo depth error at 3 m / 5 m, if matching is good to 0.25 pixels | 0.12 / 0.34 m | 0.06 / 0.17 m |
| Six grey images at 60 fps | 207 MB/s | 746 / 829 MB/s |
| Tracking time per set (median, simulated images, 4 s) | about 10 ms | 15-16 ms |

The first four rows are calculated. HD sees depth better, but costs about four times the pixels
and leaves almost nothing of the 16.7 ms per set at 60 fps.

- **HD at 60 fps may not be possible with the present wiring.** All three cameras share one half of the
  capture card. Stereolabs' forum answers give [30 fps for up to four cameras on one connector](https://community.stereolabs.com/t/zed-link-duo-quad/9747)
  and [60 fps on the Quad with two per connector](https://community.stereolabs.com/t/zed-x-with-duo-capture-card/10632).
  Ours run SVGA at 60 fps all the same; HD at 60 was not tried.
- **No recording can answer it yet.** All rig recordings are of a standing car, and the older drive
  bags on the car hold no camera images.
- **The new card removes the link's limit, not the GPU's.** At HD, tracking alone takes 15-16 ms of the 16.7 ms
  per set at 60 fps, before the lidar filters and NDT. So HD live probably means 30 fps.
- **To repeat after the change:** all three cameras open, sync within 1 ms, no lost frames for 10 minutes, at SVGA
  first and then at HD. Recording HD also writes more to the disk, which is not measured.
- **How to decide:** drive the course at HD, if it streams, and at SVGA, and score both
  against NDT. A larger resolution is worth it only if the drift falls clearly and tracking still fits.

## 8. What the review found

| | Finding | Change |
|---|---|---|
| 1 | Recording and tracking are two programs, and only one can open the cameras. A live run can't be recorded | Switch on the SDK's recording inside `ZedRigSource`. **Untested, and the design depends on it:** try it first |
| 2 | There is no way to run at 30 fps on a 60 fps recording | Add Pick to both sources |
| 3 | The live source rectifies every frame before anything decides whether it is needed | Pick before rectifying |
| 4 | The estimator makes one state per N frames (`every`), so 30 fps with the 60 fps setting would halve its rate without a word | Configure states per second and derive N |
| 5 | `autoware_localization.launch.xml` gives the rig's speed to NDT's filter, so NDT is not independent | Use `gyro_odom`; the localizer publishes a camera's IMU for it, since nothing else can read the cameras |
| 6 | Nothing limits the exposure time | A setting, used by the recorder and the localizer |
| 7 | The debug view copies whole images to the CPU on the tracking thread | Fine at a few images per second; off when measuring |

**What would change the design:**
- The SDK can't record and give images at 60 fps in one program without losing frames. Then record
  through its encoded packets (`retrieveEncodedStreamPacket`), or drop recording from live runs.
- 30 fps drifts too much at 3 m/s and 60 fps doesn't fit beside NDT. Then the lidar filters come
  first: more than half of their GPU time went into sorting.

## 9. Order of the work

![Roadmap](assets/rig-image-pipeline/chart-5.svg)

The milestones, the course and the pass marks are in [roadmap 17](../roadmap/17-rig-localization.md); progress is
tracked in [issue 17](https://github.com/NEWSLabNTU/AutoSDV/issues/17). Three things come before the rest:

- **Tracking and recording in one program for a minute,** because the design depends on it. It needs no driving.
- **Pick** (60 or 30 fps) and states per second in the estimator's configuration.
- **The recorder on a busy disk:** heavy extra writes made the camera service fail once
  ([manual, 3i](https://github.com/NEWSLabNTU/rig_localization/blob/main/docs/rig-car-manual.md#3i-recording-everything-load)).

**Decided with this design:** the target speed is 3 m/s, "simulation" means a replay, and live tests save
the video.

## 10. Open questions

- **When the capture card is changed.** The resolution test waits for it.
- **The pass mark.** 2 % drift against NDT is still a proposal. On an 11 m stretch that is 22 cm, close to
  what NDT itself may be off by, so it should be judged over whole loops.
- **Who drives,** and whether 3 m/s in the corridor is safe with people around.
- **CUDA NDT's time per scan on car C.** 5 ms is its package's figure.
