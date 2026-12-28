# 17. Camera localization with the three-ZED rig

**Status:** M1 in progress (2026-12-28): recording works standing still, nothing has been driven yet.
**Progress, item by item:** [issue 17](https://github.com/NEWSLabNTU/AutoSDV/issues/17).
**Design:** [The camera rig's image pipeline](../design/rig-image-pipeline.md).
**Code:** [rig_localization](https://github.com/NEWSLabNTU/rig_localization), planned as a submodule here
([roadmap 16, phase 5](16-autoware-drift/5-cameras-and-estimator.md), item 5.5).

**Goal:** localize car C from three ZED X Minis at **3 m/s or more**, live. Localization here means the
position and heading **relative to where the car started**, not a position in a map. The lidar is not
fused with the cameras: CUDA NDT in the lab 3 map is the reference they are measured against.

![Roadmap](../design/assets/rig-image-pipeline/chart-5.svg)

## Milestones

| | Milestone | Done when |
|---|---|---|
| **M1** | **Record:** cameras at 60 fps, lidar and wheel speed in one bag | 10 minutes standing and one slow drive pass the recording checks |
| **M2** | **Replay:** the bag through the rig localizer at 60 or 30 fps, and through NDT | The same bag gives the same result twice, at both rates |
| **M3** | **Choose the rate and the resolution:** drives at 1.4, 2 and 3 m/s, replayed at both rates | The lowest rate that passes the drift check at 3 m/s is known |
| **M4** | **Live, slow** (about 1.4 m/s): localizer, NDT, view and recording together | 99 % of the frame sets are tracked before the next one arrives, over 5 loops in a row |
| **M5** | **Live at 3 m/s** on the straights | 5 runs in a row pass the localization checks |

15 km/h is set aside until 3 m/s works.

## Checks

**Recording** (`rig_record_check.py` reads the recorded files, not the live counters):

| Check | Pass |
|---|---|
| Camera frame sets | at least 99.9 %, no gap over 33 ms |
| Sync between the three cameras | within 1 ms |
| Lidar scans | at least 99.9 %, evenly spaced |
| Camera clock against lidar clock | within 1 ms |
| Over the 10 minutes | no slowdown from heat or the disk |

**Localization** (the marks are proposals, not decided):

| Check | Pass |
|---|---|
| Drift against NDT | at most 2 % of the distance, over whole loops |
| 10 m straight | within 2 % of a tape measure |
| A full circle | ends within 3° of its starting heading |
| First loop | ends within 2 m of the start |
| Mounting on a level floor | the tilts agree within 0.5° |

NDT is the reference, not the truth: it can slip along a plain corridor. Tape marks at the start and the
corners are the independent check.

## Where it stands (2026-12-28, all with the car standing)

- **Cameras:** three, synced within 1 ms, 36,005 of 36,006 frame sets in 10 minutes at 60 fps.
- **Lidar:** 6004 of 6004 scans in 10 minutes, filtered on the GPU.
- **Everything together:** six runs of 1 minute, no lidar scan and, after the first 0.1 s, no camera frame lost.
  One run failed because the lidar lost its clock lock.
- **In the way of 10 minutes:** that lock, and other programs writing to the disk. With 250 MB/s of extra writes
  the camera service failed once.
- **Replay:** the same bag tracked twice gives the same result, 1.25 times faster than real time.
- **Simulation only:** 0.3-0.6 % drift per 100 m at 5 km/h and 10 fps. At 3-8 m/s and 10 fps tracking failed.

## The course

The lab 3 corridor loop, with team 1's map (the `lab3` branch of its AutoSDV fork, `lab3/map/`, commit `bea2834`;
the map on its `final` branch is a different one).

- **Shape:** 97.4 m around, four straights of 20-22 m, flat floor.
- **3 m/s fits only on the straights:** speeding up and braking at 1 m/s² takes 9 m, which leaves 11-13 m,
  about 4 s, at full speed.
- **To check:** the map was made before car C's lidar position was measured, and its floor is 0.2-0.4 m below its
  zero height, so NDT's start height has to match.

## Known limits

- Wheel speed comes from one rear wheel: in turns it differs from the car's own speed, by about 13 % at a 1 m
  turning radius. It reads positive when rolling backwards.
- Steering has no sensor: `steering_status` is the smoothed command.
- The lidar's height on car C is a guess until it is checked on a level floor.
