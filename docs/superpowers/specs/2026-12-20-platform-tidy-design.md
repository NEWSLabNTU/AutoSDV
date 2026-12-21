# AutoSDV platform tidy: course split and Autoware-convention layout

Date: 2026-12-20. Status: design, for approval.

## Intent

AutoSDV served a one-semester university course (Labs 0-3 and a final
project) from September to December 2026. Course work landed in this
repository under course names: `src/lab/`, a top-level `lab3/`,
`scripts/testing/lab2/`, `just lab2|lab3|coach`, `docs/guides/lab*.md`, and
course wording in otherwise generic files (468 tracked files match). The
launch package also drifted from Autoware's layout: copied configs at
non-Autoware paths, renamed component launch files, and an RC "profile"
switch outside Autoware's conventions.

Goal: AutoSDV reads as a generic small-vehicle Autoware platform that an
Autoware developer can navigate by convention, with what the course taught
us kept as platform knowledge. Course-only material lives in the course
repository (`~/repos/ntu-sdv-course`), which owns everything course-shaped.

## Goals

1. **No course content in AutoSDV.** No labs, parts, teams, TAs, students,
   handouts, grading, submissions or course names in paths, package names,
   recipes, launch files, configs, docs or comments. `NEWSLabNTU` (the
   GitHub organisation) stays. "Course" meaning a driven route is renamed
   ("route" or "track") where it would read as the university course.
2. **Course-only material moves to `ntu-sdv-course`** and keeps working
   there against a pinned AutoSDV commit.
3. **Reusable work stays**, under Autoware-style package names in the right
   `src/<component>/` folder.
4. **`autosdv_launch` follows the `autoware_launch` fork model.**
5. **RC-car planning/control parameters follow `vehicle_model`.**
6. **A lessons document** records what the deployment taught us, in
   platform terms.

## Non-goals

- Rewriting git history. Reference solutions already published stay in
  history; this design only stops shipping them.
- Upgrading Autoware (the 1.5.0 default stays; the 2.1.0 track is separate).
- Changing node behaviour beyond what renames and moves force, with one
  deliberate exception: the car's default planning/control parameters
  become the RC set (see 2).
- Tidying `docs/superpowers/` history (past plans/specs stay as records;
  only course-only ones move, see Docs).

## Anti-goals

- A tidy tree that no longer builds, launches, or replays: `just build`,
  `just test`, `just demo run-headless`, `just sim planning`, `just sim rc`
  and the car launch must work after every step.
- A course repository that silently breaks: its recipes must run against
  the pinned AutoSDV commit they name.
- Keeping TA answer code in AutoSDV under a new name.

## Decisions (made with the user)

- Course-only material goes to `ntu-sdv-course`.
- Lands on `develop` directly, now: every team pins an AutoSDV commit.
- **The tidy finishes on 1.5.0 first.** `feature/autoware-2.1.0` is rebased
  onto the tidied `develop` afterwards, as separate work.
- `autosdv_launch` uses the **fork model**: Autoware's paths and file names,
  every file `autoware_launch` ships present, edited in place.
- **Pure pursuit stays** in AutoSDV as an optional tracker for the waypoint
  follower. The **stock Autoware planner stays the default** stack.
- **RC parameters follow `vehicle_model`** (approach 1 below).
- **The RC values become the car's default.** `vehicle_model:=autosdv_vehicle`
  (every car instance, `sim`, `twin`, `just sim rc`) runs the RC set, which is
  what Lab 3 and the final project drove with. Stock values remain only
  through `vehicle_model:=sample_vehicle` (replays, the planning simulator).

## Approaches considered

Config layout:
1. *Fork model* (chosen): full `autoware_launch` tree at its paths, edited in
   place. Upgrades are path-for-path diffs; familiar to Autoware users. Cost:
   carries unchanged files.
2. *Overrides only* at Autoware's paths: smaller, but every override needs
   a `*_param_path` argument wired by hand, which is error-prone.
3. *Rename only*: does not meet the convention goal.

RC profile switch:
1. *Parameters follow `vehicle_model`* (chosen): the RC car's planning and
   control overrides live in its vehicle description package, at Autoware's
   sub-paths, and are passed wherever the vehicle provides one, as Autoware
   already does for `vehicle_info.param.yaml`. The car cannot be launched
   with the wrong set by forgetting a flag.
2. *Preset file* (`planning_preset:=rc`), like `planning_module_preset`:
   all in one package, but needs a flag on the car, as today.
3. *Two trees*: duplicates everything; rejected.

## Design

### 1. `autosdv_launch` as an `autoware_launch` fork

- `config/` mirrors `/opt/autoware/1.5.0/share/autoware_launch/config`
  path for path. Missing upstream files are copied in; the 61 copies that
  are identical today stay; the 37 modified ones stay at their paths.
- AutoSDV-only configs (diagnostics graphs, perception presets, indoor NDT,
  waypoint follower) go under the matching component folder with an
  `autosdv_`-free descriptive name, e.g.
  `config/system/diagnostics/waypoint_follower.yaml`.
- `launch/components/` uses Autoware's names:
  `tier4_{control,map,perception,planning,system,localization,autoware_api}_component.launch.xml`,
  carrying today's `autosdv_*_component` content. AutoSDV-only components
  (`dead_reckoning`, `map_container_*`, `jetson_system_monitor`,
  `model_vehicle_interface`) keep descriptive names without the `autosdv_`
  prefix.
- Top-level launches follow `autoware_launch`'s names:
  `autosdv.launch.yaml` (car), `logging_simulator.launch.*`,
  `planning_simulator.launch.*`; `autosdv_autoware.launch.xml` becomes the
  `autoware.launch.xml` equivalent. The fork covers `autoware_launch`'s
  `config/` and `launch/`, so `autosdv_launch` stops depending on
  `autoware_launch` at run time. Old names are removed, not aliased
  (teams pin commits). Course-only launches move out (see 3).
- Each modified upstream file carries a one-line header naming the
  upstream file and what AutoSDV changed, so a reader and an upgrade diff
  agree. A script `scripts/launch/diff-autoware-launch.sh` lists
  identical / modified / AutoSDV-only files against the installed
  `autoware_launch`.
- `src/localization/tier4_localization_launch` (a hand copy) becomes a fork
  submodule (`NEWSLabNTU/autoware_universe`-style or a dedicated fork repo)
  on a tracked `autosdv-1.5.0` branch, per CLAUDE.md's submodule rules.

### 2. RC parameters follow `vehicle_model`

- `config/planning_rc/` and `config/control_rc/` dissolve. Their files move
  to `autosdv_vehicle_description/config/{planning,control}/...`, at the
  same sub-path the stock file has under `autoware_launch/config/`.
- The top-level launch resolves each such parameter path as: the vehicle
  description's file if it exists, else `autosdv_launch`'s. One small launch
  helper does the existence check, so the rule is written once.
- `planning_profile` and `control_profile` arguments are removed. The car
  (`vehicle_model:=autosdv_vehicle`) gets RC values everywhere it runs: the
  car instances, `sim`, `twin` and `just sim rc`. Today these default to
  stock and only Lab 3 and the twin pass `planning_profile:=rc`, so this is a
  behaviour change for plain `just launch` and `just sim rc`, and the
  verification below checks it. `sample_vehicle` replays get stock values.
- Only files whose values differ from stock move. Copies kept in
  `planning_rc/` only so teams could tune them are dropped. Switches that
  today follow the profile (e.g. enabling the start planner) follow the
  same vehicle rule.
- `autosdv_vehicle_launch` is a submodule: its commits push first, then the
  pin (lockstep).

### 3. Course split

Moves to `ntu-sdv-course` (destination: a colcon/just tree inside that
repo; exact folder is the builder's call, stated in its plan):
- `lab3/`, `scripts/testing/lab2/` (minus the generic keeps below),
  `just/lab2.just`, `just/lab3.just`, the pursuit half of `just/coach.just`.
- From `autosdv_waypoint_lab`: `part1/`, `stub/`,
  `reference/speed_pid_part1.py`, grading/audit/submission/bag tooling,
  `uturn.py`, `straight.py`, `faulty_path_tracker.py`, `config/courses/lab2_*`,
  `config/part1/`, lab defaults and reference yamls, lab RViz/PlotJuggler
  files.
- From `autosdv_coach_lab`: coach/virtual-coach/pursuit/tracker code,
  `stub/`, `reference/cruise_controller.py`, `faulty_speed_controller.py`,
  `speed_csv.py`.
- From `autosdv_lab3`: `grade.py`, `alignment.py`, team/run metadata,
  classroom-loop route/sim-lap fixtures, `lab3_*` launches.
- From `autosdv_rc_sim`: `grade.py`, its tests,
  `reference_speed_controller.yaml`, the grading model variants in
  `vehicle.yaml`, `scripts/testing/rc_sim/calibrate.py`.
- `CoachState`, `PursuitDebug` messages; `coach_pursuit*`,
  `lab2_part1_sim`, `lab2_vehicle_gate` launches; `autosdv_pursuit_*`
  components; `*-pursuit.yaml` diagnostics.
- The Lab 2 Part 1 overlay workflow whole: the team vehicle-model overlay
  build, `submission.py`, `just sim grade`, the `src/lab2_vehicles`
  ignore entry. The course repo builds team packages against a pinned
  AutoSDV.
- Course-only docs: `docs/guides/lab*.md` (after the generic content below
  is rewritten), `docs/design/{coach-cruise-lab,lab2-part1-sim-design,lab2-team-vehicle-models}.md`,
  `docs/roadmap/{9-workshop-laptop-onboarding,12-student-container}.md`,
  `docs/superpowers/plans/2026-10-18-lab2-*.md`,
  `docs/superpowers/specs/2026-09-20-autosdv-base-image-and-lab0-design.md`.

The course repo gains its own recipes for these (same verbs as today, e.g.
`just lab2 sim`) that call AutoSDV's generic recipes and its own packages,
overlaying a pinned AutoSDV workspace.

### 4. What stays, renamed

| From | To | Folder |
|---|---|---|
| `autosdv_waypoint_lab` (path publisher, tracker host, localization monitor, steering calibration, kinematic bench, `hall_demo` route) | `autosdv_waypoint_follower` | `src/planning/` |
| pure pursuit (`reference/path_tracker.py`) | `autosdv_waypoint_follower.pure_pursuit`, an optional tracker | same |
| `autosdv_coach_lab` bench plant, `sim_pose_init`, `drive_gear_hold` | `autosdv_vehicle_bench` | `src/simulation/` |
| `autosdv_coach_lab` calibration, speed-step planner | `autosdv_vehicle_calibration` | `src/vehicle/` |
| `autosdv_lab3` GLIM, point cloud I/O, bag/lanelet checks, localization report | `autosdv_map_tools` | `src/map/` |
| `autosdv_lab3` indoor NDT/filter yamls | `autosdv_launch/config/localization/...` | — |
| `autosdv_lab_msgs` `WaypointProgress`, `TrackerDebug` | `autosdv_planning_msgs` | `src/planning/` |
| `src/sim/autosdv_rc_sim` (minus grader) | `autosdv_rc_sim` | `src/simulation/` |
| `scripts/testing/lab2/` `align_bench.py`, `synthetic_camera/`, `waypoint_preflight.py`, `health.py` | generic names | `scripts/testing/localization/` and `scripts/testing/drive/` |
| `just coach` calibration recipes, `just lab2 steer-cal` etc. | `just calibration ...`, `just waypoint ...`, `just map ...` | `just/` |
| `docs/guides/lab3-tuning.md`, `lab2-field-calibration.md`, generic parts of `rc-sim.md` | `planning-rc-tuning.md`, `vehicle-calibration` (merged), `rc-sim.md` | `docs/guides/` |

`src/sim/` and `src/lab/` disappear. `autosdv_aruco_localization` and
`autosdv_marker_survey` stay put; only wording changes. Coupling the move
must fix (from the survey): `autosdv_launch` and `autosdv_rc_sim`
dependencies on the lab packages, `rc_sim`'s import of the bench plant,
`just bag map` calling `autosdv_lab3`, `just sim grade`,
`scripts/aruco_map/test_survey_align.py`'s package-name guard, `.gitignore`,
`.packignore`, `setup/autosdv_setup/registry.py`.

### 5. Wording sweep

Every remaining match of
`lab ?[0-3]|lab[23]|Lab [0-3]|\bcourse\b|NTU (?!Lab)|grading|grader|team[0-9]|handout|Part [12]|coach|student|\bTA\b`
outside `NEWSLabNTU` and `docs/superpowers/` history is rewritten or
removed, including CLAUDE.md, READMEs, launch/config comments, `docker/`,
`setup/`, `versions.yaml`, `demo/`. A CI-runnable check
(`scripts/testing/no_course_terms.sh`) fails on new matches, with an
allow-list for `NEWSLabNTU` and history docs.

### 6. Lessons document

`docs/reports/small-vehicle-deployment-lessons.md`: what a fleet of small
cars running Autoware 1.5.0 for a semester taught us, by component
(vehicle interface and ESC/servo, wheel speed, steering ratio,
localization indoors, planning/control on a 0.32 m-wheelbase car, the
speed limit and MRM, simulation fidelity, CUDA/toolchain, fleet
operations), each item with the evidence (commit, report, known defect)
and its current status. Built from git history Sep-Dec 2026,
`docs/known-config-defects.md`, `docs/reports/`, and the guides being
retired. No course wording.

### 7. Forks and branches

- Our fork submodules (`autoware_individual_params`,
  `autosdv_vehicle_launch`) are in scope for the wording sweep and the RC
  move; the no-course-terms check covers them. Each pushes before its pin.
- `autosdv_vehicle_launch` gets a new `autosdv-1.5.0` branch from today's
  `autosdv-1.5.0-wheel-speed` tip, recorded in `.gitmodules`; the old branch
  is kept.

## Constraints

- CLAUDE.md submodule lockstep (submodule push before pin; branch, not
  detached HEAD); linear history on `develop`; no force push.
- Never move released tags (`lab2-v1`, `lab2-v2`, `lab2-v2.1`, `lab3-*`).
- Course repo work follows that repo's own conventions.
- Temporary files under `./tmp`.

## Verification (each step)

`just build`; `just test`; `just demo run-headless` (localization unchanged
vs a run before the step); `just sim planning` reaches a goal;
`just sim rc` drives, on the RC parameter set (check a moved value, e.g.
the velocity smoother's resampling interval, in the running node);
`just sim planning` and replays still load stock values; `scripts/launch/diff-autoware-launch.sh` clean apart
from intended modifications; the car launch resolves (dry run with
`vehicle_id:=sim`); the no-course-terms check passes; the course repo's
moved recipes run against the new AutoSDV pin.

## Calls made during review (not discussed with the user)

- Only differing RC files move; profile-following switches follow the
  vehicle rule (2).
- Fork submodules are swept too, with lockstep pushes (7).
- New `autosdv-1.5.0` branch in `autosdv_vehicle_launch` (7).
- The fork covers `config/` and `launch/`, dropping the `autoware_launch`
  run-time dependency (1).
- Lab 2 Part 1's overlay workflow moves out whole (3).

## Left to the builder

Ordering of steps (suggested: split course material out first, then
rename/move reusable packages, then the launch fork, then the profile move,
then wording and lessons), the course repo's folder layout, the exact launch
helper for parameter-path resolution, and the fork repository name for
`tier4_localization_launch`.
