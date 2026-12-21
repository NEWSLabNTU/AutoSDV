# Platform Tidy Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** AutoSDV with no course content, reusable course work under Autoware-style packages, `autosdv_launch` as an `autoware_launch` fork, and RC planning/control parameters chosen by `vehicle_model`.

**Architecture:** Course-only files are archived in `ntu-sdv-course` next to a pin of the last pre-tidy AutoSDV commit, which still contains everything they need. AutoSDV then drops them, renames what stays, forks `autoware_launch`'s `config/` and `launch/` into `autosdv_launch`, and moves the RC overrides into `autosdv_vehicle_description` behind one resolver function.

**Tech Stack:** ROS 2 Humble, Autoware 1.5.0 (`/opt/autoware/1.5.0`), colcon, ament_cmake/ament_python, just, bash, pytest.

**Spec:** `docs/superpowers/specs/2026-12-20-platform-tidy-design.md`

## Global Constraints

- Work on `develop` directly; linear history (`git pull --rebase`); no force push; add files by name.
- Submodule lockstep: commit on the tracking branch (never detached HEAD), push the submodule, then commit and push the pin. Both fork submodules are currently detached: check out their branch first.
- Never move released tags (`lab2-v1`, `lab2-v2`, `lab2-v2.1`, `lab3-*`).
- Temporary files under `./tmp`. Never search `/` or `$HOME` broadly.
- Kill launched stacks by PGID only.
- Old launch/package/recipe names are removed, not aliased.
- Commit trailer:
  ```
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_01U3R52UUKvHutvdbTidpiDT
  ```
- After every task: `just build` succeeds and `just test` has no new failures versus the Task 1 baseline.

## Review Focus

1. A launch file still `find-pkg-share`s a removed package (`autosdv_waypoint_lab`, `autosdv_coach_lab`, `autosdv_lab3`, `autosdv_lab_msgs`): builds pass, launch dies at run time. Task 4–6 each end with a `git grep` for the old name returning nothing, plus a launch dry run.
2. `vehicle_model:=sample_vehicle` (logging simulation, planning simulator) must keep stock values after Task 8; a resolver that falls through to the vehicle package unconditionally would hand it RC values. Test `test_sample_vehicle_falls_back` in Task 8.
3. A vehicle model whose `_description` package is not installed at all (a team's own model): resolver must fall back, not raise. Test `test_unknown_vehicle_falls_back` in Task 8.
4. The course repo's delegated recipes must still run after AutoSDV develop moves on: they run in a checkout of the pinned commit, never in the live tree. Task 2 step verifies `just lab2` lists recipes from the pin.
5. Fork submodule wording edits pushed without their pin, or a pin to a detached commit. Task 10's final step runs `git submodule status --recursive | grep '^+'` and checks each fork's `HEAD` is on its `.gitmodules` branch.

---

### Task 1: Baseline and checking tools

**Files:**
- Create: `scripts/testing/no_course_terms.sh`, `scripts/testing/test_no_course_terms.sh`
- Create: `scripts/launch/diff-autoware-launch.sh`
- Create: `tmp/tidy-baseline/` (untracked)

**Interfaces:**
- Produces: `scripts/testing/no_course_terms.sh [PATH...]` — prints `file:line:match` for each hit, exits 1 on any hit, 0 on none. Default paths: tracked files of the repo and of `src/param/autoware_individual_params`, `src/vehicle/autosdv_vehicle_launch`. Pattern (Perl regex, case-insensitive except `TA`): `lab ?[0-3]\b|\blab[23]\b|\bcourse\b|NTU(?! ?Lab)|grading|grader|team[0-9]|handout|\bPart [12]\b|coach|student|\bTA\b`. Allow-list: `NEWSLabNTU`, anything under `docs/superpowers/`, the script and its test.
- Produces: `scripts/launch/diff-autoware-launch.sh` — walks `$(ros2 pkg prefix autoware_launch)/share/autoware_launch/{config,launch}` against `src/launcher/autosdv_launch/{config,launch}`, prints three sections `IDENTICAL`, `MODIFIED`, `MISSING`, then `AUTOSDV-ONLY`; exits 1 if `MISSING` is non-empty.

- [ ] **Step 1: Record the baseline.** `just build 2>&1 | tail -3 > tmp/tidy-baseline/build.txt`; `just test > tmp/tidy-baseline/test.txt 2>&1`; `just demo run-headless tidy-base` and copy its report to `tmp/tidy-baseline/demo.txt`. Expected: build passes; note the test failure list (that list is the "no new failures" reference).
- [ ] **Step 2: Write `test_no_course_terms.sh`**: creates `tmp/nct/` with files `a.md` ("Lab 2 grading"), `b.md` ("NEWSLabNTU route"), `docs/superpowers/c.md` ("Lab 3"); asserts the script on `tmp/nct` exits 1 and reports `a.md` only.
- [ ] **Step 3: Run it.** Expected: FAIL, script missing.
- [ ] **Step 4: Write `no_course_terms.sh`** (bash + `grep -P`).
- [ ] **Step 5: Run the test.** Expected: PASS. Then run the script on the repo and save the count to `tmp/tidy-baseline/terms.txt` (expect several hundred hits).
- [ ] **Step 6: Write `diff-autoware-launch.sh`** and run it; save output to `tmp/tidy-baseline/launch-diff.txt`. Expected: the counts reported in the spec (≈61 identical, 37 modified, many missing).
- [ ] **Step 7: Commit** both scripts and the test (`Add course-term and autoware_launch diff checks`).

### Task 2: Archive course material in `ntu-sdv-course`

**Files (in `~/repos/ntu-sdv-course`):**
- Create: `2026/autosdv/README.md`, `2026/autosdv/justfile`, `2026/autosdv/AUTOSDV_COMMIT`
- Create: `2026/autosdv/archive/` — copies, at their AutoSDV-relative paths, of every course-only path listed in spec §3 (including the Lab 2 Part 1 overlay workflow and the course docs).

**Interfaces:**
- Produces: `AUTOSDV_COMMIT` holding the full hash of AutoSDV `develop` at the start of this task (after Task 1's commit is pushed).
- Produces: `just` in `2026/autosdv/` with recipes `checkout` (clone/worktree AutoSDV into `2026/autosdv/autosdv/` at `AUTOSDV_COMMIT`, gitignored) and a pass-through `run *ARGS` that executes `just ARGS` inside that checkout, so `just run lab2 sim` is today's `just lab2 sim`.

Ruling (spec leaves the folder to the builder): the pinned commit already contains every course file at its working path, so the course repo pins it and delegates rather than rebuilding a colcon overlay; `archive/` keeps the files readable without a checkout.

- [ ] **Step 1:** Push AutoSDV `develop` (Task 1). Write its hash to `AUTOSDV_COMMIT`.
- [ ] **Step 2:** Copy the spec §3 list into `archive/` with `git -C ~/repos/AutoSDV archive <commit> <paths> | tar -x -C archive/`.
- [ ] **Step 3:** Write `justfile`, `README.md` (what each former recipe is, how to run it), and `.gitignore` entry for `2026/autosdv/autosdv/`.
- [ ] **Step 4: Verify.** `cd 2026/autosdv && just checkout && just run --list lab2`. Expected: the `lab2` recipe list from the pin.
- [ ] **Step 5: Commit and push** the course repo (`AutoSDV course tooling: archive and pinned runner`).

### Task 3: Remove course-only material from AutoSDV

**Files:**
- Delete: `lab3/`, `just/lab2.just`, `just/lab3.just`, the pursuit/coach recipes of `just/coach.just` (keep `record-cal`, `speed-steps`, `fit-motor`, `export-speed-csv`, `braking-report`, `detector-report` for Task 5), course files of `scripts/testing/lab2/` (all except `align_bench.py`, `synthetic_camera/`, `waypoint_preflight.py`, `health.py` and their tests), `scripts/testing/rc_sim/calibrate.py`.
- Delete from `src/launcher/autosdv_launch/launch/`: `coach_pursuit*.launch.xml`, `lab2_part1_sim.launch.xml`, `lab2_vehicle_gate.launch.xml`, `components/autosdv_pursuit_*`; delete `config/system/diagnostics/*pursuit*.yaml`.
- Delete the course docs of spec §3; delete `just sim grade` and `just sim make-track` if they only serve grading; delete `src/lab2_vehicles` from `.gitignore`/`.packignore`; drop `submission.py` callers.
- Modify: `justfile` (`mod` lines), `setup/autosdv_setup/registry.py`, CLAUDE.md command sections.

- [ ] **Step 1:** Delete with `git rm` by name. Remove `mod lab2`, `mod lab3` from `justfile`.
- [ ] **Step 2: Verify.** `just --list` parses; `git grep -nE 'lab2\.just|lab3\.just|coach_pursuit|lab2_part1_sim|lab2_vehicle_gate|submission\.py|lab2_vehicles'` returns only `docs/superpowers/` hits. `just build`, `just test`: no new failures beyond deleted tests.
- [ ] **Step 3: Commit** (`Move course-only material to ntu-sdv-course`).

### Task 4: `autosdv_planning_msgs` and `autosdv_waypoint_follower`

**Files:**
- Move: `src/lab/autosdv_lab_msgs` → `src/planning/autosdv_planning_msgs` (keep `WaypointProgress.msg`, `TrackerDebug.msg`; delete `CoachState.msg`, `PursuitDebug.msg`).
- Move: `src/lab/autosdv_waypoint_lab` → `src/planning/autosdv_waypoint_follower`, keeping `path.py`, `path_tracker_node.py`, `tracker_api.py`, `waypoint_path_publisher_node.py`, `localization_monitor_node.py`, `steer_cal.py`, `kinematic_bench.py`, `bench_straight_driver_node.py`, `record.py`, `config/courses/hall_demo/` (renamed `config/routes/hall_demo/`, file `course.yaml` → `route.yaml`), `config/dictionaries/`, `config/path_tracker.param.yaml`, `config/waypoint_path_publisher.param.yaml`, `config/localization_monitor.param.yaml`, `config/speed_pid_car.yaml`, `launch/waypoint_nodes.launch.xml`, and their tests. Everything else in that package was archived in Task 2 and is deleted.
- Create: `autosdv_waypoint_follower/pure_pursuit.py` from `reference/path_tracker.py`.
- Move: `scripts/testing/lab2/{align_bench.py,synthetic_camera/}` → `scripts/testing/localization/`; `scripts/testing/lab2/{waypoint_preflight.py,health.py}` and tests → `scripts/testing/drive/`; `scripts/testing/lab2/` is then gone.
- Modify: `autosdv_launch/launch/waypoint_follow*.launch.xml`, `autosdv_launch/package.xml`, `just/aruco_map.just`, `scripts/aruco_map/test_survey_align.py` (package-name guard), `autosdv_aruco_localization`/`autosdv_marker_survey` imports if any.

**Interfaces:**
- Produces: package `autosdv_waypoint_follower`; tracker class parameter `tracker_class`, default `autosdv_waypoint_follower.pure_pursuit:PurePursuit` (class renamed from `PathTracker`); routes under `share/autosdv_waypoint_follower/config/routes/<name>/route.yaml`; package `autosdv_planning_msgs` with `msg/WaypointProgress`, `msg/TrackerDebug`.
- Produces: `just waypoint` module (`just/waypoint.just`) with the generic recipes formerly in `just lab2`: `stack VEHICLE_ID *ARGS`, `steer-hold`, `steer-fit`, `camera-check`, `loc-check`, `make-uturn`, `make-straight` (both write a route dir).

- [ ] **Step 1:** Rename `test/test_tracker.py` imports to the new module path and add `test_default_tracker_class_is_pure_pursuit` asserting the node's declared default equals `autosdv_waypoint_follower.pure_pursuit:PurePursuit`. Run: FAIL (module missing).
- [ ] **Step 2:** `git mv` the packages, delete the archived files, rename the Python module, the `course` → `route` names in kept code, `package.xml`/`setup.py`/`setup.cfg`/`resource/` names.
- [ ] **Step 3:** Run `colcon test --packages-select autosdv_waypoint_follower autosdv_planning_msgs` (with the standard `just build` flags first). Expected: PASS.
- [ ] **Step 4:** Update consumers, add `just/waypoint.just` and `mod waypoint`.
- [ ] **Step 5: Verify.** `git grep -nE 'autosdv_waypoint_lab|autosdv_lab_msgs'` empty outside `docs/superpowers/`; `just build`; `just test`; `play_launch launch autosdv_launch waypoint_follow_bench.launch.xml vehicle_id:=sim` reaches a published path within 30 s, then kill by PGID.
- [ ] **Step 6: Commit** (`autosdv_waypoint_follower: the waypoint follower, with pure pursuit as an optional tracker`).

### Task 5: `autosdv_vehicle_bench`, `autosdv_vehicle_calibration`, `autosdv_rc_sim` move

**Files:**
- Create from `src/lab/autosdv_coach_lab`: `src/simulation/autosdv_vehicle_bench` (`bench_plant.py`, `vehicle_bench_plant_node.py`, `sim_pose_init.py`, `drive_gear_hold.py`, tests `test_bench_plant.py`, `test_sim_pose_init.py`) and `src/vehicle/autosdv_vehicle_calibration` (`calibration/{bagio,braking,motor_fit,speed_steps}.py`, `speed_step_planner_node.py`, tests). Delete the rest of `autosdv_coach_lab` (archived).
- Move: `src/sim/autosdv_rc_sim` → `src/simulation/autosdv_rc_sim`; delete `grade.py`, `test/test_grade.py`, `config/reference_speed_controller.yaml`, the grading variants in `vehicle.yaml`.
- Rename: `just/coach.just` → `just/calibration.just` (`mod calibration`), recipes `record`, `speed-steps`, `fit-motor`, `braking-report`, `detector-report`; drop `export-speed-csv`.
- Modify: `just/sim.just`, `autosdv_rc_sim` imports of the bench plant, launch files referencing `autosdv_coach_lab`.

**Interfaces:**
- Produces: `autosdv_vehicle_bench.bench_plant` (same public names as `autosdv_coach_lab.bench_plant`), executables `vehicle_bench_plant`, `sim_pose_init`, `drive_gear_hold`; `autosdv_vehicle_calibration` executable `speed_step_planner`.

- [ ] **Step 1:** Point `autosdv_rc_sim`'s tests at `autosdv_vehicle_bench`; run `colcon test --packages-select autosdv_rc_sim`. Expected: FAIL (import).
- [ ] **Step 2:** Split and move with `git mv`; fix names.
- [ ] **Step 3:** Run the three packages' tests. Expected: PASS; `test/golden/nominal_digests.json` unchanged.
- [ ] **Step 4: Verify.** `git grep -n 'autosdv_coach_lab\|src/sim/'` empty outside `docs/superpowers/`; `just build`; `just test`; `just sim rc` drives a goal (headless run as the recipe allows), killed by PGID.
- [ ] **Step 5: Commit** (`Split the bench plant and calibration tools out; rc_sim moves to src/simulation`).

### Task 6: `autosdv_map_tools`

**Files:**
- Move: `src/lab/autosdv_lab3` → `src/map/autosdv_map_tools`, keeping `glim.py`, `pointcloud_io.py`, `downsample.py`, `check_bag.py`, `lanelet_check.py`, `lanelet_speed.py`, `localization_report.py`, `mapdir.py`, `record.py`, `config/glim/`, `config/record/`, tests for these. Delete `grade.py`, `alignment.py`, `cars.py`, `run_meta.py`, `fixtures.py`, `route.py`, `sim_lap.py`, `launch/lab3_*`, their tests (archived). Rename `config/record/run_topics.txt` stays.
- Move: `config/ndt_indoor*.param.yaml`, `config/pointcloud_map_filter_indoor.param.yaml`, `config/localization/*_robin_w.param.yaml` → `src/launcher/autosdv_launch/config/localization/indoor/` (`ndt_scan_matcher.param.yaml`, `ndt_scan_matcher_builtin.param.yaml`, `ndt_scan_matcher_robin_w.param.yaml`, `pointcloud_map_filter.param.yaml`, `voxel_grid_robin_w.param.yaml`, `random_downsample_robin_w.param.yaml`).
- Modify: `just/bag.just` (`map` recipe), `just/map.just` (gains `glim`, `downsample`, `check-lanelet`, `lanelet-speed`, `check-bag`), `scripts/` callers, docs referencing the old paths.

- [ ] **Step 1:** Rename test imports to `autosdv_map_tools`; run: FAIL.
- [ ] **Step 2:** `git mv`, delete archived files, rename module.
- [ ] **Step 3:** `colcon test --packages-select autosdv_map_tools`. Expected: PASS.
- [ ] **Step 4: Verify.** `git grep -n 'autosdv_lab3\|ndt_indoor'` empty outside `docs/superpowers/`; `just --list map`, `just --list bag` parse; `just build`; `just test`. `src/lab/` is gone (`autosdv_marker_survey` leftover `__pycache__` removed).
- [ ] **Step 5: Commit** (`autosdv_map_tools: mapping, point cloud and lanelet tools`).

### Task 7: `autosdv_launch` as an `autoware_launch` fork

**Files:**
- Copy in: every file `diff-autoware-launch.sh` lists as `MISSING` under `config/` and `launch/`.
- Move: AutoSDV-only configs to their component folder with descriptive names (spec §1).
- Rename: `launch/components/autosdv_{api,control,map,perception,planning,system}_component.launch.xml` → `tier4_{autoware_api,control,map,perception,planning,system}_component.launch.xml`, replacing the upstream copies; `autosdv_dead_reckoning_component` → `dead_reckoning_component`, `autosdv_map_container_*` → `map_container_*`, `autosdv_default_adapi.launch.py` → `default_adapi.launch.py`.
- Rename: `autosdv_autoware.launch.xml` → `autoware.launch.xml`; `logging_simulation.launch.yaml` → `logging_simulator.launch.yaml`; add `planning_simulator.launch.yaml` if `just sim planning` currently launches `autoware_launch`'s directly.
- Modify: every `$(find-pkg-share autoware_launch)` in `autosdv_launch` → `$(find-pkg-share autosdv_launch)`; `package.xml` drops `<exec_depend>autoware_launch</exec_depend>` and adds the packages that brings in transitively only if a launch needs them; justfiles, `demo/`, scripts, docs for renamed launches.
- Modify: each modified upstream file's first line: `<!-- autoware_launch <rel path> (1.5.0), AutoSDV: <what changed> -->` (XML) or `# autoware_launch <rel path> (1.5.0), AutoSDV: <what changed>` (YAML).

- [ ] **Step 1:** Run `diff-autoware-launch.sh`. Expected: exit 1 (MISSING non-empty).
- [ ] **Step 2:** Copy, move and rename as above.
- [ ] **Step 3:** Run it again. Expected: exit 0; `MODIFIED` lists only files with a header line (add `--check-headers` to the script: fail on a modified file without one).
- [ ] **Step 4: Verify.** `git grep -n 'find-pkg-share autoware_launch' src/launcher` empty; `just build`; `just test`; `just demo run-headless tidy-fork` matches the baseline (track NVTL mean within ±0.05 of 2.011 and ≥645 poses; rerun a 0-pose run once); `just sim planning` reaches a goal; car launch dry run `play_launch launch autosdv_launch autosdv.launch.yaml vehicle_id:=sim` brings all containers up, then kill by PGID.
- [ ] **Step 5: Commit** (`autosdv_launch: fork autoware_launch's config and launch trees`).

### Task 8: RC parameters follow `vehicle_model`

**Files:**
- Create: `src/launcher/autosdv_launch/autosdv_launch/vehicle_param.py`, `src/launcher/autosdv_launch/test/test_vehicle_param.py`
- Modify: `src/launcher/autosdv_launch/CMakeLists.txt` (`ament_python_install_package(${PROJECT_NAME})`, pytest test)
- Move (submodule `autosdv_vehicle_launch`, new branch `autosdv-1.5.0` from `autosdv-1.5.0-wheel-speed`): each file of `config/planning_rc/` and `config/control_rc/` whose values differ from the stock file → `autosdv_vehicle_description/config/<the stock file's sub-path under autoware_launch/config/>`, e.g. `planning/scenario_planning/common/autoware_velocity_smoother/velocity_smoother.param.yaml`. Files identical in values to stock are dropped. Delete `config/planning_rc/`, `config/control_rc/`.
- Modify: `tier4_planning_component.launch.xml`, `tier4_control_component.launch.xml`, `autoware.launch.xml`, `autosdv.launch.yaml`, `logging_simulator.launch.yaml`, `rc_sim.launch.xml`, `autosdv_twin` launches, `scripts/testing/drive/preflight.py` message: remove `planning_profile`/`control_profile`; `.gitmodules` branch line.

**Interfaces:**
- Produces: `autosdv_launch.vehicle_param.vehicle_param_path(vehicle_model: str, sub_path: str) -> str` — returns `<share of {vehicle_model}_description>/config/<sub_path>` if that file exists, else `<share of autosdv_launch>/config/<sub_path>`. A missing `_description` package means fallback.
- Launch use (one `<let>` per overridden path):
  `$(eval "__import__('autosdv_launch.vehicle_param', fromlist=['_']).vehicle_param_path('$(var vehicle_model)', '<sub_path>')")`
- Produces: `launch_start_planner_module` is `false` when `vehicle_param_path(vehicle_model, '<start_planner sub_path>')` resolves into the vehicle package.

- [ ] **Step 1: Write tests** in `test_vehicle_param.py` using a temporary `AMENT_PREFIX_PATH` with fake packages:
  - `test_vehicle_file_wins`: `fake_description/config/planning/x.yaml` exists → returns it.
  - `test_sample_vehicle_falls_back`: description package without the file → returns `autosdv_launch`'s path.
  - `test_unknown_vehicle_falls_back`: no `nope_description` package → returns `autosdv_launch`'s path, no exception.
- [ ] **Step 2: Run** `colcon test --packages-select autosdv_launch --pytest-args -k vehicle_param`. Expected: FAIL (module missing).
- [ ] **Step 3:** Implement with `ament_index_python.get_package_share_directory`, catching `PackageNotFoundError`.
- [ ] **Step 4: Run.** Expected: 3 passed.
- [ ] **Step 5:** In the submodule: `git checkout -b autosdv-1.5.0 origin/autosdv-1.5.0-wheel-speed`, move the differing files (compare with `python3 -c` YAML load of both, ignoring comments), commit, push `-u origin autosdv-1.5.0`. Superproject: update `.gitmodules` branch to `autosdv-1.5.0`.
- [ ] **Step 6:** Wire the launches; remove the profile args everywhere (`git grep -n 'planning_profile\|control_profile\|planning_rc\|control_rc'` empty outside `docs/superpowers/`).
- [ ] **Step 7: Verify behaviour.** Start `just sim rc` headless; `ros2 param get /planning/scenario_planning/velocity_smoother resample.dense_resample_ds` (or whichever key `def8aca` changed) shows the RC value; stop by PGID. Start the logging simulation (`sample_vehicle`) and check the same parameter shows the stock value. `just demo run-headless tidy-rc` matches baseline as in Task 7.
- [ ] **Step 8: Commit** the superproject (pin + `.gitmodules` + launch + helper) and push both in order (`RC planning/control parameters follow vehicle_model`).

### Task 9: `tier4_localization_launch` as a fork submodule

**Files:**
- Replace: `src/localization/tier4_localization_launch` (hand copy) with a submodule on branch `autosdv-1.5.0`.

STOP before creating any new GitHub repository: check `gh repo view NEWSLabNTU/autoware_universe` and `gh repo view NEWSLabNTU/tier4_localization_launch`. If neither exists, ask the user which to create; creating a repository is outside the push authorization.

- [ ] **Step 1:** Diff the hand copy against `/opt/autoware/1.5.0/share/tier4_localization_launch` and against upstream `autoware_universe` tag for 1.5.0; record the patch list.
- [ ] **Step 2:** In the fork repo, branch `autosdv-1.5.0` from the upstream 1.5.0 tag, apply the patches as commits, push.
- [ ] **Step 3:** `git rm -r` the hand copy, `git submodule add -b autosdv-1.5.0 <url> src/localization/tier4_localization_launch` (sparse path if the fork is the whole `autoware_universe`: then instead pin a dedicated repo; decide by Step 0's answer).
- [ ] **Step 4: Verify.** `just build`; `just demo run-headless tidy-loc` matches baseline.
- [ ] **Step 5: Commit and push** pin after submodule.

### Task 10: Wording sweep

**Files:** every hit of `scripts/testing/no_course_terms.sh`, including `CLAUDE.md`, READMEs, launch/config comments, `docker/`, `setup/`, `versions.yaml`, `demo/`, and the two fork submodules (on their branches: `autoware_individual_params` `1.5.0`, `autosdv_vehicle_launch` `autosdv-1.5.0`).

- [ ] **Step 1:** Run the check; save the hit list to `tmp/tidy-terms.txt`.
- [ ] **Step 1b:** Rename guides per spec §4: `docs/guides/lab3-tuning.md` → `planning-rc-tuning.md`; merge `lab2-field-calibration.md` into `vehicle_calibration.md`; keep generic parts of `rc-sim.md`; fix links (`git grep -n 'lab3-tuning\|lab2-field-calibration'` empty).
- [ ] **Step 2:** Rewrite each hit in platform terms ("course" as route → "route"/"track"); delete sentences that only made sense for the course. CLAUDE.md: replace the `lab2`/`lab3`/`coach`/`sim grade` sections with the new `waypoint`, `calibration`, `map` modules and the `vehicle_model` rule for RC parameters.
- [ ] **Step 3:** Add `scripts/testing/no_course_terms.sh` to `just test` (or the CI workflow that runs lint).
- [ ] **Step 4: Verify.** The check exits 0. `just build`; `just test`.
- [ ] **Step 5: Commit and push** each submodule, then the superproject with the pins (`Remove course wording`). Then `git submodule status --recursive | grep '^+'` prints nothing and each fork's `git branch --show-current` matches `.gitmodules`.

### Task 11: Lessons document

**Files:**
- Create: `docs/reports/small-vehicle-deployment-lessons.md`

- [ ] **Step 1:** Build it per spec §6 from `git log --since=2026-09-01 --until=2026-12-31`, `docs/known-config-defects.md`, `docs/reports/`, and the archived guides (in the course repo). Sections: vehicle interface and ESC/servo; wheel speed; steering ratio; indoor localization; planning/control on a 0.32 m wheelbase; speed limit and MRM; simulation fidelity; CUDA/toolchain; fleet operations. Each item: lesson, evidence (commit hash / doc path), status (fixed / open / workaround).
- [ ] **Step 2: Verify.** `no_course_terms.sh` exits 0; every cited hash resolves (`git cat-file -e`).
- [ ] **Step 3: Commit and push** (`Lessons from running a small-vehicle fleet on Autoware 1.5.0`).

### Task 12: Final verification

- [ ] Fresh `rm -rf build install && just build`: passes.
- [ ] `just test`: no new failures versus baseline.
- [ ] `just demo run-headless tidy-final`: within baseline tolerance.
- [ ] `just sim planning` reaches a goal; `just sim rc` drives on RC values; car dry run `vehicle_id:=sim` comes up.
- [ ] `diff-autoware-launch.sh --check-headers` exits 0; `no_course_terms.sh` exits 0.
- [ ] Course repo: `just checkout && just run --list lab2` still lists the pinned recipes.
