# 17. Autoware 2.1.0

**Status:** started 2026-11-17 on branch `feature/autoware-2.1.0`; replayed 2026-12-22 onto the
reorganised `develop` as `feature/autoware-2.1.0-r2`, which is the branch to work on. Phases
0-4 done on the workstation (one checkout builds either version; perception and the simulators
match 1.5.0); phase 5 waits for car access. The fleet runs Autoware 1.5.0 from `develop`, so
the default stays 1.5.0 until phase 6.

**Goal:** AutoSDV builds, launches and drives on Autoware 2.1.0, with 1.5.0 still selectable
until the cars move, and the default switched only when every phase's exit holds.

**Sources.** The golf cart migrated first (NEWSLabNTU/2026-golf-cart, branch
`autoware-2.1.0`): `docs/research/system/autoware-1.5.0-to-2.1.0-changes.md`,
`docs/roadmaps/11-autoware-2.1.0-migration.md`, and the step-10 validation report when it
lands. Our own survey of the two installs is in [0-host-and-install.md](0-host-and-install.md).

## Phases

| # | phase | needs | exit, in one line |
|---|---|---|---|
| 0 | [Host and install](0-host-and-install.md) | — | both versions under `/opt/autoware/<ver>`, models and play_launch ready, 1.5.0 libraries load |
| 1 | [Versioned build](1-versioned-build.md) | 0 | `just build` on either version from one tree, separate workspaces, submodules bumped |
| 2 | [Launch layer](2-launch-layer.md) | 1 | main launch, logging and planning simulations resolve on 2.1.0 with no dead include or missing parameter |
| 3 | [Perception and models](3-perception-and-models.md) | 2 | the perception presets run or refuse with a named error; engines built per version |
| 4 | [Simulation regression](4-simulation-regression.md) | 2, 3 | COSS demo, RC sim, planning sim and waypoint bench within 1.5.0's numbers |
| 5 | [On the cars](5-on-the-cars.md) | 4 | a jetpack62 2.1.0 install on one Orin; localization and a lap on car A or B |
| 6 | [Switch the default](6-switch-default.md) | 5 | develop merged with 1.5.0 still the default; then 2.1.0 the default |
| 7 | [Direction change and reverse](7-direction-change-and-reverse.md) | 2; car checks 5 | a tagged three-point turn drives in the planning sim, the RC sim and on a car; reverse off by default |

## Global constraints

- **develop stays on 1.5.0** while the fleet runs it: cars and workstations follow `develop`,
  so its default is their Autoware. Work lands on `feature/autoware-2.1.0-r2`, rebased onto
  develop (linear history, no merge commits).
- **Both versions build from one tree** until phase 6: the version is chosen before
  anything is sourced, never by mixing underlays. Files that differ per version are selected,
  not duplicated wholesale.
- **Released tags are never moved,** and they stay on 1.5.0. The cars stay on 1.5.0 until
  phase 5 says otherwise.
- **Installed Autoware stays official.** Every adaptation is in this repository or its
  submodules (CLAUDE.md, "Important Notes").
- **`just test` passes at the end of every phase**, on both versions from phase 1 on.
