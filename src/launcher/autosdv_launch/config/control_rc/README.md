# control_profile:=rc

Copies of four of Autoware's control files, byte for byte (Autoware 1.5.0,
`autoware_launch/config/control/`, 2026-11-23), so a Lab 3 team can tune them in its
fork; `/opt` is root-owned. Loaded by `launch/components/autosdv_control_component.launch.xml`
when `control_profile:=rc`, which follows `planning_profile` (so `lab3/run.sh`'s
`planning_profile:=rc` selects them); `stock` loads `autoware_launch`'s files.

| file | node | what a team may tune |
|---|---|---|
| `mpc.param.yaml` | the lateral controller (MPC) | weights, prediction horizon, steering filters; MPC stays the controller |
| `autonomous_emergency_braking.param.yaml` | AEB | the width it checks (`expand_width`), the distance it keeps, how long it holds a stop |
| `control_validator.param.yaml` | control validator | the deviation that triggers an emergency stop |
| `lane_departure_checker.param.yaml` | lane departure checker | footprint margins |

**Autoware 2.1.0** (`.autoware-version`) changed the keys of three of them, so MPC,
the control validator and the lane departure checker have 2.1.0 copies, byte for byte
2.1.0's `autoware_control_config`, in `autoware/2.1.0/config/control_rc/2.1.0/` in the
source (installed as `config/control_rc/2.1.0/`); emergency braking's keys did not
change, and 2.1.0 reads this directory's copy. Loaded by
`autoware/2.1.0/launch/components/autosdv_control_component.launch.xml`.

Values are upstream's on purpose: nothing was pre-tuned. Re-copy after an Autoware
upgrade. `docs/guides/lab3-tuning.md` says what each parameter does.
