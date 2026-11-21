# Mayhem integration

`robot.mayhem.json` is the single Mayhem project for this robot (field "2025 REEFSCAPE"). Open it in
the Mayhem desktop app (Open project file) to see and edit:

- the five autonomous routines (chooser names and order come from the project), and
- the three superstructure state machines (`Superstructure`, `ArmSequence`, `EndEffector`).

The machines are written as a compact spec in `tools/mayhem/machines.json` and applied with
`node <Mayhem>/scripts/mayhem.mjs machine apply robot.mayhem.json tools/mayhem/machines.json`
(MCP `apply_machine_spec`), which also regenerates `src/main/include/commands/MayhemProject.h`.
`tools/mayhem/export.sh` runs Mayhem's exporter at the commit in `docs/mayhem/vendor-snapshot.json`;
`--check` is what CI runs (project valid, header current, vendored headers unchanged).

## Auto actions the robot handles

| ID | Kind | Done when |
| --- | --- | --- |
| `superstructure.prepL1` … `prepL4` | action / path event | the arm holds that level (skipped without a coral) |
| `superstructure.barge`, `superstructure.processor` | action / path event | the arm holds the pose (skipped without an algae) |
| `superstructure.algaeLow`, `algaeHigh`, `algaeGround` | action / path event | an algae is held |
| `superstructure.intakeStation`, `intakeGround` | action / path event | a coral is held |
| `superstructure.score` | action | the piece has left (or nothing was held) |
| `superstructure.stow` | action | at once |
| `superstructure.hasCoral`, `hasAlgae`, `atGoal` | signals | |

A routine that names an ID the robot doesn't handle raises a dashboard error when it is selected
(`AutoChooserTest.EveryAutoActionEventAndSignalIsHandled` checks the project).

## Sim proof

`tools/mayhem/scenarios.json` is the regression gate for driver behavior (Mayhem → Changes → Sim
proof, or MCP `run_scenarios`): L4 and stow sequencing, disabled buttons, auto-align + score on the
field, station loading, reef algae to the processor, eject. Add a scenario for every behavior a
driver relies on.
