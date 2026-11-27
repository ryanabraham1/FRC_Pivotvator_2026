# Mayhem integration

`robot.mayhem.json` is the single Mayhem project for this robot (field "2025 REEFSCAPE"). Open it in
the Mayhem desktop app (Open project file) to see and edit:

- the seven autonomous routines (chooser names and order come from the project), and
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
| `superstructure.barge`, `bargeBack`, `processor` | action / path event | the arm holds the front barge, rear barge or processor pose (skipped without an algae) |
| `superstructure.algaeLow`, `algaeHigh`, `algaeGround` | action / path event | an algae is held |
| `superstructure.intakeStation`, `intakeGround` | action / path event | a coral is held |
| `superstructure.punch` | action / path event | the arm is cocked for the staged-coral strike (ground pose, end effector still up) |
| `superstructure.markPickupLate`, `markPickupClose` | during (on the steps toward and through a staged coral) | never (it runs with the step): keeps the robot back until the arm is cocked, slows it to the strike speed, and swings the end effector down when the coral is the strike distance ahead |
| `superstructure.knockReefAlgae` | path event | at once: from then on, leaving a back-side L4 the arm sweeps the face's algae off on its way down (the robot holds for it) |
| `drive.brakeToStop` | during (on a step whose point the robot should be able to stop on) | never: the drivetrain brakes onto the step's point within the anti-tip limit, so the step can use a high gain without overshooting |
| `superstructure.score` | action | the piece has left (or nothing was held) |
| `superstructure.stow` | action | at once |
| `superstructure.hasCoral`, `hasAlgae`, `atGoal` | signals | |
| `superstructure.algaeReady` | signal | the arm holds a reef algae pose (the drive in to the algae can go) |
| `superstructure.coralSeen` | signal | the wheels have a coral (seated, or still on its way in) |
| `superstructure.punchReady` | signal | the arm is on its way to the cocked pose |
| `superstructure.pickupMissed` | signal | the ground pose is down with nothing coming in and the robot past where a staged coral is taken (or stopped): it isn't there |

A prep request (`prepL3Back`, ...) that arrives while a coral is still feeding in is held until the
coral is seated (asking sooner would stop the intake), so a drive back to the reef can start the
moment the wheels have the coral.

**Racing a drive against a condition** (ABBA 4 Coral, "through the staged coral ... until the
wheels have it"): Mayhem only checks a pose step's exits once the pose is reached, except on a
pass-through step with conditional exits, which hands off as soon as an exit is true inside its
handoff radius. Those steps therefore carry a handoff radius larger than the path (3 m). It reads
oddly in the editor; a first-class "leave when" exit has been asked for in Mayhem.

A routine that names an ID the robot doesn't handle raises a dashboard error when it is selected
(`AutoChooserTest.EveryAutoActionEventAndSignalIsHandled` checks the project).

## Sim proof

`tools/mayhem/scenarios.json` is the regression gate for driver behavior (Mayhem → Changes → Sim
proof, or MCP `run_scenarios`): L4 and stow sequencing, disabled buttons, auto-align + score on the
field, station loading, reef algae to the processor, eject. Add a scenario for every behavior a
driver relies on.
