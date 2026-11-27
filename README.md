# FRC Pivotvator 2026 (2025 REEFSCAPE)

C++ robot code for a swerve robot with a **pivoting elevator** ("pivotvator"): a two-stage
belt-in-tube elevator on a pivot at the back of the frame, a wrist on the carriage, and an end
effector that holds a coral (between two stacks of compliant wheels) and an algae (between two rows
of flex wheels). Everything runs through [Mayhem](https://github.com/ryanabraham1/Mayhem): the state
machines and autos live in `robot.mayhem.json`, the C++ runtime is Mayhem's, and the whole robot
program runs on Mayhem's physics engine in simulation (drivetrain, arm, rollers, battery, field and
every game piece) with the CAD as the 3D model.

## The robot, from the CAD

Geometry, gear ratios, travel and masses come from the Onshape export `00. Main Unconstrained.glb`.

| Mechanism | Motors (CAN ID) | Reduction (from the CAD) | Range |
| --- | --- | --- | --- |
| Pivot | 4 Kraken X60 (20 leader, 21, 22, 23; 22/23 mirrored) | 12:64 × 16:62 × #35 chain 12:64 = **110.2:1** | 0° (stowed on the 3D-printed stops) to 100° |
| Elevator | 2 Kraken X60 (24, 25; their 50t gears mesh, so 25 is opposed) | 12:50 to a 36t HTD5 pulley = **23.15 rotor rot/m** | 0.914 m (18 in per stage, the CAD configurations; the CAD's hardstop parts sit at 0.442 + 0.371 m: check the real stops) |
| Wrist | Kraken X44 (26) | 12:36 HTD5 belt × Thrifty cycloidal 23:1 = **69:1** | −130° to +100° |
| Coral rollers | 2 Kraken X44 (27, 28 opposed) | 12:40 × 14:40 = **9.52:1**, 4 in compliant wheels | |
| Algae roller | Kraken X60 (29) | 12:52 × #25 chain 14:22 = **6.81:1**, nine 2 in flex wheels | |
| Drivetrain | SDS MK4n, Kraken X60 drive/steer (IDs 0–7), Pigeon 2 (1) | 5.90:1 | module centres ±0.258 m (CAD) |

The arm's mass model (`src/main/include/subsystems/arm/ArmKinematics.h`) is each part's CAD volume
times its material density (COTS motors at catalog weight): fixed stage 5.25 kg, stage 1 1.18 kg,
carriage 2.39 kg, end effector 4.55 kg, each with its CAD centre of mass. The robot code uses it for
gravity feedforward on all three joints, and the simulator for the arm's inertia, gravity and the
load it puts on the chassis (tipping).

**Not in the CAD — measure or set these before trusting them on the real robot:**

- Camera mounts (`VisionConstants.h`): no cameras in the CAD; two front-corner cameras are assumed.
- Battery, bumpers and electronics masses (`sim/SimConstants.h`); the MK4n modules are placeholder
  blocks in the CAD and are counted at the SDS weight.
- Coral sensors: two CANranges (IDs 30 open end, 31 far end) looking across the coral path 12 mm
  inside each end of the end effector, wired to the coral Talon as remote hardware limits. A coral
  runs straight through the end effector, so these stop it centred (station: in the open end, the
  far CANrange stops it; ground: in the far end, the open-end one does) and both seeing it is
  HasCoral. Scoring and eject ignore the limits. Mount them; the CAD has none.
- Algae possession is still read from the roller stalling on the seated ball under hold voltage.
- The algae's top roller: the outer plates (0308/0309) have its 1/2 in hex bearing holes but the
  CAD has no roller. The code and sim assume 2 in flex wheels across the same width, driven with the
  bottom row (`ArmKinematics.h`); the algae seat and every algae pose are solved from that.
- Bumper height: the arm keeps the end effector out of a 0.19 m tall bumper box (the rules' bumper
  zone top); set `kBumperTopM` to the real bumpers.
- Wrist zero: the wrist must be folded up (stowed, +90°) at boot; there is no absolute encoder.

## Driver controls (Xbox, port 0)

| Input | Does |
| --- | --- |
| Left stick / right stick X | Drive field-centric / turn. Top speed and acceleration drop as the arm rises (anti-tip). |
| **A / B / X / Y** | Arm to **L1 / L2 / L3 / L4**. L2-L4 go over the back (the coral out of the end effector's far end) when the reef is behind the robot. |
| **Right trigger** (hold) | Score what's held at the current pose (coral at a reef level, algae at the processor or barge). The arm goes home by itself once the piece leaves. |
| **Right bumper** (hold) | **Auto-align** (once a level or pickup is picked) to the goal's target: nearest branch for the level, nearest reef face for algae, nearest coral station, the processor, or the barge spot. |
| Left trigger (hold) | Coral station intake; stows by itself once a coral is in. |
| D-pad up / down / left | High reef algae / low reef algae / ground algae |
| D-pad right | Processor |
| Left stick click | Barge. The front or rear preset follows which end faces the net, then holds that choice during alignment and scoring. |
| Left bumper (hold) | Ground coral intake (coral lying in front, pointing at the robot) |
| Right stick click (hold) | Eject everything |
| Back | Stow |
| Start | Reset field-centric heading |

## How the code fits together

There is no command scheduler. `RobotContainer::Periodic()` runs the whole loop in a fixed order:
every mechanism reads its inputs, the drivetrain and vision update the pose estimate, then the
scoring side (`ScoringSide`), the align target, the anti-tip and reef limits (`ReefTracker`), the
driver's buttons (`DriverControls`), the auto, the drive (`DriverControls` sticks, `AutoAlign` or
the auto) and last the superstructure, which commands the arm and rollers. The scoring side reads
the buttons sampled the loop before: moving it after the buttons changes the robot's timing
(`tools/verify.sh --same-behavior` shows it).

| Where | What |
| --- | --- |
| `RobotContainer`, `DriverControls`, `AutoAlign` | the loop (wiring only), the driver's controller, the right-bumper align |
| `Alliance.h` | red or blue, for everything |
| `subsystems/Superstructure` | the three state machines and every arm and roller command |
| `subsystems/ScoringSide`, `ReefTracker`, `ScoringTargets` | front or back scoring and staged algae; the reef gap and face, knocked-off algae, the drive's keep-out; where the robot stands for each goal |
| `subsystems/arm/` | `Joint` (one per joint) on `JointIO` (TalonFX, or the same Talons simulated); each `*Constants.h` has its `Spec()` (every hardware fact: CAN IDs, config, FOC, rates, travel); `ArmReach` keeps the end effector inside the 18 in limit; `ArmKinematics`, `ArmSetpoints` |
| `subsystems/endeffector/` | rollers, the coral CANranges, possession |
| `subsystems/swerve/` | the Phoenix drivetrain with the anti-tip and reef keep-out limits |
| `subsystems/vision/` | PhotonVision (or simulated) cameras into the pose estimate |
| `commands/MayhemAutos` | the autos' actions and signals bound to the robot |
| `utils/` | Phoenix config and device health alerts, robot alerts, the driver dashboard |
| `sim/` | the physics world (only in simulation, behind the `*IOSim` classes) |

Three Mayhem state machines (`tools/mayhem/machines.json`, applied to `robot.mayhem.json`, generated
into `src/main/include/commands/MayhemProject.h`), run by `subsystems/Superstructure.cpp`:

- **Superstructure** (goal): STOW, the intakes, PREP_L1–L4, the algae poses, processor, barge, and
  MARK_PUNCH (autos: the end effector cocked for the staged-coral strike, below).
- **ArmSequence** (priority): RETRACTING → SWINGING → EXTENDING → HOLDING. The elevator comes in before
  any long pivot swing and goes back out (with the wrist) once the pivot is within 6°. During a swing
  the wrist turns to its goal only if the end effector (and a held algae) stays clear of the carpet
  and bumpers the whole way (`Superstructure::SwingWristAngle`, checked against the CAD outline of
  the end effector); otherwise it waits in line with the elevator and turns once the pivot is there.
- **Reef keep-out** (`ReefClearance.h`): instead of a fixed "stay 0.43 m away while the arm moves",
  the robot code works out, from the reef's real pipes (2025 field model), its base and its algae,
  which bumper-to-reef gaps the rest of the arm's move (elevator stages and the end effector's CAD
  outline, sampled along the sequence it will run) would reach into the reef from. A move starts
  only from a clear gap (else the whole arm holds, RETRACTING); while it runs, the drivetrain caps
  the robot's speed along the face normal so it can always stop inside the clear stretch
  (`Drivetrain::SetReefKeepOut`, braking within the anti-tip limit). So the robot drives straight
  in while the arm rises, and only slows if the arm is late, like 2910's single drive-to-point
  approach. After scoring it backs off only as far as the arm's way home needs.
- **Leaving the reef over the back** without waiting for the robot to back away: from back L4 the
  pivot first tilts forward to 80° with the elevator still out (the end effector comes out from
  over the branches) and the elevator comes in as far as stays clear on the way; the wrist keeps
  its scoring angle until the pivot is past 80° (turning it sooner swings the end effector into
  the branches). An algae the arm has been through is remembered as gone for that face, so the
  arm's way home is not planned around it. From back L2 and L3 the arm leaves at once; from back
  L4 in 0.6 s instead of 0.75-1.0 s.
- **Extension limit** (2025 G415 / R105: nothing more than 18 in beyond the frame perimeter,
  `arm::kMaxReachM`): the elevator is held to what the pivot and wrist angles allow, where they
  are and where they are about to be, and the wrist waits for the elevator to come in and for the
  pivot to swing to where its turn fits (`Superstructure::ApplyArm`). Every pose is inside the
  limit (`ArmSetpointTest.EveryPoseIsInsideTheExtensionLimit` prints them), the two ground poses
  at it: elevator all the way in, end effector straight down, 18.05 in by the CAD outline. Two
  things are over, both from the geometry (the wrist axis is 6 in outside the frame with the
  pivot down, and the end effector is 12 in long, 13 in to its far corner):
  - turning the end effector down to a ground pose and back up, that corner sweeps 19.5 in out
    for about a tenth of a second. No order of the joints avoids it (the least, raising the pivot
    33 deg first, is 18.6 in and much slower);
  - the processor pose is 19.7 in out, and no pose with the ball level at the opening is inside.
  The sim records the furthest reach of every run (`Metrics::maxReachM`): autos that don't pick
  up off the carpet are held to 18 in, the two that do to that 19.5 in sweep.
- Auto-align at the reef drives straight in under the same keep-out; at a station or the
  processor it waits 0.45 m back in its lane until the arm is at its goal.
- **EndEffector**: IDLE (holding), INTAKING_CORAL/ALGAE, SCORING_CORAL/ALGAE, EJECTING.

Arm setpoints (`ArmSetpoints.h`) were solved with the arm's inverse kinematics from the field
geometry (`FieldConstants.h`) for the robot standing where `ScoringTargets.cpp` puts it;
`ArmTest.cpp` checks every branch, algae and the station chute against those poses.

## Anti-tip (`subsystems/AntiTip.h`)

The robot stays on its wheels while its zero-moment point stays inside the wheels. Every loop the
code computes the whole robot's mass state from the measured arm pose and any held piece (the same
CAD mass model the sim uses), then:

- **Pivot:** its acceleration is set per loop (Dynamic Motion Magic) so that the reaction of
  swinging the arm uses at most half the room left (8 cm kept inside the wheels): about 1.3 rot/s^2
  stowed, 0.76 at the station pose, 0.6 at the ground pose, capped at 2.4.
- **Drive:** every command (autos, auto-align, teleop) is slewed so its acceleration in each
  direction keeps the zero-moment point inside, keeping room for the pivot's reaction while it
  swings.

The sim applies the arm's full reaction to the chassis (its momentum and angular momentum change,
through a 30 ms structural compliance) plus a held piece's mass. Without these limits the 3-coral
autos lifted a wheel (up to 16 deg) at the station.

Arm motion profiles (sim characterization, `CharacterizeTest`, run with
`--gtest_also_run_disabled_tests --gtest_filter='*Characterize*'`): elevator 3.8 m/s and 16 m/s^2,
wrist 1.6 rot/s and 9 rot/s^2; the pivot may start swinging with the elevator under 0.25 m and the
elevator goes out in the last 15 deg of the swing (both well inside where a wheel lifts). The
worst-case moves are 12.5% faster than before with every wheel down.

## Autos (`robot.mayhem.json`)

| Auto | What it does | Sim score |
| --- | --- | --- |
| Leave | Off the starting line | 3 |
| Center L4 | Preload on H, L4 | 10 |
| ABBA 4 Coral | 2910's 2025 "ABBA" plan with our arm, all four on the AB face over the back: preload on A L4 (the arm sweeps the face's algae off as it comes down), then the middle staged coral to B L3, the left one to A L3, the right one to B L4. Scores at about 3.7, 7.2, 11.0 and 14.8 s. One straight drive to each staged coral, taken on the move, and one straight drive back with the arm rising | 29 |
| Staged 2 Coral L4 | Preload on IJ, then the staged coral nearest the left side onto K, L4, taken on the move (second coral at 7.3 s) | 17 |
| Center L4 + 3 Barge | Preload on H (L4), then GH, IJ and EF algae in the net. Back up to throw all three over the rear, keeping the front available for reef pickup. | 19 |
| Left 3 Coral L4 | IJ, then KL ×2 from the left coral station (last coral at ~14.5-14.8 s) | 24 |
| Right 3 Coral L4 | The same on the processor side (EF, CD ×2; last coral at ~14.6-15.0 s, tight) | 24 |

**Staged coral pickup on the move** (ABBA 4 Coral and Staged 2 Coral L4; after 2910's "mark
punch", inside the extension limit): the arm waits cocked on the way out (MARK_PUNCH: the ground
pose with the end effector still up, 15° nose-down, the elevator in). The robot drives straight
at the standing coral at 1.4 m/s. With the coral 0.84 m ahead (0.79 m on ABBA's closer approaches; plus 0.13 s of the closing speed)
the end effector swings down to the ground pose: the coral meets its far corner 20-30 cm up,
part-way through the swing, and tips over away from the robot; the end effector finishes down
behind it and the robot carries on, onto the lying coral, which goes in through the far end. The
elevator never goes out, and the robot never stops or backs up. The auto leaves for the reef as
soon as the wheels have the coral; the arm starts up when it is seated. The timing has about 4 cm
either way: later and the end effector comes down on the coral, earlier and the end effector,
already down, only shoves it along (`MayhemAutos.cpp`, the `superstructure.markPickupLate` / `markPickupClose` actions,
which also keep the robot back until the arm is cocked and slows it to the strike speed). A
staged coral that is not there is noticed 0.2 m short of its spot, and the auto goes on to the
next one.
Levels and the algae: the AB face's algae rests on its L3 branches, so a coral cannot go on L3
there until it is off. The auto asks for that (`superstructure.knockReefAlgae`,
`Superstructure::SetKnockReefAlgae`): leaving the first L4 the robot stays put for 0.3 s while
the elevator comes straight in with the pivot 2.5° forward of the scoring angle, so the end
effector comes down the reef's face through the algae, out from the reef, and sweeps it off its
branches (straight down it grazes the branch it just scored on; with the usual tilt-first exit
it misses the algae). The two middle corals then go on L3. Back L4 is slow to leave, so it is
used first (the arm rises during the long first drive) and last (nothing to leave for).

**Stopping on a scoring pose** (`drive.brakeToStop`, a `during` action on a step): the path
follower slows in proportion to the distance left, which asks for more braking than the robot has
with the arm up (the anti-tip limit), so it overshot the pose by up to 6 cm toward the reef and
crept back. Steps with this action are braked by the drivetrain instead: speed <= sqrt(2 a d),
with a = 0.75 x the anti-tip limit for the arm's pose now and at its goal (at most 3 m/s^2). Those
steps then use a high gain (8) and arrive without overshoot. Their arrival tolerance is 1.5 cm:
back L3 drops the coral straight onto the pipe and misses from 2 cm short.

**Station pickup**: the human player's coral is dropped once the robot is all but stopped at the
station (< 0.2 m/s), and it falls into the end effector physically. So the station approach is
tuned not to overshoot (acceleration 4 m/s^2, gain 2.2), and the station spot sits 0.38 m off
(at 0.42 m the end effector was 19.3 in behind the frame, over the extension limit).

The four-coral auto is checked beyond its nominal run (`AutoTest.cpp`, `AbbaTest`): six
perturbed runs per alliance (start pose off by up to 4 cm and 1.7°, mass ±5 %, carpet friction
±10 %) take all three staged coral and score all four in every run in the sim, and with any one
staged coral missing the auto scores the preload and at least one more, touching nothing. The
fourth coral lands with about 0.25 s to spare, and the pickup is a contact the sim can only
approximate, so on the real robot expect to tune it: the numbers that matter are in
`MayhemAutos.cpp` (strike distance, lead and speed) and `ArmSetpoints.h` (`kMarkPunch`).
`AUTO_TRACE=1` on the auto test prints the timeline (robot, tilt, nearest coral, arm) to tune
against.

Every auto runs on both alliances (red is the blue routine rotated about the field centre) with
zero wall, reef or station contacts in the sim (`AutoTest.cpp`). Pose steps raise the arm on a path
marker partway in, approach the last 0.7 m straight-on at 1.3 m/s (anticipated, gentle final gain)
so the robot never brakes hard with the elevator up.

## Simulation

**Coral** (`sim/PhysicsWorldCoral.cpp`, Mayhem `CylinderPieces`): every coral is a rigid
cylinder. It lies, stands, rolls, tips, and gets pushed by the bumpers, the elevator stages and the
end effector's CAD outline. The reef's pipes, base, trough and core stop it. The wheels take a coral
only once it is 3 cm into an opening of the coral path, lined up within 20 deg and 4 cm. The
openings' first 5 cm are open for the compliant wheels' lead-in. The CANranges are Mayhem's
emulated CANrange, wired as the coral Talon's remote hardware limits. A coral that a free branch's
tip goes into slides down the pipe under gravity and friction, and counts once it rests. The
station's coral rides out of the chute and falls into the end effector, or wherever it goes
(station standoff 0.38 m: the coral's axis is a radius off the chute floor). Not modeled: the
arm's force limit when it pinches a coral against the carpet or a wall, which is requested from
Mayhem.

**Reef algae and coral**: a reef algae rests on its face's two branches at its level (the high
one on L3, the low one on L2) against the pipes behind it. While it is there a coral let go at
those branches does not go on (`Metrics::coralBlockedByAlgae`). The end effector takes it with
the wheels through the mouth, or knocks it off with a real shove (5 cm in) that moves out from
the reef or upward; pushed toward the reef it only presses into the pipes and stays
(`Metrics::algaePressed`). Every auto is checked for neither happening.

```bash
./gradlew build                     # roboRIO + desktop + every test
B=build/install/frcUserProgramTest/osxuniversal/release
$B/frcUserProgramTest --gtest_filter='EveryAuto/*'      # every auto, both alliances, full field
ROBOT_SIM_REALTIME=1 $B/frcUserProgramTest --gtest_filter=...   # wall-clock pace, to watch live
./gradlew simulateNative            # the robot program in real time, with the sim GUI
```

See [docs/sim/README.md](docs/sim/README.md) for what's simulated and the 3D model, and
[docs/mayhem/README.md](docs/mayhem/README.md) for the Mayhem integration.
