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
| Left stick click | Barge |
| Left bumper (hold) | Ground coral intake (coral lying in front, pointing at the robot) |
| Right stick click (hold) | Eject everything |
| Back | Stow |
| Start | Reset field-centric heading |

## How the code fits together

Three Mayhem state machines (`tools/mayhem/machines.json`, applied to `robot.mayhem.json`, generated
into `src/main/include/commands/MayhemProject.h`), run by `subsystems/Superstructure.cpp`:

- **Superstructure** (goal): STOW, the intakes, PREP_L1–L4, the algae poses, processor, barge, and
  MARK_PUNCH (autos: the pose that knocks a staged coral over, below).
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
  the branches). An algae the arm has been through (back L3 knocks its face's algae off) is
  remembered as gone for that face, so the arm's way home is not planned around it. From back L3
  the arm now leaves at once; from back L4 in 0.6 s instead of 0.75-1.0 s.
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
| ABBA 4 Coral | 2910's 2025 "ABBA" plan with our arm, all four on the AB face over the back: preload on A L4, then the middle staged coral to B L3, the left one to A L3, the right one to B L4. Scores at about 3.7, 7.4, 11.0 and 14.6 s. One straight drive to each staged coral, taken on the move, and one straight drive back with the arm rising | 29 |
| Staged 2 Coral L4 | Preload on IJ, then the staged coral nearest the left side onto K, L4 (a third doesn't fit in 15 s) | 17 |
| Center L4 + 2 Barge | Preload on H (L4), GH low algae → net, IJ high algae → net | 15 |
| Left 3 Coral L4 | IJ, then KL ×2 from the left coral station (last coral at ~14.5-14.8 s) | 24 |
| Right 3 Coral L4 | The same on the processor side (EF, CD ×2; last coral at ~14.6-15.0 s, tight) | 24 |

**Staged coral pickup on the move** (ABBA 4 Coral; 2910's "mark punch"): the arm goes to
MARK_PUNCH on the way out (elevator flat and 0.5 m out, end effector nose-down 15°, so its flat
front face meets the top of the standing coral). The robot drives straight at the coral, meets
it at no more than 1.4 m/s and tips it over away from itself; the end effector then goes to the
ground pose (the elevator coming 0.35 m in is the room that takes, so the robot never backs up)
and the robot carries on, onto the lying coral, which goes in through the far end. The auto
leaves for the reef as soon as the wheels have the coral; the arm starts up when it is seated.
Robot code keeps the timing honest whatever the path does (`MayhemAutos.cpp`, the
`superstructure.markPickup` action): the robot stays out of reach of the coral until the punch
pose is out, slows to the punch speed by the time it gets there, and stays 1.1 m off while the end
effector comes down, so that never lands on the coral. A staged coral that is not there is
noticed 0.2 m past where it would have been taken, and the auto goes on to the next one.
Order and levels: the first L3 knocks AB's algae off, after which the arm leaves the reef at once;
back L4 is slow to leave (the tilt above), so it is used first (the arm rises during the long first
drive) and last (nothing to leave for).

**Stopping on a scoring pose** (`drive.brakeToStop`, a `during` action on a step): the path
follower slows in proportion to the distance left, which asks for more braking than the robot has
with the arm up (the anti-tip limit), so it overshot the pose by up to 6 cm toward the reef and
crept back. Steps with this action are braked by the drivetrain instead: speed <= sqrt(2 a d),
with a = 0.75 x the anti-tip limit for the arm's pose now and at its goal (at most 3 m/s^2). Those
steps then use a high gain (8) and arrive without overshoot. Their arrival tolerance is 1.5 cm:
back L3 drops the coral straight onto the pipe and misses from 2 cm short.

**Staged coral pickup, stop-and-go** (Staged 2 Coral L4): the robot lines up on the staged coral
with the arm stowed, so the stowed end effector's tip (out past the bumper, 0.16-0.34 m up) is the
knocker. It drives 0.25 m into the coral, which tips over away from the robot, lying lined up with
it. Then the end effector comes down onto it at the ground pose and the wheels take it. If they
haven't got it once the arm is down, the robot drives 0.14 m onto it, in through the far end.

**Station pickup**: the human player's coral is dropped once the robot is all but stopped at the
station (< 0.2 m/s), and it falls into the end effector physically. So the station approach is
tuned not to overshoot (acceleration 4 m/s^2, gain 2.2), and the station spot sits 0.42 m off.

The four-coral auto is checked beyond its nominal run (`AutoTest.cpp`, `AbbaTest`): six
perturbed runs per alliance (start pose off by up to 4 cm and 1.7°, mass ±5 %, carpet friction
±10 %) take all three staged coral and score all four in every run in the sim, and with any one
staged coral missing the auto scores the preload and at least one more, touching nothing. The
fourth coral lands with about 0.3 s to spare, so on the real robot expect to tune it: the
numbers that matter are in `MayhemAutos.cpp` (punch speed, push, the stand-off while the end
effector comes down) and `ArmSetpoints.h` (`kMarkPunch`). `AUTO_TRACE=1` on the auto test prints
the timeline (robot, nearest coral, arm) to tune against.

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
(station standoff 0.42 m: the coral's axis is a radius off the chute floor). Not modeled: the
arm's force limit when it pinches a coral against the carpet or a wall, which is requested from
Mayhem.

```bash
./gradlew build                     # roboRIO + desktop + every test
B=build/install/frcUserProgramTest/osxuniversal/release
$B/frcUserProgramTest --gtest_filter='EveryAuto/*'      # every auto, both alliances, full field
ROBOT_SIM_REALTIME=1 $B/frcUserProgramTest --gtest_filter=...   # wall-clock pace, to watch live
./gradlew simulateNative            # the robot program in real time, with the sim GUI
```

See [docs/sim/README.md](docs/sim/README.md) for what's simulated and the 3D model, and
[docs/mayhem/README.md](docs/mayhem/README.md) for the Mayhem integration.
