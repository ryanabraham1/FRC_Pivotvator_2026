# Physics simulation

The robot program runs in simulation on **Mayhem's physics engine** (`mayhem::sim`, vendored in
`src/main/include/mayhem/sim/`). Everything is the real robot code: `RobotContainer`,
`Superstructure`, the Mayhem auto runner, Phoenix control requests. Only the motors, the drivetrain
and the field are simulated, on stepped time: a 15 s auto runs in about a third of a second and
the same inputs give the same result every time.

## What is simulated (`src/main/cpp/sim/PhysicsWorld.cpp`)

| | How |
| --- | --- |
| Every TalonFX | Each loop the sim reads what the code last sent each real `TalonFX` and runs it on Mayhem's TalonFX emulator, configured from the same `TalonFXConfiguration` (gains, Motion Magic, current and soft limits, ratios). Followers follow. |
| Pivot | `Arm` plant whose inertia, mass and centre of mass are recomputed every millisecond from the elevator extension and wrist angle (the CAD mass model in `ArmKinematics.h`), hard stops at 0° and 105°. |
| Elevator | `Elevator` plant lifting the carriage + end effector (+ stage 1 once it moves) against gravity along the pivot angle. |
| Wrist | `Arm` plant: end-effector mass at its CAD CoM, gravity on its angle in the world (pivot + wrist + robot pitch). |
| Rollers | `Roller` plants; a seated piece is a hard stop for rollers pulling in (that stall is how the code knows it has a piece), a sliding piece barely loads them. |
| Arm on the chassis | The chassis carries the arm at its stowed CoM; as the arm moves, the shift of its weight and the force to accelerate it with the chassis are applied to the chassis, so a raised elevator changes load transfer and tipping. |
| Drivetrain | 6-DOF chassis on four spring wheel contacts with tire slip; Phoenix's swerve request math every 4 ms; odometry fused with simulated cameras. |
| Battery | Internal + wiring resistance, brownout at 4.75 V. |
| REEFSCAPE field | Walls, both reefs (hexagonal), the four coral station corners (`Reefscape2025.cpp`). |
| Coral | Preload; staged coral; human-player loading at either station's chute (0.35 s after the rollers are there); ground pickup; scoring on any L2–L4 branch tip (within 10 cm, pointing down) or in the L1 trough; misses fall to the carpet. |
| Algae | Reef algae (high on AB/EF/IJ, low on the others) and staged algae; loose algae fly and roll with drag (`GamePieces`); thrown over the barge net or into the processor. Taken only by contact: the two flex-wheel rows must touch the ball through the mouth while pulling in, and then roll it to the seat at their surface speed (half that on one row); touched any other way, a reef algae is knocked off the pipes and a loose one is shoved. It leaves through the mouth at the wheels' speed plus the end effector's own velocity. The processor scores only a ball that reaches the wall inside the opening (7–27 in off the carpet). |
| Arm clearance | The end effector's CAD outline (and a held algae) against the carpet and the bumpers. `armHits` counts contacts, which the scoring tests require to be zero. |
| Barge and L4 contacts | The welded field's rim, dividers, truss and sagging net use physical colliders. A held algae that hits the barge is stripped from the rollers and bounces off the collision surface. Loose algae can remain in the net and contact later shots. Arm motion into the barge or reef stops at contact, including when driving into the structure with the arm raised. The hollow L4 coral can seat over an aligned post and jams against the post if its tube wall hits it. |
| Score | REEFSCAPE points with auto/teleop values, leave at the end of auto: `Sim/Points`, `Sim/AutoPoints`, `Sim/CoralScored` (L1–L4), `Sim/AlgaeNet`, `Sim/AlgaeProcessor`, `Sim/LastScore`. |

## 3D model (AdvantageScope and the Mayhem app)

The robot model is the CAD, articulated: base, elevator fixed stage, stage 1, carriage and end
effector, posed from the same kinematics the robot code uses (`ArmComponents.h`).

```bash
uv run tools/sim/tag_arm_stages.py "$HOME/Downloads/00. Main Unconstrained.glb" build/sim/robot.tagged.glb
uv run tools/sim/cad-to-advantagescope.py build/sim/robot.tagged.glb tools/sim/robot-cad.json \
  --out "$HOME/Library/Application Support/AdvantageScope/userAssets"
```

This writes `Robot_Pivotvator2025` (≈27 MB) and a preview PNG. In AdvantageScope's **3D Field** tab
(field "2025 Field (Welded)"):

- **Robot**: `RealOutputs/Sim/RobotPose`, model "Pivotvator 2025", components `RealOutputs/Sim/Components`
  (on the real robot: `RealOutputs/Superstructure/Components`, from the encoders).
- **Ghost**: `RealOutputs/DriveState/Pose` (the pose estimate).
- **Game pieces**: `RealOutputs/Sim/Coral` (poses) as "Coral", `RealOutputs/Sim/Algae` as "Algae".

The Mayhem app's Changes → Sim proof 3D replay uses the same asset.

## Tests that use the sim

- `ArmTest` — kinematics, gravity model, every setpoint against the field geometry.
- `SuperstructureTest` — every driver control through the whole program: each level scores on its
  branch, station / ground / algae intakes, processor and barge, eject, the elevator coming in
  before a pivot swing, the arm-up speed limit, auto-align.
- `AutoTest` — every auto, both alliances, full field, 15 s: expected score, no contacts, upright.
- `Tuning.*` — printed traces used while tuning (`TUNE=1` to run).

## Tuning off the sim

Gains, Motion Magic, current limits and ratios are in the robot's constants files and the sim uses
exactly those. Physical parameters that are estimates (tread friction, joint friction, roller
inertia, the cycloidal ratio) are marked in `SimConstants.h` and the constants files.
