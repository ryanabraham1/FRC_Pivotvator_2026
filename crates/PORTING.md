# C++ → Rust port: rules every porter follows

The C++ robot program (`src/main`, `src/test`) is the specification. The Rust port must make the
robot do **exactly the same thing**: same loop order, same math, same constants, same state
machines, same physics. The C++ sim and the Rust sim are compared run against run (score, score
times, contacts, tilt, arm sequencing, logged values), so a port that "simplifies" changes behavior
and will be caught.

## Crates (Cargo workspace at the repo root)

| Crate | What | Ported from |
| --- | --- | --- |
| `wpimath` | WPILib geometry, kinematics, pose estimator, filters, MathUtil (DONE, read it) | WPILib |
| `wpilog` | `.wpilog` writer + reader, WPILib struct schemas | WPILib DataLog |
| `frc` | Robot framework: DriverStation, joysticks/Xbox, RobotController, timing, NetworkTables, SmartDashboard/SendableChooser/Field2d/Mechanism2d/Alert, TimedRobot loop, AdvantageKit-style logging. Sim backend (pure Rust, stepped time) and real backend (`roborio` feature: WPILib HAL + ntcore C API via FFI) | WPILib + `src/main/*/logging` |
| `phoenix6` | Phoenix 6 configs, control requests, devices (TalonFX, CANcoder, CANrange, Pigeon2), status signals, swerve requests + SwerveDrivetrain. Sim backend (records applied controls/configs for the sim) and real backend (`roborio` feature: `extern "C"` into a small C++ shim over CTRE's Phoenix 6, the only C++ left) | Phoenix 6 API |
| `mayhem` | Mayhem runtime: state machines, auto runner, pose controller/driver, alliance flip, signals, observers | `src/main/include/mayhem/*.hpp` |
| `mayhem-sim` | Mayhem physics engine core: field, mesh, motor, mechanisms, battery, canrange, talonfx, rng, sensors, swerve, swerve_requests | `src/main/include/mayhem/sim/` those headers |
| `mayhem-game` | camera, game_pieces, cylinder_pieces, mechanism_collision (modules at its root, e.g. `mayhem_game::cylinder_pieces`) and `mayhem_game::games::reefscape2025` | the rest of `mayhem/sim/` + `games/reefscape2025.hpp` |
| `mayhem-project` | `robot.mayhem.json` as Rust data (the C++ `commands/MayhemProject.h`), generated | Mayhem's C++ exporter output |
| `robot` | Everything robot-specific (lib + `robot` binary) and the sim world, tests in `crates/robot/tests/` | `src/main/cpp`, `src/main/include` (non-mayhem), `src/test/cpp` |

`mayhem-sim` and `mayhem-game` depend on nothing else (it is pure C++17 with no dependencies in C++ too).
`games/rebuilt2026*.hpp` is NOT ported (another season).

## Naming (mechanical, so code written against a module that isn't done yet still matches)

- Namespace `a::b` → module `a::b` (snake_case). One Rust file per C++ header (+ its .cpp):
  `subsystems/arm/ArmKinematics.h` → `crates/robot/src/subsystems/arm/arm_kinematics.rs`;
  `mayhem/sim/talonfx.hpp` → `crates/mayhem-sim/src/talonfx.rs` (module `mayhem_sim::talonfx`).
  Re-export the main types at the crate root too (`mayhem_sim::TalonFx`).
- Types keep their C++ names: `TalonFx`, `SwerveSim`, `CylinderPieces`, `ArmState`, `Superstructure`.
- Functions and methods → snake_case of the C++ name, keeping a `Get`/`Set` prefix:
  `GetGoal()` → `get_goal()`, `ArmHeight()` → `arm_height()`, `ToPose2d` → `to_pose2d`,
  `RotorPosition()` → `rotor_position()`, `IsRed()` → `is_red()`.
- Constants `kFooBar` → `FOO_BAR` (`kL4TipHeight` → `L4_TIP_HEIGHT`, `kMaxReachM` → `MAX_REACH_M`).
  `constexpr` functions → `const fn` when possible.
- Fields `maxTiltDeg` / `m_maxTilt` → `max_tilt_deg` / `max_tilt`. Plain-data structs get `pub`
  fields and `#[derive(Clone, Copy?, Debug, Default?, PartialEq?)]` with the same defaults as the
  C++ member initializers (write `impl Default` by hand when they are not zero).
- Enum variants → UpperCamelCase: `kPivot` → `Pivot`, `STOW` → `Stow`, `PREP_L4` → `PrepL4`,
  `INTAKING_CORAL` → `IntakingCoral`. Keep the C++ order (it is sometimes indexed).
- Overloads: a suffix that says what differs (`from_phoenix_talon`, `from_phoenix_canrange`).
- Default arguments: keep the full parameter list; add a short helper only when it helps callers.
- `std::array<double, 3>` vectors (mayhem `Vec3`/`Vec2`) → `[f64; 3]` / `[f64; 2]` type aliases.
- `std::optional` → `Option`, `std::variant` → `enum`, `std::function` → `Box<dyn Fn..>` (or a
  generic), virtual interfaces (`JointIO`) → traits.
- WPILib units: plain `f64` in SI (metres, radians, seconds, volts, amps), as the C++ `.value()`
  calls already did. Phoenix rotations stay rotations.

## Numerical parity (this is what makes the comparison work)

- `f64` everywhere the C++ uses `double`; `f32` where it uses `float`.
- **Keep every expression's operation order** as in C++ (`a * b / c` stays `a * b / c`, not
  `a / c * b`); keep `std::hypot` → `f64::hypot`, `std::clamp` → `.clamp()` (note: Rust's clamp
  panics if min > max; where C++ might call clamp with min > max, write `max(min, min(v, hi))` in
  the C++ argument order instead), `std::fmod` → `%` on f64 (same semantics), `std::round` →
  `.round()`, `std::remainder` → write it out (round-half-even of the quotient).
- Same iteration orders: `std::map` → `BTreeMap`; `std::unordered_map` iteration order must not
  leak into behavior (check, and use a `Vec`/`BTreeMap` if it does).
- Same integer semantics (`int` → `i32`, `std::size_t` → `usize`), same RNG (port `mayhem::sim::rng`
  bit for bit).
- No `unsafe` outside the FFI backends. No new external crates except `serde`/`serde_json`
  (project data) and `cc` (the Phoenix shim build) without asking.

## Global state

C++ singletons (`sim::PhysicsWorld::Get()`, Phoenix's signal registry, the logger) become
**thread-local** state in Rust (`thread_local!` + accessor functions/`with_*` closures). Rust tests
run in parallel threads, so each test gets its own robot, world and clock. Never use a process-wide
`static mut`.

## Docs and comments

Port the C++ comments (they explain *why*); keep them accurate to the Rust. Every public item keeps
its doc comment.

## Tests

Port each C++ test to Rust with the same name in snake_case and the same numbers. A test that
can't pass yet because another crate isn't ported is still written; mark it
`#[ignore = "needs <crate>"]` only until that crate lands.

## Working rules for porters

- Only edit files in the crate(s) you own. If you need something from a crate another porter owns,
  write your code against the name this document predicts, and list it in your final report.
- Build and test only your crate: `cargo test -p <crate>` (`cargo build -p <crate>`).
- Don't run Gradle, don't touch `src/` (the C++ stays the reference), don't commit.
- When done: `cargo fmt -p <crate>`, `cargo clippy -p <crate>` clean of errors, all your tests pass.
  Report what is ported, what isn't, every place behavior might differ from C++ and why.
