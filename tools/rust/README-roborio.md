# Building and deploying the Rust robot to a roboRIO

The Rust crates run in two places:

* **Simulation** (the default): pure Rust, nothing to install. `cargo test` and the Mayhem sim
  use this.
* **roboRIO**: build with `--features roborio`. `frc` then calls the real WPILib HAL and ntcore
  through `extern "C"`. `phoenix6` calls CTRE Phoenix 6 through a small C++ shim
  (`crates/phoenix6/src/shim`).

On a development machine, `cargo check -p frc -p phoenix6 --features roborio` works with
nothing installed. The build scripts print a `cargo:warning` that the libraries are not linked.
Building a real roboRIO binary needs the toolchain and libraries below.

## 1. Toolchain

The roboRIO runs NI Linux RT on an ARM Cortex-A9 (ARMv7, soft-float calling convention). The
Rust target for it is **`armv7-unknown-linux-gnueabi`**.

* Add the Rust standard library for the target: `rustup target add armv7-unknown-linux-gnueabi`.
* For the linker and the C++ compiler, use the FRC 2026 roboRIO GCC toolchain. Install it from
  the repo root with `./gradlew installRoboRioToolchain`, or use the copy the WPILib installer
  puts in `~/wpilib/2026/roborio`. Its executables are in `~/wpilib/2026/roborio/bin` and are
  named `arm-frc2025-linux-gnueabi-gcc` / `-g++`. The 2026 toolchain keeps the 2025 prefix:
  check `ls ~/wpilib/2026/roborio/bin`.

Tell Cargo to link with that toolchain, for example in `~/.cargo/config.toml`, or in the repo's
`.cargo/config.toml` if the team agrees:

```toml
[target.armv7-unknown-linux-gnueabi]
linker = "/Users/<you>/wpilib/2026/roborio/bin/arm-frc2025-linux-gnueabi-gcc"
```

The `cc` crate compiles the Phoenix shim with `CXX`. Set
`CXX_armv7_unknown_linux_gnueabi=~/wpilib/2026/roborio/bin/arm-frc2025-linux-gnueabi-g++`.

## 2. Libraries (linuxathena zips)

Every library is in the local Maven caches that the WPILib installer and GradleRIO fill. Use
the `-linuxathena.zip` files, not the `debug` ones.

| What | Where |
| --- | --- |
| WPILib HAL, ntcore, wpinet, wpiutil (also wpimath if Phoenix needs it) | `~/wpilib/2026/maven/edu/wpi/first/<hal\|ntcore\|wpinet\|wpiutil\|wpimath>/<name>-cpp/2026.2.1/<name>-cpp-2026.2.1-linuxathena.zip` |
| WPILib headers (Phoenix shim only) | the same folders, `*-headers.zip` (hal, ntcore, wpiutil, wpinet, wpimath, wpilibc) |
| NI libraries (link time only; they are already on the roboRIO image) | `~/wpilib/2026/maven/edu/wpi/first/ni-libraries/{netcomm,chipobject,visa,runtime}/2026.1.2/*-linuxathena.zip` (also `*-headers.zip`) |
| CTRE Phoenix 6 26.3.0 | `~/.gradle/caches/modules-2/files-2.1/com.ctre.phoenix6/{wpiapi-cpp,api-cpp,tools}/26.3.0/<hash>/*-linuxathena.zip` (also `*-headers.zip`) |

Unzip all the linuxathena zips into one folder, for example `~/frc-rio-libs`. Inside each zip
the libraries are under `linux/athena/shared/`. Unzip the header zips into another folder, for
example `~/frc-rio-include`.

Set these environment variables for the build:

| Variable | Used by | Value |
| --- | --- | --- |
| `WPILIB_ROBORIO_LIB_DIR` | `crates/frc/build.rs` | the folder of WPILib and NI `.so` files. Links `wpiHal`, `ntcore`, `wpinet`, `wpiutil`. |
| `PHOENIX_ROBORIO_LIB_DIR` | `crates/phoenix6/build.rs` | the folder of Phoenix `.so` files. Links `CTRE_Phoenix6_WPI`, `CTRE_PhoenixTools`. |
| `PHOENIX_INCLUDE_DIR` | `crates/phoenix6/build.rs` | the folder of Phoenix headers (the one that contains `ctre/`) |
| `WPILIB_INCLUDE_DIR` | `crates/phoenix6/build.rs` | the folder of WPILib headers (`frc/`, `hal/`, `units/`, `wpi/`, ...) |
| `CXX_armv7_unknown_linux_gnueabi` | `cc` | the roboRIO `g++` |

If the NI libraries are in a different folder from the WPILib ones, add `-L` for it:
`RUSTFLAGS="-L ~/frc-rio-libs/ni"`. libwpiHal needs them when it is linked.

Then build:

```sh
cargo build --release --target armv7-unknown-linux-gnueabi -p robot --features roborio
```

(The `robot` crate turns on `frc/roborio` and `phoenix6/roborio` through its own `roborio`
feature.)

## 3. Deploy (what GradleRIO does for a C++ robot)

GradleRIO 2026's `FRCNativeArtifact` deploys over SSH to `admin@roborio-<team>-frc.local`
(or `10.TE.AM.2`). Do the same steps by hand or in a script:

1. **Stop the running program:**
   `ssh admin@RIO '. /etc/profile.d/natinst-path.sh; /usr/local/frc/bin/frcKillRobot.sh -t 2> /dev/null'`
2. **Libraries:** copy every `.so` the binary needs to `/usr/local/frc/third-party/lib`. That is
   the WPILib `.so` files (`libwpiHal.so`, `libntcore.so`, `libwpinet.so`, `libwpiutil.so`,
   `libwpimath.so`) and the Phoenix ones (`libCTRE_Phoenix6_WPI.so`, `libCTRE_PhoenixTools.so`).
   Do not copy the NI libraries: they come with the image. Leave out `*.so.debug`. Then run:
   `ssh admin@RIO 'chmod -R 777 /usr/local/frc/third-party/lib || true; chown -R lvuser:ni /usr/local/frc/third-party/lib; ldconfig'`
3. **Binary:** copy `target/armv7-unknown-linux-gnueabi/release/robot` to
   `/home/lvuser/frcUserProgram`, then:
   `ssh admin@RIO 'chmod +x "/home/lvuser/frcUserProgram"; chown lvuser "/home/lvuser/frcUserProgram"; setcap cap_sys_nice+eip "/home/lvuser/frcUserProgram"'`
   (`setcap` lets the program set real-time thread priorities.)
4. **Deploy files:** copy `src/main/deploy/` to `/home/lvuser/deploy/`. On the robot,
   `frc::filesystem::get_deploy_directory()` returns `/home/lvuser/deploy`.
5. **robotCommand:** this file is how the roboRIO's robot launcher starts the program.
   GradleRIO's `RobotCommandArtifact` writes the quoted binary path followed by a space:
   ```sh
   ssh admin@RIO "echo '\"/home/lvuser/frcUserProgram\" ' > /home/lvuser/robotCommand; chmod +x /home/lvuser/robotCommand; chown lvuser /home/lvuser/robotCommand"
   ```
6. **Start it:**
   `ssh admin@RIO 'sync; . /etc/profile.d/natinst-path.sh; /usr/local/frc/bin/frcKillRobot.sh -t -r 2> /dev/null'`

Robot output goes to the Driver Station console. Data logs go to `/u/logs` when a USB stick is
plugged in (mounted at `/u`), otherwise to `/home/lvuser/logs`.

## Notes

* Sim and roboRIO share everything except `crates/frc/src/hal/real.rs`, `crates/frc/src/nt/real.rs`
  and `crates/phoenix6/src/ffi.rs`. Those are the only places with `unsafe`.
* The FFI structs are hand-written to match the WPILib 2026.2.1 and Phoenix 26.3.0 headers.
  When either is upgraded, check them against the new headers. Phoenix has a roborio-only test
  that checks struct sizes and offsets.
* On the roboRIO the robot loop waits on a HAL notifier (`HAL_UpdateNotifierAlarm` /
  `HAL_WaitForNotifierAlarm`), as the C++ TimedRobot does.
