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

Use an official Rust compiler and standard library from the same distribution. A Homebrew
compiler can reject an upstream rust-std archive even with the same version number. For a
project-local toolchain, install the official rustc and rust-std components for the host and
rust-std for ARM with their install.sh scripts using the same
`--prefix="$PWD/target/rio/toolchain" --disable-ldconfig` from the repository root.
The build script detects this compiler. Otherwise it uses Cargo's normal compiler.

## 2. Cross-build

Run from the repository root after installing WPILib 2026 and fetching the C++ project's
Gradle dependencies. The script uses the following local caches.

* `~/wpilib/2026/maven/edu/wpi/first` holds WPILib 2026.2.1 and NI 2026.1.2.
* `~/.gradle/caches/modules-2/files-2.1/com.ctre.phoenix6` holds Phoenix 26.3.0
  (wpiapi-cpp and tools, headers and linuxathena).

Set WPILIB_HOME to the installation directory containing roborio and maven, or GRADLE_USER_HOME
to your Gradle directory if needed.

```sh
tools/rust/build-rio.sh
file target/armv7-unknown-linux-gnueabi/release/robot
```

The script extracts the libraries under `target/rio/sdk-rio-2026.2.1-26.3.0-2026.1.2`,
creates the NI soname links needed for dependency resolution, and sets the Cargo linker,
compiler, archiver, include and library paths for this build only. The linker uses rpath-link
to find transitive dependencies without embedding a development machine path. A successful
build checks the ARM link. It does not test startup, timing, sensors or motor operation.
This command never connects to a robot.

## 3. Deploy (what GradleRIO does for a C++ robot)

GradleRIO 2026's `FRCNativeArtifact` deploys over SSH to `admin@roborio-<team>-frc.local`
(or `10.TE.AM.2`). Do the same steps by hand or in a script:

1. **Stop the running program:**
   `ssh admin@RIO '. /etc/profile.d/natinst-path.sh; /usr/local/frc/bin/frcKillRobot.sh -t 2> /dev/null'`
2. **Libraries:** copy every `.so` the binary needs to `/usr/local/frc/third-party/lib`. That is
   the WPILib `.so` files (`libwpiHal.so`, `libntcore.so`, `libwpinet.so`, `libwpiutil.so`,
   `libwpimath.so`, `libwpilibc.so`) and the Phoenix ones (`libCTRE_Phoenix6_WPI.so`, `libCTRE_PhoenixTools.so`).
   Do not copy the NI libraries: they come with the image. Leave out `*.so.debug`. Then run:
   `ssh admin@RIO 'chmod -R u+rwX,go+rX /usr/local/frc/third-party/lib || true; chown -R lvuser:ni /usr/local/frc/third-party/lib; ldconfig'`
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

Robot output goes to the Driver Station console. Data logs go to `/U/wpilogs` when `/U` exists,
otherwise to `/home/lvuser/wpilogs`.

## Notes

* Sim and roboRIO share everything except `crates/frc/src/hal/real.rs`, `crates/frc/src/nt/real.rs`
  and `crates/phoenix6/src/ffi.rs`. Those are the only places with `unsafe`.
* The FFI structs are hand-written to match the WPILib 2026.2.1 and Phoenix 26.3.0 headers.
  When either is upgraded, check them against the new headers. Phoenix has a roborio-only test
  that checks struct sizes and offsets.
* On the roboRIO the robot loop waits on a HAL notifier (`HAL_UpdateNotifierAlarm` /
  `HAL_WaitForNotifierAlarm`), as the C++ TimedRobot does.
