# Rust robot

Run from the repo root. The Cargo binary is the Rust program. Gradle and Mayhem's existing
review tools still build the C++ reference. The Rust desktop tests use stepped simulation
time and run the actual robot loop.

```sh
cargo test --workspace
cargo clippy -p robot --tests -- -D warnings
tools/verify.sh --same-behavior
BEHAVIOR_TRACE_OUT="$PWD/build/verify/rust.txt" cargo test -p robot --test behavior_trace
python3 tools/rust/compare-traces.py build/verify/trace-head.txt build/verify/rust.txt
```

The normal test judges completion at 15 seconds, disables, then checks leave and scoring.
With trace output it records 800 enabled loops per auto to match BehaviorTrace.cpp,
plus both scripted teleop sessions. Trace scores precede the disable transition.
The comparison prints peak horizontal displacement and differing state or score counts.
It fails on alignment or final score differences. It does not require identical trajectories.

To capture a single blue ABBA replay with the simulated field and Driver Station, run

```sh
TRACE_ONLY='ABBA 4 Coral/B' ROBOT_LOG_DIR="$PWD/build/abba" cargo test -p robot --test behavior_trace -- --nocapture
```

Open the resulting WPILOG in Mayhem or AdvantageScope. Use /RealOutputs/Sim/LastScore,
Points, HoldsCoral and CoralScored for game events. The first five loops are disabled.

See [roboRIO build instructions](README-roborio.md) for the hardware target.
