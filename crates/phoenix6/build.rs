//! Builds the Phoenix 6 shim for the `roborio` feature.
//!
//! Environment (see tools/rust/README-roborio.md):
//! - `PHOENIX_INCLUDE_DIR`: the Phoenix 6 headers (the dir containing `ctre/`), from the
//!   `api-cpp` / `wpiapi-cpp` `headers` zips.
//! - `WPILIB_INCLUDE_DIR`: the WPILib headers (wpimath, wpiutil, units, frc, hal...), all
//!   extracted into one dir.
//! - `PHOENIX_ROBORIO_LIB_DIR`: the linuxathena `.so` files (CTRE_Phoenix6_WPI,
//!   CTRE_PhoenixTools) to link against.
//! - `CXX` (via the cc crate): the roboRIO C++ compiler, e.g.
//!   `arm-frc2026-linux-gnueabi-g++` from `./gradlew installRoboRioToolchain`.
//!
//! Without the include dirs the shim is not compiled (a `cargo:warning` says so), so
//! `cargo check --features roborio` works on a development machine; linking a roboRIO binary
//! needs them.

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/shim/phoenix_shim.cpp");
    println!("cargo:rerun-if-changed=src/shim/phoenix_shim.h");
    println!("cargo:rerun-if-changed=src/shim/phoenix_shim_types.h");
    println!("cargo:rerun-if-changed=src/shim/phoenix_shim_generated.inc");
    println!("cargo:rerun-if-env-changed=PHOENIX_INCLUDE_DIR");
    println!("cargo:rerun-if-env-changed=WPILIB_INCLUDE_DIR");
    println!("cargo:rerun-if-env-changed=PHOENIX_ROBORIO_LIB_DIR");

    // Only the roborio feature compiles the C++ shim.
    #[cfg(feature = "roborio")]
    build_shim();
}

#[cfg(feature = "roborio")]
fn build_shim() {
    let phoenix = std::env::var("PHOENIX_INCLUDE_DIR").ok();
    let wpilib = std::env::var("WPILIB_INCLUDE_DIR").ok();
    let (Some(phoenix), Some(wpilib)) = (phoenix, wpilib) else {
        println!(
            "cargo:warning=phoenix6: PHOENIX_INCLUDE_DIR / WPILIB_INCLUDE_DIR not set; the \
             Phoenix shim is not compiled (fine for `cargo check`, a roboRIO link needs it; \
             see tools/rust/README-roborio.md)"
        );
        return;
    };
    cc::Build::new()
        .cpp(true)
        .std("c++20")
        .file("src/shim/phoenix_shim.cpp")
        .include("src/shim")
        .include(&phoenix)
        .include(&wpilib)
        .flag_if_supported("-Wno-deprecated-declarations")
        .flag_if_supported("-Wno-psabi")
        .compile("phoenix_shim");

    if let Ok(lib_dir) = std::env::var("PHOENIX_ROBORIO_LIB_DIR") {
        println!("cargo:rustc-link-search=native={lib_dir}");
        println!("cargo:rustc-link-lib=dylib=CTRE_Phoenix6_WPI");
        println!("cargo:rustc-link-lib=dylib=CTRE_PhoenixTools");
        // The Phoenix swerve templates also call WPILib symbols directly.
        println!("cargo:rustc-link-lib=dylib=wpilibc");
        println!("cargo:rustc-link-lib=dylib=wpimath");
    } else {
        println!(
            "cargo:warning=phoenix6: PHOENIX_ROBORIO_LIB_DIR not set; CTRE_Phoenix6_WPI and \
             CTRE_PhoenixTools must be found by the linker some other way"
        );
    }
}
