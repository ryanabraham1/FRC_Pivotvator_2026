//! Links the roboRIO's WPILib libraries for the `roborio` feature.
//!
//! `WPILIB_ROBORIO_LIB_DIR`: a directory with the linuxathena `.so` files of WPILib 2026.2.1
//! (`libwpiHal.so`, `libntcore.so`, `libwpiutil.so`, `libwpinet.so`) and the NI libraries they
//! need (see tools/rust/README-roborio.md). Without it nothing is linked, which is fine for
//! `cargo check`.

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=WPILIB_ROBORIO_LIB_DIR");
    if std::env::var_os("CARGO_FEATURE_ROBORIO").is_none() {
        return;
    }
    match std::env::var("WPILIB_ROBORIO_LIB_DIR") {
        Ok(dir) => {
            println!("cargo:rustc-link-search=native={dir}");
            for lib in ["wpiHal", "ntcore", "wpinet", "wpiutil"] {
                println!("cargo:rustc-link-lib=dylib={lib}");
            }
        }
        Err(_) => println!(
            "cargo:warning=frc: WPILIB_ROBORIO_LIB_DIR is not set; the roboRIO libraries are not \
             linked (fine for `cargo check`; see tools/rust/README-roborio.md)"
        ),
    }
}
