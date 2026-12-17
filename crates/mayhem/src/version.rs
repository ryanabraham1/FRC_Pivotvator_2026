//! Mayhem C++ library version (`mayhem/version.hpp`). CMake, the MayhemCpp vendordep and
//! `mayhem.mjs vendor` read MAYHEM_CPP_VERSION from the C++ header; this is the version the Rust
//! port was made from.

/// The Mayhem C++ library version this crate ports (`MAYHEM_CPP_VERSION`).
pub const CPP_VERSION: &str = "0.17.1";
