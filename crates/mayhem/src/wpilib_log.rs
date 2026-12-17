//! WPILOG state observer (`mayhem/wpilib_log.hpp`).
//!
//! TODO(wpilog): `WpiLogObserver` (one observer per machine: string entries
//! Mayhem/States/<machine>/{state,transition,from,to}, Mayhem/Schema/<machine> written by
//! describe, Mayhem/Goals/<machine>/{id,translationError,rotationError,reached}, a boolean entry
//! per registered guard at Mayhem/States/<machine>/guards/<transition>/<input>, and a typed entry
//! per registered input at its channel or Mayhem/States/<machine>/inputs/<key>; timestamps are
//! `(seconds * 1e6) as i64`) needs the `wpilog` crate's DataLog entries; port it when that crate
//! lands. It implements [`crate::StateObserver`] including `describe` and `register_guard`.
