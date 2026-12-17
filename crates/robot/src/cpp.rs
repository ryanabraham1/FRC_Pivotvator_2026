//! The C++ standard library's `std::min`, `std::max` and `std::clamp` on doubles, exactly.
//!
//! Rust's `f64::min`/`max` treat NaN and the sign of zero differently from `std::min`/`max`
//! (`std::max(0.0, -0.0)` is `0.0`, the first argument; `f64::max` may return either), and
//! `f64::clamp` panics when `lo > hi` where `std::clamp` just returns a bound. The port calls
//! these everywhere the C++ calls the `std` versions, so every result matches bit for bit.
//!
//! (The same helpers as `mayhem_sim::cpp`; this crate keeps its own copy so it builds without
//! the physics crates.)

/// `std::min(a, b)`: `(b < a) ? b : a` (the first argument on ties and NaN).
#[inline]
pub fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `std::max(a, b)`: `(a < b) ? b : a` (the first argument on ties and NaN).
#[inline]
pub fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// `std::clamp(v, lo, hi)`: `v < lo ? lo : (hi < v ? hi : v)`. Never panics (with `lo > hi`
/// it returns a bound, like the C++).
#[inline]
pub fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if hi < v {
        hi
    } else {
        v
    }
}

/// `std::clamp` on `int`.
#[inline]
pub fn clamp_i32(v: i32, lo: i32, hi: i32) -> i32 {
    if v < lo {
        lo
    } else if hi < v {
        hi
    } else {
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_std_semantics() {
        assert!(max(0.0, -0.0).is_sign_positive());
        assert!(max(-0.0, 0.0).is_sign_negative());
        assert!(min(-0.0, 0.0).is_sign_negative());
        assert!(min(0.0, -0.0).is_sign_positive());
        assert!(max(f64::NAN, 1.0).is_nan());
        assert_eq!(max(1.0, f64::NAN), 1.0);
        assert_eq!(clamp(5.0, 2.0, 1.0), 1.0);
        assert_eq!(clamp(0.0, 2.0, 1.0), 2.0);
        assert_eq!(clamp_i32(0, 1, 10), 1);
    }
}
