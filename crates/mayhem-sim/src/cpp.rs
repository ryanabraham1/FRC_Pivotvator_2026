//! The C++ standard library's `std::min`, `std::max`, `std::clamp`, `std::lerp` and three-argument
//! `std::hypot` on doubles, exactly.
//!
//! Rust's `f64::min`/`max` treat NaN and the sign of zero differently from `std::min`/`max`
//! (`std::max(0.0, -0.0)` is `0.0`, the first argument; `f64::max` may return either), and
//! `f64::clamp` panics when `lo > hi` where `std::clamp` just returns a bound. The port calls
//! these everywhere the C++ calls the `std` versions, so every result matches bit for bit.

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

/// `std::min({a, b, c, ...})`: the first smallest.
#[inline]
pub fn min_of(values: &[f64]) -> f64 {
    let mut best = values[0];
    for &v in &values[1..] {
        if v < best {
            best = v;
        }
    }
    best
}

/// `std::max({a, b, c, ...})`: the first largest.
#[inline]
pub fn max_of(values: &[f64]) -> f64 {
    let mut best = values[0];
    for &v in &values[1..] {
        if best < v {
            best = v;
        }
    }
    best
}

/// C++20 `std::lerp(a, b, t)` as libstdc++ and libc++ both implement it (P0811): exact at
/// `t == 1`, and monotonic, so not always `a + t * (b - a)`.
#[inline]
pub fn lerp(a: f64, b: f64, t: f64) -> f64 {
    if (a <= 0.0 && b >= 0.0) || (a >= 0.0 && b <= 0.0) {
        return t * b + (1.0 - t) * a;
    }
    if t == 1.0 {
        return b;
    }
    let x = a + t * (b - a);
    if (t > 1.0) == (b > a) {
        if b < x {
            x
        } else {
            b
        }
    } else if x < b {
        x
    } else {
        b
    }
}

/// C++17 three-argument `std::hypot(x, y, z)` as libc++ (clang, macOS) implements it: scaled by a
/// power of two only near overflow or underflow, else `sqrt(x*x + y*y + z*z)`. (libstdc++ divides
/// by the largest argument instead, which can differ in the last bit.)
#[inline]
pub fn hypot3(x: f64, y: f64, z: f64) -> f64 {
    const EXP: i32 = f64::MAX_EXP / 2;
    let overflow_threshold = 2f64.powi(EXP);
    let overflow_scale = 2f64.powi(-(EXP + 20));
    let max_abs = x.abs().max(y.abs().max(z.abs()));
    let scale = if max_abs > overflow_threshold {
        overflow_scale
    } else if max_abs < 1.0 / overflow_threshold {
        1.0 / overflow_scale
    } else {
        1.0
    };
    let (x, y, z) = (x * scale, y * scale, z * scale);
    (x * x + y * y + z * z).sqrt() / scale
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_std_semantics() {
        assert!(max(0.0, -0.0).is_sign_positive());
        // std::max returns the first argument on ties, so the sign of zero follows it.
        assert!(max(-0.0, 0.0).is_sign_negative());
        assert!(min(-0.0, 0.0).is_sign_negative());
        assert!(max(f64::NAN, 1.0).is_nan());
        assert_eq!(max(1.0, f64::NAN), 1.0);
        assert_eq!(clamp(5.0, 2.0, 1.0), 1.0);
        assert_eq!(clamp(0.0, 2.0, 1.0), 2.0);
        assert_eq!(min_of(&[3.0, 1.0, 2.0]), 1.0);
        assert_eq!(max_of(&[3.0, 1.0, 4.0]), 4.0);
    }

    #[test]
    fn lerp_and_hypot3() {
        assert_eq!(lerp(0.46, 1.45, 1.0), 1.45);
        assert_eq!(lerp(1.58, 1.83, 0.0), 1.58);
        assert_eq!(lerp(-1.0, 1.0, 0.5), 0.0);
        assert_eq!(hypot3(1.0, 2.0, 2.0), 3.0);
        assert_eq!(hypot3(1e300, 0.0, 0.0), 1e300);
    }
}
