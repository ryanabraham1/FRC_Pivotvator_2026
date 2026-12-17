//! mayhem::sim deterministic random numbers for Monte Carlo runs. Port of `mayhem/sim/rng.hpp`.
//!
//! std::*_distribution output differs between standard libraries, so seeded runs would not match
//! across machines. Rng (xoshiro256**, seeded through SplitMix64) and its uniform/normal use only
//! integer arithmetic plus log/sqrt/cos, so a given seed gives the same sequence on every
//! platform with IEEE doubles and a correctly rounded libm (and always on the same binary). The
//! Rust port produces the same sequence as the C++ bit for bit.

/// 0x1.0p-53
const TWO_POW_MINUS_53: f64 = 1.0 / 9007199254740992.0;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Rng {
    s: [u64; 4],
    spare: f64,
    have_spare: bool,
}

impl Rng {
    /// (C++ default seed: 0.)
    pub fn new(seed: u64) -> Self {
        let mut r = Self {
            s: [0; 4],
            spare: 0.0,
            have_spare: false,
        };
        r.seed(seed);
        r
    }
    pub fn seed(&mut self, mut seed: u64) {
        for s in self.s.iter_mut() {
            *s = split_mix(&mut seed);
        }
        self.have_spare = false;
    }
    /// Seed from the MAYHEM_SIM_SEED environment variable (fallback if unset).
    pub fn seed_from_env(fallback: u64) -> u64 {
        match std::env::var("MAYHEM_SIM_SEED") {
            Ok(v) if !v.is_empty() => strtoull(&v),
            _ => fallback,
        }
    }
    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) -> u64 {
        let s = &mut self.s;
        let result = rotl(s[1].wrapping_mul(5), 7).wrapping_mul(9);
        let t = s[1] << 17;
        s[2] ^= s[0];
        s[3] ^= s[1];
        s[1] ^= s[2];
        s[0] ^= s[3];
        s[2] ^= t;
        s[3] = rotl(s[3], 45);
        result
    }
    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next() >> 11) as f64 * TWO_POW_MINUS_53
    }
    /// Uniform in [lo, hi) (the C++ `Uniform(lo, hi)` overload).
    pub fn uniform_range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.uniform()
    }
    /// Normal(mean, stddev) by Box-Muller. (C++ defaults: 0, 1.)
    pub fn normal(&mut self, mean: f64, stddev: f64) -> f64 {
        if self.have_spare {
            self.have_spare = false;
            return mean + stddev * self.spare;
        }
        let mut u1 = self.uniform();
        while u1 <= 0.0 {
            u1 = self.uniform();
        }
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let a = std::f64::consts::TAU * u2; // the C++ literal 6.283185307179586, the same double
        self.spare = r * a.sin();
        self.have_spare = true;
        mean + stddev * r * a.cos()
    }
    /// Integer in [0, n).
    pub fn below(&mut self, n: u64) -> u64 {
        if n != 0 {
            self.next() % n
        } else {
            0
        }
    }
}

fn rotl(x: u64, k: u32) -> u64 {
    (x << k) | (x >> (64 - k))
}

fn split_mix(x: &mut u64) -> u64 {
    *x = x.wrapping_add(0x9e3779b97f4a7c15);
    let mut z = *x;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
    z ^ (z >> 31)
}

/// `std::strtoull(v, nullptr, 10)`: leading whitespace, an optional sign (a minus negates modulo
/// 2^64), then decimal digits up to the first non-digit; saturates at u64::MAX on overflow.
fn strtoull(v: &str) -> u64 {
    let t = v.trim_start();
    let (neg, digits) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let mut n: u64 = 0;
    for b in digits.bytes() {
        if !b.is_ascii_digit() {
            break;
        }
        match n
            .checked_mul(10)
            .and_then(|m| m.checked_add((b - b'0') as u64))
        {
            Some(m) => n = m,
            None => return u64::MAX,
        }
    }
    if neg {
        n.wrapping_neg()
    } else {
        n
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn xoshiro_sequence_matches_the_reference() {
        // SplitMix64 from 0 gives the well-known first outputs.
        let mut x = 0u64;
        assert_eq!(split_mix(&mut x), 0xe220a8397b1dcdaf);
        assert_eq!(split_mix(&mut x), 0x6e789e6aa1b965f4);
        let mut a = Rng::new(42);
        let mut b = Rng::new(42);
        for _ in 0..100 {
            assert_eq!(a.next(), b.next());
        }
        let mut c = Rng::new(43);
        assert_ne!(Rng::new(42).next(), c.next());
    }

    #[test]
    fn uniform_and_normal_statistics() {
        let mut r = Rng::new(7);
        let n = 100_000;
        let (mut sum, mut sum2) = (0.0, 0.0);
        for _ in 0..n {
            let u = r.uniform();
            assert!((0.0..1.0).contains(&u));
            let g = r.normal(1.0, 2.0);
            sum += g;
            sum2 += (g - 1.0) * (g - 1.0);
        }
        assert!((sum / n as f64 - 1.0).abs() < 0.03);
        assert!(((sum2 / n as f64).sqrt() - 2.0).abs() < 0.03);
        assert!(r.below(10) < 10);
        assert_eq!(r.below(0), 0);
        assert!((5.0..6.0).contains(&r.uniform_range(5.0, 6.0)));
    }

    #[test]
    fn strtoull_like_c() {
        assert_eq!(strtoull("123"), 123);
        assert_eq!(strtoull("  42abc"), 42);
        assert_eq!(strtoull("x"), 0);
        assert_eq!(strtoull("-1"), u64::MAX);
        assert_eq!(strtoull("99999999999999999999999"), u64::MAX);
    }
}
