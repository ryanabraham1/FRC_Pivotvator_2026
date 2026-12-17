//! SampledSignal and GyroModel: the Signals and Gyro parts of Mayhem's
//! `tests/sim_sensors_test.cpp` (same numbers). The camera parts are in mayhem-game.

mod common;
use mayhem_sim::*;

const DT: f64 = 0.001;

#[test]
fn signals() {
    let mut s = SampledSignal::<f64>::new(0.01, 0.005);
    let (mut seen_at_20, mut stamp_at_20) = (-1.0, -1.0);
    for k in 0..=30 {
        let t = k as f64 * DT;
        s.update(t, &t); // the true value is the time itself
        if k == 20 {
            seen_at_20 = *s.value();
            stamp_at_20 = s.timestamp();
        }
    }
    // At t = 20 ms: samples at 0, 10, 20 ms; the 20 ms one arrives at 25 ms, so 10 ms is visible.
    near!(
        seen_at_20,
        0.010,
        1e-12,
        "100 Hz with 5 ms latency: value at 20 ms is the 10 ms sample"
    );
    near!(stamp_at_20, 0.010, 1e-12, "timestamp is the capture time");
}

#[test]
fn gyro() {
    // 1% scale error over ten turns, plus 0.001 rad/s bias over the same 20 s.
    let p = GyroParams {
        scale_error: 0.01,
        bias_rad_per_s: 0.001,
        update_period_s: 0.0,
        ..Default::default()
    };
    let mut g = GyroModel::new(p);
    let w = 10.0 * 2.0 * PI / 20.0;
    for k in 0..=20000 {
        let t = k as f64 * DT;
        g.step(t, DT, w * t, [0.0, 0.0, w]);
    }
    let expected = 1.01 * 10.0 * 2.0 * PI + 0.001 * 20.0;
    println!(
        "gyro: ten turns read {:.4} rad (expected {expected:.4})",
        g.yaw()
    );
    near!(g.yaw(), expected, 1e-3, "scale error and bias accumulate");

    let sat = GyroParams {
        update_period_s: 0.0,
        ..Default::default()
    };
    let mut s = GyroModel::new(sat);
    for k in 0..=1000 {
        s.step(k as f64 * DT, DT, 40.0 * k as f64 * DT, [0.0, 0.0, 40.0]);
    }
    near!(
        s.yaw(),
        34.9,
        0.05,
        "spinning past 2000 deg/s under-reports"
    );
    near!(s.rates()[2], 34.9, 1e-9, "the rate saturates");

    let rw = GyroParams {
        bias_random_walk: 0.0005,
        yaw_noise_rad: 0.001,
        ..Default::default()
    };
    let mut a = GyroModel::new(rw);
    let mut b = GyroModel::new(rw);
    for k in 0..=5000 {
        a.step(k as f64 * DT, DT, 0.0, [0.0; 3]);
        b.step(k as f64 * DT, DT, 0.0, [0.0; 3]);
    }
    println!(
        "gyro still for 5 s with bias instability: {:.5} rad",
        a.yaw()
    );
    assert!(
        a.yaw() == b.yaw() && a.yaw() != 0.0,
        "random walk is seeded and deterministic"
    );
}
