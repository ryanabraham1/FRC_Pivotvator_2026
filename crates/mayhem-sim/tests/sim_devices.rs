//! Motor curves, TalonFX emulation, battery and 1-DOF mechanisms. Port of Mayhem's
//! `tests/sim_devices_test.cpp` (same numbers).
// (Configs are built field by field, as the C++ test does.)
#![allow(clippy::field_reassign_with_default)]

use mayhem_sim::canrange::UpdateMode;
use mayhem_sim::talonfx::*;
use mayhem_sim::*;
use std::cell::RefCell;
use std::rc::Rc;

const DT: f64 = 0.001;

macro_rules! near {
    ($a:expr, $b:expr, $tol:expr, $what:expr) => {{
        let (a, b, tol) = ($a as f64, $b as f64, $tol as f64);
        assert!(
            (a - b).abs() <= tol,
            "{}: {} vs {} (tol {})",
            $what,
            a,
            b,
            tol
        );
    }};
}

fn flywheel(inertia: f64, gearing: f64, viscous: f64, coulomb: f64) -> Flywheel {
    Flywheel {
        inertia,
        gearing,
        viscous,
        coulomb_friction: coulomb,
        ..Default::default()
    }
}

#[allow(clippy::too_many_arguments)]
fn arm(
    inertia: f64,
    gearing: f64,
    mass: f64,
    length: f64,
    min: f64,
    max: f64,
    stiffness: f64,
    start: f64,
) -> Arm {
    Arm {
        inertia,
        gearing,
        mass_kg: mass,
        com_length_m: length,
        min_angle: min,
        max_angle: max,
        hard_stop_stiffness: stiffness,
        start_angle: start,
        ..Default::default()
    }
}

#[allow(clippy::too_many_arguments)]
fn elevator(
    mass: f64,
    drum: f64,
    gearing: f64,
    min: f64,
    max: f64,
    angle: f64,
    stiffness: f64,
    start: f64,
) -> Elevator {
    Elevator {
        mass_kg: mass,
        drum_radius: drum,
        gearing,
        min,
        max,
        angle_from_horizontal: angle,
        hard_stop_stiffness: stiffness,
        start,
        ..Default::default()
    }
}

fn volts(v: f64) -> VoltageOut {
    VoltageOut {
        volts: v,
        ..Default::default()
    }
}

fn step_fly(w: &mut Flywheel, t: &mut TalonFx, bus: f64) {
    let tau = t.step(DT, bus, w.rotor_position(), w.rotor_velocity());
    w.step(DT, tau, t.rotor_damping());
}

// Free speed: unloaded rotor at 12 V settles at the published free speed and free current.
#[test]
fn motor_curves() {
    for m in [
        DcMotor::kraken_x60(),
        DcMotor::kraken_x60_foc(),
        DcMotor::falcon500(),
        DcMotor::kraken_x44(),
        DcMotor::neo(),
    ] {
        let cfg = TalonFxConfig {
            supply_limit_enable: false,
            stator_limit_enable: false,
            ..Default::default()
        };
        let mut talon = TalonFx::new(m, cfg);
        talon.set_control(volts(12.0));
        let mut rotor = flywheel(1e-4, 1.0, 0.0, 0.0);
        for _ in 0..3000 {
            step_fly(&mut rotor, &mut talon, 12.0);
        }
        near!(
            rotor.velocity(),
            m.free_speed,
            0.01 * m.free_speed,
            "free speed"
        );
        near!(talon.stator_current(), m.free_current, 0.2, "free current");
        // Stall: rotor held still.
        talon.step(DT, 12.0, 0.0, 0.0);
        near!(
            talon.torque_current(),
            m.stall_current,
            1e-6 * m.stall_current,
            "stall current"
        );
        near!(talon.torque_at(0.0), m.stall_torque, 1e-9, "stall torque");
    }
    // Kv / R / Kt identities.
    let k = DcMotor::kraken_x60();
    near!(
        k.current(k.free_speed, 12.0),
        k.free_current,
        1e-9,
        "Current() at free speed"
    );
    near!(
        k.with_count(2).stall_torque,
        2.0 * k.stall_torque,
        1e-12,
        "WithCount"
    );
    near!(
        k.with_count(2).r(),
        k.r() / 2.0,
        1e-12,
        "WithCount resistance"
    );
    near!(k.with_count(2).kv(), k.kv(), 1e-9, "WithCount Kv");
}

#[test]
fn foc_curve() {
    let mut talon = TalonFx::kraken_x60(TalonFxConfig::default());
    let cfg = TalonFxConfig {
        stator_limit_enable: false,
        supply_limit_enable: false,
        ..Default::default()
    };
    talon.configure(&cfg);
    talon.set_control(VoltageOut {
        volts: 12.0,
        enable_foc: true,
        ..Default::default()
    });
    talon.step(DT, 12.0, 0.0, 0.0);
    near!(talon.torque_at(0.0), 9.37, 1e-9, "FOC stall torque");
    talon.set_control(VoltageOut {
        volts: 12.0,
        enable_foc: false,
        ..Default::default()
    });
    talon.step(DT, 12.0, 0.0, 0.0);
    near!(talon.torque_at(0.0), 7.09, 1e-9, "trapezoidal stall torque");
}

// Shooter-like flywheel under velocity closed loop.
#[test]
fn velocity_loop() {
    let mut cfg = TalonFxConfig::default();
    cfg.slots[0].k_p = 0.5;
    cfg.slots[0].k_v = 12.0 / (6000.0 / 60.0 / 1.5); // V per mechanism rot/s
    cfg.sensor_to_mechanism_ratio = 1.5;
    let mut talon = TalonFx::new(DcMotor::kraken_x60(), cfg);
    let mut wheel = flywheel(0.004, 1.5, 0.0, 0.02);
    talon.set_control(VelocityVoltage {
        velocity: 40.0,
        ..Default::default()
    });
    let mut peak_stator: f64 = 0.0;
    for _ in 0..2000 {
        step_fly(&mut wheel, &mut talon, 12.0);
        peak_stator = peak_stator.max(talon.stator_current().abs());
    }
    near!(
        talon.velocity(),
        40.0,
        0.4,
        "flywheel velocity (mechanism rps)"
    );
    near!(
        wheel.velocity() / (2.0 * PI),
        40.0,
        0.4,
        "flywheel physical speed"
    );
    assert!(peak_stator <= 120.5, "stator limit held: {peak_stator}");
    // A game piece takes energy out; the loop recovers.
    let before = wheel.velocity();
    let e = wheel.energy();
    wheel.remove_energy(0.25 * e);
    assert!(wheel.velocity() < before * 0.9, "energy removed");
    for _ in 0..1500 {
        step_fly(&mut wheel, &mut talon, 12.0);
    }
    near!(talon.velocity(), 40.0, 0.4, "flywheel recovers");
}

// Elevator (50 lb carriage-ish) with position control and gravity feedforward.
#[test]
fn position_and_motion_magic() {
    let make_elevator = || elevator(8.0, 0.0254, 9.0, 0.0, 1.2, PI / 2.0, 0.0, 0.1);
    // Mechanism units: drum rotations (sensor_to_mechanism_ratio = gearing).
    let mut cfg = TalonFxConfig::default();
    cfg.sensor_to_mechanism_ratio = 9.0;
    cfg.slots[0].k_p = 60.0;
    cfg.slots[0].k_d = 1.0;
    cfg.slots[0].k_g = 0.35;
    cfg.slots[0].k_v = 1.1;
    cfg.mm_cruise_velocity = 4.0;
    cfg.mm_acceleration = 12.0;
    cfg.neutral = Neutral::Brake;
    let target = 1.0 / (2.0 * PI * 0.0254); // drum rotations for 1 m

    // PositionVoltage.
    {
        let mut e = make_elevator();
        let mut talon = TalonFx::new(DcMotor::kraken_x60(), cfg);
        talon.set_mechanism_position(e.position() / (2.0 * PI * 0.0254));
        talon.set_control(PositionVoltage {
            position: target,
            ..Default::default()
        });
        for _ in 0..3000 {
            let tau = talon.step(DT, 12.0, e.rotor_position(), e.rotor_velocity());
            e.step(DT, tau, talon.rotor_damping());
        }
        near!(e.position(), 1.0, 0.01, "PositionVoltage elevator height");
        near!(
            talon.position(),
            target,
            0.05,
            "PositionVoltage reported position"
        );
    }
    // Motion Magic trapezoid: reference never exceeds cruise, reaches target.
    for mode in 0..3 {
        let mut e = make_elevator();
        let mut c = cfg;
        if mode == 1 {
            c.mm_jerk = 100.0;
        }
        let mut talon = TalonFx::new(DcMotor::kraken_x60(), c);
        talon.set_mechanism_position(e.position() / (2.0 * PI * 0.0254));
        if mode == 2 {
            c.mm_expo_kv = 1.1;
            c.mm_expo_ka = 0.2;
            talon.configure(&c);
            talon.set_control(MotionMagicExpoVoltage {
                position: target,
                ..Default::default()
            });
        } else {
            talon.set_control(MotionMagicVoltage {
                position: target,
                ..Default::default()
            });
        }
        let (mut max_ref_vel, mut max_err, mut prev_ref): (f64, f64, f64) =
            (0.0, 0.0, talon.position());
        for _ in 0..4000 {
            let tau = talon.step(DT, 12.0, e.rotor_position(), e.rotor_velocity());
            e.step(DT, tau, talon.rotor_damping());
            let r = talon.closed_loop_reference();
            max_ref_vel = max_ref_vel.max((r - prev_ref) / DT);
            prev_ref = r;
            max_err = max_err.max(talon.closed_loop_error().abs());
        }
        let name = ["MotionMagic", "MotionMagic+jerk", "MotionMagicExpo"][mode];
        println!(
            "{name}: max reference velocity {max_ref_vel:.3} rot/s, max tracking error {max_err:.4} rot, final {:.4} m",
            e.position()
        );
        near!(e.position(), 1.0, 0.01, name);
        if mode < 2 {
            assert!(
                max_ref_vel <= c.mm_cruise_velocity + 1e-6,
                "{name} cruise velocity respected: {max_ref_vel}"
            );
        } else {
            assert!(
                max_ref_vel <= 12.0 / c.mm_expo_kv + 1e-6,
                "Expo max velocity respected: {max_ref_vel}"
            );
        }
    }
}

// Arm with ArmCosine kG: exact gravity feedforward holds it at any angle with kP = 0.
#[test]
fn arm_gravity() {
    let (gearing, mass, length) = (60.0, 3.0, 0.4);
    let m = DcMotor::kraken_x60();
    // Volts that cancel gravity at horizontal: torque = m g L / gearing at the rotor.
    let k_g = mass * GRAVITY * length / gearing / m.kt() * m.r();
    for start in [0.0, 0.6, -0.4] {
        let mut a = arm(0.5, gearing, mass, length, -1.5, 1.5, 0.0, start);
        let mut cfg = TalonFxConfig::default();
        cfg.sensor_to_mechanism_ratio = gearing;
        cfg.slots[0].k_g = k_g;
        cfg.slots[0].gravity = Gravity::ArmCosine;
        cfg.slots[0].k_d = 2.0;
        let mut talon = TalonFx::new(m, cfg);
        talon.set_mechanism_position(start / (2.0 * PI));
        talon.set_control(PositionVoltage {
            position: start / (2.0 * PI),
            ..Default::default()
        });
        for _ in 0..1000 {
            let tau = talon.step(DT, 12.0, a.rotor_position(), a.rotor_velocity());
            a.step(DT, tau, talon.rotor_damping());
        }
        // Internal friction of the motor slightly helps; the arm must not sag.
        near!(a.angle(), start, 0.01, "ArmCosine kG holds the arm");
    }
    // Pitch offset changes gravity: tilting the robot makes the held arm sag.
    let mut a = arm(0.5, gearing, mass, length, -1.5, 1.5, 0.0, 0.0);
    a.set_pitch_offset(0.5);
    let mut cfg = TalonFxConfig::default();
    cfg.sensor_to_mechanism_ratio = gearing;
    cfg.slots[0].k_g = k_g;
    cfg.slots[0].gravity = Gravity::ArmCosine;
    let mut talon = TalonFx::new(m, cfg);
    talon.set_control(PositionVoltage {
        position: 0.0,
        ..Default::default()
    });
    for _ in 0..500 {
        let tau = talon.step(DT, 12.0, a.rotor_position(), a.rotor_velocity());
        a.step(DT, tau, talon.rotor_damping());
    }
    assert!(
        a.angle() > 0.005,
        "tilted robot changes the arm's gravity torque: {}",
        a.angle()
    );
}

// Current limits: stator limit at stall, supply limit with the lower limit after the lower time.
#[test]
fn current_limits() {
    {
        let cfg = TalonFxConfig {
            stator_limit: 40.0,
            ..Default::default()
        };
        let mut talon = TalonFx::new(DcMotor::kraken_x60(), cfg);
        talon.set_control(volts(12.0));
        talon.step(DT, 12.0, 0.0, 0.0);
        near!(talon.stator_current(), 40.0, 1e-6, "stator limit at stall");
        near!(
            talon.torque_at(0.0),
            40.0 * DcMotor::kraken_x60().kt(),
            1e-9,
            "torque at the stator limit"
        );
    }
    {
        // A spinning load that demands > 70 A supply: flywheel with heavy viscous drag.
        let cfg = TalonFxConfig {
            stator_limit: 200.0,
            ..Default::default()
        };
        let mut talon = TalonFx::new(DcMotor::kraken_x60(), cfg);
        let mut load = flywheel(0.01, 1.0, 0.12, 0.0);
        talon.set_control(volts(12.0));
        let (mut max_supply, mut late_supply): (f64, f64) = (0.0, 0.0);
        for i in 0..3000 {
            step_fly(&mut load, &mut talon, 12.0);
            if i > 200 && i < 900 {
                max_supply = max_supply.max(talon.supply_current());
            }
            if i > 1300 {
                late_supply = late_supply.max(talon.supply_current());
            }
        }
        println!("supply limit: {max_supply:.2} A before lower time, {late_supply:.2} A after");
        assert!(
            max_supply <= 70.0 + 1e-6 && max_supply > 65.0,
            "supply limit 70 A: {max_supply}"
        );
        assert!(
            late_supply <= 40.0 + 1e-6 && talon.supply_limit_lowered(),
            "lowered to 40 A: {late_supply}"
        );
    }
    {
        // Torque current request is honoured up to the peak torque current.
        let mut talon = TalonFx::new(DcMotor::kraken_x60_foc(), TalonFxConfig::default());
        talon.set_control(TorqueCurrentFOC {
            amps: 60.0,
            ..Default::default()
        });
        talon.step(DT, 12.0, 0.0, 0.0);
        near!(talon.torque_current(), 60.0, 1e-9, "TorqueCurrentFOC amps");
    }
}

// Brake vs coast, follower directions.
#[test]
fn neutral_and_followers() {
    let mut w1 = flywheel(0.002, 1.0, 0.0, 0.0);
    let mut w2 = flywheel(0.002, 1.0, 0.0, 0.0);
    w1.set_state(0.0, 300.0);
    w2.set_state(0.0, 300.0);
    let brake = TalonFxConfig {
        neutral: Neutral::Brake,
        ..Default::default()
    };
    let mut a = TalonFx::new(DcMotor::kraken_x60(), brake);
    let mut b = TalonFx::new(DcMotor::kraken_x60(), TalonFxConfig::default());
    for _ in 0..300 {
        step_fly(&mut w1, &mut a, 12.0);
        step_fly(&mut w2, &mut b, 12.0);
    }
    assert!(
        w1.velocity() < 0.2 * w2.velocity(),
        "brake stops faster than coast: {} vs {}",
        w1.velocity(),
        w2.velocity()
    );

    // Leader (not inverted) + opposed follower (not inverted): the follower's rotor turns the other
    // raw way, i.e. both drive the shared mechanism the same way when wired in the leader's frame.
    let leader = Rc::new(RefCell::new(TalonFx::new(
        DcMotor::kraken_x60(),
        TalonFxConfig::default(),
    )));
    let mut follower = TalonFx::new(DcMotor::kraken_x60(), TalonFxConfig::default());
    follower.set_leader(Some(leader.clone()));
    follower.set_control(Follower {
        leader_id: 1,
        opposed: true,
    });
    leader.borrow_mut().set_control(volts(6.0));
    leader.borrow_mut().step(DT, 12.0, 0.0, 0.0);
    let tf = follower.step(DT, 12.0, 0.0, 0.0);
    near!(
        follower.motor_voltage(),
        -leader.borrow().motor_voltage(),
        1e-9,
        "opposed follower voltage (its own frame)"
    );
    assert!(
        tf > 0.0,
        "follower torque helps the leader in the mechanism frame: {tf}"
    );
    follower.set_control(StrictFollower { leader_id: 1 });
    follower.step(DT, 12.0, 0.0, 0.0);
    near!(
        follower.motor_voltage(),
        leader.borrow().motor_voltage(),
        1e-9,
        "strict follower voltage"
    );
}

#[test]
fn battery_and_stops() {
    let mut battery = Battery::default();
    battery.step(100.0);
    near!(
        battery.voltage(),
        12.6 - 102.0 * 0.023,
        1e-9,
        "battery sag at 100 A (+2 A base load)"
    );
    assert!(!battery.brownout(), "no brownout at 100 A");
    battery.step(300.0);
    assert!(
        battery.brownout(),
        "brownout below 6.75 V: {}",
        battery.voltage()
    );
    // Driving an elevator into its top stop at full voltage: clamps, no NaN, no overshoot.
    let mut e = elevator(5.0, 0.02, 5.0, 0.0, 0.5, PI / 2.0, 0.0, 0.0);
    let cfg = TalonFxConfig {
        stator_limit_enable: false,
        supply_limit_enable: false,
        ..Default::default()
    };
    let mut talon = TalonFx::new(DcMotor::kraken_x60(), cfg);
    talon.set_control(volts(12.0));
    let mut max_pos: f64 = 0.0;
    for _ in 0..3000 {
        let tau = talon.step(DT, 12.0, e.rotor_position(), e.rotor_velocity());
        e.step(DT, tau, talon.rotor_damping());
        max_pos = max_pos.max(e.position());
        assert!(e.position().is_finite(), "finite");
    }
    assert!(
        max_pos <= 0.5 + 1e-12 && e.at_upper_stop(),
        "rigid stop holds: {max_pos}"
    );
    // Spring stop: small, bounded penetration.
    let mut a = arm(0.2, 50.0, 2.0, 0.3, -1.0, 1.0, 2000.0, 0.0);
    let mut t2 = TalonFx::new(DcMotor::kraken_x60(), cfg);
    t2.set_control(volts(12.0));
    let mut max_angle: f64 = 0.0;
    for _ in 0..2000 {
        let tau = t2.step(DT, 12.0, a.rotor_position(), a.rotor_velocity());
        a.step(DT, tau, t2.rotor_damping());
        max_angle = max_angle.max(a.angle());
    }
    assert!(
        max_angle < 1.2 && max_angle.is_finite(),
        "spring stop bounded: {max_angle}"
    );
}

// Regenerative current is stator-limited too (|stator| <= limit), including brake mode and a
// sagging bus far below the back-EMF.
#[test]
fn regen_stator_limit() {
    let cfg = TalonFxConfig {
        stator_limit: 80.0,
        supply_limit_enable: false,
        ..Default::default()
    };
    let fast = 90.0; // rotor rot/s, ~90% of free speed
    let cases: [(&str, ControlRequest, f64, Neutral); 5] = [
        (
            "VoltageOut 0 V at speed",
            volts(0.0).into(),
            12.0,
            Neutral::Coast,
        ),
        (
            "VoltageOut 12 V on a 3.7 V bus",
            volts(12.0).into(),
            3.7,
            Neutral::Coast,
        ),
        (
            "VelocityVoltage slowing down",
            VelocityVoltage {
                velocity: 10.0,
                ..Default::default()
            }
            .into(),
            12.0,
            Neutral::Coast,
        ),
        (
            "brake mode at speed",
            NeutralOut.into(),
            12.0,
            Neutral::Brake,
        ),
        (
            "TorqueCurrentFOC 0 A on a 3.7 V bus",
            TorqueCurrentFOC::default().into(),
            3.7,
            Neutral::Coast,
        ),
    ];
    for (name, request, bus, neutral) in cases {
        let mut k = cfg;
        k.neutral = neutral;
        k.slots[0].k_p = 2.0;
        let mut talon = TalonFx::new(DcMotor::kraken_x60(), k);
        talon.set_control(request);
        talon.step(DT, bus, 0.0, fast);
        let between = talon.torque_at(fast) / DcMotor::kraken_x60().kt();
        println!(
            "{name}: stator {:.1} A, torque current {:.1} A",
            talon.stator_current(),
            talon.torque_current()
        );
        assert!(
            talon.stator_current().abs() <= 80.0 + 1e-9
                && talon.torque_current().abs() <= 80.0 + 1e-9,
            "{name} limited"
        );
        assert!(
            between.abs() <= 80.0 + 2.5,
            "{name} limited between updates ({between} A)"
        );
    }
}

// A 4-motor flywheel and a 2-motor roller spinning up together on the battery: the bus must not
// oscillate step to step (v0.9.24 robot integration saw 12.5 <-> 3.7 V with an unfiltered bus).
struct CouplingRun {
    min_bus: f64,
    flywheel_rps: f64,
    reversals: i32,
}
fn spin_up(bus_tau: f64) -> CouplingRun {
    let mut battery = Battery::default();
    battery.set_bus_time_constant(bus_tau);
    let mut fly = TalonFxConfig {
        supply_limit_enable: false,
        ..Default::default()
    };
    fly.slots[0].k_p = 0.5;
    fly.slots[0].k_v = 0.12;
    let roll = TalonFxConfig {
        supply_limit_enable: false,
        ..Default::default()
    };
    let mut flywheel_motors = vec![TalonFx::kraken_x60(fly); 4];
    let mut roller_motors = vec![TalonFx::kraken_x60(roll); 2];
    for m in &mut flywheel_motors {
        m.set_control(VelocityVoltage {
            velocity: 90.0,
            ..Default::default()
        });
    }
    for m in &mut roller_motors {
        m.set_control(volts(12.0));
    }
    let mut fw = flywheel(0.004, 1.0, 0.0, 0.0);
    let mut roller = Roller {
        inertia: 0.0005,
        gearing: 1.0,
        load_torque: 0.05,
        ..Default::default()
    };
    let mut r = CouplingRun {
        min_bus: 1e9,
        flywheel_rps: 0.0,
        reversals: 0,
    };
    let mut prev = battery.bus_voltage();
    let mut prev_delta = 0.0;
    for i in 0..2000 {
        let bus = battery.bus_voltage();
        let (mut tf, mut df, mut tr, mut dr, mut current) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for m in &mut flywheel_motors {
            tf += m.step(DT, bus, fw.rotor_position(), fw.rotor_velocity());
            df += m.rotor_damping();
            current += m.supply_current();
        }
        for m in &mut roller_motors {
            tr += m.step(DT, bus, roller.rotor_position(), roller.rotor_velocity());
            dr += m.rotor_damping();
            current += m.supply_current();
        }
        fw.step(DT, tf, df);
        roller.step(DT, tr, dr);
        battery.step_dt(current, DT);
        let v = battery.bus_voltage();
        let delta = v - prev;
        if i > 5 && delta.abs() > 0.3 && f64::abs(prev_delta) > 0.3 && delta * prev_delta < 0.0 {
            r.reversals += 1;
        }
        prev_delta = delta;
        prev = v;
        r.min_bus = r.min_bus.min(v);
    }
    r.flywheel_rps = fw.velocity() / (2.0 * PI);
    r
}

#[test]
fn battery_coupling() {
    for tau in [0.005, 0.003, 0.0] {
        let r = spin_up(tau);
        println!(
            "6-motor spin-up, bus tau {:.0} ms: min bus {:.2} V, {} step-to-step reversals, flywheel {:.1} rps",
            tau * 1000.0,
            r.min_bus,
            r.reversals,
            r.flywheel_rps
        );
        if tau > 0.0 {
            // Default 5 ms: none. 3 ms (the robot integration's choice): at most a transient.
            assert!(
                r.reversals <= if tau >= 0.005 { 0 } else { 3 },
                "no sustained bus oscillation ({})",
                r.reversals
            );
            near!(r.flywheel_rps, 90.0, 1.5, "flywheel reaches its target");
        } else {
            assert!(
                r.reversals > 10,
                "the unfiltered bus does oscillate (the test reproduces the bug): {}",
                r.reversals
            );
        }
    }
}

#[test]
fn can_range_sensor() {
    let mut range = CanRange::default(); // ShortRange100Hz, threshold 0.4 m, hysteresis 0.01 m
    near!(range.period(), 0.010, 1e-12, "ShortRange100Hz period");
    range.set_distance(0.2);
    assert!(
        !range.is_detected(),
        "nothing detected before the first sample"
    );
    assert!(range.step(DT), "the first Step measures");
    assert!(
        range.is_detected() && range.distance() == 0.2,
        "detected at 0.2 m"
    );
    // Hysteresis: 0.405 m keeps it detected; above 0.41 m clears it; 0.395 m does not re-detect.
    let mut samples = 0;
    let mut settle = |range: &mut CanRange, d: f64| {
        range.set_distance(d);
        for _ in 0..10 {
            samples += range.step(DT) as i32;
        }
    };
    settle(&mut range, 0.405);
    assert!(
        range.is_detected(),
        "inside the hysteresis band stays detected"
    );
    settle(&mut range, 0.415);
    assert!(!range.is_detected(), "above threshold + hysteresis clears");
    settle(&mut range, 0.395);
    assert!(!range.is_detected(), "inside the band stays undetected");
    settle(&mut range, 0.385);
    assert!(range.is_detected(), "below threshold - hysteresis detects");
    assert_eq!(samples, 4, "one sample per 10 ms");
    // The reading only changes on a sample.
    range.set_distance(1.0);
    for _ in 0..9 {
        range.step(DT);
    }
    assert!(
        range.is_detected() && range.distance() == 0.385,
        "holds the last sample between samples"
    );
    range.step(DT);
    assert!(
        !range.is_detected() && range.distance() == 1.0,
        "new sample after 10 ms"
    );
    let user = CanRangeConfig {
        update_mode: UpdateMode::ShortRangeUserFreq,
        update_frequency: 25.0,
        ..Default::default()
    };
    near!(
        CanRange::new(user).period(),
        0.04,
        1e-12,
        "user frequency period"
    );
}

#[test]
fn hardware_limits() {
    // Default config: the pin is enabled but unwired and normally open, so nothing asserts.
    let mut t = TalonFx::new(DcMotor::kraken_x60(), TalonFxConfig::default());
    t.set_control(volts(6.0));
    t.step(DT, 12.0, 0.0, 0.0);
    assert!(
        !t.is_neutral() && !t.forward_limit(),
        "unwired normally-open pin does not limit"
    );
    t.set_forward_limit_pin(true);
    t.step(DT, 12.0, 0.0, 0.0);
    assert!(
        t.forward_limit() && t.is_neutral() && t.forward_hard_limit_stopped(),
        "closed forward pin stops forward output"
    );
    t.set_control(volts(-6.0));
    t.step(DT, 12.0, 0.0, 0.0);
    assert!(
        !t.is_neutral() && t.motor_voltage() < -3.0,
        "reverse output is allowed at the forward limit"
    );
    t.set_control(VoltageOut {
        volts: 6.0,
        enable_foc: true,
        ignore_hardware_limits: true,
        ..Default::default()
    });
    t.step(DT, 12.0, 0.0, 0.0);
    assert!(
        !t.is_neutral() && t.motor_voltage() > 3.0,
        "ignoreHardwareLimits drives through the limit"
    );
    // The request's own limit flags, with no switch.
    t.set_forward_limit_pin(false);
    let mut forced = volts(-6.0);
    forced.limit_reverse_motion = true;
    t.set_control(forced);
    t.step(DT, 12.0, 0.0, 0.0);
    assert!(
        t.is_neutral() && t.reverse_hard_limit_stopped(),
        "limitReverseMotion stops reverse output"
    );
    forced.ignore_hardware_limits = true;
    t.set_control(forced);
    t.step(DT, 12.0, 0.0, 0.0);
    assert!(
        !t.is_neutral(),
        "ignoreHardwareLimits overrides limitReverseMotion"
    );
    // Torque-current and closed loops limit by the sign of their output.
    t.set_forward_limit_pin(true);
    t.set_control(TorqueCurrentFOC {
        amps: 20.0,
        ..Default::default()
    });
    t.step(DT, 12.0, 0.0, 0.0);
    assert!(t.is_neutral(), "torque current into the limit is stopped");
    let mut gains = TalonFxConfig::default();
    gains.slots[0].k_p = 4.0;
    let mut lp = TalonFx::new(DcMotor::kraken_x60(), gains);
    lp.set_forward_limit_pin(true);
    lp.set_control(PositionVoltage {
        position: 5.0,
        ..Default::default()
    });
    lp.step(DT, 12.0, 0.0, 0.0);
    assert!(
        lp.is_neutral(),
        "position loop pushing forward into the limit is neutral"
    );
    lp.set_control(PositionVoltage {
        position: -5.0,
        ..Default::default()
    });
    lp.step(DT, 12.0, 0.0, 0.0);
    assert!(
        !lp.is_neutral() && lp.motor_voltage() < -3.0,
        "position loop backing off the limit drives"
    );

    // Normally closed and unwired: always asserted (the real gotcha). Disabled: never.
    let mut nc = TalonFxConfig::default();
    nc.reverse_hardware_limit.normally_closed = true;
    let mut nc_talon = TalonFx::new(DcMotor::kraken_x60(), nc);
    nc_talon.set_control(volts(-3.0));
    nc_talon.step(DT, 12.0, 0.0, 0.0);
    assert!(
        nc_talon.reverse_limit() && nc_talon.is_neutral(),
        "unwired normally-closed pin asserts"
    );
    nc.reverse_hardware_limit.enable = false;
    nc_talon.configure(&nc);
    nc_talon.step(DT, 12.0, 0.0, 0.0);
    assert!(
        nc_talon.reverse_limit() && !nc_talon.is_neutral(),
        "a disabled limit reports but does not stop"
    );

    // Brake vs coast while stopped by the limit.
    let brake = TalonFxConfig {
        neutral: Neutral::Brake,
        ..Default::default()
    };
    let mut wb = flywheel(0.002, 1.0, 0.0, 0.0);
    let mut wc = flywheel(0.002, 1.0, 0.0, 0.0);
    wb.set_state(0.0, 300.0);
    wc.set_state(0.0, 300.0);
    let mut tb = TalonFx::new(DcMotor::kraken_x60(), brake);
    let mut tc = TalonFx::new(DcMotor::kraken_x60(), TalonFxConfig::default());
    for talon in [&mut tb, &mut tc] {
        talon.set_forward_limit_pin(true);
        talon.set_control(volts(12.0));
    }
    for _ in 0..300 {
        step_fly(&mut wb, &mut tb, 12.0);
        step_fly(&mut wc, &mut tc, 12.0);
    }
    assert!(
        wb.velocity() < 0.2 * wc.velocity(),
        "limit neutral honors brake"
    );

    // Remote sensors by source and ID.
    let mut remote = TalonFxConfig::default();
    remote.forward_hardware_limit.source = LimitSource::RemoteCANcoder;
    remote.forward_hardware_limit.remote_sensor_id = 3;
    let mut rt = TalonFx::new(DcMotor::kraken_x60(), remote);
    rt.set_control(volts(6.0));
    rt.set_forward_limit_pin(true);
    rt.set_remote_limit(LimitSource::RemoteCANrange, 3, true);
    rt.set_remote_limit(LimitSource::RemoteCANcoder, 4, true);
    rt.step(DT, 12.0, 0.0, 0.0);
    assert!(
        !rt.is_neutral(),
        "the pin, another source and another ID do not count"
    );
    rt.set_remote_limit(LimitSource::RemoteCANcoder, 3, true);
    rt.step(DT, 12.0, 0.0, 0.0);
    assert!(rt.is_neutral(), "remote CANcoder 3 stops it");

    // Autoset: the reverse limit zeroes the position while asserted.
    let mut home = TalonFxConfig {
        sensor_to_mechanism_ratio: 10.0,
        ..Default::default()
    };
    home.reverse_hardware_limit.autoset_position_enable = true;
    home.reverse_hardware_limit.autoset_position_value = 0.25;
    let mut ht = TalonFx::new(DcMotor::kraken_x60(), home);
    ht.step(DT, 12.0, 37.0, 0.0);
    near!(ht.position(), 3.7, 1e-9, "position before homing");
    ht.set_reverse_limit_pin(true);
    ht.step(DT, 12.0, 37.0, 0.0);
    near!(ht.position(), 0.25, 1e-9, "autoset at the reverse limit");
    ht.set_reverse_limit_pin(false);
    ht.step(DT, 12.0, 47.0, 0.0);
    near!(
        ht.position(),
        1.25,
        1e-9,
        "position counts on from the autoset value"
    );

    // ignoreSoftwareLimits.
    let soft = TalonFxConfig {
        forward_soft_limit_enable: true,
        forward_soft_limit_threshold: 0.0,
        ..Default::default()
    };
    let mut st = TalonFx::new(DcMotor::kraken_x60(), soft);
    st.set_control(volts(6.0));
    st.step(DT, 12.0, 1.0, 0.0);
    near!(st.motor_voltage(), 0.0, 1e-9, "past the forward soft limit");
    let mut past = volts(6.0);
    past.ignore_software_limits = true;
    st.set_control(past);
    st.step(DT, 12.0, 1.0, 0.0);
    assert!(
        st.motor_voltage() > 3.0,
        "ignoreSoftwareLimits: {}",
        st.motor_voltage()
    );
}

// A roller pulls a game piece in; a CANrange 0.1 m along the path is the forward limit. The
// Talon sees the CANrange at 100 Hz, so it stops within one sample (plus the coast-down) of
// the piece reaching the detection distance, never before.
#[test]
fn remote_can_range_limit() {
    let range_config = CanRangeConfig {
        proximity_threshold: 0.03,
        proximity_hysteresis: 0.005,
        ..Default::default()
    };
    let range = Rc::new(RefCell::new(CanRange::new(range_config)));
    let mut cfg = TalonFxConfig {
        neutral: Neutral::Brake,
        ..Default::default()
    };
    cfg.forward_hardware_limit.source = LimitSource::RemoteCANrange;
    cfg.forward_hardware_limit.remote_sensor_id = 21;
    let mut talon = TalonFx::new(DcMotor::kraken_x60(), cfg);
    talon.attach_can_range(21, Some(range.clone()));
    let mut roller = flywheel(0.0005, 5.0, 0.0, 0.0); // 5:1, light load
    let (wheel_radius, sensor_at) = (0.025, 0.10);
    talon.set_control(volts(2.0));
    let (mut piece, mut detected_at, mut stopped_at, mut detection_crossed) =
        (0.0, -1.0, -1.0, -1.0);
    for i in 0..2000 {
        let t = i as f64 * DT;
        let gap = sensor_at - piece;
        range
            .borrow_mut()
            .set_distance(if gap > 0.0 { gap } else { 0.0 });
        range.borrow_mut().step(DT);
        if detection_crossed < 0.0
            && gap <= range_config.proximity_threshold - range_config.proximity_hysteresis
        {
            detection_crossed = t;
        }
        step_fly(&mut roller, &mut talon, 12.0);
        piece += roller.velocity() * 2.0 * PI * wheel_radius * DT;
        if detected_at < 0.0 && talon.forward_limit() {
            detected_at = t;
        }
        if detected_at >= 0.0 && stopped_at < 0.0 && roller.velocity().abs() < 0.05 {
            stopped_at = t;
        }
        if detection_crossed < 0.0 {
            assert!(
                !talon.is_neutral(),
                "running before the piece is in range (t={t})"
            );
        }
    }
    assert!(
        detection_crossed > 0.0 && detected_at >= detection_crossed,
        "the limit asserts no earlier than the piece arrives"
    );
    assert!(
        detected_at - detection_crossed <= 0.010 + 1e-9,
        "the Talon sees it within one 10 ms sample"
    );
    assert!(
        stopped_at > 0.0 && talon.is_neutral(),
        "the roller stops and stays stopped"
    );
    assert!(
        piece < sensor_at,
        "the piece stops before the sensor: {piece}"
    );
    talon.attach_can_range(21, None);
    talon.step(DT, 12.0, roller.rotor_position(), roller.rotor_velocity());
    assert!(!talon.is_neutral(), "a detached CANrange no longer limits");
}
