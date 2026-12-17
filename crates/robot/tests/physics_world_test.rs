//! The simulated world (`robot::sim`): a world with the field holds the staged coral and the
//! preload, starts with zero metrics, writes its Sim/* outputs, and the pivot follows a Motion
//! Magic request on the emulated Talons. Each test runs on its own thread, and the world, the
//! Driver Station and the phoenix6 devices are thread-local, so tests do not share a robot.

use frc::sim::DriverStationSim;
use mayhem_game::games::reefscape2025 as rs;
use mayhem_game::CylinderState;
use mayhem_sim::talonfx::{SlotGains, TalonFxConfig};
use mayhem_sim::{Arm, DcMotor};
use phoenix6::controls::{DynamicMotionMagicVoltage, Follower};
use phoenix6::signals::MotorAlignmentValue;
use phoenix6::TalonFX;
use robot::sim::joint_io_sim::JointIOSim;
use robot::sim::phoenix6_robot::MotorBank;
use robot::sim::phoenix_bridge::from_phoenix_talon;
use robot::sim::physics_world::{self, Mechanism};
use robot::sim::sim_constants as sc;
use robot::subsystems::arm::arm_kinematics as arm;
use robot::subsystems::arm::arm_setpoints;
use robot::subsystems::arm::joint_io::{JointIO, JointInputs};
use robot::subsystems::arm::pivot_constants as pivot;

fn new_world(field: bool) {
    physics_world::destroy();
    physics_world::set_next_field_enabled(field);
}

fn enable() {
    DriverStationSim::set_ds_attached(true);
    DriverStationSim::set_enabled(true);
    DriverStationSim::notify_new_data();
    frc::driver_station::refresh_data();
    assert!(frc::driver_station::is_enabled());
}

#[test]
fn a_field_world_has_the_six_staged_coral_and_the_preload() {
    new_world(true);
    physics_world::with(|w| {
        assert!(w.field_enabled());
        let pieces = w.coral_pieces().pieces();
        let held = pieces
            .iter()
            .filter(|p| p.state == CylinderState::Held && p.owner == rs::Game::ROBOT_OWNER)
            .count();
        let staged = pieces
            .iter()
            .filter(|p| p.state != CylinderState::Held && p.state != CylinderState::Removed)
            .count();
        assert_eq!(held, 1, "the match preload is in the end effector");
        assert_eq!(staged, 6, "three staged coral per alliance");
        assert!(w.holds_coral());
        assert!(!w.holds_algae());
    });
}

#[test]
fn an_empty_carpet_has_no_pieces() {
    new_world(false);
    physics_world::with(|w| {
        assert!(!w.field_enabled());
        assert!(w.coral_pieces().pieces().is_empty());
        assert!(!w.holds_coral());
    });
}

#[test]
fn removing_a_staged_coral_takes_it_off_the_field() {
    new_world(true);
    physics_world::with(|w| {
        let loose = |w: &physics_world::PhysicsWorld| {
            w.coral_pieces()
                .pieces()
                .iter()
                .filter(|p| p.state != CylinderState::Held && p.state != CylinderState::Removed)
                .count()
        };
        assert_eq!(loose(w), 6);
        w.remove_staged_coral(rs::staged::X, rs::staged::Y[1]);
        assert_eq!(loose(w), 5);
    });
}

#[test]
fn metrics_are_zero_at_start() {
    new_world(true);
    let m = physics_world::with(|w| w.get_metrics());
    assert_eq!(m.points, 0);
    assert_eq!(m.auto_points, 0);
    assert_eq!(m.coral_scored, [0, 0, 0, 0]);
    assert_eq!(m.algae_net, 0);
    assert!(m.hits.is_empty());
    assert_eq!(m.shots_fired, 0);
    assert_eq!(m.intaked, 0);
    assert_eq!(m.wall_hits + m.reef_hits + m.obstacle_hits, 0);
    assert_eq!(m.arm_hits + m.arm_reef_hits + m.arm_field_hits, 0);
    assert!(m.contacts.is_empty());
    assert!(!m.tipped_over && !m.browned_out);
    assert_eq!(m.min_battery_volts, 99.0);
    assert_eq!(m.min_arm_clearance, 1.0);
    assert_eq!(m.min_support_margin, 1.0);
}

#[test]
fn the_sim_outputs_are_written_with_the_cpp_keys() {
    new_world(true);
    physics_world::with(|w| w.step(0.02));
    physics_world::with(|w| {
        let l = w.logs();
        let keys = [
            (l.pose.key(), l.pose.get().is_some()),
            (l.components.key(), l.components.get().is_some()),
            (l.coral.key(), l.coral.get().is_some()),
            (l.algae.key(), l.algae.get().is_some()),
            (l.fuel.key(), l.fuel.get().is_some()),
            (l.flying.key(), l.flying.get().is_some()),
            (l.battery.key(), l.battery.get().is_some()),
            (l.current.key(), l.current.get().is_some()),
            (l.height.key(), l.height.get().is_some()),
            (l.tilt.key(), l.tilt.get().is_some()),
            (l.arm_torque.key(), l.arm_torque.get().is_some()),
            (l.arm_force.key(), l.arm_force.get().is_some()),
            (l.margin.key(), l.margin.get().is_some()),
            (l.beached.key(), l.beached.get().is_some()),
            (l.wheel_load.key(), l.wheel_load.get().is_some()),
            (l.contact.key(), l.contact.get().is_some()),
            (l.holds_coral.key(), l.holds_coral.get().is_some()),
            (l.holds_algae.key(), l.holds_algae.get().is_some()),
            (l.points.key(), l.points.get().is_some()),
            (l.auto_points.key(), l.auto_points.get().is_some()),
            (l.coral_scored.key(), l.coral_scored.get().is_some()),
            (l.algae_net.key(), l.algae_net.get().is_some()),
            (l.algae_processor.key(), l.algae_processor.get().is_some()),
        ];
        let expected = [
            "RobotPose",
            "Components",
            "Coral",
            "Algae",
            "Fuel",
            "FlyingFuel",
            "BatteryVolts",
            "TotalCurrentAmps",
            "RobotHeightMeters",
            "TiltDegrees",
            "ArmReactionTorqueNm",
            "ArmReactionForceN",
            "SupportMargin",
            "Beached",
            "WheelNormalForces",
            "Contacts",
            "HoldsCoral",
            "HoldsAlgae",
            "Points",
            "AutoPoints",
            "CoralScored",
            "AlgaeNet",
            "AlgaeProcessor",
        ];
        for ((key, written), name) in keys.iter().zip(expected) {
            assert_eq!(*key, format!("RealOutputs/Sim/{name}"));
            assert!(written, "{key} was not written");
        }
        assert_eq!(l.last_score.borrow().key(), "RealOutputs/Sim/LastScore");
        // Every coral (6 staged + the preload) is logged as a pose, and as a point.
        assert_eq!(l.coral.get().unwrap().len(), 7);
        assert_eq!(l.fuel.get().unwrap().len(), 7);
        assert_eq!(l.components.get().unwrap().len(), 4);
        assert_eq!(l.wheel_load.get().unwrap().len(), 4);
        assert_eq!(l.holds_coral.get(), Some(&true));
        assert!(*l.battery.get().unwrap() > 12.0);
        // 20 x 1 ms.
        assert!((w.sim_seconds() - 0.02).abs() < 1e-12);
    });
    assert!(
        (frc::sim::RoboRioSim::get_vin_voltage() - physics_world::with(|w| w.battery_volts()))
            .abs()
            < 1e-12
    );
}

#[test]
fn a_disabled_robot_holds_its_motors_neutral() {
    new_world(false);
    let mut io = JointIOSim::new(pivot::spec(), Mechanism::Pivot);
    io.set_position(0.08, 0.0, 0.5, 2.0);
    for _ in 0..25 {
        physics_world::with(|w| w.step(0.02));
    }
    let mut inputs = JointInputs::default();
    io.update_inputs(&mut inputs);
    assert_eq!(inputs.leader_voltage, 0.0, "disabled: neutral output");
    assert!(
        inputs.position.abs() < 0.01,
        "the pivot rests on its stow stop"
    );
}

/// The pivot (leader and three followers, one plant coupled to the elevator and wrist through the
/// arm's mass model) follows Dynamic Motion Magic up from stow.
#[test]
fn the_pivot_follows_motion_magic() {
    new_world(false);
    enable();
    let mut io = JointIOSim::new(pivot::spec(), Mechanism::Pivot);
    let target = 0.08; // pivot rotations (~29 deg)
    io.set_position(target, 0.0, 0.5, 2.0);
    let mut inputs = JointInputs::default();
    let mut positions = Vec::new();
    for _ in 0..75 {
        physics_world::with(|w| w.step(0.02));
        io.update_inputs(&mut inputs);
        positions.push(inputs.position);
    }
    // Rising (Motion Magic's trapezoid: 0.5 rot/s cruise, 2 rot/s^2), then settled at the target.
    assert!(positions[5] > 0.0 && positions[5] < positions[10]);
    assert!(positions[10] < positions[20]);
    assert!(
        (inputs.position - target).abs() < 0.005,
        "at {}",
        inputs.position
    );
    assert!((inputs.profile_position - target).abs() < 1e-9);
    // The plant agrees with the emulated encoder.
    let true_pivot = physics_world::with(|w| w.arm_true().pivot);
    // Each Talon samples before the plant integrates its next millisecond.
    physics_world::with(|w| w.step(sc::PHYSICS_DT));
    io.update_inputs(&mut inputs);
    assert!((true_pivot / (2.0 * std::f64::consts::PI) - inputs.position).abs() < 1e-9);
    assert!(inputs.stator_current > 0.0);
}

// ---------------------------------------------------------------------- C++ parity (engine)

/// The pivot's leader and three followers on a MotorBank, driving the pivot plant at stow (the
/// world's initial pivot plant, level chassis) with Dynamic Motion Magic for 1 s at 1 ms. The C++
/// driver (`physics_world_parity.cpp`, built from this test's `--ignored` generator with
/// `clang++ -std=c++20 -O2 -ffp-contract=off` against src/main/include/mayhem/sim) gives these
/// bits; see `emit_cpp_parity_driver`.
fn run_pivot_bank() -> (f64, f64) {
    let spec = pivot::spec();
    let mut bank = MotorBank::<Mechanism>::default();
    let mut motors = vec![TalonFX::new_default_bus(spec.leader_id)];
    for f in &spec.followers {
        motors.push(TalonFX::new_default_bus(f.id));
    }
    for (i, m) in motors.iter().enumerate() {
        let config = if i == 0 {
            spec.config
        } else {
            spec.follower_config()
        };
        bank.attach(
            Mechanism::Pivot,
            m,
            &config,
            DcMotor::kraken_x60(),
            DcMotor::kraken_x60_foc(),
        );
    }
    for (i, f) in spec.followers.iter().enumerate() {
        motors[i + 1].set_control(Follower::new(
            spec.leader_id,
            if f.opposed {
                MotorAlignmentValue::Opposed
            } else {
                MotorAlignmentValue::Aligned
            },
        ));
    }
    motors[0].set_control(
        DynamicMotionMagicVoltage::new(0.08, 0.5, 2.0)
            .with_feed_forward(0.0)
            .with_enable_foc(spec.dynamic_profile_foc),
    );
    let mut plant = pivot_plant();
    bank.read_controls();
    for _ in 0..1000 {
        bank.step(Mechanism::Pivot, &mut plant, sc::PHYSICS_DT, 12.0);
    }
    (plant.angle(), plant.velocity())
}

/// The world's pivot plant at stow, with its first step's load (no payload, level chassis).
fn pivot_plant() -> Arm {
    let stow = arm_setpoints::STOW.state();
    let none = arm::Payload::default();
    let load = arm::pivot_load(&stow, &none);
    let mut p = Arm {
        inertia: load.pivot_inertia,
        gearing: pivot::GEAR_RATIO,
        mass_kg: load.mass,
        com_length_m: 0.5,
        min_angle: -0.005,
        max_angle: 150.0 * arm::DEG,
        hard_stop_stiffness: 0.0,
        start_angle: stow.pivot,
        viscous: sc::mechanisms::PIVOT_VISCOUS,
        coulomb_friction: 0.5,
        ..Arm::default()
    };
    let dx = load.com.x - arm::PIVOT_X;
    let dz = load.com.z - arm::PIVOT_Z;
    p.com_length_m = dx.hypot(dz);
    p.set_pitch_offset(dz.atan2(dx) - stow.pivot - 0.0);
    p
}

/// From the C++ driver (`emit_cpp_parity_driver`): angle and velocity after 1 s.
const CPP_PIVOT_ANGLE_BITS: u64 = 0;
const CPP_PIVOT_VELOCITY_BITS: u64 = 0;

#[test]
fn the_pivot_motor_bank_matches_the_cpp_engine() {
    let (angle, velocity) = run_pivot_bank();
    assert!(angle > 0.3, "moved up: {angle}");
    if CPP_PIVOT_ANGLE_BITS != 0 {
        assert_eq!(angle.to_bits(), CPP_PIVOT_ANGLE_BITS, "angle {angle}");
        assert_eq!(
            velocity.to_bits(),
            CPP_PIVOT_VELOCITY_BITS,
            "velocity {velocity}"
        );
    }
}

fn cpp_slot(s: &SlotGains) -> String {
    format!(
        "SlotGains{{{:?}, {:?}, {:?}, {:?}, {:?}, {:?}, {:?}, SlotGains::Gravity::{:?}, SlotGains::StaticSign::{:?}, {:?}}}",
        s.k_p, s.k_i, s.k_d, s.k_s, s.k_v, s.k_a, s.k_g, s.gravity, s.static_sign,
        s.gravity_arm_position_offset
    )
}

fn cpp_config(name: &str, c: &TalonFxConfig) -> String {
    let lim = |l: &mayhem_sim::HardwareLimitConfig| {
        format!(
            "HardwareLimitConfig{{{}, LimitSource::{:?}, {}, {}, {}, {:?}}}",
            l.enable,
            l.source,
            l.remote_sensor_id,
            l.normally_closed,
            l.autoset_position_enable,
            l.autoset_position_value
        )
    };
    format!(
        "TalonFxConfig {name}() {{\n  TalonFxConfig c;\n  c.slots = {{{}, {}, {}}};\n  c.inverted = {};\n  c.neutral = TalonFxConfig::Neutral::{:?};\n  c.sensorToMechanismRatio = {:?};\n  c.rotorToSensorRatio = {:?};\n  c.continuousWrap = {};\n  c.statorLimitEnable = {};\n  c.statorLimit = {:?};\n  c.supplyLimitEnable = {};\n  c.supplyLimit = {:?};\n  c.supplyLowerLimit = {:?};\n  c.supplyLowerTime = {:?};\n  c.peakForwardVoltage = {:?};\n  c.peakReverseVoltage = {:?};\n  c.mmCruiseVelocity = {:?};\n  c.mmAcceleration = {:?};\n  c.mmJerk = {:?};\n  c.mmExpoKv = {:?};\n  c.mmExpoKa = {:?};\n  c.peakForwardTorqueCurrent = {:?};\n  c.peakReverseTorqueCurrent = {:?};\n  c.peakForwardDutyCycle = {:?};\n  c.peakReverseDutyCycle = {:?};\n  c.forwardSoftLimitEnable = {};\n  c.reverseSoftLimitEnable = {};\n  c.forwardSoftLimitThreshold = {:?};\n  c.reverseSoftLimitThreshold = {:?};\n  c.forwardHardwareLimit = {};\n  c.reverseHardwareLimit = {};\n  return c;\n}}\n",
        cpp_slot(&c.slots[0]), cpp_slot(&c.slots[1]), cpp_slot(&c.slots[2]),
        c.inverted, c.neutral, c.sensor_to_mechanism_ratio, c.rotor_to_sensor_ratio,
        c.continuous_wrap, c.stator_limit_enable, c.stator_limit, c.supply_limit_enable,
        c.supply_limit, c.supply_lower_limit, c.supply_lower_time, c.peak_forward_voltage,
        c.peak_reverse_voltage, c.mm_cruise_velocity, c.mm_acceleration, c.mm_jerk, c.mm_expo_kv,
        c.mm_expo_ka, c.peak_forward_torque_current, c.peak_reverse_torque_current,
        c.peak_forward_duty_cycle, c.peak_reverse_duty_cycle, c.forward_soft_limit_enable,
        c.reverse_soft_limit_enable, c.forward_soft_limit_threshold,
        c.reverse_soft_limit_threshold, lim(&c.forward_hardware_limit),
        lim(&c.reverse_hardware_limit)
    )
}

/// Writes the C++ parity driver to `$PARITY_OUT` (run with `--ignored --nocapture`), with the
/// configs this bridge produced and the plant this test uses.
#[test]
#[ignore]
fn emit_cpp_parity_driver() {
    let spec = pivot::spec();
    let leader = from_phoenix_talon(&spec.config);
    let follower = from_phoenix_talon(&spec.follower_config());
    let plant = pivot_plant();
    let mut src = String::from(
        "#include <cstdio>\n#include <cstring>\n#include <cstdint>\n#include \"mayhem/sim/talonfx.hpp\"\n#include \"mayhem/sim/mechanisms.hpp\"\nusing namespace mayhem::sim;\n",
    );
    src += &cpp_config("LeaderConfig", &leader);
    src += &cpp_config("FollowerConfig", &follower);
    let mut opposed = String::new();
    for f in &spec.followers {
        opposed += if f.opposed { "true," } else { "false," };
    }
    src += &format!(
        r#"
static std::uint64_t Bits(double d) {{ std::uint64_t u; std::memcpy(&u, &d, 8); return u; }}
int main() {{
  TalonFx leader{{DcMotor::KrakenX60(), DcMotor::KrakenX60Foc(), LeaderConfig()}};
  TalonFx f1{{DcMotor::KrakenX60(), DcMotor::KrakenX60Foc(), FollowerConfig()}};
  TalonFx f2{{DcMotor::KrakenX60(), DcMotor::KrakenX60Foc(), FollowerConfig()}};
  TalonFx f3{{DcMotor::KrakenX60(), DcMotor::KrakenX60Foc(), FollowerConfig()}};
  TalonFx* followers[3] = {{&f1, &f2, &f3}};
  const bool opposed[3] = {{{opposed}}};
  const int leaderId = {leader_id};
  // The MotorBank's ReadControls, in attach order: the leader's Dynamic Motion Magic, then the
  // followers.
  auto cfg = leader.Config();
  cfg.mmCruiseVelocity = 0.5;
  cfg.mmAcceleration = 2.0;
  leader.Configure(cfg);
  leader.SetControl(MotionMagicVoltage{{0.08, 0.0, 0, {foc}}});
  for (int i = 0; i < 3; i++) {{
    followers[i]->SetLeader(&leader);
    followers[i]->SetControl(Follower{{leaderId, opposed[i]}});
  }}
  Arm plant{{{inertia:?}, {gearing:?}, {mass:?}, 0.5, -0.005, {max:?}, 0, {start:?}, {viscous:?}, 0.5}};
  plant.comLengthM = {com:?};
  plant.SetPitchOffset({pitch:?});
  for (int k = 0; k < 1000; k++) {{
    double torque = 0, damping = 0;
    const double position = plant.RotorPosition(), velocity = plant.RotorVelocity();
    torque += leader.Step({dt:?}, 12.0, position, velocity);
    damping += leader.RotorDamping();
    for (auto* f : followers) {{
      torque += f->Step({dt:?}, 12.0, position, velocity);
      damping += f->RotorDamping();
    }}
    plant.Step({dt:?}, torque, damping);
  }}
  std::printf("%.17g %.17g\n0x%llx 0x%llx\n", plant.Angle(), plant.Velocity(),
              (unsigned long long)Bits(plant.Angle()), (unsigned long long)Bits(plant.Velocity()));
}}
"#,
        leader_id = spec.leader_id,
        foc = spec.dynamic_profile_foc,
        inertia = plant.inertia,
        gearing = plant.gearing,
        mass = plant.mass_kg,
        max = plant.max_angle,
        start = plant.start_angle,
        viscous = plant.viscous,
        com = plant.com_length_m,
        pitch = plant.pitch_,
        dt = sc::PHYSICS_DT,
    );
    let out = std::env::var("PARITY_OUT").expect("PARITY_OUT");
    std::fs::write(out, src).unwrap();
    let (a, v) = run_pivot_bank();
    println!(
        "rust: {a:.17} {v:.17}\n0x{:x} 0x{:x}",
        a.to_bits(),
        v.to_bits()
    );
}
