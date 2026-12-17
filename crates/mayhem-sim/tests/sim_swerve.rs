//! Swerve plant: traction/current-limited acceleration, top speed, sliding, walls, the REBUILT
//! bump (straight, 45 degrees, crawling high-centre), braking on a ramp, static slope loads,
//! Phoenix request emulation and determinism. Port of Mayhem's `tests/sim_swerve_test.cpp`
//! (same numbers).

mod common;
use common::*;
use mayhem_sim::swerve_requests::*;
use mayhem_sim::talonfx::{ControlRequest, PositionVoltage, StaticBrake, VoltageOut};
use mayhem_sim::*;

const DEG: f64 = PI / 180.0;

// REBUILT BUMP (2026 manual 5.5): 1.128 m deep, 1.854 m wide, 0.1654 m tall, two 15-degree HDPE
// ramps meeting at a ridge; the 1.27 cm ramp board leaves a lip at each toe.
fn add_rebuilt_bump(t: &mut Terrain, cx: f64, cy: f64, yaw: f64) {
    t.add_profile(
        cx,
        cy,
        yaw,
        1.854,
        vec![
            [-0.564, 0.0],
            [-0.556, 0.0127],
            [0.0, 0.1654],
            [0.556, 0.0127],
            [0.564, 0.0],
        ],
    );
}

fn finite(s: &SwerveSim) -> bool {
    let p = s.pose3();
    p.x.is_finite()
        && p.y.is_finite()
        && p.z.is_finite()
        && p.roll.is_finite()
        && p.pitch.is_finite()
        && p.yaw.is_finite()
}

#[test]
fn acceleration_and_top_speed() {
    // Open loop at 12 V: traction-limited launch, then the FOC free speed (5.23 m/s at 12 V).
    let mut rig = Rig::reference();
    let full: SwerveRequest = FieldCentric {
        velocity_x: 5.23, // 12 V
        drive_request_type: DriveRequestType::OpenLoopVoltage,
        forward_perspective: ForwardPerspective::BlueAlliance,
        desaturate_wheel_speeds: false,
        ..Default::default()
    }
    .into();
    let mut v250 = 0.0;
    let mut ms = 0;
    rig.run_with(&full, 3.0, None, None, |s| {
        ms += 1;
        if ms == 250 {
            v250 = s.field_velocity().vx;
        }
    });
    let top = rig.sim.field_velocity().vx;
    let launch = v250 / 0.25;
    let p = rig.sim.params().clone();
    println!("open loop 12 V: launch {launch:.2} m/s^2, top speed {top:.3} m/s");
    near!(top, 5.2, 0.1, "top speed");
    assert!(
        launch > 0.8 * p.mu_kinetic * GRAVITY && launch < 1.02 * p.mu_static * GRAVITY,
        "traction-limited launch: {launch}"
    );

    // Current-limited: 40 A slip current is far below the traction limit.
    let sp = reference_params(0.041);
    let mut sim = SwerveSim::new(sp.clone());
    let c = reference_constants(&sp);
    configure_like_phoenix(
        &mut sim,
        &c,
        &steer_gains(),
        &drive_gains(),
        40.0,
        Default::default(),
        Default::default(),
    );
    for i in 0..4 {
        sim.drive_motor_mut(i).set_control(VoltageOut {
            volts: 12.0,
            ..Default::default()
        });
        // coupling torque must not turn the modules
        sim.steer_motor_mut(i).set_control(PositionVoltage {
            position: 0.0,
            ..Default::default()
        });
    }
    for _ in 0..100 {
        sim.step(0.001, 12.5, None, None);
    }
    let motor_torque =
        40.0 * DcMotor::kraken_x60_foc().kt() - DcMotor::kraken_x60_foc().friction_torque();
    // Effective mass includes the four wheels' rotational inertia (J / R^2 each).
    let effective_mass = sp.mass_kg + 4.0 * sp.wheel_inertia / (sp.wheel_radius * sp.wheel_radius);
    let expected = 4.0 * motor_torque * sp.drive_gearing * sp.drive_efficiency
        / sp.wheel_radius
        / effective_mass
        - sp.rolling_resistance * GRAVITY * sp.mass_kg / effective_mass;
    let measured = sim.field_velocity().vx / 0.1;
    println!("40 A current-limited launch: {measured:.3} m/s^2 (closed form {expected:.3})");
    near!(
        measured,
        expected,
        0.05 * expected,
        "current-limited acceleration"
    );
}

#[test]
fn lateral_slide() {
    // Wheels locked forward, robot sliding sideways at 3 m/s: kinetic friction stops it.
    let mut rig = Rig::reference();
    let fwd: SwerveRequest = PointWheelsAt {
        module_direction: 0.0,
        ..Default::default()
    }
    .into();
    rig.run(&fwd, 0.3, None, None);
    rig.sim.set_velocity(0.0, 3.0, 0.0);
    let (mut t, mut stopped, mut slip) = (0.0, -1.0, 0.0f64);
    rig.run_with(&fwd, 1.0, None, None, |s| {
        t += 0.001;
        slip = slip.max(s.module_slip(0));
        if stopped < 0.0 && s.field_velocity().vy.abs() < 0.01 {
            stopped = t;
        }
    });
    let decel = 3.0 / stopped;
    println!("lateral slide from 3 m/s: stops in {stopped:.3} s ({decel:.2} m/s^2), peak slip {slip:.2} m/s");
    assert!(stopped > 0.0, "stops");
    assert!(
        decel > 0.85 * GRAVITY && decel < 1.15 * 1.2 * GRAVITY,
        "kinetic decel {decel}"
    );
    assert!(
        rig.sim.field_velocity().vy.abs() < 0.01 && rig.sim.field_velocity().vx.abs() < 0.05,
        "at rest"
    );

    // Commanding a lateral speed with the wheels turning: steer settles, robot reaches it.
    let mut r2 = Rig::reference();
    r2.run(&drive(0.0, 2.0, 0.0), 1.5, None, None);
    near!(
        r2.sim.field_velocity().vy,
        2.0,
        0.08,
        "field-centric strafe speed"
    );
    near!(
        r2.sim.module_steer_angle(0).cos(),
        0.0,
        0.05,
        "modules pointed sideways"
    );
}

#[test]
fn walls() {
    let mut obstacles = Obstacles::new();
    obstacles.set_perimeter(0.0, 0.0, 8.0, 8.0, 0.3, 0.5, "perimeter");
    obstacles.add_box("thin_panel", 3.0, 6.0, 0.0, 0.05, 2.0, 0.0, f64::INFINITY); // 5 cm thick panel
    let mut rig = Rig::reference();
    rig.sim.set_pose(5.0, 2.0, 0.0, None);
    let mut max_front = 0.0f64;
    let mut saw_wall = false;
    rig.run_with(&drive(5.0, 0.0, 0.0), 2.5, None, Some(&obstacles), |s| {
        max_front = max_front.max(s.pose().x + 0.42);
        for e in s.contacts() {
            saw_wall = saw_wall || e.name == "perimeter/xmax";
        }
    });
    println!(
        "wall at 8.000: deepest bumper position {max_front:.4}, final speed {:.3}",
        rig.sim.field_velocity().vx
    );
    assert!(saw_wall, "contact event for perimeter/xmax");
    assert!(max_front < 8.03, "no tunnelling: {max_front}");
    assert!(
        rig.sim.field_velocity().vx.abs() < 0.05 && finite(&rig.sim),
        "stopped, finite"
    );
    assert!(rig.sim.pose3().pitch.abs() < 5.0 * DEG, "no explosion");

    // Full speed into a 5 cm panel: never pushed through.
    let mut r2 = Rig::reference();
    r2.sim.set_pose(1.0, 6.0, 0.0, None);
    let mut max_x = 0.0f64;
    r2.run_with(&drive(5.2, 0.0, 0.0), 2.0, None, Some(&obstacles), |s| {
        max_x = max_x.max(s.pose().x)
    });
    println!("thin panel at x 2.975..3.025: robot centre max {max_x:.4}");
    assert!(
        max_x < 3.0 - 0.025 - 0.42 + 0.03,
        "thin panel not tunnelled: {max_x}"
    );

    // Overhead structure: a short robot drives under, a tall one does not.
    let mut trench = Obstacles::new();
    trench.add_box("trench", 3.0, 2.0, 0.0, 0.3, 1.3, 0.5652, 1.0);
    for height in [0.5, 0.7] {
        let mut r = Rig::reference();
        r.sim.set_robot_height(height);
        r.sim.set_pose(1.5, 2.0, 0.0, None);
        r.run(&drive(2.0, 0.0, 0.0), 2.0, None, Some(&trench));
        let passed = r.sim.pose().x > 3.5;
        println!(
            "robot {height:.2} m tall under a 0.5652 m trench: {}",
            if passed { "passes" } else { "blocked" }
        );
        assert_eq!(passed, height < 0.5652, "trench clearance");
    }
}

#[derive(Default)]
struct Crossing {
    max_pitch: f64,
    max_roll: f64,
    min_speed: f64,
    max_depth: f64,
    max_frame_force: f64,
    min_wheel: f64,
    max_z: f64,
    min_z: f64,
    crossed: bool,
    beached: bool,
    finite: bool,
    seconds: f64,
}

fn cross_bump(
    speed: f64,
    heading: f64,
    clearance: f64,
    max_seconds: f64,
    bumper_bottom: f64,
) -> Crossing {
    let mut terrain = Terrain::new();
    add_rebuilt_bump(&mut terrain, 4.0, 4.0, 0.0);
    let mut p = reference_params(clearance);
    p.bumper_bottom_m = bumper_bottom;
    let mut rig = Rig::new(p.clone());
    let start = 1.6;
    rig.sim.set_pose(4.0 - start, 4.0, heading, Some(&terrain));
    let mut c = Crossing {
        min_speed: 1e9,
        min_wheel: 1e9,
        min_z: 1e9,
        finite: true,
        ..Default::default()
    };
    let k = p.tire_normal_stiffness;
    rig.run(&drive(speed, 0.0, 0.0), 0.6, Some(&terrain), None); // get up to speed before the bump
    let mut ms = 0;
    let limit = (max_seconds * 1000.0) as i32;
    while ms < limit && rig.sim.pose().x < 4.0 + 1.3 {
        rig.run_with(&drive(speed, 0.0, 0.0), 0.02, Some(&terrain), None, |s| {
            ms += 1;
            let pose = s.pose3();
            c.max_pitch = c.max_pitch.max(pose.pitch.abs());
            c.max_roll = c.max_roll.max(pose.roll.abs());
            c.max_z = c.max_z.max(pose.z);
            c.min_z = c.min_z.min(pose.z);
            if pose.x > 3.0 && pose.x < 5.0 {
                c.min_speed = c.min_speed.min(s.field_velocity().vx);
            }
            for i in 0..4 {
                c.max_depth = c.max_depth.max(s.module_normal_force(i) / k);
                if pose.x > 3.2 && pose.x < 4.8 {
                    c.min_wheel = c.min_wheel.min(s.module_normal_force(i));
                }
            }
            c.max_frame_force = c.max_frame_force.max(s.frame_contact_force());
            c.beached = c.beached || s.beached();
            c.finite = c.finite && finite(s);
        });
    }
    c.crossed = rig.sim.pose().x >= 4.0 + 1.3;
    c.seconds = ms as f64 / 1000.0;
    c
}

#[test]
fn bump() {
    let static_load = 68.0 * GRAVITY / 4.0;
    // Straight on, generous 8 cm clearance: crosses at every speed, pitch follows the 15-degree ramps.
    for speed in [1.0, 2.0, 4.0] {
        let c = cross_bump(speed, 0.0, 0.08, 6.0, 0.06);
        println!(
            "bump straight {speed:.0} m/s: crossed {} in {:.2} s, max pitch {:.1} deg, min speed {:.2}, max z {:.3}",
            c.crossed,
            c.seconds,
            c.max_pitch / DEG,
            c.min_speed,
            c.max_z
        );
        assert!(c.finite && c.crossed, "crosses at {speed} m/s");
        assert!(
            c.max_pitch > 8.0 * DEG && c.max_pitch < 30.0 * DEG,
            "pitch {} deg",
            c.max_pitch / DEG
        );
        // Landing off the ridge compresses the tread; the wheel centre stays well above the surface.
        assert!(
            c.max_depth < 0.03,
            "nothing passes through: {}",
            c.max_depth
        );
        assert!(
            c.min_z > -0.03,
            "robot never sinks below the floor: {}",
            c.min_z
        );
        assert!(
            c.min_speed < speed - 0.05,
            "climbing costs speed ({})",
            c.min_speed
        );
    }
    // 45 degrees: roll appears and a wheel unloads.
    {
        let c = cross_bump(1.5, 45.0 * DEG, 0.08, 6.0, 0.06);
        println!(
            "bump at 45 deg: max roll {:.1} deg, min wheel load {:.0} N",
            c.max_roll / DEG,
            c.min_wheel
        );
        assert!(c.finite && c.crossed, "crosses at 45 deg");
        assert!(
            c.max_roll > 3.0 * DEG,
            "roll appears: {} deg",
            c.max_roll / DEG
        );
        assert!(
            c.min_wheel < 0.5 * static_load,
            "a wheel unloads: {} N",
            c.min_wheel
        );
    }
    // This robot's 4.1 cm belly pan on the ridge: crawling high-centres it.
    {
        let c = cross_bump(0.3, 0.0, 0.041, 8.0, 0.06);
        println!(
            "crawl 0.3 m/s with 4.1 cm clearance: beached {}, crossed {}",
            c.beached, c.crossed
        );
        assert!(c.finite && c.beached, "high-centred on the ridge");
    }
    {
        let c = cross_bump(4.0, 0.0, 0.041, 6.0, 0.06);
        assert!(c.finite, "finite at 4 m/s, low clearance");
    }
}

#[test]
fn ramp_hold_and_slope_loads() {
    // A long ramp; the robot parks on it facing uphill.
    for mu in [1.2, 0.15] {
        let mut terrain = Terrain::new();
        let (angle, length) = (15.0 * DEG, 6.0);
        terrain.add_ramp(5.0, 4.0, 0.0, length, 4.0, 0.0, length * angle.tan());
        let mut p = reference_params(0.08);
        p.mu_static = mu;
        p.mu_kinetic = mu * 0.85;
        let mut rig = Rig::new(p);
        rig.sim.set_pose(5.0, 4.0, 0.0, Some(&terrain));
        let brake: SwerveRequest = SwerveDriveBrake::default().into();
        rig.run(&brake, 0.5, Some(&terrain), None); // settle into the X
        let x0 = rig.sim.pose().x;
        rig.run(&brake, 2.0, Some(&terrain), None);
        let moved = rig.sim.pose().x - x0;
        println!("X-brake on a 15-degree ramp, mu_s {mu:.2}: moved {moved:.4} m in 2 s");
        if mu > angle.tan() {
            assert!(moved.abs() < 0.01, "holds: {moved}");
        } else {
            assert!(moved < -0.2, "slides down: {moved}");
        }
    }
    // Static wheel loads on a 10-degree slope vs the rigid-body closed form.
    let mut terrain = Terrain::new();
    let (angle, length) = (10.0 * DEG, 6.0);
    terrain.add_ramp(5.0, 4.0, 0.0, length, 4.0, 0.0, length * angle.tan());
    let p = reference_params(0.08);
    let mut rig = Rig::new(p.clone());
    rig.sim.set_pose(5.0, 4.0, 0.0, Some(&terrain));
    rig.run(
        &SwerveDriveBrake::default().into(),
        2.0,
        Some(&terrain),
        None,
    );
    let (m, g, a, h) = (p.mass_kg, GRAVITY, 0.2627, p.cg_height_m);
    // Front (uphill) pair total: N_f 2a = m g (a cos - h sin).
    let front = m * g * (a * angle.cos() - h * angle.sin()) / (2.0 * a) / 2.0;
    let rear = m * g * angle.cos() / 2.0 - front;
    let fl = rig.sim.module_normal_force(0);
    let bl = rig.sim.module_normal_force(2);
    println!("10-degree slope loads: front {fl:.1} N (closed form {front:.1}), rear {bl:.1} N (closed form {rear:.1})");
    // Wheel normals are perpendicular to the ramp; the closed form counts those components.
    near!(fl, front, 0.03 * front, "front wheel load");
    near!(bl, rear, 0.03 * rear, "rear wheel load");
}

fn drive_velocity(c: &ModuleCommand) -> Option<mayhem_sim::talonfx::VelocityVoltage> {
    match c.drive {
        ControlRequest::VelocityVoltage(v) => Some(v),
        _ => None,
    }
}

#[test]
fn requests() {
    // Discretize: pure translation unchanged; rotation bends translation per the Pose2d log.
    let d = discretize(
        ChassisSpeeds {
            vx: 1.0,
            vy: 0.0,
            omega: 0.0,
        },
        0.02,
    );
    near!(d.vx, 1.0, 1e-12, "discretize vx");
    let r = discretize(
        ChassisSpeeds {
            vx: 2.0,
            vy: 0.0,
            omega: 3.0,
        },
        0.02,
    );
    assert!(
        r.vy < 0.0 && (r.omega - 3.0).abs() < 1e-12,
        "discretize adds lateral correction ({})",
        r.vy
    );
    // Optimize flips > 90 degrees.
    let o = optimize(
        ModuleTarget {
            speed: 2.0,
            angle: PI,
        },
        0.1,
    );
    near!(o.speed, -2.0, 1e-12, "optimize speed");
    near!(wrap_angle(o.angle), 0.0, 1e-12, "optimize angle");
    // Module math: straight request with modules already at 0: drive rotor rps = v G / (2 pi R).
    let p = reference_params(0.041);
    let mut em = SwerveRequestEmulator::new(reference_constants(&p));
    let mut params = ControlParameters {
        update_period: 0.0,
        ..Default::default()
    };
    let fc = FieldCentric {
        velocity_x: 2.0,
        drive_request_type: DriveRequestType::Velocity,
        forward_perspective: ForwardPerspective::BlueAlliance,
        ..Default::default()
    };
    let zeros = [0.0; 4];
    let out = em.compute(&fc.into(), &params, &zeros, &zeros);
    let vv = drive_velocity(&out[0]).expect("VelocityVoltage drive");
    near!(
        vv.velocity,
        2.0 * p.drive_gearing / (2.0 * PI * p.wheel_radius),
        1e-9,
        "drive rotor rps"
    );
    // Cosine compensation and coupling.
    let out = em.compute(
        &fc.into(),
        &params,
        &[0.5, 0.0, 0.0, 0.0],
        &[1.0, 0.0, 0.0, 0.0],
    );
    let vv = drive_velocity(&out[0]).unwrap();
    near!(
        vv.velocity,
        2.0 * p.drive_gearing / (2.0 * PI * p.wheel_radius) * 0.5f64.cos()
            + 1.0 / (2.0 * PI) * 3.125,
        1e-9,
        "cosine + coupling"
    );
    // Deadband and operator perspective.
    let small = FieldCentric {
        velocity_x: 0.05,
        deadband: 0.1,
        ..fc
    };
    let out = em.compute(&small.into(), &params, &zeros, &zeros);
    near!(
        drive_velocity(&out[0]).unwrap().velocity,
        0.0,
        1e-12,
        "deadband"
    );
    let red = FieldCentric {
        forward_perspective: ForwardPerspective::OperatorPerspective,
        ..fc
    };
    params.operator_forward_direction = PI;
    let out = em.compute(&red.into(), &params, &[PI; 4], &zeros);
    near!(
        wrap_angle(out[0].target.angle).abs(),
        PI,
        1e-9,
        "red perspective drives toward -x"
    );
    // Desaturation to speed_at_12_volts.
    let fast = ApplyRobotSpeeds {
        speeds: ChassisSpeeds {
            vx: 5.0,
            vy: 0.0,
            omega: 6.0,
        },
        ..Default::default()
    };
    let out = em.compute(&fast.into(), &params, &zeros, &zeros);
    let max_speed = out.iter().map(|m| m.target.speed.abs()).fold(0.0, f64::max);
    near!(max_speed, 5.23, 1e-9, "desaturated");
    // Open loop volts.
    let ol = FieldCentric {
        drive_request_type: DriveRequestType::OpenLoopVoltage,
        ..fc
    };
    let out = em.compute(&ol.into(), &params, &zeros, &zeros);
    match out[0].drive {
        ControlRequest::VoltageOut(vo) => {
            near!(vo.volts, 2.0 / 5.23 * 12.0, 1e-9, "open-loop volts")
        }
        _ => panic!("VoltageOut drive"),
    }
    // Wheel force feedforward: 50 N forward per module -> volts.
    let ff = ApplyRobotSpeeds {
        speeds: ChassisSpeeds {
            vx: 1.0,
            vy: 0.0,
            omega: 0.0,
        },
        drive_request_type: DriveRequestType::Velocity,
        wheel_force_feedforwards_x: vec![50.0; 4],
        wheel_force_feedforwards_y: vec![0.0; 4],
        ..Default::default()
    };
    let out = em.compute(&ff.into(), &params, &zeros, &zeros);
    let foc = DcMotor::kraken_x60_foc();
    near!(
        drive_velocity(&out[0]).unwrap().feed_forward,
        50.0 * p.wheel_radius / p.drive_gearing / foc.kt() * 12.0 / foc.stall_current,
        1e-9,
        "force ff volts"
    );
    // Facing angle turns the robot to the target heading.
    let mut rig = Rig::reference();
    let face = FieldCentricFacingAngle {
        target_direction: PI / 2.0,
        heading_controller: HeadingGains {
            k_p: 6.0,
            k_i: 0.0,
            k_d: 0.0,
            ..Default::default()
        },
        drive_request_type: DriveRequestType::Velocity,
        forward_perspective: ForwardPerspective::BlueAlliance,
        ..Default::default()
    };
    rig.run(&face.into(), 2.0, None, None);
    near!(
        rig.sim.pose().yaw,
        PI / 2.0,
        0.03,
        "FieldCentricFacingAngle heading"
    );
    // Closed-loop velocity tracking through the emulator.
    let mut r2 = Rig::reference();
    r2.run(&drive(3.0, 0.0, 0.0), 2.0, None, None);
    near!(
        r2.sim.field_velocity().vx,
        3.0,
        0.1,
        "FieldCentric Velocity 3 m/s"
    );
    near!(r2.sim.pose().y, 0.0, 0.01, "drives straight");
}

fn trace() -> Vec<f64> {
    let mut terrain = Terrain::new();
    add_rebuilt_bump(&mut terrain, 4.0, 4.0, 0.3);
    let mut obstacles = Obstacles::new();
    obstacles.set_perimeter(0.0, 0.0, 8.0, 8.0, 0.0, 0.5, "perimeter");
    let mut rig = Rig::reference();
    rig.sim.set_pose(2.0, 3.6, 0.2, Some(&terrain));
    let mut out = Vec::new();
    rig.run_with(
        &drive(3.0, 0.5, 1.0),
        2.0,
        Some(&terrain),
        Some(&obstacles),
        |s| {
            let p = s.pose3();
            out.extend_from_slice(&[
                p.x,
                p.y,
                p.z,
                p.roll,
                p.pitch,
                p.yaw,
                s.total_supply_current(),
            ]);
        },
    );
    out
}

#[test]
fn robot_contacts() {
    // A robot drives into a parked (coasting) one: it pushes it, they never overlap deeply.
    let mut a = Rig::reference();
    let mut b = Rig::reference();
    a.sim.set_pose(2.0, 4.0, 0.0, None);
    b.sim.set_pose(3.0, 4.0, PI / 2.0, None);
    let mut max_overlap = 0.0f64;
    for _ in 0..100 {
        let params = SwerveRequestEmulator::params_from(&a.sim, a.time, 0.0, 1.0 / 250.0);
        a.requests.apply(&drive(3.0, 0.0, 0.0), &mut a.sim, params);
        for _ in 0..20 {
            collide_robots(&mut a.sim, &mut b.sim, 1e6, 0.4, 0.4);
            a.sim.step(0.001, 12.5, None, None);
            b.sim.step(0.001, 12.5, None, None);
            a.time += 0.001;
            max_overlap = max_overlap.max(0.84 - (b.sim.pose().x - a.sim.pose().x));
        }
    }
    println!(
        "robot pushing a coasting robot: pushed {:.2} m, max overlap {:.1} mm",
        b.sim.pose().x - 3.0,
        max_overlap * 1000.0
    );
    assert!(b.sim.pose().x > 3.5, "pushed: {}", b.sim.pose().x);
    // Contact forces are capped at 3x weight, so a 3 m/s hit compresses the bumpers a few cm.
    assert!(max_overlap < 0.05, "no deep overlap: {max_overlap}");
    // Two robots teleported 30 cm into each other separate gently.
    {
        let mut r1 = Rig::reference();
        let mut r2 = Rig::reference();
        r1.sim.set_pose(2.0, 2.0, 0.0, None);
        r2.sim.set_pose(2.54, 2.1, 0.2, None);
        let mut peak = 0.0f64;
        let brake: SwerveRequest = SwerveDriveBrake::default().into();
        for _ in 0..100 {
            let p1 = SwerveRequestEmulator::params_from(&r1.sim, r1.time, 0.0, 1.0 / 250.0);
            r1.requests.apply(&brake, &mut r1.sim, p1);
            let p2 = SwerveRequestEmulator::params_from(&r2.sim, r2.time, 0.0, 1.0 / 250.0);
            r2.requests.apply(&brake, &mut r2.sim, p2);
            for _ in 0..20 {
                collide_robots(&mut r1.sim, &mut r2.sim, 1e6, 0.4, 0.4);
                r1.sim.step(0.001, 12.5, None, None);
                r2.sim.step(0.001, 12.5, None, None);
                r1.time += 0.001;
                r2.time += 0.001;
                let v1 = r1.sim.field_velocity();
                let v2 = r2.sim.field_velocity();
                peak = peak.max(v1.vx.hypot(v1.vy)).max(v2.vx.hypot(v2.vy));
            }
        }
        println!("robots spawned 30 cm into each other: peak speed {peak:.2} m/s");
        assert!(
            peak < 1.0 && finite(&r1.sim) && finite(&r2.sim) && r1.sim.tilt_angle() < 3.0 * DEG,
            "gentle separation"
        );
    }
    // 20 ms steps stay numerically stable (the physics sub-step length is fixed; the devices then
    // update at 50 Hz, so closed loops are not Phoenix-like: call step at 1 ms for that).
    let mut c = Rig::reference();
    for i in 0..4 {
        c.sim.drive_motor_mut(i).set_control(VoltageOut {
            volts: 6.0,
            ..Default::default()
        });
        c.sim.steer_motor_mut(i).set_control(StaticBrake);
    }
    let mut max_tilt = 0.0f64;
    for _ in 0..100 {
        c.sim.step(0.02, 12.5, None, None);
        max_tilt = max_tilt.max(c.sim.tilt_angle());
    }
    let speed = c.sim.field_velocity().vx.hypot(c.sim.field_velocity().vy);
    println!(
        "20 ms steps: speed {speed:.2} m/s, max tilt {:.2} deg",
        max_tilt / DEG
    );
    assert!(
        finite(&c.sim) && speed < 5.5 && max_tilt < 5.0 * DEG,
        "20 ms steps stable: {speed}"
    );
}

#[derive(Default)]
struct SpawnRun {
    max_z: f64,
    max_speed: f64,
    max_tilt: f64,
    final_load: f64,
    ever_beached: bool,
    finite: bool,
}

fn run_from(
    rig: &mut Rig,
    request: &SwerveRequest,
    seconds: f64,
    obstacles: &Obstacles,
) -> SpawnRun {
    let mut r = SpawnRun {
        finite: true,
        ..Default::default()
    };
    rig.run_with(request, seconds, None, Some(obstacles), |s| {
        let p = s.pose3();
        let v = s.field_velocity();
        r.max_z = r.max_z.max(p.z);
        r.max_speed = r.max_speed.max(v.vx.hypot(v.vy));
        r.max_tilt = r.max_tilt.max(s.tilt_angle());
        r.ever_beached = r.ever_beached || s.beached();
        r.finite = r.finite && finite(s);
    });
    for i in 0..4 {
        r.final_load += rig.sim.module_normal_force(i);
    }
    r
}

// Regression (v0.9.24): a robot teleported under an overhead trench arm (taller than its z_min)
// was launched metres into the air and ended overturned, floating on its bumper edges.
#[test]
fn spawn_inside_obstacles() {
    let weight = 68.0 * GRAVITY;
    {
        let mut p = reference_params(0.041);
        p.robot_height_m = 0.61;
        let mut rig = Rig::new(p);
        let mut obstacles = Obstacles::new();
        obstacles.set_perimeter(0.0, 0.0, 16.54, 8.07, 0.0, 0.5, "perimeter");
        obstacles.add_box("trench_arm", 4.62, 7.43, 0.0, 1.19, 1.28, 0.5652, 1.02);
        rig.sim.set_pose(4.43, 7.42, -1.57, None);
        // Keeps commanding a path into the arm for 3 s: it is pushed out, then rams the arm with its
        // top edge (a wheelie, as a real robot would), but never launches.
        let r = run_from(&mut rig, &drive(1.0, -0.5, 0.0), 3.0, &obstacles);
        let settle = run_from(&mut rig, &drive(0.0, 0.0, 0.0), 1.0, &obstacles);
        println!(
            "spawned under a trench arm: max z {:.3} m, max speed {:.2} m/s, max tilt {:.1} deg; wheel load {:.0} N",
            r.max_z,
            r.max_speed,
            r.max_tilt / DEG,
            settle.final_load
        );
        assert!(
            r.finite && r.max_z < 0.15 && r.max_speed < 2.0 && r.max_tilt < 30.0 * DEG,
            "no launch"
        );
        assert!(!rig.sim.beached(), "not beached once stopped");
        assert!(
            settle.final_load > 0.95 * weight && rig.sim.tilt_angle() < 2.0 * DEG,
            "settles on its wheels"
        );
        // A robot shorter than the arm is unaffected.
        let mut short_rig = Rig::reference();
        short_rig.sim.set_robot_height(0.5);
        short_rig.sim.set_pose(4.43, 7.42, -1.57, None);
        let s2 = run_from(&mut short_rig, &drive(0.0, 0.0, 0.0), 0.5, &obstacles);
        assert!(
            (short_rig.sim.pose().x - 4.43).abs() < 0.01 && s2.max_speed < 0.05,
            "short robot under the arm stays put"
        );
    }
    {
        // Overlapping the perimeter wall by 22 cm and a full-height column by 30 cm: pushed out gently.
        let mut obstacles = Obstacles::new();
        obstacles.set_perimeter(0.0, 0.0, 8.0, 8.0, 0.0, 0.5, "perimeter");
        obstacles.add_box("column", 4.0, 4.0, 0.0, 0.6, 0.6, 0.0, 2.0);
        for which in 0..2 {
            let mut rig = Rig::reference();
            if which == 0 {
                rig.sim.set_pose(0.2, 2.0, 0.0, None);
            } else {
                rig.sim.set_pose(4.0 - 0.3 - 0.42 + 0.3, 4.0, 0.0, None);
            }
            let r = run_from(
                &mut rig,
                &SwerveDriveBrake::default().into(),
                2.0,
                &obstacles,
            );
            let x = rig.sim.pose().x;
            let clear_of = if which == 0 {
                x - 0.42
            } else {
                (4.0 - 0.3) - (x + 0.42)
            };
            println!(
                "spawned case {which}: max speed {:.2} m/s, final clearance {clear_of:.3} m",
                r.max_speed
            );
            assert!(
                r.finite && r.max_speed < 0.6 && r.max_tilt < 3.0 * DEG && r.max_z < 0.02,
                "gentle push-out"
            );
            assert!(clear_of > -0.03, "resolved: {clear_of}");
            assert!(r.final_load > 0.95 * weight, "on its wheels");
        }
    }
}

#[test]
fn determinism() {
    let a = trace();
    let b = trace();
    assert_eq!(a.len(), b.len());
    assert!(
        a.iter().zip(&b).all(|(x, y)| x.to_bits() == y.to_bits()),
        "two identical runs match bit for bit"
    );
}

#[test]
fn speed() {
    let mut terrain = Terrain::new();
    add_rebuilt_bump(&mut terrain, 4.0, 4.0, 0.0);
    let mut obstacles = Obstacles::new();
    obstacles.set_perimeter(0.0, 0.0, 16.5, 8.1, 0.3, 0.5, "perimeter");
    let mut rig = Rig::reference();
    rig.sim.set_pose(2.0, 4.0, 0.0, Some(&terrain));
    let t0 = std::time::Instant::now();
    rig.run(
        &drive(2.0, 0.0, 0.5),
        20.0,
        Some(&terrain),
        Some(&obstacles),
    );
    let wall = t0.elapsed().as_secs_f64();
    println!(
        "20 s of swerve ({} sub-steps/ms): {:.1} ms wall clock",
        rig.sim.substeps(),
        wall * 1000.0
    );
    // (The C++ asserts < 2 s only in optimized builds; informational here.)
}
