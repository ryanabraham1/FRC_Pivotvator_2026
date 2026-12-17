//! Reference robot for the sim tests (Mayhem's `tests/sim_robot.hpp`): 68 kg, 0.525 m square
//! wheelbase, Kraken X60 (FOC) at 5.9:1 on 2 in wheels (~5.2 m/s free), 18.75:1 steer with 3.125
//! coupling; Phoenix gains from Team 3256's 2026 TunerConstants.
#![allow(dead_code)]

use mayhem_sim::swerve_requests::*;
use mayhem_sim::talonfx::{SlotGains, StaticSign, TalonFxConfig};
use mayhem_sim::*;

#[macro_export]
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

pub fn reference_params(frame_clearance: f64) -> SwerveParams {
    let a = 0.2627;
    SwerveParams {
        mass_kg: 68.0,
        moi_kg_m2: 5.5,
        cg_height_m: 0.18,
        module_positions: vec![[a, a], [a, -a], [-a, a], [-a, -a]], // FL, FR, BL, BR
        wheel_radius: 0.0508,
        drive_gearing: 5.902777777777778,
        steer_gearing: 18.75,
        coupling_ratio: 3.125,
        drive_motor: DcMotor::kraken_x60(),
        drive_motor_foc: DcMotor::kraken_x60_foc(),
        wheel_inertia: 0.004,
        steer_inertia: 0.004,
        bumper_length_x: 0.84,
        bumper_length_y: 0.84,
        frame_clearance_m: frame_clearance,
        ..SwerveParams::default()
    }
}

pub fn reference_constants(p: &SwerveParams) -> DrivetrainConstants {
    DrivetrainConstants::from(p, 5.23)
}

pub fn steer_gains() -> SlotGains {
    SlotGains {
        k_p: 100.0,
        k_d: 0.5,
        k_s: 0.1,
        k_v: 2.33,
        static_sign: StaticSign::ClosedLoopSign,
        ..Default::default()
    }
}
pub fn drive_gains() -> SlotGains {
    SlotGains {
        k_p: 0.1,
        k_v: 0.124,
        ..Default::default()
    }
}

/// A robot plus the Phoenix request emulator, stepped like a 50 Hz robot loop over 1 ms physics.
pub struct Rig {
    pub sim: SwerveSim,
    pub requests: SwerveRequestEmulator,
    pub time: f64,
}

impl Rig {
    pub fn new(p: SwerveParams) -> Self {
        let mut sim = SwerveSim::new(p.clone());
        let requests = SwerveRequestEmulator::new(reference_constants(&p));
        configure_like_phoenix(
            &mut sim,
            requests.constants(),
            &steer_gains(),
            &drive_gains(),
            120.0,
            TalonFxConfig::default(),
            TalonFxConfig::default(),
        );
        Self {
            sim,
            requests,
            time: 0.0,
        }
    }
    pub fn reference() -> Self {
        Self::new(reference_params(0.041))
    }
    /// Run `seconds` with `request` re-applied every 20 ms; on_ms is called after every 1 ms step.
    pub fn run_with(
        &mut self,
        request: &SwerveRequest,
        seconds: f64,
        terrain: Option<&Terrain>,
        obstacles: Option<&Obstacles>,
        mut on_ms: impl FnMut(&SwerveSim),
    ) {
        let loops = (seconds / 0.02 + 0.5) as i32;
        for _ in 0..loops {
            let params = SwerveRequestEmulator::params_from(&self.sim, self.time, 0.0, 1.0 / 250.0);
            self.requests.apply(request, &mut self.sim, params);
            for _ in 0..20 {
                self.sim.step(0.001, 12.5, terrain, obstacles);
                self.time += 0.001;
                on_ms(&self.sim);
            }
        }
    }
    pub fn run(
        &mut self,
        request: &SwerveRequest,
        seconds: f64,
        terrain: Option<&Terrain>,
        obstacles: Option<&Obstacles>,
    ) {
        self.run_with(request, seconds, terrain, obstacles, |_| {});
    }
}

pub fn drive(vx: f64, vy: f64, omega: f64) -> SwerveRequest {
    FieldCentric {
        velocity_x: vx,
        velocity_y: vy,
        rotational_rate: omega,
        drive_request_type: DriveRequestType::Velocity,
        forward_perspective: ForwardPerspective::BlueAlliance,
        ..Default::default()
    }
    .into()
}
