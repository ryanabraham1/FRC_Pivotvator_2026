//! `sim/DrivetrainSim.h` + `DrivetrainSim.cpp`: the drivetrain in simulation: Mayhem's
//! `phoenix6_robot::DrivetrainSim` (Phoenix's requests and odometry on simulated time) on this
//! robot's PhysicsWorld chassis, with the TunerConstants modules. It ticks on the world's control
//! tick while it exists, and a pose reset places the simulated robot there.
//!
//! Rust: the C++ class derives from the Mayhem one and registers `this` with the world; here it
//! shares the Mayhem drivetrain with the world's tick (`Rc`, the tick holds a `Weak`), so
//! [`DrivetrainSim::state`] returns a `Ref` rather than a plain reference.

use std::cell::{Ref, RefCell};
use std::rc::Rc;

use mayhem_sim::swerve_requests::DrivetrainConstants;
use mayhem_sim::DcMotor;
use phoenix6::swerve::{SwerveDriveState, SwerveRequest};
use wpimath::{Pose2d, Rotation2d};

use super::phoenix6_robot::{self as p6, drivetrain_constants_from};
use super::physics_world;
use crate::subsystems::swerve::generated::tuner_constants as tuner;

fn constants() -> DrivetrainConstants {
    // Voltage closed loops; the drive request does not enable FOC (no Phoenix Pro license).
    drivetrain_constants_from(
        [
            &tuner::FRONT_LEFT,
            &tuner::FRONT_RIGHT,
            &tuner::BACK_LEFT,
            &tuner::BACK_RIGHT,
        ],
        tuner::SPEED_AT_12_VOLTS,
        false,
        DcMotor::kraken_x60(),
    )
}

pub struct DrivetrainSim {
    inner: Rc<RefCell<p6::DrivetrainSim>>,
}

impl DrivetrainSim {
    pub fn new(operator_forward: Box<dyn Fn() -> Rotation2d>) -> Self {
        let inner = Rc::new(RefCell::new(p6::DrivetrainSim::new(
            Box::new(|| physics_world::with(|w| w.swerve().clone())),
            &constants(),
            operator_forward,
            // The robot was placed at the reset pose (unless a test keeps its own placement).
            Some(Box::new(|pose: &Pose2d| {
                physics_world::with(|w| w.on_odometry_reset(pose))
            })),
        )));
        let weak = Rc::downgrade(&inner);
        physics_world::with(|w| {
            w.set_control_tick(Some(Box::new(move |fpga_seconds, swerve| {
                if let Some(d) = weak.upgrade() {
                    d.borrow_mut().control_tick_with(fpga_seconds, swerve);
                }
            })))
        });
        Self { inner }
    }

    /// `SetControl(request)`.
    pub fn set_control(&mut self, request: &SwerveRequest) {
        self.inner.borrow_mut().set_control(request);
    }

    /// `State()`.
    pub fn state(&self) -> Ref<'_, SwerveDriveState> {
        Ref::map(self.inner.borrow(), |d| d.state())
    }

    /// `ResetPose(pose)`: also places the simulated robot there.
    pub fn reset_pose(&mut self, pose: &Pose2d) {
        self.inner.borrow_mut().reset_pose(pose);
    }

    /// `SeedFieldCentric(rotation)`.
    pub fn seed_field_centric(&mut self, rotation: Rotation2d) {
        self.inner.borrow_mut().seed_field_centric(rotation);
    }

    /// `AddVisionMeasurement(pose, timestamp (FPGA s), std devs)`.
    pub fn add_vision_measurement(
        &mut self,
        pose: Pose2d,
        fpga_seconds: f64,
        std_devs: Option<[f64; 3]>,
    ) {
        self.inner
            .borrow_mut()
            .add_vision_measurement(pose, fpga_seconds, std_devs);
    }
}

impl Drop for DrivetrainSim {
    fn drop(&mut self) {
        physics_world::try_with_existing(|w| w.set_control_tick(None));
    }
}
