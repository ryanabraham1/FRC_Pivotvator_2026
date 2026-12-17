//! What the robot's decision logic (AutoAlign, DriverControls, the Mayhem autos, ReefTracker)
//! asks of the drivetrain, and the plain data it hands it.
//!
//! The C++ code calls `subsystems::Drivetrain` directly. The drivetrain is ported separately
//! (`subsystems/swerve/Drivetrain.h` → `drivetrain.rs`), so this crate's logic is written against
//! this trait; at integration `Drivetrain` implements it by forwarding each method to its own
//! method of the same name, and [`KeepOut`] / [`TipState`] become (or are re-exported as) the
//! C++ `Drivetrain::KeepOut` / `Drivetrain::TipState`.

use crate::subsystems::anti_tip::{self, MassState};
use wpimath::{ChassisSpeeds, Pose2d, Translation2d};

/// `Drivetrain::KeepOut`: a keep-out along a face's normal. The robot's speed along `(nx, ny)`
/// (the face's normal into the field, field frame) is capped so it can still stop at either end
/// of the free stretch [lo, hi] (m, measured the way `gap`, where it is now, is). `plan_for_goal`:
/// plan the stop with the braking the anti-tip limit allows with the arm at its goal pose too
/// (where the arm swings out the way the robot is going, that allowance shrinks as it swings).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeepOut {
    pub active: bool,
    pub nx: f64,
    pub ny: f64,
    pub gap: f64,
    pub lo: f64,
    pub hi: f64,
    pub plan_for_goal: bool,
}

impl Default for KeepOut {
    fn default() -> Self {
        KeepOut {
            active: false,
            nx: 1.0,
            ny: 0.0,
            gap: 0.0,
            lo: -1e9,
            hi: 1e9,
            plan_for_goal: false,
        }
    }
}

/// `Drivetrain::TipState`: what the anti-tip limit needs each loop: the robot's mass state and
/// the pivot's swing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TipState {
    pub mass: MassState,
    pub pivot_swinging: bool,
    /// (rad/s^2)
    pub pivot_accel: f64,
    /// The mass state with the arm at its goal pose.
    pub goal_mass: MassState,
}

impl TipState {
    /// C++ `TipState{mass}` (the other members at their initializers).
    pub fn new(mass: MassState) -> Self {
        TipState {
            mass,
            pivot_swinging: false,
            pivot_accel: 0.0,
            goal_mass: MassState {
                mass_kg: anti_tip::BASE_MASS_KG,
                com_x: 0.0,
                com_z: 0.14,
                pivot_inertia: 4.0,
            },
        }
    }
}

/// The drivetrain as the robot's logic uses it (`subsystems::Drivetrain`'s methods of the same
/// names). One drive method per loop.
pub trait DriveApi {
    /// `State().Pose`: the pose estimate (blue-origin field frame), from the state cached once
    /// per loop. (`&self`: the Mayhem guard signals read it through a shared reference; the
    /// drivetrain refreshes its cache in `periodic`/`invalidate_state_cache` or keeps it in a
    /// Cell.)
    fn pose(&self) -> Pose2d;
    /// `GetFieldRelativeSpeeds()` (m/s, rad/s, field frame).
    fn get_field_relative_speeds(&self) -> ChassisSpeeds;
    /// `DriveToPose(target, maxSpeed, maxOmega, toleranceMeters, toleranceRadians)`: straight to
    /// `target`, never faster than it can stop in the distance left. True once within the
    /// tolerances. (C++ defaults: 0.025 m, 0.03 rad.)
    fn drive_to_pose(
        &mut self,
        target: &Pose2d,
        max_speed: f64,
        max_omega: f64,
        tolerance_meters: f64,
        tolerance_radians: f64,
    ) -> bool;
    /// `ApplyMayhemSpeeds(speeds)`: blue-origin field speeds from Mayhem's path follower.
    fn apply_mayhem_speeds(&mut self, speeds: ChassisSpeeds);
    /// `StopBrake(stopAt)`: what the robot can brake at (m/s^2) on its way to a stop at
    /// `stop_at`.
    fn stop_brake(&mut self, stop_at: &Translation2d) -> f64;
    /// `LimitForTip(field)`: anti-tip limit of a field-relative velocity command.
    fn limit_for_tip(&mut self, field: &ChassisSpeeds) -> ChassisSpeeds;
    /// `ResetPose(pose)`.
    fn reset_pose(&mut self, pose: &Pose2d);
}
