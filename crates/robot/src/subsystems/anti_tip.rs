//! `subsystems/AntiTip.h`: the whole robot's mass model and what keeps it on its wheels. Shared by
//! the robot code (the drive and pivot limits) and the simulator (the chassis it simulates).
//!
//! The robot stays on its wheels while its zero-moment point (where the resultant of weight,
//! inertia and the arm's reaction meets the carpet) stays inside the wheels' contact patches. In
//! the robot's x-z plane, for a horizontal acceleration a and a pivot-reaction torque T:
//!
//! ```text
//!   zmp = com_x - (h / g) a + T / (M g)
//! ```
//!
//! (T: the torque the pivot motors put on the frame, positive nose-down.)
//!
//! Units: kg, metres, rad/s^2, m/s^2 (plain `double` in the C++ too).

use super::arm::arm_kinematics::{self as arm, ArmState, Payload};
use crate::cpp;

pub const LB_TO_KG: f64 = 0.45359237;
/// Chassis from the CAD: frame tubes, bellypan, crossbars, the pivot gearbox and towers, 4 pivot
/// Krakens: 13.5 kg at 0.10 m. The four MK4n modules are placeholder blocks in the CAD, so they
/// are counted at the SDS module weight with two Kraken X60s each (2.45 kg).
pub const CHASSIS_MASS_KG: f64 = 13.52 + 4.0 * 2.45;
pub const CHASSIS_CG_HEIGHT_M: f64 = 0.096;
/// Battery (12.9 lb). Not in CAD: assumed on the bellypan at the centre.
pub const BATTERY_MASS_KG: f64 = 12.9 * LB_TO_KG;
pub const BATTERY_CG_HEIGHT_M: f64 = 0.13;
/// Bumpers (~15 lb with covers). Not in CAD.
pub const BUMPER_MASS_KG: f64 = 15.0 * LB_TO_KG;
pub const BUMPER_CG_HEIGHT_M: f64 = 0.09;
/// roboRIO, PDH, CAN wiring, radio. Not in CAD.
pub const ELECTRONICS_MASS_KG: f64 = 4.0;
pub const ELECTRONICS_CG_HEIGHT_M: f64 = 0.08;
/// Everything but the arm, centred left-right and front-back.
pub const BASE_MASS_KG: f64 =
    CHASSIS_MASS_KG + BATTERY_MASS_KG + BUMPER_MASS_KG + ELECTRONICS_MASS_KG;
pub const BASE_CG_HEIGHT_M: f64 = (CHASSIS_MASS_KG * CHASSIS_CG_HEIGHT_M
    + BATTERY_MASS_KG * BATTERY_CG_HEIGHT_M
    + BUMPER_MASS_KG * BUMPER_CG_HEIGHT_M
    + ELECTRONICS_MASS_KG * ELECTRONICS_CG_HEIGHT_M)
    / BASE_MASS_KG;
/// Wheel contact patches (MK4n module centres, CAD): +-10.157 in each way.
pub const WHEEL_HALF_BASE_M: f64 = 10.157 * 0.0254;
/// The zero-moment point keeps at least this far inside the wheels (m).
pub const MARGIN_M: f64 = 0.08;
/// The pivot may use at most this share of what is left for its reaction torque.
pub const PIVOT_SHARE: f64 = 0.5;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MassState {
    pub mass_kg: f64,
    /// Robot frame (x forward).
    pub com_x: f64,
    /// Robot frame (z up).
    pub com_z: f64,
    /// The arm about the pivot (kg m^2).
    pub pivot_inertia: f64,
}

/// The whole robot's mass state with the arm at `a` (C++ default: `payload = {}`).
pub fn compute(a: &ArmState, payload: &Payload) -> MassState {
    let arm = arm::pivot_load(a, payload);
    let m = BASE_MASS_KG + arm.mass;
    MassState {
        mass_kg: m,
        com_x: arm.mass * arm.com.x / m,
        com_z: (BASE_MASS_KG * BASE_CG_HEIGHT_M + arm.mass * arm.com.z) / m,
        pivot_inertia: arm.pivot_inertia,
    }
}

/// Room for the zero-moment point to move forward / back before the margin (m, >= 0).
pub fn room_forward(s: &MassState) -> f64 {
    cpp::max(0.0, WHEEL_HALF_BASE_M - MARGIN_M - s.com_x)
}
pub fn room_back(s: &MassState) -> f64 {
    cpp::max(0.0, WHEEL_HALF_BASE_M - MARGIN_M + s.com_x)
}
pub fn room_side(_s: &MassState) -> f64 {
    WHEEL_HALF_BASE_M - MARGIN_M
}

/// The pivot's largest acceleration (rad/s^2) whose reaction moves the zero-moment point no more
/// than [`PIVOT_SHARE`] of the room on the tighter side.
pub fn max_pivot_accel(s: &MassState) -> f64 {
    let room = cpp::min(room_forward(s), room_back(s));
    PIVOT_SHARE * room * s.mass_kg * arm::GRAVITY / cpp::max(s.pivot_inertia, 1e-3)
}

/// The drive's largest acceleration (m/s^2) in a robot-frame direction (unit ux, uy), keeping
/// room for the pivot's reaction when it is swinging. Accelerating forward moves the zero-moment
/// point back.
pub fn max_drive_accel(
    s: &MassState,
    ux: f64,
    uy: f64,
    pivot_swinging: bool,
    pivot_accel: f64,
) -> f64 {
    let reserve = if pivot_swinging {
        s.pivot_inertia * pivot_accel / (s.mass_kg * arm::GRAVITY)
    } else {
        0.0
    };
    let gh = arm::GRAVITY / cpp::max(s.com_z, 0.05);
    let rx = (if ux >= 0.0 {
        room_back(s)
    } else {
        room_forward(s)
    }) - reserve;
    let ry = room_side(s);
    // Each axis on its own (the support region is a square).
    let ax = if ux.abs() > 1e-6 {
        cpp::max(rx, 0.0) * gh / ux.abs()
    } else {
        1e9
    };
    let ay = if uy.abs() > 1e-6 {
        ry * gh / uy.abs()
    } else {
        1e9
    };
    cpp::min(ax, ay)
}
