//! `sim/SimConstants.h` (namespace `sim_constants`): physical parameters of the simulated robot:
//! what the physics engine (mayhem_sim, vendored from Mayhem) needs that is not already in the
//! robot's own constants. The game (field, coral, algae) is Mayhem's:
//! `mayhem_game::games::reefscape2025`. Motor configs, gear ratios, gains and current limits always
//! come from the real constants files, so tuning those in simulation tunes the robot. The arm's
//! geometry and mass model are shared with the robot code (`subsystems::arm::arm_kinematics`).
//!
//! Masses are from the CAD (00. Main Unconstrained.glb: each part's volume x its material's
//! density, COTS motors at catalog weight). Items marked "not in CAD" are things the CAD does not
//! contain; measure them on the robot.

pub const LB_TO_KG: f64 = 0.45359237;
pub const IN_TO_M: f64 = 0.0254;

/// Fixed physics step. The robot loop (20 ms) runs 20 of these.
pub const PHYSICS_DT: f64 = 0.001;

pub mod robot {
    use crate::subsystems::anti_tip;
    use crate::subsystems::arm::arm_kinematics as arm;

    // The chassis, battery, bumpers and electronics: anti_tip (subsystems/AntiTip.h), shared with
    // the robot code's anti-tip limits.
    pub const CHASSIS_MASS_KG: f64 = anti_tip::CHASSIS_MASS_KG;
    pub const CHASSIS_CG_HEIGHT_M: f64 = anti_tip::CHASSIS_CG_HEIGHT_M;
    pub const BATTERY_MASS_KG: f64 = anti_tip::BATTERY_MASS_KG;
    pub const BATTERY_CG_HEIGHT_M: f64 = anti_tip::BATTERY_CG_HEIGHT_M;
    pub const BUMPER_MASS_KG: f64 = anti_tip::BUMPER_MASS_KG;
    pub const BUMPER_CG_HEIGHT_M: f64 = anti_tip::BUMPER_CG_HEIGHT_M;
    pub const ELECTRONICS_MASS_KG: f64 = anti_tip::ELECTRONICS_MASS_KG;
    pub const ELECTRONICS_CG_HEIGHT_M: f64 = anti_tip::ELECTRONICS_CG_HEIGHT_M;
    /// The arm (pivot load) from ArmKinematics: fixed stage + stage 1 + carriage + end effector.
    pub const ARM_MASS_KG: f64 = arm::FIXED_STAGE_MASS_KG
        + arm::STAGE1_MASS_KG
        + arm::CARRIAGE_MASS_KG
        + arm::END_EFFECTOR_MASS_KG;
    pub const MASS_KG: f64 =
        CHASSIS_MASS_KG + BATTERY_MASS_KG + BUMPER_MASS_KG + ELECTRONICS_MASS_KG + ARM_MASS_KG;
    /// The chassis model carries the arm at its stowed CoM (computed in PhysicsWorld); as the arm
    /// moves the world applies the difference (gravity and inertia of the arm's CoM shift) as
    /// forces, so a raised elevator changes load transfer and tipping.
    pub const STOWED_ARM_CG_HEIGHT_M: f64 = 0.25;
    pub const STOWED_ARM_CG_FORWARD_M: f64 = 0.22;
    pub const CG_HEIGHT_M: f64 = (CHASSIS_MASS_KG * CHASSIS_CG_HEIGHT_M
        + BATTERY_MASS_KG * BATTERY_CG_HEIGHT_M
        + BUMPER_MASS_KG * BUMPER_CG_HEIGHT_M
        + ELECTRONICS_MASS_KG * ELECTRONICS_CG_HEIGHT_M
        + ARM_MASS_KG * STOWED_ARM_CG_HEIGHT_M)
        / MASS_KG;
    pub const CG_FORWARD_M: f64 = ARM_MASS_KG * STOWED_ARM_CG_FORWARD_M / MASS_KG;
    /// Yaw inertia: a 0.69 m square frame of the chassis mass plus the bumper ring and the arm.
    pub const MOI_KG_M2: f64 =
        (CHASSIS_MASS_KG + ELECTRONICS_MASS_KG + BATTERY_MASS_KG) * (0.686 * 0.686 * 2.0) / 12.0
            + BUMPER_MASS_KG * 0.813 * 0.813 / 6.0
            + ARM_MASS_KG * 0.30 * 0.30;
    pub const ROLL_MOI_KG_M2: f64 = MASS_KG * (0.813 * 0.813 + 0.5 * 0.5) / 12.0;
    pub const PITCH_MOI_KG_M2: f64 = ROLL_MOI_KG_M2;
    /// Bellypan bottom above the carpet (CAD 0102_Drivebase_Bellypan bottom z = 0.041).
    pub const FRAME_CLEARANCE_M: f64 = 0.041;
    /// Frame 27 in square (CAD drivebase tubes outer edges +/-0.343 m); bumpers 32 in square.
    pub const FRAME_LENGTH_M: f64 = 0.686;
    pub const BUMPER_LENGTH_M: f64 = 0.813;
    pub const BUMPER_WIDTH_M: f64 = 0.813;
    /// Height of the robot's collision box: the pivot towers and the folded end effector.
    pub const COLLISION_HEIGHT_M: f64 = 0.60;
}

pub mod swerve {
    /// Tread friction on carpet (MK4n with Colson/blue nitrile tread). measure
    pub const MU_STATIC: f64 = 1.15;
    pub const MU_KINETIC: f64 = 1.0;
    pub const SLIP_VELOCITY: f64 = 0.05;
    pub const ROLLING_RESISTANCE: f64 = 0.012;
    pub const DRIVE_EFFICIENCY: f64 = 0.95;
    /// Wheel + gears + reflected Kraken rotor inertia, at the wheel (kg m^2).
    pub const WHEEL_INERTIA: f64 = 0.0035;
    pub const STEER_INERTIA: f64 = 0.01;
}

pub mod mechanisms {
    /// Viscous friction at each joint (N m per rad/s, N per m/s). measure
    pub const PIVOT_VISCOUS: f64 = 0.6;
    pub const ELEVATOR_VISCOUS: f64 = 8.0;
    pub const ELEVATOR_COULOMB_N: f64 = 6.0;
    pub const WRIST_VISCOUS: f64 = 0.05;
    /// Coral roller shaft: two 4 in compliant wheels + ThunderHex + gears, reflected.
    pub const CORAL_ROLLER_INERTIA: f64 = 0.0012;
    /// Algae shaft: nine 2 in flex wheels on the 12.375 in ThunderHex.
    pub const ALGAE_ROLLER_INERTIA: f64 = 0.0008;
    /// A seated piece is a hard stop for rollers pulling in (N m at the roller, beyond the motors).
    pub const SEATED_LOAD_TORQUE: f64 = 500.0;
    /// Roller load while a piece slides through the end effector (N m at the roller).
    pub const SLIDING_LOAD_TORQUE: f64 = 0.05;
}

pub mod coral {
    /// Travel inside the end effector from first contact to seated.
    pub const TRAVEL_M: f64 = 0.20;
    /// Coral held by the end effector is scored on a branch if its tip is this close to the tip.
    pub const BRANCH_CAPTURE_M: f64 = 0.10;
    /// Ground coral within this of the rollers' tip (horizontally) is picked up.
    pub const GROUND_CAPTURE_M: f64 = 0.22;
    pub const GROUND_CAPTURE_HEIGHT_M: f64 = 0.16;
    /// The human player drops a coral this long after the robot is in place at the chute.
    pub const STATION_LOAD_SECONDS: f64 = 0.35;
    /// The rollers' tip must be within this of the chute's opening (anywhere along it).
    pub const STATION_CAPTURE_M: f64 = 0.30;
}

pub mod algae {
    use crate::subsystems::arm::arm_kinematics as arm;
    use mayhem_game::games::reefscape2025 as rs;

    /// Algae: the game's ball (`mayhem_game::games::reefscape2025::algae`).
    pub const RADIUS_M: f64 = rs::algae::RADIUS_M;
    const _: () = assert!(RADIUS_M == arm::ALGAE_RADIUS_M);
    pub const RESTITUTION: f64 = rs::algae::RESTITUTION;
    /// The flex wheels grip an algae they touch from the mouth side once their surface moves
    /// inward at least this fast (m/s); slower, or touching from anywhere else, they just push it.
    pub const GRIP_SURFACE_SPEED: f64 = 0.3;
    /// A reef or staged algae (wedged between two pipes / on its coral) comes off only when the end
    /// effector pushes this far into it (m): a real shove, not a scrape.
    pub const DISLODGE_DEPTH_M: f64 = 0.05;
    /// ...and only when that push moves out from the reef, or up, at least this fast (m/s).
    pub const DISLODGE_OUT_SPEED: f64 = 0.05;
    /// Launch speed per m/s of algae-roller surface speed (the ball leaves at the wheels' speed).
    pub const LAUNCH_SPEED_RATIO: f64 = 1.0;
}

pub mod battery {
    pub const OPEN_CIRCUIT_VOLTS: f64 = 12.6;
    pub const INTERNAL_RESISTANCE_OHMS: f64 = 0.015;
    pub const WIRING_RESISTANCE_OHMS: f64 = 0.008;
}
