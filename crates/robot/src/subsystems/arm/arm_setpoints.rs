//! `subsystems/arm/ArmSetpoints.h`: every arm pose the robot uses.
//!
//! Each was solved with [`solve`](super::arm_kinematics::solve) from the field geometry
//! (`field_constants`) and the CAD geometry (`arm_kinematics`) for the robot standing where
//! ScoringTargets puts it: square to the target, bumpers `standoff_m` metres back from touching
//! it. ArmSetpointTest checks that each one still puts the coral or algae where it has to go, so
//! change them together with that test.
//!
//! Units: as in the C++, setpoint angles are stored in degrees (`pivot_deg`, `wrist_deg`) and
//! every `..._DEG` constant is degrees; [`Setpoint::state`] converts with `deg * DEG`, the C++
//! arithmetic (`pivotDeg * arm::kDeg`).

use super::arm_kinematics::{ArmState, DEG};

/// One arm pose, in the units it was solved in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Setpoint {
    pub name: &'static str,
    pub pivot_deg: f64,
    pub extension_m: f64,
    pub wrist_deg: f64,
    /// Robot bumpers this far back from touching the reef / station / wall (m).
    pub standoff_m: f64,
    /// The coral leaves through the far end of the end effector (wheels pulling in), not the open
    /// end: the back-side levels, where that end reaches back over the reef.
    pub far_end: bool,
}

impl Setpoint {
    /// All fields (C++ default: `far_end = false`).
    pub const fn new(
        name: &'static str,
        pivot_deg: f64,
        extension_m: f64,
        wrist_deg: f64,
        standoff_m: f64,
        far_end: bool,
    ) -> Self {
        Self {
            name,
            pivot_deg,
            extension_m,
            wrist_deg,
            standoff_m,
            far_end,
        }
    }

    /// The joint state (rad, m, rad).
    pub const fn state(&self) -> ArmState {
        ArmState {
            pivot: self.pivot_deg * DEG,
            extension: self.extension_m,
            wrist: self.wrist_deg * DEG,
        }
    }
}

/// The CAD pose: elevator flat on its hardstops, end effector in line with it.
pub const STOW: Setpoint = Setpoint::new("STOW", 0.0, 0.0, 0.0, 0.0, false);
/// Holding an algae: elevator down, mouth up, so the ball rides on top just over the bumper.
pub const STOW_ALGAE: Setpoint = Setpoint::new("STOW_ALGAE", 0.13, 0.003, 22.04, 0.0, false);

// Coral: the open end of the coral (where it leaves) just above and outside the branch tip, the
// coral pointing down the pipe, so the rollers push it straight onto the pipe.
/// L1: coral end over the trough, 0.62 m up, pointing 17 deg down.
pub const L1: Setpoint = Setpoint::new("L1", 22.16, 0.021, 50.84, 0.20, false);
/// L2: coral 35 deg down, in line with the L2 pipe.
pub const L2: Setpoint = Setpoint::new("L2", 42.02, 0.020, 12.98, 0.04, false);
/// L3: coral 35 deg down, in line with the L3 pipe.
pub const L3: Setpoint = Setpoint::new("L3", 60.44, 0.263, -5.44, 0.0, false);
/// L4: coral 50 deg down, its end 1.5 cm over the post (elevator 8 mm from its soft limit).
pub const L4: Setpoint = Setpoint::new("L4", 71.93, 0.800, -31.93, 0.0, false);

// L2-L4 over the back (the robot's back to the reef): the coral pushed out of the end effector's
// FAR end, which reaches back over the branch. Solved against the real branch pipes (2025 field
// model) with the elevator and end effector clear. L4: the far end of the held coral sits above
// and just outside the post. The rollers feed the coral onto the post after the chassis has
// stopped. L3 drops the coral straight onto the pipe; L2, 16 cm off the reef, meets it 26 deg off
// its axis.
/// L2 over the back.
pub const L2_BACK: Setpoint = Setpoint::new("L2_BACK", 109.0, 0.0, 42.0, 0.16, true);
/// L3 over the back.
pub const L3_BACK: Setpoint = Setpoint::new("L3_BACK", 93.0, 0.192, 32.0, 0.03, true);
/// L4 over the back.
pub const L4_BACK: Setpoint = Setpoint::new("L4_BACK", 96.75, 0.884, 38.25, 0.12, true);

/// Coral station, loaded over the back (the robot's back to the station, 0.38 m off it): the open
/// end points up at the chute, on the axis of a coral riding out on the chute's floor (a coral
/// radius out from the bottom of the opening). Over the front the wrist would have to fold back
/// into the carriage. The end effector is 17.7 in behind the frame here (0.42 m off, as it used
/// to be, it was 19.3 in: over the extension limit).
pub const STATION: Setpoint = Setpoint::new("STATION", 131.84, 0.009, 60.16, 0.38, false);
/// Coral on the carpet: elevator flat and all the way in, end effector hanging straight down, so
/// a coral lying in front of the robot (0.65 m ahead of its centre, pointing at it) passes
/// between the wheel stacks 7 cm off the carpet. The end effector's far end is then 18.05 in
/// beyond the frame by the CAD outline: the extension limit
/// ([`MAX_REACH_M`](super::arm_kinematics::MAX_REACH_M)), with nothing to spare, so the elevator cannot be out at
/// all in this pose.
pub const GROUND_CORAL: Setpoint = Setpoint::new("GROUND_CORAL", 0.0, 0.0, -90.0, 0.0, false);

/// Staged coral ("mark") strike, autos: the ground pose with the end effector still cocked up
/// (15 deg nose-down), 15.3 in beyond the frame. Driving at a standing staged coral, the end
/// effector then swings down to the ground pose: its far corner comes down and forward onto the
/// coral's top and tips it over away from the robot, and the same swing leaves the end effector
/// down behind the lying coral's near end, so the robot just drives on, onto it (2910's
/// MARK_PUNCH, inside the extension limit: the elevator stays in).
pub const MARK_PUNCH: Setpoint = Setpoint::new("MARK_PUNCH", 0.0, 0.0, -15.0, 0.0, false);

// Algae: the ball's centre on the seat between the two flex-wheel rows (arm::AlgaeCenter), the
// mouth (arm::AlgaeMouthAngle) pointing at it, so the robot drives the wheels onto the ball and
// they pull it in. Solved with the CAD end effector's outline clear of the carpet and the ball
// clear of the elevator tubes.
/// Low reef algae: mouth level, ball 0.32 m beyond the bumper.
pub const ALGAE_LOW: Setpoint = Setpoint::new("ALGAE_LOW", 55.05, 0.002, -133.37, 0.32, false);
/// High reef algae: mouth level, bumpers 8 cm off the reef (room to press the wheels in).
pub const ALGAE_HIGH: Setpoint = Setpoint::new("ALGAE_HIGH", 80.36, 0.219, -158.19, 0.08, false);
/// Algae on the carpet: elevator flat and in, end effector hanging straight down (the coral
/// ground pose: the only one down there inside the extension limit), mouth forward 12 deg down at
/// the ball, 0.33 m beyond the bumper. The robot drives onto the ball; its seat is 1.6 cm lower
/// than a ball resting on the carpet sits, so the wheels take it a little high and it seats as
/// the arm lifts.
pub const ALGAE_GROUND: Setpoint = Setpoint::new("ALGAE_GROUND", 0.0, 0.0, -90.0, 0.0, false);
/// Algae on a staged coral (0.51 m up): mouth 12.5 deg down at the ball, 0.54 m beyond the
/// bumper, the end effector above the coral's top (and clear of the carpet and bumpers), so the
/// wheels take the algae without the robot shoving the coral over. Lined up with the right bumper
/// (ScoringTargets.h StagedAlgaePose). Solved like the others from the CAD end effector.
pub const ALGAE_STAGED: Setpoint = Setpoint::new("ALGAE_STAGED", 24.73, 0.0, -115.06, 0.54, false);
/// Robot centre to the seated ball's centre in the staged-algae pose (m, straight ahead).
pub const ALGAE_STAGED_REACH_M: f64 = 0.945;
/// Processor: mouth level with the ball's centre at the opening's mid-height (the opening starts
/// 7 in off the carpet, so a ball on the carpet can't go in), 8 cm short of the wall; the wheels
/// push it through.
///
/// NOTE: the end effector is 19.7 in beyond the frame here, over the 18 in extension limit, and
/// no pose that puts the ball level at the opening is inside it (ArmSetpointTest). Not used in
/// any auto.
pub const PROCESSOR: Setpoint = Setpoint::new("PROCESSOR", 11.02, 0.003, -88.85, 0.82, false);
/// Barge shots clear the rim with the entire ball before it falls into the net.
pub const BARGE: Setpoint = Setpoint::new("BARGE", 91.0, 0.897, -113.83, 0.0, false);
pub const BARGE_BACK: Setpoint = Setpoint::new("BARGE_BACK", 85.0, 0.905, -44.5, 0.0, false);

/// The elevator comes in to (this - 4 cm) for a long pivot swing (m), so the end effector never
/// sweeps the field at full reach.
pub const SAFE_EXTENSION_M: f64 = 0.12;
/// The swing may start once the elevator is in under this (m), while it finishes coming in.
/// Sim characterization: 0.25 m keeps every wheel down; a wheel lifts from 0.40 m.
pub const SWING_START_EXTENSION_M: f64 = 0.25;
/// The pivot is "near" its goal inside this band (deg; the elevator and wrist then go to the
/// goal), and stops being near outside the wider one (hysteresis). Sim characterization:
/// extending in the last 15 deg of the swing keeps every wheel down; a wheel lifts from 25 deg.
pub const PIVOT_NEAR_DEG: f64 = 15.0;
/// The wrist waits here (in line with the elevator, as in the CAD) while the pivot swings, unless
/// its goal angle is clear the whole way (Superstructure::SwingWristAngle).
pub const WRIST_TRAVEL_DEG: f64 = 0.0;
/// Clearance the end effector keeps from the carpet and bumpers while the arm moves (m).
pub const SWING_CLEARANCE_M: f64 = 0.02;
pub const PIVOT_FAR_DEG: f64 = 19.0;
/// Leaving the reef from back L4: the pivot tilts forward to here with the elevator still out,
/// which takes the end effector out from over the branches, and the elevator then comes in
/// without the robot having to back away first (at 85 deg it is clear from the scoring
/// distance).
pub const BACK_EXIT_PIVOT_DEG: f64 = 80.0;

/// Sweeping a reef algae off on the way down from back L4 (Superstructure::SetKnockReefAlgae):
/// the elevator comes straight in with the pivot tilted this far forward of the scoring angle
/// (deg; sim: at 0 the end effector grazes the branch it scored on by 10 mm, from 1.5 to 3.5 it
/// is clear and takes the algae off, past 5 it misses the algae), and the end effector is through
/// the algae once the elevator is in to [`KNOCK_DONE_EXTENSION_M`] (m).
pub const KNOCK_TILT_DEG: f64 = 2.5;
pub const KNOCK_DONE_EXTENSION_M: f64 = 0.30;
/// The extension limit while the arm moves (Superstructure::ApplyArm): the elevator is kept this
/// far inside it (m), for the pivot where it will be this far ahead (s) and the wrist's next
/// stretch (deg). At or under [`REACH_ELEVATOR_IN_M`] the elevator counts as in, and within
/// [`REACH_PIVOT_ARRIVED_DEG`] of its target the pivot counts as arrived.
pub const REACH_MARGIN_M: f64 = 0.015;
pub const REACH_LOOKAHEAD_S: f64 = 0.10;
pub const REACH_WRIST_AHEAD_DEG: f64 = 25.0;
pub const REACH_ELEVATOR_IN_M: f64 = 0.015;
pub const REACH_PIVOT_ARRIVED_DEG: f64 = 3.0;
/// Under this the pivot is flat (deg): the wrist turns to and from the ground pose there.
pub const REACH_FLAT_PIVOT_DEG: f64 = 6.0;
