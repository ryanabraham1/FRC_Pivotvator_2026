//! `subsystems/Superstructure.h` + `Superstructure.cpp`.
//!
//! Ownership: the C++ superstructure holds references to the three joints and the end effector,
//! which RobotContainer owns. Here the superstructure owns them (the same objects, moved in), and
//! RobotContainer reaches them through [`Superstructure::pivot_mut`] and friends (e.g. to call
//! their `periodic()` first each loop). Nothing else changes.

use crate::commands::mayhem_observer::MayhemObserver;
use crate::cpp;
use crate::platform::driver_station;
use crate::platform::logging::{LoggedTracer, Output};
use crate::platform::timer;
use crate::platform::{Alert, AlertType};
use crate::subsystems::anti_tip::{self, MassState};
use crate::subsystems::arm::arm_kinematics::{self as arm, ArmState, Payload};
use crate::subsystems::arm::arm_reach;
use crate::subsystems::arm::arm_setpoints::{self as sp, Setpoint};
use crate::subsystems::arm::joint::Joint;
use crate::subsystems::arm::{
    component_pose, elevator_constants as elevator, pivot_constants as pivot,
    wrist_constants as wrist, Component,
};
use crate::subsystems::endeffector::end_effector::EndEffector;
use crate::subsystems::endeffector::end_effector_constants as ee;
use crate::subsystems::reef_clearance as rc;
use mayhem::{InputLogging, TypedMachine};
use mayhem_project::{arm_sequence, end_effector as rollers_machine, superstructure};
use std::f64::consts::PI;
use wpimath::{DebounceType, Debouncer, Pose3d};

/// The goal (C++ `Superstructure::Goal`): the Superstructure machine's states.
pub type Goal = superstructure::State;
/// The arm's sequence (C++ `Superstructure::ArmPhase`): the ArmSequence machine's states.
pub type ArmPhase = arm_sequence::State;
/// The rollers (C++ `Superstructure::Rollers`): the EndEffector machine's states.
pub type Rollers = rollers_machine::State;

const TWO_PI: f64 = 2.0 * PI;
fn to_rotations(radians: f64) -> f64 {
    radians / TWO_PI
}

/// The driver's buttons this loop: presses/releases are edges, helds are levels.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OperatorInputs {
    /// Left trigger.
    pub station_pressed: bool,
    pub station_released: bool,
    /// Left bumper.
    pub ground_pressed: bool,
    pub ground_released: bool,
    /// A B X Y.
    pub l1_pressed: bool,
    pub l2_pressed: bool,
    pub l3_pressed: bool,
    pub l4_pressed: bool,
    /// D-pad up / down.
    pub algae_high_pressed: bool,
    pub algae_low_pressed: bool,
    /// D-pad left.
    pub algae_ground_pressed: bool,
    /// D-pad right.
    pub processor_pressed: bool,
    /// Left stick.
    pub barge_pressed: bool,
    /// Back.
    pub stow_pressed: bool,
    /// Right trigger.
    pub score_held: bool,
    /// Right stick.
    pub eject_held: bool,
}

/// A wrist turn: from pose `at` (its wrist angle) to `to_wrist` (rad).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WristTurn {
    pub at: ArmState,
    pub to_wrist: f64,
}

/// The rest of the move (robot frame), for the reef check: the poses it goes through, and the
/// poses the wrist may be anywhere on a turn at. The first `retract_poses` poses and
/// `retract_turns` turns are the retract (the elevator in, the pivot holding).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ArmPath {
    pub poses: Vec<ArmState>,
    pub turns: Vec<WristTurn>,
    pub retract_poses: usize,
    pub retract_turns: usize,
}

/// How much the arm's motions overlap (characterization): the pivot may start swinging once the
/// elevator is in under `swing_start_extension` (m; it keeps coming in to the swing extension),
/// and the elevator starts out once the pivot is within `extend_within_deg`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Overlap {
    pub swing_start_extension: f64,
    pub extend_within_deg: f64,
}

impl Default for Overlap {
    fn default() -> Self {
        Overlap {
            swing_start_extension: sp::SWING_START_EXTENSION_M,
            extend_within_deg: sp::PIVOT_NEAR_DEG,
        }
    }
}

/// What ApplyArm's `command` lambda captures: the loop's pose and loads.
struct Command {
    now: ArmState,
    goal_wrist: f64,
    rear_barge: bool,
    elevator_ff: f64,
    wrist_ff: f64,
}

/// Runs the robot's three Mayhem state machines (robot.mayhem.json, spec in
/// tools/mayhem/machines.json) and drives the arm and rollers from their states:
///  - Superstructure: the goal (stowed, an intake pose, or a scoring pose), from driver buttons
///    and auto requests; getting a piece or scoring it brings it home.
///  - ArmSequence: how the arm gets there safely (elevator in before a long pivot swing).
///  - EndEffector: what the rollers do (intake, hold, score, eject).
///
/// Each loop: `set_operator_inputs()` and the auto's requests, then `periodic()`.
pub struct Superstructure {
    pivot: Joint,
    elevator: Joint,
    wrist: Joint,
    end_effector: EndEffector,

    operator: OperatorInputs,
    auto_request: String,
    auto_score: bool,
    stop_all: bool,
    piece_released: bool,
    scored: i32,
    pivot_near: bool,
    /// (C++ `m_everEnabled`: declared, never read or set there either.)
    #[allow(dead_code)]
    ever_enabled: bool,
    reef_clear: bool,
    /// RETRACTING, the whole move not yet clear: the retract on its own is (update_reef).
    retract_clear: bool,
    reef_tilt: bool,
    reef_tilt_extension: f64,
    algae_displaced: bool,
    wrist_held: bool,
    wrist_held_at: f64,
    reef_free: rc::Interval,
    knock_reef_algae: bool,
    knock_hold: bool,
    reef_gap: f64,
    reef_cleared_for: &'static str,
    reef_facing: rc::Facing,
    mass: MassState,
    pivot_accel: f64,
    overlap: Overlap,
    back_side: bool,
    staged_algae: bool,
    auto_back_side: bool,
    reef_hold_valid: bool,
    reef_hold_extension: f64,
    reef_hold_wrist: f64,
    /// Rotations: where the pivot waits while the elevator comes in.
    retract_hold_pivot: f64,

    goal_machine: superstructure::Machine,
    arm_machine: arm_sequence::Machine,
    roller_machine: rollers_machine::Machine,

    at_goal_debouncer: Debouncer,
    arm_slow_alert: Alert,
    score_slow_alert: Alert,

    goal_log: Output<String>,
    arm_phase_log: Output<String>,
    rollers_log: Output<String>,
    goal_pivot_log: Output<f64>,
    goal_extension_log: Output<f64>,
    goal_wrist_log: Output<f64>,
    pivot_log: Output<f64>,
    extension_log: Output<f64>,
    wrist_log: Output<f64>,
    arm_height_log: Output<f64>,
    at_goal_log: Output<bool>,
    ready_log: Output<bool>,
    scored_log: Output<f64>,
    /// The arm's three moving parts as AdvantageScope components (measured), robot frame.
    components_log: Output<Vec<Pose3d>>,
    fault_log: Output<String>,
}

impl Superstructure {
    /// The arm this far (m) into a reef algae's sphere has pushed it off.
    const ALGAE_DISPLACED_DEPTH_M: f64 = 0.06;
    const ARM_SLOW_WARN_SECONDS: f64 = 3.0;
    const SCORE_SLOW_WARN_SECONDS: f64 = 1.5;

    pub fn new(pivot: Joint, elevator: Joint, wrist: Joint, end_effector: EndEffector) -> Self {
        let mut s = Superstructure {
            pivot,
            elevator,
            wrist,
            end_effector,
            operator: OperatorInputs::default(),
            auto_request: String::new(),
            auto_score: false,
            stop_all: false,
            piece_released: false,
            scored: 0,
            pivot_near: false,
            ever_enabled: false,
            reef_clear: true,
            retract_clear: false,
            reef_tilt: false,
            reef_tilt_extension: 0.0,
            algae_displaced: false,
            wrist_held: false,
            wrist_held_at: 0.0,
            reef_free: rc::Interval { lo: -1e9, hi: 1e9 },
            knock_reef_algae: false,
            knock_hold: false,
            reef_gap: 1e9,
            reef_cleared_for: "",
            reef_facing: rc::Facing::default(),
            mass: MassState {
                mass_kg: anti_tip::BASE_MASS_KG,
                com_x: 0.0,
                com_z: 0.14,
                pivot_inertia: 4.0,
            },
            pivot_accel: 0.0,
            overlap: Overlap::default(),
            back_side: false,
            staged_algae: false,
            auto_back_side: false,
            reef_hold_valid: false,
            reef_hold_extension: 0.0,
            reef_hold_wrist: 0.0,
            retract_hold_pivot: 0.0,
            goal_machine: TypedMachine::new(),
            arm_machine: TypedMachine::new(),
            roller_machine: TypedMachine::new(),
            at_goal_debouncer: Debouncer::new(
                0.04,
                DebounceType::Rising,
                timer::get_fpga_timestamp(),
            ),
            arm_slow_alert: Alert::new("Arm: has not reached its goal.", AlertType::Warning),
            score_slow_alert: Alert::new("End effector: piece has not left.", AlertType::Warning),
            goal_log: Output::new("Superstructure/Goal"),
            arm_phase_log: Output::new("Superstructure/ArmPhase"),
            rollers_log: Output::new("Superstructure/EndEffector"),
            goal_pivot_log: Output::new("Superstructure/GoalPivotDegrees"),
            goal_extension_log: Output::new("Superstructure/GoalExtensionMeters"),
            goal_wrist_log: Output::new("Superstructure/GoalWristDegrees"),
            pivot_log: Output::new("Superstructure/PivotDegrees"),
            extension_log: Output::new("Superstructure/ExtensionMeters"),
            wrist_log: Output::new("Superstructure/WristDegrees"),
            arm_height_log: Output::new("Superstructure/ArmHeightMeters"),
            at_goal_log: Output::new("Superstructure/AtGoal"),
            ready_log: Output::new("Superstructure/ReadyToScore"),
            scored_log: Output::new("Superstructure/Scored"),
            components_log: Output::new("Superstructure/Components"),
            fault_log: Output::new("Superstructure/Fault"),
        };
        // The clock times settle(); every declared input is logged each loop for the Mayhem
        // viewer.
        let clock: mayhem::Clock = timer::get_fpga_timestamp;
        s.goal_machine.attach(
            Box::new(MayhemObserver::new("Superstructure")),
            Some(clock),
            InputLogging::On,
        );
        s.arm_machine.attach(
            Box::new(MayhemObserver::new("ArmSequence")),
            Some(clock),
            InputLogging::On,
        );
        s.roller_machine.attach(
            Box::new(MayhemObserver::new("EndEffector")),
            Some(clock),
            InputLogging::On,
        );
        s
    }

    // ------------------------------------------------------------------------- the mechanisms
    pub fn pivot(&self) -> &Joint {
        &self.pivot
    }
    pub fn pivot_mut(&mut self) -> &mut Joint {
        &mut self.pivot
    }
    pub fn elevator(&self) -> &Joint {
        &self.elevator
    }
    pub fn elevator_mut(&mut self) -> &mut Joint {
        &mut self.elevator
    }
    pub fn wrist(&self) -> &Joint {
        &self.wrist
    }
    pub fn wrist_mut(&mut self) -> &mut Joint {
        &mut self.wrist
    }
    pub fn end_effector(&self) -> &EndEffector {
        &self.end_effector
    }
    pub fn end_effector_mut(&mut self) -> &mut EndEffector {
        &mut self.end_effector
    }

    // ------------------------------------------------------------------------------- requests
    /// Call once per loop before `periodic()`; all false while disabled or during an auto.
    pub fn set_operator_inputs(&mut self, inputs: OperatorInputs) {
        self.operator = inputs;
    }

    // Autonomous requests, applied by the next periodic().
    /// Ask for a goal by its name in the Superstructure machine's autoRequest input ("L4", ...).
    pub fn request(&mut self, goal: &str) {
        self.auto_request = goal.to_string();
    }
    pub fn set_auto_score(&mut self, scoring: bool) {
        self.auto_score = scoring;
    }
    /// Everything home and off (the auto ended or failed, or test mode started).
    pub fn stop_all(&mut self) {
        self.stop_all = true;
        self.auto_score = false;
    }

    // -------------------------------------------------------------------------------- getters
    pub fn get_goal(&self) -> Goal {
        self.goal_machine.current()
    }
    pub fn get_arm_phase(&self) -> ArmPhase {
        self.arm_machine.current()
    }
    pub fn get_rollers(&self) -> Rollers {
        self.roller_machine.current()
    }
    pub fn goal_name(&self) -> &'static str {
        self.goal_machine.state_name()
    }
    pub fn arm_phase_name(&self) -> &'static str {
        self.arm_machine.state_name()
    }
    pub fn rollers_name(&self) -> &'static str {
        self.roller_machine.state_name()
    }

    /// `back`: the L2-L4 pose over the back of the robot. (C++ defaults: `back = false`,
    /// `staged = false`.)
    pub fn setpoint_for(goal: Goal, back: bool, staged: bool) -> &'static Setpoint {
        if staged && goal == Goal::IntakeAlgaeGround {
            return &sp::ALGAE_STAGED;
        }
        if back && goal == Goal::PrepL2 {
            return &sp::L2_BACK;
        }
        if back && goal == Goal::PrepL3 {
            return &sp::L3_BACK;
        }
        if back && goal == Goal::PrepL4 {
            return &sp::L4_BACK;
        }
        match goal {
            Goal::Stow => &sp::STOW,
            Goal::StowAlgae => &sp::STOW_ALGAE,
            Goal::IntakeStation => &sp::STATION,
            Goal::IntakeGround => &sp::GROUND_CORAL,
            Goal::MarkPunch => &sp::MARK_PUNCH,
            Goal::PrepL1 => &sp::L1,
            Goal::PrepL2 => &sp::L2,
            Goal::PrepL3 => &sp::L3,
            Goal::PrepL4 => &sp::L4,
            Goal::IntakeAlgaeLow => &sp::ALGAE_LOW,
            Goal::IntakeAlgaeHigh => &sp::ALGAE_HIGH,
            Goal::IntakeAlgaeGround => &sp::ALGAE_GROUND,
            Goal::PrepProcessor => &sp::PROCESSOR,
            Goal::PrepBarge => {
                if back {
                    &sp::BARGE_BACK
                } else {
                    &sp::BARGE
                }
            }
        }
    }
    pub fn current_setpoint(&self) -> &'static Setpoint {
        Self::setpoint_for(self.get_goal(), self.back_side, self.staged_algae)
    }

    /// Where the robot is relative to the nearest reef face (bumper gap, m, and how the arm faces
    /// it). Works out the gaps the rest of the arm's move would reach into the reef from
    /// (reef_clearance): the arm only starts a long move from a free gap, and
    /// `reef_free_gap()` says how far the robot may move in or out meanwhile.
    pub fn set_reef_context(&mut self, gap: f64, facing: &rc::Facing) {
        self.reef_gap = gap;
        self.reef_facing = *facing;
        self.update_reef();
    }
    /// The arm is well into where the nearest face's algae sits: that algae has been knocked off.
    pub fn reef_algae_displaced(&self) -> bool {
        self.algae_displaced
    }
    /// The free stretch of reef gaps around the robot's for the rest of the arm's move (m).
    pub fn reef_free_gap(&self) -> rc::Interval {
        // Sweeping the algae off (set_knock_reef_algae): the robot stays where it is until the
        // end effector has come down through it.
        if self.knock_hold {
            rc::Interval {
                lo: self.reef_free.lo,
                hi: cpp::min(self.reef_free.hi, self.reef_gap + 0.01),
            }
        } else {
            self.reef_free
        }
    }
    /// Autos: the reef algae in the arm's way is to be swept off. Leaving a back-side L4, the
    /// algae then does not count as in the way, and the robot stays put while the end effector
    /// comes down the reef's face through it (out from the reef, which is what takes it off its
    /// branches), so the L3 branches under it are free for a coral.
    pub fn set_knock_reef_algae(&mut self, knock: bool) {
        self.knock_reef_algae = knock;
    }
    /// The whole robot's mass state at the measured arm pose (anti-tip).
    pub fn mass(&self) -> &MassState {
        &self.mass
    }
    /// The same with the arm at its goal pose (what the robot must be able to stop with).
    pub fn goal_mass(&self) -> MassState {
        anti_tip::compute(
            &self.current_setpoint().state(),
            &arm::held_payload(self.has_coral(), self.has_algae(), 0.0),
        )
    }
    /// The pivot's current profile acceleration (rad/s^2) and whether it is swinging.
    pub fn pivot_accel_rad(&self) -> f64 {
        self.pivot_accel * 2.0 * PI
    }
    pub fn pivot_swinging(&self) -> bool {
        !self.pivot_near
    }
    pub fn set_overlap(&mut self, overlap: Overlap) {
        self.overlap = overlap;
    }
    /// Score L2/L3 over the back (out of the end effector's far end), not the front.
    pub fn set_back_side(&mut self, back: bool) {
        self.back_side = back;
    }
    /// Ground algae: take it off a staged coral (arm_setpoints ALGAE_STAGED), not the carpet.
    pub fn set_staged_algae(&mut self, staged: bool) {
        self.staged_algae = staged;
    }
    pub fn back_side(&self) -> bool {
        self.back_side
    }
    /// The side the auto asked for (prepL2-L4 front, prepL4Back back).
    pub fn set_auto_back_side(&mut self, back: bool) {
        self.auto_back_side = back;
    }
    pub fn auto_back_side(&self) -> bool {
        self.auto_back_side
    }

    pub fn has_coral(&self) -> bool {
        self.end_effector.has_coral()
    }
    /// A coral CANrange sees a coral (one coming in, or held).
    pub fn coral_seen(&self) -> bool {
        self.end_effector.coral_seen()
    }
    pub fn has_algae(&self) -> bool {
        self.end_effector.has_algae()
    }
    /// The arm is holding the goal pose.
    pub fn at_goal(&self) -> bool {
        self.arm_machine.is(ArmPhase::Holding)
    }
    /// The pivot is at the goal angle and the elevator and wrist are nearly there.
    pub fn near_goal(&self) -> bool {
        let goal = self.current_setpoint().state();
        let now = self.measured();
        self.pivot_near
            && (now.pivot - goal.pivot).abs() < 4.0 * arm::DEG
            && (now.extension - goal.extension).abs() < 0.12
            && (now.wrist - goal.wrist).abs() < 12.0 * arm::DEG
    }
    /// Pieces scored (coral or algae released at a scoring pose) since boot.
    pub fn scored_count(&self) -> i32 {
        self.scored
    }
    /// Measured joint angles.
    pub fn measured(&self) -> ArmState {
        ArmState {
            pivot: self.pivot.position() * TWO_PI,
            extension: self.elevator.position(),
            wrist: self.wrist.position() * TWO_PI,
        }
    }
    /// How high the arm reaches right now (m); drive speed is limited as it rises.
    pub fn arm_height(&self) -> f64 {
        arm::arm_top_height(&self.measured())
    }
    /// Ready-to-score light: holding a piece at a scoring pose.
    pub fn ready_to_score(&self) -> bool {
        self.at_goal()
            && ((self.is_coral_score_pose() && self.has_coral())
                || (self.is_algae_score_pose() && self.has_algae()))
    }

    /// The goal's name in the machine ("PREP_L4", ...).
    pub fn to_string(goal: Goal) -> &'static str {
        superstructure::Machine::name(goal)
    }

    fn is_coral_score_pose(&self) -> bool {
        let g = self.get_goal();
        g == Goal::PrepL1 || g == Goal::PrepL2 || g == Goal::PrepL3 || g == Goal::PrepL4
    }
    fn is_algae_score_pose(&self) -> bool {
        let g = self.get_goal();
        g == Goal::PrepProcessor || g == Goal::PrepBarge
    }

    // ---------------------------------------------------------------------------- feedforward
    /// Volts each joint needs to hold the arm still against gravity at `s`. (C++ default:
    /// `payload = {}`.)
    pub fn pivot_feedforward(s: &ArmState, payload: &Payload) -> f64 {
        let rotor_torque = -arm::pivot_gravity_torque(s, payload)
            / (pivot::GEAR_RATIO * f64::from(pivot::MOTOR_COUNT));
        rotor_torque * pivot::VOLTS_PER_ROTOR_NM
    }
    pub fn elevator_feedforward(s: &ArmState, payload: &Payload) -> f64 {
        let rotor_torque = -arm::elevator_gravity_force(s, payload) * elevator::PULLEY_RADIUS_M
            / (elevator::GEAR_RATIO * f64::from(elevator::MOTOR_COUNT));
        rotor_torque * elevator::VOLTS_PER_ROTOR_NM
    }
    pub fn wrist_feedforward(s: &ArmState, payload: &Payload) -> f64 {
        -arm::wrist_gravity_torque(s, payload) / wrist::GEAR_RATIO * wrist::VOLTS_PER_ROTOR_NM
    }

    /// Wrist angle (rad) to hold while the pivot swings from `now` to `goal` with the elevator
    /// at `extension`: the goal angle if the end effector (and a held algae) stays clear of the
    /// carpet and bumpers turning there and swinging with it, else in line with the elevator
    /// (the CAD stow angle), turning once the pivot has arrived.
    pub fn swing_wrist_angle(
        now: &ArmState,
        goal: &ArmState,
        extension: f64,
        holding_algae: bool,
        pivot_stop: f64,
    ) -> f64 {
        let clear = |pivot: f64, wrist: f64| {
            arm::end_effector_clearance(
                &ArmState {
                    pivot,
                    extension,
                    wrist,
                },
                holding_algae,
            ) >= sp::SWING_CLEARANCE_M
        };
        const SAMPLES: i32 = 12;
        for i in 0..=SAMPLES {
            let t = f64::from(i) / f64::from(SAMPLES);
            // Turning to the goal angle where the pivot is now (or as far as it still goes the
            // other way before it turns round, if it is swinging away from the goal), then
            // swinging with it.
            if !clear(now.pivot, now.wrist + (goal.wrist - now.wrist) * t)
                || !clear(pivot_stop, now.wrist + (goal.wrist - now.wrist) * t)
                || !clear(now.pivot + (pivot_stop - now.pivot) * t, goal.wrist)
                || !clear(now.pivot + (goal.pivot - now.pivot) * t, goal.wrist)
            {
                return sp::WRIST_TRAVEL_DEG * arm::DEG;
            }
        }
        goal.wrist
    }

    /// Whether the pivot counts as at its goal's angle (the arm moves its elevator and wrist
    /// there, without the swing sequence): within `within_deg`, and once near, until beyond it by
    /// the near/far hysteresis.
    pub fn pivot_near(was_near: bool, pivot_error_deg: f64, within_deg: f64) -> bool {
        // Hysteresis: near inside 6 deg, far again only beyond 10 deg.
        if pivot_error_deg <= within_deg {
            return true;
        }
        was_near && pivot_error_deg <= within_deg + (sp::PIVOT_FAR_DEG - sp::PIVOT_NEAR_DEG)
    }

    /// pivot_near for the goal set now (`pivot_near` the field is the arm machine's, from its
    /// last update).
    fn pivot_near_goal(&self) -> bool {
        let pivot_error =
            (self.pivot.position() - to_rotations(self.current_setpoint().state().pivot)).abs()
                * 360.0;
        Self::pivot_near(self.pivot_near, pivot_error, self.overlap.extend_within_deg)
    }

    /// The rest of the arm's move from where it is now, sampled (see [`ArmPath`]).
    pub fn remaining_arm_path(&self) -> ArmPath {
        // The sequence apply_arm runs (elevator in, swing, elevator and wrist out), sampled from
        // where the arm is now.
        let goal = self.current_setpoint().state();
        let now = self.measured();
        let mut out = ArmPath::default();
        let lerp = |a: f64, b: f64, t: f64| a + (b - a) * t;
        const SAMPLES: i32 = 10;
        // (For the goal set now: the arm machine updates pivot_near for it only after this
        // check.)
        if self.pivot_near_goal() {
            for i in 0..=SAMPLES {
                let t = f64::from(i) / f64::from(SAMPLES);
                out.poses.push(ArmState {
                    pivot: lerp(now.pivot, goal.pivot, t),
                    extension: lerp(now.extension, goal.extension, t),
                    wrist: lerp(now.wrist, goal.wrist, t),
                });
            }
            return out;
        }
        let swing_extension = cpp::min(
            now.extension,
            cpp::max(self.overlap.swing_start_extension, goal.extension),
        );
        let safe_extension = cpp::min(goal.extension, sp::SAFE_EXTENSION_M - 0.04);
        // The angle apply_arm turns the wrist to for the swing (from the same extension it uses).
        let swing_wrist = Self::swing_wrist_angle(
            &now,
            &goal,
            cpp::max(now.extension, safe_extension),
            self.has_algae(),
            self.pivot_stop(&now, &goal),
        );
        // Over the back at the reef the wrist stays as it is until the pivot has swung out from
        // over the branches (hold_wrist_over_reef), then turns.
        let hold = self.hold_wrist_over_reef(&now, &goal);
        let exit_pivot = sp::BACK_EXIT_PIVOT_DEG * arm::DEG;
        // The wrist turns to its swing angle from the start (apply_arm, RETRACTING and SWINGING),
        // at its own speed (and arm_reach may hold it part-way), so until the swing is over it
        // may be at any angle of that turn (reef_clearance::add_wrist_turn).
        let turning = |turns: &mut Vec<WristTurn>, pivot: f64, extension: f64| {
            if !hold {
                turns.push(WristTurn {
                    at: ArmState {
                        pivot,
                        extension,
                        wrist: now.wrist,
                    },
                    to_wrist: swing_wrist,
                });
            }
        };
        // The retract (RETRACTING, the pivot holding): the elevator heads for the safe extension,
        // so it is anywhere between there, the swing extension and where it is now.
        let retract_lo = cpp::min(swing_extension, safe_extension);
        let retract_hi = cpp::max(now.extension, safe_extension);
        for i in 0..=SAMPLES {
            let e = lerp(retract_hi, retract_lo, f64::from(i) / f64::from(SAMPLES));
            out.poses.push(ArmState {
                pivot: now.pivot,
                extension: e,
                wrist: now.wrist,
            });
            if !hold {
                out.poses.push(ArmState {
                    pivot: now.pivot,
                    extension: e,
                    wrist: swing_wrist,
                });
                turning(&mut out.turns, now.pivot, e);
            }
        }
        out.retract_poses = out.poses.len();
        out.retract_turns = out.turns.len();
        // The swing (apply_arm, SWINGING): the elevator heads for the safe extension. Coming in,
        // that takes it well under a fifth of the swing (counted at the start extension that
        // long); going out (from further in), it may be anywhere on its way.
        for i in 0..=2 * SAMPLES {
            let t = f64::from(i) / f64::from(2 * SAMPLES);
            let pivot = lerp(now.pivot, goal.pivot, t);
            let inn = if t <= 0.2 {
                swing_extension
            } else {
                cpp::min(swing_extension, safe_extension)
            };
            for e in [inn, cpp::max(inn, safe_extension)] {
                if !hold || pivot <= exit_pivot {
                    out.poses.push(ArmState {
                        pivot,
                        extension: e,
                        wrist: swing_wrist,
                    });
                    turning(&mut out.turns, pivot, e);
                }
                if hold && pivot >= exit_pivot - 3.0 * arm::DEG {
                    out.poses.push(ArmState {
                        pivot,
                        extension: e,
                        wrist: now.wrist,
                    });
                }
                if safe_extension <= inn {
                    break; // (one extension only)
                }
            }
        }
        if hold {
            // the turn, at the exit angle
            for i in 0..=SAMPLES {
                out.poses.push(ArmState {
                    pivot: exit_pivot,
                    extension: cpp::min(swing_extension, safe_extension),
                    wrist: lerp(now.wrist, swing_wrist, f64::from(i) / f64::from(SAMPLES)),
                });
            }
        }
        let out_from = cpp::min(swing_extension, safe_extension);
        for i in 0..=SAMPLES {
            // out to the goal
            let t = f64::from(i) / f64::from(SAMPLES);
            out.poses.push(ArmState {
                pivot: goal.pivot,
                extension: lerp(out_from, goal.extension, t),
                wrist: lerp(swing_wrist, goal.wrist, t),
            });
            out.poses.push(ArmState {
                pivot: goal.pivot,
                extension: lerp(out_from, goal.extension, t),
                wrist: goal.wrist,
            });
        }
        out
    }

    fn hold_wrist_over_reef(&self, now: &ArmState, goal: &ArmState) -> bool {
        let exit_pivot = sp::BACK_EXIT_PIVOT_DEG * arm::DEG;
        self.reef_gap < 1.0
            && self.reef_facing.toward_reef < -0.8
            && now.pivot > exit_pivot
            && goal.pivot < exit_pivot
    }

    fn update_reef(&mut self) {
        let gap = self.reef_gap;
        let facing = self.reef_facing;
        self.reef_tilt = false;
        self.retract_clear = false;
        // Sweeping this face's algae off on the way down from a back-side L4: until the elevator
        // is in past it (or the algae is known gone), the robot holds (reef_free_gap).
        {
            let at = self.measured();
            self.knock_hold = self.knock_reef_algae
                && facing.algae_height > 0.0
                && facing.toward_reef < -0.8
                && gap < 0.5
                && at.pivot > sp::BACK_EXIT_PIVOT_DEG * arm::DEG
                && at.extension > sp::KNOCK_DONE_EXTENSION_M
                && self.current_setpoint().state().pivot < sp::BACK_EXIT_PIVOT_DEG * arm::DEG;
        }
        if gap > 1.6 {
            // nothing of the arm reaches that far
            self.reef_clear = true;
            self.reef_cleared_for = self.current_setpoint().name;
            self.reef_free = rc::Interval { lo: -1e9, hi: 1e9 };
            return;
        }
        // The arm well into where this face's algae sits: the algae is not there any more
        // (RobotContainer remembers it per face and stops counting it).
        self.algae_displaced = false;
        if facing.algae_height > 0.0 {
            let mut none = facing;
            none.algae_height = -1.0;
            let mut with = rc::Blocked::new();
            let mut without = rc::Blocked::new();
            rc::add_pose(
                &self.measured(),
                &facing,
                &mut with,
                -Self::ALGAE_DISPLACED_DEPTH_M,
            );
            rc::add_pose(
                &self.measured(),
                &none,
                &mut without,
                -Self::ALGAE_DISPLACED_DEPTH_M,
            );
            self.algae_displaced = rc::is_blocked(&with, gap) && !rc::is_blocked(&without, gap);
        }
        // A goal that is itself into the face's algae (knocking it off on purpose, or taking it):
        // the algae doesn't count.
        let mut f = facing;
        f.holding_coral = self.has_coral();
        if self.knock_reef_algae {
            f.algae_height = -1.0; // to be swept off (set_knock_reef_algae)
        }
        if f.algae_height > 0.0 {
            let setpoint = self.current_setpoint();
            let mut at_goal = rc::Blocked::new();
            rc::add_pose(&setpoint.state(), &f, &mut at_goal, rc::POSE_MARGIN_M);
            if rc::is_blocked(&at_goal, setpoint.standoff_m + 0.02) {
                f.algae_height = -1.0;
            }
        }
        // The gaps the rest of the move blocks: the retract's first, then the whole move's.
        let arm_path = self.remaining_arm_path();
        let goal = self.current_setpoint().state();
        // At (or within a hair of) the goal pose itself: reef_clearance POSE_MARGIN_M. A held
        // coral doesn't count against the L4 post there: driving in at the goal is the coral
        // going onto it.
        let at_goal = |a: &ArmState| {
            (a.pivot - goal.pivot).abs() < 2.0 * arm::DEG
                && (a.extension - goal.extension).abs() < 0.02
                && (a.wrist - goal.wrist).abs() < 3.0 * arm::DEG
        };
        let mut scoring = f;
        scoring.holding_coral = false;
        let mut retract = rc::Blocked::new();
        let add_poses = |from: usize, to: usize, out: &mut rc::Blocked| {
            for a in &arm_path.poses[from..to] {
                if at_goal(a) {
                    rc::add_pose(a, &scoring, out, rc::POSE_MARGIN_M);
                } else {
                    rc::add_pose(a, &f, out, rc::MARGIN_M);
                }
            }
        };
        let add_turns = |from: usize, to: usize, out: &mut rc::Blocked| {
            for t in &arm_path.turns[from..to] {
                rc::add_wrist_turn(&t.at, t.to_wrist, &f, out, rc::MARGIN_M);
            }
        };
        add_poses(0, arm_path.retract_poses, &mut retract);
        add_turns(0, arm_path.retract_turns, &mut retract);
        let mut blocked = retract.clone();
        add_poses(arm_path.retract_poses, arm_path.poses.len(), &mut blocked);
        add_turns(arm_path.retract_turns, arm_path.turns.len(), &mut blocked);
        // A move is cleared once, as it starts (from a clear gap for all of it). From then on it
        // isn't stopped part-way (the pivot would brake mid-swing, and a pose held at the goal
        // still counts): the drive keeps the robot out of its blocked gaps, and only the arm's
        // pose now actually touching something stops it (beyond what the pose estimate's noise
        // could explain).
        let goal_name = self.current_setpoint().name;
        let committed =
            self.reef_cleared_for == goal_name && !self.arm_machine.is(ArmPhase::Retracting);
        if committed {
            let mut now = rc::Blocked::new();
            let measured = self.measured();
            rc::add_pose(
                &measured,
                if at_goal(&measured) { &scoring } else { &f },
                &mut now,
                0.0,
            );
            self.reef_clear = !rc::is_blocked(&now, gap + rc::POSE_NOISE_M);
        } else {
            self.reef_clear = !rc::is_blocked(&blocked, gap);
        }
        self.reef_cleared_for = if self.reef_clear { goal_name } else { "" };
        if self.reef_clear {
            self.reef_free = rc::free_around(&blocked, gap);
            return;
        }
        // Over the back with the elevator out (back L4): tilting the pivot forward first takes
        // the end effector out from over the reef where the robot stands, so it doesn't have to
        // back away before the elevator comes in. Allowed if that tilt itself touches nothing.
        if self.arm_machine.is(ArmPhase::Retracting) || !self.pivot_near_goal() {
            let at = self.measured();
            let tilt = sp::BACK_EXIT_PIVOT_DEG * arm::DEG;
            if facing.toward_reef < -0.8
                && at.pivot > tilt
                && goal.pivot < tilt
                && at.extension > self.overlap.swing_start_extension
            {
                let mut tilting = rc::Blocked::new();
                // (From a little way in: where the arm already is, it is; tilting only takes it
                // away.)
                for i in 1..=10 {
                    rc::add_pose(
                        &ArmState {
                            pivot: at.pivot + (tilt - at.pivot) * f64::from(i) / 10.0,
                            extension: at.extension,
                            wrist: at.wrist,
                        },
                        &f,
                        &mut tilting,
                        rc::POSE_MARGIN_M,
                    );
                }
                self.reef_tilt = !rc::is_blocked(&tilting, gap);
                // While it tilts, the elevator comes in as far as stays clear at the pivot's angle
                // now (less mass up high, so the tilt itself speeds up); all the way once the
                // angle allows.
                self.reef_tilt_extension = at.extension;
                if self.reef_tilt {
                    const STEPS: i32 = 16;
                    let inn = cpp::max(self.overlap.swing_start_extension, 0.0);
                    for i in 1..=STEPS {
                        let e =
                            at.extension + (inn - at.extension) * f64::from(i) / f64::from(STEPS);
                        let mut b = rc::Blocked::new();
                        rc::add_pose(
                            &ArmState {
                                pivot: at.pivot,
                                extension: e,
                                wrist: at.wrist,
                            },
                            &f,
                            &mut b,
                            if at.extension - e < 0.03 {
                                rc::POSE_MARGIN_M
                            } else {
                                rc::MARGIN_M
                            },
                        );
                        if rc::is_blocked(&b, gap) {
                            break;
                        }
                        self.reef_tilt_extension = e;
                    }
                }
            }
        }
        // The swing waits (RETRACTING) until the robot moves to a gap the whole move is clear
        // from. The retract itself (the elevator in, the wrist turning, the pivot holding) goes on
        // as soon as it is clear on its own: the swing is then checked from where the arm really
        // is by the time it starts (the wrist's turn done, or as far as it got). Until then the
        // elevator and wrist hold where they are.
        self.retract_clear = self.arm_machine.is(ArmPhase::Retracting)
            && arm_path.retract_poses > 0
            && !self.reef_tilt
            && !self.knock_hold
            && !rc::is_blocked(&retract, gap);
        // Only the pose the arm holds (and the retract it is on) limits the drive. Already into
        // something: out only.
        let mut now = rc::Blocked::new();
        let measured = self.measured();
        rc::add_pose(
            &measured,
            if at_goal(&measured) { &scoring } else { &f },
            &mut now,
            rc::POSE_MARGIN_M,
        );
        if self.retract_clear {
            now.extend_from_slice(&retract);
        }
        self.reef_free = if rc::is_blocked(&now, gap) {
            rc::Interval { lo: gap, hi: 1e9 }
        } else {
            rc::free_around(&now, gap)
        };
    }

    /// Where the pivot stops if it is swinging away from `goal` (rad).
    pub fn pivot_stop(&self, now: &ArmState, goal: &ArmState) -> f64 {
        // Swinging away from the goal (the goal changed mid-swing): where the pivot stops before
        // it turns round, at its profile's acceleration.
        let v = self.pivot.velocity() * 2.0 * PI;
        let a = cpp::max(self.pivot_accel, pivot::MIN_ACCEL_ROT_PER_S2) * 2.0 * PI;
        if v * (goal.pivot - now.pivot) >= 0.0 {
            return now.pivot;
        }
        now.pivot + v * v.abs() / (2.0 * a)
    }

    // ------------------------------------------------------------------------------- machines
    fn update_goal_machine(&mut self, enabled: bool) {
        let has_coral = self.has_coral();
        let has_algae = self.has_algae();
        let op = self.operator;
        let input = self.goal_machine.inputs_mut();
        input.enabled = enabled;
        input.stop_all = self.stop_all;
        input.station_pressed = op.station_pressed;
        input.station_released = op.station_released;
        input.ground_pressed = op.ground_pressed;
        input.ground_released = op.ground_released;
        input.l1_pressed = op.l1_pressed;
        input.l2_pressed = op.l2_pressed;
        input.l3_pressed = op.l3_pressed;
        input.l4_pressed = op.l4_pressed;
        input.algae_high_pressed = op.algae_high_pressed;
        input.algae_low_pressed = op.algae_low_pressed;
        input.algae_ground_pressed = op.algae_ground_pressed;
        input.processor_pressed = op.processor_pressed;
        input.barge_pressed = op.barge_pressed;
        input.stow_pressed = op.stow_pressed;
        input.auto_request.clone_from(&self.auto_request);
        input.has_coral = has_coral;
        input.has_algae = has_algae;
        input.piece_released = self.piece_released;
        self.goal_machine.settle_clocked();
    }

    fn update_arm_machine(&mut self, enabled: bool) {
        let goal = self.current_setpoint();
        let target = goal.state();
        self.pivot_near = self.pivot_near_goal();
        let at_goal = self.at_goal_debouncer.calculate(
            self.pivot_near
                && self.pivot.at_position_of(to_rotations(target.pivot))
                && self.elevator.at_position_of(target.extension)
                && self.wrist.at_position_of(to_rotations(target.wrist)),
            timer::get_fpga_timestamp(),
        );
        let before = self.arm_machine.current();
        let extension_safe = self.elevator.position() <= self.overlap.swing_start_extension;
        let input = self.arm_machine.inputs_mut();
        input.enabled = enabled;
        input.pivot_near = self.pivot_near;
        input.extension_safe = extension_safe;
        input.reef_clear = self.reef_clear;
        input.at_goal = at_goal;
        self.arm_machine.settle_clocked();
        if self.arm_machine.is(ArmPhase::Retracting) && before != ArmPhase::Retracting {
            self.retract_hold_pivot = self.pivot.position();
        }
    }

    fn update_roller_machine(&mut self, enabled: bool) {
        let g = self.get_goal();
        let before = self.roller_machine.current();
        let has_coral = self.has_coral();
        let has_algae = self.has_algae();
        let coral_score_pose = self.is_coral_score_pose();
        let algae_score_pose = self.is_algae_score_pose();
        let arm_at_goal = self.at_goal();
        let input = self.roller_machine.inputs_mut();
        input.enabled = enabled;
        input.score_held = self.operator.score_held;
        input.eject_held = self.operator.eject_held;
        input.auto_score = self.auto_score;
        input.has_coral = has_coral;
        input.has_algae = has_algae;
        input.want_coral = g == Goal::IntakeStation || g == Goal::IntakeGround;
        input.want_algae =
            g == Goal::IntakeAlgaeLow || g == Goal::IntakeAlgaeHigh || g == Goal::IntakeAlgaeGround;
        input.coral_score_pose = coral_score_pose;
        input.algae_score_pose = algae_score_pose;
        input.arm_at_goal = arm_at_goal;
        self.roller_machine.settle_clocked();
        // A piece left the end effector at a scoring pose: the goal machine sends the arm home
        // next loop.
        let coral_out = before == Rollers::ScoringCoral
            && self.roller_machine.is(Rollers::Idle)
            && !self.has_coral();
        let algae_out = before == Rollers::ScoringAlgae
            && self.roller_machine.is(Rollers::Idle)
            && !self.has_algae();
        self.piece_released = coral_out || algae_out;
        if self.piece_released {
            self.scored += 1;
        }
    }

    // -------------------------------------------------------------------------------- outputs
    /// Where the elevator and wrist stopped when the arm had to hold at the reef (kept until it
    /// moves). (C++ ApplyArm's `holdReefPose` lambda.)
    fn hold_reef_pose(&mut self, at: &ArmState) {
        if !self.reef_hold_valid {
            self.reef_hold_extension = at.extension;
            self.reef_hold_wrist = at.wrist;
            self.reef_hold_valid = true;
        }
    }

    /// The elevator and wrist toward (extension, wrist_target), held inside the extension limit
    /// (arm_reach) with the pivot on its way to pivot_target. (C++ ApplyArm's `command` lambda.)
    fn command(&mut self, c: &Command, pivot_target: f64, extension: f64, wrist_target: f64) {
        let plan = arm_reach::next(&arm_reach::Request {
            now: c.now,
            pivot_velocity: self.pivot.velocity() * TWO_PI,
            pivot_target,
            extension,
            wrist_target,
            goal_wrist: c.goal_wrist,
            rear_barge: c.rear_barge,
            holding_algae: self.has_algae(),
        });
        self.elevator
            .set_position(plan.extension, c.elevator_ff, 0.0, 0.0);
        if c.rear_barge {
            // The loaded wrist turns nearly a quarter rotation as the chassis backs toward the
            // net.
            self.wrist
                .set_position(to_rotations(plan.wrist), c.wrist_ff, 1.05, 4.5);
        } else {
            self.wrist
                .set_position(to_rotations(plan.wrist), c.wrist_ff, 0.0, 0.0);
        }
    }

    fn apply_arm(&mut self) {
        if self.arm_machine.is(ArmPhase::Idle) {
            self.pivot.off();
            self.elevator.off();
            self.wrist.off();
            return;
        }
        let goal = self.current_setpoint().state();
        let now = self.measured();
        // Gravity feedforward at the measured pose (the CAD mass model, arm_kinematics).
        // The held piece adds to the loads (coral 1.5 lb, algae 1.4 lb at their spots in the end
        // effector).
        let payload = arm::held_payload(self.has_coral(), self.has_algae(), 0.0);
        let pivot_ff = Self::pivot_feedforward(&now, &payload);
        // Anti-tip: the pivot's acceleration for this pose (its reaction on the frame may use at
        // most half the room the robot's balance has left), within the configured profile.
        self.mass = anti_tip::compute(&now, &payload);
        self.pivot_accel = cpp::clamp(
            anti_tip::max_pivot_accel(&self.mass) / (2.0 * PI),
            pivot::MIN_ACCEL_ROT_PER_S2,
            pivot::ACCEL_ROT_PER_S2,
        );
        let rear_barge = self.get_goal() == Goal::PrepBarge && self.back_side;
        if self.get_goal() == Goal::PrepBarge {
            // Keep the pivot's reaction down while the drivetrain and wrist are also moving.
            const BARGE_PIVOT_ACCEL_ROT_PER_S2: f64 = 1.55;
            self.pivot_accel = cpp::min(self.pivot_accel, BARGE_PIVOT_ACCEL_ROT_PER_S2);
        }
        let elevator_ff = Self::elevator_feedforward(&now, &payload);
        let wrist_ff = Self::wrist_feedforward(&now, &payload);
        let safe_extension = cpp::min(goal.extension, sp::SAFE_EXTENSION_M - 0.04);
        // RETRACTING: the elevator and wrist move once the whole move, or the retract on its own,
        // is clear at the reef (update_reef).
        let retract_moves = self.reef_clear || self.retract_clear;
        if (retract_moves && !self.knock_hold) || !self.arm_machine.is(ArmPhase::Retracting) {
            self.reef_hold_valid = false;
        }
        let swing_wrist = Self::swing_wrist_angle(
            &now,
            &goal,
            cpp::max(now.extension, safe_extension),
            self.has_algae(),
            self.pivot_stop(&now, &goal),
        );
        // Leaving the reef over the back: the wrist stays where it was until the pivot is out
        // from over the branches.
        let hold_wrist = self.hold_wrist_over_reef(&now, &goal);
        if hold_wrist && !self.wrist_held {
            self.wrist_held_at = now.wrist;
        }
        self.wrist_held = hold_wrist;
        let travel_wrist = if hold_wrist {
            self.wrist_held_at
        } else {
            swing_wrist
        };
        let c = Command {
            now,
            goal_wrist: goal.wrist,
            rear_barge,
            elevator_ff,
            wrist_ff,
        };
        match self.arm_machine.current() {
            ArmPhase::Retracting => {
                // The pivot holds, or (back L4 at the reef) tilts forward out from over it.
                if self.reef_tilt && !self.knock_hold {
                    self.retract_hold_pivot = to_rotations(sp::BACK_EXIT_PIVOT_DEG * arm::DEG);
                }
                if self.knock_hold {
                    // Sweeping the reef algae off (set_knock_reef_algae): pivot and wrist as they
                    // scored, the elevator straight in, the end effector coming down the reef's
                    // face through the algae. Tilted a little off the scoring angle: straight
                    // down, the end effector grazes the branch it just scored on.
                    self.hold_reef_pose(&now);
                    let knock_pivot = self.retract_hold_pivot - sp::KNOCK_TILT_DEG / 360.0;
                    self.pivot.set_position(
                        knock_pivot,
                        pivot_ff,
                        pivot::CRUISE_ROT_PER_S,
                        self.pivot_accel,
                    );
                    let hold_wrist = self.reef_hold_wrist;
                    self.command(&c, knock_pivot * TWO_PI, safe_extension, hold_wrist);
                    return;
                }
                self.pivot.set_position(
                    self.retract_hold_pivot,
                    pivot_ff,
                    pivot::CRUISE_ROT_PER_S,
                    self.pivot_accel,
                );
                if retract_moves {
                    let hold_pivot = self.retract_hold_pivot * TWO_PI;
                    self.command(&c, hold_pivot, safe_extension, travel_wrist);
                } else {
                    // Still at the reef: the elevator and wrist hold too (coming in, the end
                    // effector would slide down the elevator through a high algae under L4).
                    self.hold_reef_pose(&now);
                    let hold_pivot = self.retract_hold_pivot * TWO_PI;
                    let extension = if self.reef_tilt {
                        cpp::min(self.reef_hold_extension, self.reef_tilt_extension)
                    } else {
                        self.reef_hold_extension
                    };
                    let hold_wrist = self.reef_hold_wrist;
                    self.command(&c, hold_pivot, extension, hold_wrist);
                }
            }
            ArmPhase::Swinging => {
                self.pivot.set_position(
                    to_rotations(goal.pivot),
                    pivot_ff,
                    pivot::CRUISE_ROT_PER_S,
                    self.pivot_accel,
                );
                self.command(&c, goal.pivot, safe_extension, travel_wrist);
            }
            ArmPhase::Extending | ArmPhase::Holding | ArmPhase::Idle => {
                self.pivot.set_position(
                    to_rotations(goal.pivot),
                    pivot_ff,
                    pivot::CRUISE_ROT_PER_S,
                    self.pivot_accel,
                );
                self.command(&c, goal.pivot, goal.extension, goal.wrist);
            }
        }
    }

    fn apply_rollers(&mut self) {
        if !driver_station::is_enabled() {
            self.end_effector.off();
            return;
        }
        let g = self.get_goal();
        let mut coral = if self.has_coral() {
            ee::CORAL_HOLD_VOLTS
        } else {
            0.0
        };
        let mut algae = if self.has_algae() {
            ee::ALGAE_HOLD_VOLTS
        } else {
            0.0
        };
        // Scoring and ejecting push a coral out past the CANranges, which otherwise stop the
        // wheels.
        let mut coral_ignore_limits = false;
        match self.roller_machine.current() {
            Rollers::IntakingCoral => {
                coral = if g == Goal::IntakeGround {
                    ee::CORAL_GROUND_INTAKE_VOLTS
                } else {
                    ee::CORAL_STATION_INTAKE_VOLTS
                };
                // A CANrange has the coral coming in: the rest of the way at index speed, so the
                // CANrange at the other end stops it (the Talon's limit) right in the middle.
                // Seen by one end only, toward the other (a coral the end effector came down onto
                // may lie past the middle).
                if self.end_effector.coral_seen() {
                    let side = self.end_effector.coral_side();
                    coral = if side != 0 {
                        f64::from(side) * ee::CORAL_INDEX_VOLTS
                    } else {
                        ee::CORAL_INDEX_VOLTS.copysign(coral)
                    };
                }
            }
            Rollers::IntakingAlgae => {
                algae = ee::ALGAE_INTAKE_VOLTS;
            }
            Rollers::ScoringCoral => {
                coral = if g == Goal::PrepL1 {
                    ee::CORAL_L1_SCORE_VOLTS
                } else {
                    ee::CORAL_SCORE_VOLTS
                };
                // Back-side levels: out of the far end (the wheels turning the pulling-in way).
                if self.current_setpoint().far_end {
                    coral = -coral;
                }
                coral_ignore_limits = true;
            }
            Rollers::ScoringAlgae => {
                algae = if g == Goal::PrepBarge {
                    ee::ALGAE_BARGE_VOLTS
                } else {
                    ee::ALGAE_PROCESSOR_VOLTS
                };
            }
            Rollers::Ejecting => {
                coral = ee::EJECT_VOLTS;
                algae = ee::EJECT_VOLTS;
                coral_ignore_limits = true;
            }
            Rollers::Idle => {}
        }
        self.end_effector
            .set_voltages(coral, algae, coral_ignore_limits);
    }

    /// Ticks the state machines and drives the mechanisms. Call once per loop, after the inputs.
    pub fn periodic(&mut self) {
        let enabled = driver_station::is_enabled();
        if !enabled {
            self.operator = OperatorInputs::default();
            self.auto_score = false;
        }
        // Goal first (driver and auto requests are events: used by the first step only), then the
        // arm sequence toward that goal, then the rollers.
        self.update_goal_machine(enabled);
        self.update_reef(); // for the goal just set
        self.update_arm_machine(enabled);
        self.update_roller_machine(enabled);
        self.apply_arm();
        self.apply_rollers();

        // Slow phases are reported, never acted on.
        let arm_slow = !self.arm_machine.is(ArmPhase::Holding)
            && !self.arm_machine.is(ArmPhase::Idle)
            && self.arm_machine.state_time() > Self::ARM_SLOW_WARN_SECONDS;
        let score_slow = (self.roller_machine.is(Rollers::ScoringCoral)
            || self.roller_machine.is(Rollers::ScoringAlgae))
            && self.roller_machine.state_time() > Self::SCORE_SLOW_WARN_SECONDS;
        self.arm_slow_alert.set(arm_slow);
        self.score_slow_alert.set(score_slow);
        self.fault_log.set(if arm_slow {
            "Arm has not reached its goal"
        } else if score_slow {
            "Piece has not left the end effector"
        } else {
            ""
        });
        // One-loop requests are used up.
        self.auto_request.clear();
        self.stop_all = false;
        self.publish();
        LoggedTracer::record("Superstructure");
    }

    fn publish(&mut self) {
        let goal = self.current_setpoint();
        let now = self.measured();
        self.goal_log.set(self.goal_machine.state_name());
        self.arm_phase_log.set(self.arm_machine.state_name());
        self.rollers_log.set(self.roller_machine.state_name());
        self.goal_pivot_log.set(goal.pivot_deg);
        self.goal_extension_log.set(goal.extension_m);
        self.goal_wrist_log.set(goal.wrist_deg);
        self.pivot_log.set(now.pivot / arm::DEG);
        self.extension_log.set(now.extension);
        self.wrist_log.set(now.wrist / arm::DEG);
        self.arm_height_log.set(arm::arm_top_height(&now));
        let at_goal = self.at_goal();
        self.at_goal_log.set(at_goal);
        let ready = self.ready_to_score();
        self.ready_log.set(ready);
        self.scored_log.set(f64::from(self.scored));
        self.components_log.set(vec![
            component_pose(&now, Component::FixedStage),
            component_pose(&now, Component::Stage1),
            component_pose(&now, Component::Carriage),
            component_pose(&now, Component::EndEffector),
        ]);
    }
}
