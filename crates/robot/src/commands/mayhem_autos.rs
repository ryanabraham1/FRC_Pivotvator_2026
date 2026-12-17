//! `commands/MayhemAutos.h` + `MayhemAutos.cpp`: Mayhem routines from robot.mayhem.json:
//! execution and the disabled field preview.
//!
//! Rust shape: the C++ routine holds `Drivetrain&` and `Superstructure&`. Here the routine is
//! generic over the robot's context `C` ([`AutoContext`]), which the runner hands every bound
//! action, signal and stop-deceleration function (mayhem `AutoRunner<'static, C>`); the routine's
//! own state (C++ members the callbacks touch) lives in an `Rc<RefCell<Shared>>` they share.
//!
//! StagedCoralAhead reads the runner's active step. The callbacks cannot reach the runner, so the
//! routine records the active step before each tick and again after it: inside a tick every
//! callback that asks (during ticks, held path events, guards, the lookahead, the stop
//! deceleration) runs while the step the tick started in is active, as in C++, and
//! LimitForStagedCoral (after the tick) sees the step the tick ended in.

use crate::alliance;
use crate::commands::auto_chooser::AutoRoutine;
use crate::commands::mayhem_observer::MayhemObserver;
use crate::cpp;
use crate::field_constants;
use crate::platform::logging::Output;
use crate::platform::timer;
use crate::platform::{Alert, AlertType};
use crate::subsystems::superstructure::{Goal, Superstructure};
use crate::subsystems::swerve::drive_api::DriveApi;
use mayhem::{
    instant, Action, ActionStatus, AllianceRoutine, AutoRunner, FieldTransform, NodeKind, Pose,
    RobotHooks, RoutineInfo, RoutineView, RunStatus, RunnerOptions, SignalValue, StopQuery,
    Velocity,
};
use std::cell::RefCell;
use std::rc::Rc;
use wpimath::{ChassisSpeeds, Pose2d, Rotation2d, Translation2d};

/// What the autos reach on the robot (C++ `Drivetrain&` and `Superstructure&`). RobotContainer
/// (or the test harness) implements it; `RobotHooks` can be empty (every ID is bound here).
pub trait AutoContext: RobotHooks {
    fn superstructure(&self) -> &Superstructure;
    fn superstructure_mut(&mut self) -> &mut Superstructure;
    fn drive(&self) -> &dyn DriveApi;
    fn drive_mut(&mut self) -> &mut dyn DriveApi;
}

pub fn to_wpi(p: Pose) -> Pose2d {
    Pose2d::new(
        Translation2d::new(p.x, p.y),
        Rotation2d::from_radians(p.heading),
    )
}
pub fn transform(red: bool) -> FieldTransform {
    // REEFSCAPE is rotationally symmetric: red is the blue routine rotated 180 degrees.
    if red {
        FieldTransform::Flip
    } else {
        FieldTransform::None
    }
}
/// A blue-origin project pose on the current alliance's side.
pub fn resolve(p: Pose, red: bool) -> Pose {
    mayhem::transform_pose(
        p,
        transform(red),
        field_constants::FIELD_LENGTH,
        field_constants::FIELD_WIDTH,
    )
}
pub fn find(name: &str) -> Option<&'static RoutineInfo<'static>> {
    mayhem::find_routine(&mayhem_project::ROUTINES, name)
}
pub fn preview(def: &RoutineInfo<'_>, red: bool) -> Vec<Pose2d> {
    let mut path = Vec::new();
    for p in mayhem::preview_path(
        def,
        transform(red),
        field_constants::FIELD_LENGTH,
        field_constants::FIELD_WIDTH,
    ) {
        path.push(to_wpi(p));
    }
    path
}

/// Staged coral pickup (distances from the coral's spot to the robot's centre, m; sim-tuned over
/// perturbed runs on both alliances, AbbaTest.FourCoralUnderPerturbations):
///  - until the strike pose is ready, the robot stays back of where it strikes (+ PUNCH_CLEAR_M);
///  - it comes to the strike at no more than PUNCH_SPEED, braking for that at PUNCH_BRAKE;
///  - the end effector starts down with the coral the strike distance ahead (STRIKE_LATE_M or
///    STRIKE_CLOSE_M), plus STRIKE_LEAD_S of the robot's closing speed (the swing takes that long
///    to reach the coral's top): the coral then meets the end effector's far corner at 20 to 30
///    cm up, part-way through the swing, which tips it away (too late and the end effector comes
///    down on it; too early and the end effector, already down, only shoves it along). The timing
///    has about 4 cm either way.
///  - a lying staged coral is in the wheels before the robot is PICKUP_MISSED_M from its spot (it
///    is pushed up to 0.4 m along first); that close with nothing in, there is none.
const PICKUP_MISSED_M: f64 = 0.20;
const OWN_SPOT_M: f64 = 0.5;
const PUNCH_CLEAR_M: f64 = 0.05;
const PUNCH_SPEED: f64 = 1.4;
const PUNCH_BRAKE: f64 = 2.5;
const STRIKE_LATE_M: f64 = 0.84;
const STRIKE_CLOSE_M: f64 = 0.79;
const STRIKE_LEAD_S: f64 = 0.13;
const CORAL_BRAKE: f64 = 3.0;

/// The C++ SuiteRoutine members its callbacks read and write.
struct Shared {
    scored_at_start: i32,
    intake_wait_start: f64,
    miss_since: f64,
    pending_goal: Option<&'static str>,
    pending_target: Goal,
    pending_back: bool,
    coral_keep_out: f64,
    coral_contact: f64,
    /// The runner's routine (`runner_.Routine()`) and its active step (`runner_.ActiveNode()`,
    /// as an index into `routine.nodes`).
    routine: RoutineView<'static>,
    active: Option<usize>,
}

type SharedRef = Rc<RefCell<Shared>>;

fn now() -> f64 {
    timer::get_fpga_timestamp()
}

/// Distance from a point to the nearest staged coral spot (m).
fn spot_distance(p: &Pose) -> f64 {
    let mut best = 1e9;
    for y in field_constants::staged::Y {
        let m = resolve(
            Pose {
                x: field_constants::staged::X,
                y,
                heading: 0.0,
            },
            alliance::is_red(),
        );
        best = cpp::min(best, (m.x - p.x).hypot(m.y - p.y));
    }
    best
}

/// The staged coral the active step is going for: the spot nearest the step's own goal, or (the
/// approach step, which ends short of it) nearest the goal of the step after it. A goal within
/// OWN_SPOT_M of a spot is assigned to that spot. Returns the distance from the robot (m) and the
/// unit vector toward the spot.
fn staged_coral_ahead(s: &Shared, drive: &dyn DriveApi) -> (f64, [f64; 2]) {
    let pose = drive.pose();
    let mut aim = Pose {
        x: pose.x(),
        y: pose.y(),
        heading: 0.0,
    };
    if let Some(node) = s.active.map(|i| &s.routine.nodes[i]) {
        if node.kind == NodeKind::Pose {
            aim = node.goal.pose;
            let routine = &s.routine;
            for t in routine.transitions {
                if t.from != node.id {
                    continue;
                }
                for n in routine.nodes.iter() {
                    if n.id == t.to && n.kind == NodeKind::Pose && spot_distance(&aim) > OWN_SPOT_M
                    {
                        aim = n.goal.pose;
                    }
                }
                break;
            }
        }
    }
    let mut spot = aim;
    let mut best = 1e9;
    for y in field_constants::staged::Y {
        let m = resolve(
            Pose {
                x: field_constants::staged::X,
                y,
                heading: 0.0,
            },
            alliance::is_red(),
        );
        let d = (m.x - aim.x).hypot(m.y - aim.y);
        if d < best {
            best = d;
            spot = m;
        }
    }
    let dx = spot.x - pose.x();
    let dy = spot.y - pose.y();
    let d = cpp::max(dx.hypot(dy), 1e-6);
    (d, [dx / d, dy / d])
}

struct SuiteRoutine<C: AutoContext + 'static> {
    def: &'static RoutineInfo<'static>,
    routine: AllianceRoutine<'static>,
    runner: AutoRunner<'static, C>,
    shared: SharedRef,
    failure_handled: bool,
    unbound_alert: Alert,
    status_log: Output<String>,
    name_log: Output<String>,
    overrun_log: Output<f64>,
    target_log: Output<Pose2d>,
    output_log: Output<ChassisSpeeds>,
}

impl<C: AutoContext + 'static> SuiteRoutine<C> {
    fn new(def: &'static RoutineInfo<'static>) -> Self {
        let routine = AllianceRoutine::from_info(
            def,
            field_constants::FIELD_LENGTH,
            field_constants::FIELD_WIDTH,
            FieldTransform::None,
        );
        let view = routine.owned_view();
        let mut runner = AutoRunner::new(view.clone(), RunnerOptions::default());
        let shared: SharedRef = Rc::new(RefCell::new(Shared {
            scored_at_start: 0,
            intake_wait_start: -1.0,
            miss_since: 1e18,
            pending_goal: None,
            pending_target: Goal::Stow,
            pending_back: false,
            coral_keep_out: -1.0,
            coral_contact: -1.0,
            routine: view,
            active: None,
        }));
        runner.attach_autonomous(
            Box::new(MayhemObserver::new("Autonomous")),
            mayhem_project::autonomous::MANIFEST,
            Some(now),
        );
        let mut r = SuiteRoutine {
            def,
            routine,
            runner,
            shared,
            failure_handled: false,
            unbound_alert: Alert::new("", AlertType::Error),
            status_log: Output::new("Mayhem/Auto/Status"),
            name_log: Output::new("Mayhem/Auto/Name"),
            overrun_log: Output::new("Mayhem/Auto/LoopOverruns"),
            target_log: Output::new("Mayhem/Auto/Target"),
            output_log: Output::new("Mayhem/Auto/FieldSpeeds"),
        };
        r.bind_all();
        // Built while disabled, when the routine is selected: an ID in the project that nothing
        // here handles is an error before the match, not a failed step during it.
        let unbound = r.runner.unbound_report().replace('\n', ";");
        r.unbound_alert.set_text(&format!(
            "Auto \"{}\" has unhandled Mayhem IDs: {}",
            r.def.name, unbound
        ));
        r.unbound_alert.set(!unbound.is_empty());
        r
    }

    fn bind_all(&mut self) {
        // Arm poses: ask once, keep asking while the goal machine is elsewhere (it ignores
        // requests it cannot take yet), done when the arm holds the pose. Bound as path events
        // too, so a marker can start the arm moving partway along a path.
        self.bind_goal("superstructure.prepL1", "L1", Goal::PrepL1, false);
        self.bind_goal("superstructure.prepL2", "L2", Goal::PrepL2, false);
        self.bind_goal("superstructure.prepL3", "L3", Goal::PrepL3, false);
        self.bind_goal("superstructure.prepL4", "L4", Goal::PrepL4, false);
        self.bind_goal("superstructure.prepL4Back", "L4", Goal::PrepL4, true);
        self.bind_goal("superstructure.prepL3Back", "L3", Goal::PrepL3, true);
        self.bind_algae_score("superstructure.barge", "BARGE", Goal::PrepBarge, false);
        self.bind_algae_score("superstructure.bargeBack", "BARGE", Goal::PrepBarge, true);
        self.bind_algae_score(
            "superstructure.processor",
            "PROCESSOR",
            Goal::PrepProcessor,
            false,
        );
        // Intakes: done once the piece is held.
        self.bind_algae_intake("superstructure.algaeLow", "ALGAE_LOW", Goal::IntakeAlgaeLow);
        self.bind_algae_intake(
            "superstructure.algaeHigh",
            "ALGAE_HIGH",
            Goal::IntakeAlgaeHigh,
        );
        self.bind_algae_intake(
            "superstructure.algaeGround",
            "ALGAE_GROUND",
            Goal::IntakeAlgaeGround,
        );
        self.bind_coral_intake(
            "superstructure.intakeStation",
            "STATION",
            Goal::IntakeStation,
        );
        self.bind_coral_intake("superstructure.intakeGround", "GROUND", Goal::IntakeGround);
        // Staged coral punch pose (knocks it over on the way in): done when the arm holds it.
        self.runner.bind(
            "superstructure.punch",
            Action::new(
                |c: &mut C| c.superstructure_mut().request("PUNCH"),
                |c: &mut C| {
                    let ss = c.superstructure_mut();
                    if ss.has_coral() {
                        return ActionStatus::Succeeded;
                    }
                    if ss.get_goal() != Goal::MarkPunch {
                        ss.request("PUNCH");
                        return ActionStatus::Running;
                    }
                    if ss.at_goal() {
                        ActionStatus::Succeeded
                    } else {
                        ActionStatus::Running
                    }
                },
                |_: &mut C, _| {},
            ),
        );
        // Two strike distances, tuned per approach: Late on the straight runs at a staged coral,
        // Close where ABBA comes at it nearer its spot.
        self.bind_staged_pickup("superstructure.markPickupLate", STRIKE_LATE_M);
        self.bind_staged_pickup("superstructure.markPickupClose", STRIKE_CLOSE_M);
        // From here on the arm sweeps the reef algae in its way off as it comes down from a
        // back-side L4 (Superstructure::set_knock_reef_algae), until the routine ends.
        self.runner.bind(
            "superstructure.knockReefAlgae",
            instant(|c: &mut C| c.superstructure_mut().set_knock_reef_algae(true)),
        );
        // Steps with a braking profile use the lower of the configured deceleration and the
        // anti-tip limit for the arm's current and requested poses.
        self.runner
            .set_stop_deceleration(|c: &mut C, q: &StopQuery<'_>| {
                if q.node.constraints.stop_deceleration <= 0.0 {
                    return 0.0;
                }
                c.drive_mut()
                    .stop_brake(&Translation2d::new(q.end.x, q.end.y))
            });
        let sh = self.shared.clone();
        let sh_wait = self.shared.clone();
        let sh_missed = self.shared.clone();
        // Score whatever is held at the current pose: done when it has left (or when there is
        // nothing to score, so a missed pickup does not stop the rest of the auto).
        self.runner
            .bind(
                "superstructure.score",
                Action::new(
                    {
                        let sh = sh.clone();
                        move |c: &mut C| {
                            sh.borrow_mut().scored_at_start = c.superstructure().scored_count();
                            c.superstructure_mut().set_auto_score(true);
                        }
                    },
                    move |c: &mut C| {
                        let ss = c.superstructure();
                        if ss.scored_count() > sh.borrow().scored_at_start
                            || (!ss.has_coral() && !ss.has_algae())
                        {
                            return ActionStatus::Succeeded;
                        }
                        ActionStatus::Running
                    },
                    |c: &mut C, _| c.superstructure_mut().set_auto_score(false),
                ),
            )
            .bind(
                "superstructure.stow",
                instant(|c: &mut C| c.superstructure_mut().request("STOW")),
            )
            // An intake pose reached: done once the coral is in, or once the arm has been there a
            // moment with nothing coming in (the auto then drives onto it, or moves on).
            .bind(
                "superstructure.waitIntake",
                Action::new(
                    {
                        let sh = sh_wait.clone();
                        move |_: &mut C| sh.borrow_mut().intake_wait_start = -1.0
                    },
                    move |c: &mut C| {
                        let now = now();
                        let ss = c.superstructure();
                        let mut s = sh_wait.borrow_mut();
                        if ss.has_coral() {
                            return ActionStatus::Succeeded;
                        }
                        if !ss.at_goal() || ss.coral_seen() {
                            s.intake_wait_start = -1.0;
                            return ActionStatus::Running;
                        }
                        if s.intake_wait_start < 0.0 {
                            s.intake_wait_start = now;
                        }
                        if now - s.intake_wait_start > 0.15 {
                            ActionStatus::Succeeded
                        } else {
                            ActionStatus::Running
                        }
                    },
                    |_: &mut C, _| {},
                ),
            )
            // Hold still until the arm has reached its goal (before driving in to a reef algae).
            .bind(
                "superstructure.waitArm",
                Action::new(
                    |_: &mut C| {},
                    |c: &mut C| {
                        if c.superstructure().at_goal() {
                            ActionStatus::Succeeded
                        } else {
                            ActionStatus::Running
                        }
                    },
                    |_: &mut C, _| {},
                ),
            )
            .bind_signal("superstructure.hasCoral", |c: &C| {
                SignalValue::Bool(c.superstructure().has_coral())
            })
            // The wheels have a coral (seated, or still on its way in).
            .bind_signal("superstructure.coralSeen", |c: &C| {
                SignalValue::Bool(c.superstructure().has_coral() || c.superstructure().coral_seen())
            })
            .bind_signal("superstructure.hasAlgae", |c: &C| {
                SignalValue::Bool(c.superstructure().has_algae())
            })
            // The arm holds a reef algae pose (the drive in to the algae can go).
            .bind_signal("superstructure.algaeReady", |c: &C| {
                let g = c.superstructure().get_goal();
                SignalValue::Bool(
                    (g == Goal::IntakeAlgaeLow || g == Goal::IntakeAlgaeHigh)
                        && c.superstructure().at_goal(),
                )
            })
            // The arm is on its way to the punch pose: on toward the staged coral (the markPickup
            // actions keep the robot off it until the pose is out).
            .bind_signal("superstructure.punchReady", |c: &C| {
                SignalValue::Bool(c.superstructure().get_goal() == Goal::MarkPunch)
            })
            // The staged coral isn't there (or got away): the ground pose is down and nothing has
            // come in, with the robot already past where a coral lying there is taken, or stopped.
            .bind_signal("superstructure.pickupMissed", move |c: &C| {
                let now = now();
                let v = c.drive().get_field_relative_speeds();
                let ss = c.superstructure();
                let down = ss.get_goal() == Goal::IntakeGround && ss.at_goal() && !ss.coral_seen();
                let mut s = sh_missed.borrow_mut();
                if !down || v.vx.hypot(v.vy) >= 0.08 {
                    s.miss_since = now;
                }
                SignalValue::Bool(
                    down && (now - s.miss_since > 0.25
                        || staged_coral_ahead(&s, c.drive()).0 < PICKUP_MISSED_M),
                )
            })
            .bind_signal("superstructure.atGoal", |c: &C| {
                SignalValue::Bool(c.superstructure().at_goal())
            });
    }

    fn bind_staged_pickup(&mut self, id: &str, strike_distance_m: f64) {
        // Staged coral pickup on the move (a `during` action of the drive through it): the arm
        // waits cocked (the strike pose); when the coral is strike_distance_m ahead (further, the
        // faster the robot closes) the end effector swings down to the ground pose, its far corner
        // tipping the coral over away from the robot on the way, and the drive carries on, onto
        // the lying coral.
        let (sb, st, se) = (
            self.shared.clone(),
            self.shared.clone(),
            self.shared.clone(),
        );
        self.runner.bind(
            id,
            Action::new(
                move |_: &mut C| {
                    let mut s = sb.borrow_mut();
                    s.coral_contact = -1.0;
                    s.coral_keep_out = -1.0;
                },
                move |c: &mut C| {
                    let mut s = st.borrow_mut();
                    s.coral_keep_out = -1.0;
                    s.coral_contact = strike_distance_m;
                    if c.superstructure().has_coral() {
                        return ActionStatus::Succeeded;
                    }
                    let g = c.superstructure().get_goal();
                    if g == Goal::MarkPunch && c.superstructure().near_goal() {
                        let (distance, toward) = staged_coral_ahead(&s, c.drive());
                        let v = c.drive().get_field_relative_speeds();
                        let closing = v.vx * toward[0] + v.vy * toward[1];
                        if distance <= strike_distance_m + STRIKE_LEAD_S * cpp::max(0.0, closing) {
                            c.superstructure_mut().request("GROUND");
                        }
                    } else if g == Goal::IntakeGround {
                        s.coral_contact = -1.0;
                        // Swinging down through the coral: the drive carries on.
                    } else {
                        // The strike pose still on its way: the robot stays back of the strike.
                        if g != Goal::MarkPunch {
                            c.superstructure_mut().request("PUNCH");
                        }
                        s.coral_keep_out =
                            strike_distance_m + STRIKE_LEAD_S * PUNCH_SPEED + PUNCH_CLEAR_M;
                    }
                    ActionStatus::Running
                },
                move |_: &mut C, _| {
                    let mut s = se.borrow_mut();
                    s.coral_contact = -1.0;
                    s.coral_keep_out = -1.0;
                },
            ),
        );
    }

    fn bind_goal(&mut self, id: &str, request: &'static str, goal: Goal, back: bool) {
        let (sb, st) = (self.shared.clone(), self.shared.clone());
        self.runner.bind(
            id,
            Action::new(
                move |c: &mut C| {
                    let mut s = sb.borrow_mut();
                    let ss = c.superstructure_mut();
                    // A coral still on its way in (the wheels have it, it isn't seated): the
                    // intake finishes first, then the arm goes.
                    if ss.coral_seen() && !ss.has_coral() {
                        s.pending_goal = Some(request);
                        s.pending_target = goal;
                        s.pending_back = back;
                        return;
                    }
                    s.pending_goal = None;
                    ss.set_auto_back_side(back);
                    ss.request(request);
                },
                move |c: &mut C| {
                    if st.borrow().pending_goal.is_some() {
                        return ActionStatus::Running;
                    }
                    let ss = c.superstructure_mut();
                    if ss.get_goal() != goal {
                        if !ss.has_coral() {
                            return ActionStatus::Succeeded;
                        }
                        ss.request(request);
                        return ActionStatus::Running;
                    }
                    if ss.at_goal() {
                        ActionStatus::Succeeded
                    } else {
                        ActionStatus::Running
                    }
                },
                |_: &mut C, _| {},
            ),
        );
    }

    fn bind_algae_score(&mut self, id: &str, request: &'static str, goal: Goal, back: bool) {
        self.runner.bind(
            id,
            Action::new(
                move |c: &mut C| {
                    let ss = c.superstructure_mut();
                    ss.set_auto_back_side(back);
                    ss.request(request);
                },
                move |c: &mut C| {
                    let ss = c.superstructure_mut();
                    if !ss.has_algae() {
                        return ActionStatus::Succeeded; // nothing to do
                    }
                    if ss.get_goal() != goal {
                        ss.request(request);
                        return ActionStatus::Running;
                    }
                    if ss.at_goal() {
                        ActionStatus::Succeeded
                    } else {
                        ActionStatus::Running
                    }
                },
                |_: &mut C, _| {},
            ),
        );
    }

    fn bind_algae_intake(&mut self, id: &str, request: &'static str, goal: Goal) {
        self.runner.bind(
            id,
            Action::new(
                move |c: &mut C| c.superstructure_mut().request(request),
                move |c: &mut C| {
                    let ss = c.superstructure_mut();
                    if ss.has_algae() {
                        return ActionStatus::Succeeded;
                    }
                    if ss.get_goal() != goal {
                        ss.request(request);
                    }
                    ActionStatus::Running
                },
                |_: &mut C, _| {},
            ),
        );
    }

    fn bind_coral_intake(&mut self, id: &str, request: &'static str, goal: Goal) {
        self.runner.bind(
            id,
            Action::new(
                move |c: &mut C| c.superstructure_mut().request(request),
                move |c: &mut C| {
                    let ss = c.superstructure_mut();
                    if ss.has_coral() {
                        return ActionStatus::Succeeded;
                    }
                    if ss.get_goal() != goal {
                        ss.request(request);
                    }
                    ActionStatus::Running
                },
                |_: &mut C, _| {},
            ),
        );
    }

    fn unbound(&self) -> String {
        self.runner.unbound_report()
    }

    /// The runner's active step, as an index into the shared routine (C++ reads
    /// `runner_.ActiveNode()` directly).
    fn record_active(&self) {
        let id = self.runner.active_node().map(|n| n.id);
        let mut s = self.shared.borrow_mut();
        s.active = id.and_then(|id| s.routine.nodes.iter().position(|n| n.id == id));
    }

    /// While the arm is not ready for it (the markPickup actions), the robot comes no closer to
    /// the staged coral than coral_keep_out: its speed toward the coral is capped to what it can
    /// brake from in the room left.
    fn limit_for_staged_coral(&self, ctx: &C, mut v: Velocity) -> Velocity {
        let s = self.shared.borrow();
        if s.coral_keep_out <= 0.0 && s.coral_contact <= 0.0 {
            return v;
        }
        let (distance, toward) = staged_coral_ahead(&s, ctx.drive());
        let closing = v.vx * toward[0] + v.vy * toward[1];
        let mut limit = 1e9;
        if s.coral_keep_out > 0.0 {
            limit = (2.0 * CORAL_BRAKE * cpp::max(0.0, distance - s.coral_keep_out - 0.02)).sqrt();
        }
        if s.coral_contact > 0.0 {
            // Slowing to the punch speed by the time the end effector's front meets the coral.
            // (From where the robot will be once the wheels follow the command.)
            let measured = ctx.drive().get_field_relative_speeds();
            let closing_now = measured.vx * toward[0] + measured.vy * toward[1];
            let room = distance - s.coral_contact - cpp::max(0.0, closing_now) * 0.08;
            limit = cpp::min(
                limit,
                (PUNCH_SPEED * PUNCH_SPEED + 2.0 * PUNCH_BRAKE * cpp::max(0.0, room)).sqrt(),
            );
        }
        if closing > limit {
            v.vx -= (closing - limit) * toward[0];
            v.vy -= (closing - limit) * toward[1];
        }
        v
    }

    fn pose(ctx: &C) -> Pose {
        let p = ctx.drive().pose();
        Pose {
            x: p.x(),
            y: p.y(),
            heading: p.rotation().radians(),
        }
    }
    fn velocity(ctx: &C) -> Velocity {
        let v = ctx.drive().get_field_relative_speeds();
        Velocity {
            vx: v.vx,
            vy: v.vy,
            omega: v.omega,
        }
    }
    fn output(ctx: &mut C, v: Velocity) {
        ctx.drive_mut()
            .apply_mayhem_speeds(ChassisSpeeds::new(v.vx, v.vy, v.omega));
    }
}

impl<C: AutoContext + 'static> AutoRoutine<C> for SuiteRoutine<C> {
    fn completed(&self) -> bool {
        self.runner.status() == RunStatus::Completed
    }

    fn start(&mut self, ctx: &mut C) {
        self.routine.apply(transform(alliance::is_red()));
        // (C++: the runner views the AllianceRoutine's storage, so Apply changes what it drives.)
        let view = self.routine.owned_view();
        self.runner.set_routine(view.clone());
        {
            let mut s = self.shared.borrow_mut();
            s.routine = view;
            s.active = None;
        }
        ctx.drive_mut()
            .reset_pose(&to_wpi(self.routine.start_pose()));
        self.failure_handled = false;
        ctx.superstructure_mut().set_knock_reef_algae(false);
        {
            let mut s = self.shared.borrow_mut();
            s.pending_goal = None;
            s.coral_contact = -1.0;
            s.coral_keep_out = -1.0;
        }
        let measured = Self::velocity(ctx);
        self.runner.start(ctx, measured);
        self.record_active();
        self.status_log.set("Running");
        self.name_log.set(self.def.name);
    }

    fn periodic(&mut self, ctx: &mut C) {
        {
            let mut s = self.shared.borrow_mut();
            if let Some(pending) = s.pending_goal {
                let ss = ctx.superstructure_mut();
                if ss.get_goal() == s.pending_target || (!ss.has_coral() && !ss.coral_seen()) {
                    s.pending_goal = None; // on its way, or the coral got away
                } else if ss.has_coral() {
                    ss.set_auto_back_side(s.pending_back);
                    ss.request(pending); // (asked until the goal machine takes it)
                }
            }
        }
        self.record_active();
        let pose = Self::pose(ctx);
        let measured = Self::velocity(ctx);
        let raw = self.runner.tick_clocked(ctx, pose, measured);
        self.record_active();
        let out = self.limit_for_staged_coral(ctx, raw);
        Self::output(ctx, out);
        let status = self.runner.status();
        if status == RunStatus::Failed && !self.failure_handled {
            self.failure_handled = true;
            self.status_log.set("Failed");
            ctx.superstructure_mut().stop_all();
        } else if status == RunStatus::Completed {
            self.status_log.set("Completed");
        }
        if let Some(goal) = self.runner.active_goal() {
            self.target_log.set(to_wpi(goal.pose));
        }
        self.overrun_log.set(self.runner.overruns() as f64);
        self.output_log
            .set(ChassisSpeeds::new(out.vx, out.vy, out.omega));
    }

    fn stop(&mut self, ctx: &mut C) {
        let running = self.runner.status() == RunStatus::Running;
        self.runner.cancel(ctx);
        Self::output(ctx, Velocity::default());
        if running {
            self.status_log.set("Cancelled");
        }
        ctx.superstructure_mut().set_auto_score(false);
        ctx.superstructure_mut().set_knock_reef_algae(false);
    }
}

/// The routine for `def`, run against the robot context `C`.
pub fn routine<C: AutoContext + 'static>(
    def: &'static RoutineInfo<'static>,
) -> Box<dyn AutoRoutine<C>> {
    Box::new(SuiteRoutine::<C>::new(def))
}

/// Every action, path event and signal the routine uses that the robot does not handle, one per
/// line; empty when all are handled. (No context needed: binding touches no subsystem.)
pub fn unbound_report<C: AutoContext + 'static>(def: &'static RoutineInfo<'static>) -> String {
    SuiteRoutine::<C>::new(def).unbound()
}
