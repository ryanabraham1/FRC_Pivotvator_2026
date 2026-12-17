//! examples/suite/competition.hpp (Mayhem's exporter test project) as Rust data, written by hand
//! from the C++ header for the ported Mayhem tests.
#![allow(dead_code)]

use mayhem::*;
use std::borrow::Cow;

pub const FIELD_LENGTH: f64 = 16.541;
pub const FIELD_WIDTH: f64 = 8.0692;
pub const START_POSE: Pose = Pose {
    x: 1.4,
    y: 2.4,
    heading: 0.0,
};

const fn p(x: f64, y: f64, heading: f64) -> Pose {
    Pose { x, y, heading }
}

const fn c(max_velocity: f64) -> Constraints {
    Constraints {
        max_velocity,
        max_acceleration: 3.0,
        max_angular_velocity: 5.0,
        max_angular_acceleration: 10.0,
        translation_kp: 3.2,
        rotation_kp: 4.0,
        handoff_radius: 0.45,
        cross_track_kp: 2.0,
        min_velocity: 0.0,
        anticipate_speed_caps: false,
        stop_deceleration: 0.0,
        stop_lag: 0.0,
    }
}

const fn goal(x: f64, y: f64, heading: f64, handoff_radius: f64) -> Goal {
    Goal {
        pose: p(x, y, heading),
        translation_tolerance: 0.06,
        rotation_tolerance: 0.04,
        velocity_tolerance: 0.15,
        settle_time: 0.12,
        handoff_radius,
        heading_mode: HeadingMode::Fixed,
        aim_x: 0.0,
        aim_y: 0.0,
        stop: false,
        projected_handoff: false,
        profiled: true,
        markers: Cow::Borrowed(&[]),
        heading_offset: 0.0,
    }
}

pub mod routine_0 {
    use super::*;
    pub const NAME: &str = "Collect & score";
    pub const START_POSE: Pose = p(1.4, 2.4, 0.0);
    pub fn guard_0(_h: &dyn RobotHooks) -> bool {
        true
    }
    pub fn guard_1(h: &dyn RobotHooks) -> bool {
        compare(
            h.signal("pieceDetected"),
            CompareOp::Eq,
            SignalValue::Bool(true),
        )
        .unwrap_or(false)
    }
    pub fn guard_2(_h: &dyn RobotHooks) -> bool {
        true
    }
    pub fn guard_3(h: &dyn RobotHooks) -> bool {
        compare(
            h.signal("shooterReady"),
            CompareOp::Eq,
            SignalValue::Bool(true),
        )
        .unwrap_or(false)
    }
    pub fn guard_4(h: &dyn RobotHooks) -> bool {
        compare(
            h.signal("shotComplete"),
            CompareOp::Eq,
            SignalValue::Bool(true),
        )
        .unwrap_or(false)
    }
    pub static NODES: [AutoNode; 6] = [
        AutoNode {
            id: "pickup",
            kind: NodeKind::Pose,
            goal: goal(5.8, 2.4, -0.35, 0.0),
            timeout: 8.0,
            action: "",
            constraints: c(3.5),
            during: &[],
            next: -1,
            intermediate: false,
            on_timeout: TimeoutOutcome::Fail,
        },
        AutoNode {
            id: "collect",
            kind: NodeKind::Action,
            goal: Goal::DEFAULT,
            timeout: 5.0,
            action: "intake.acquire",
            constraints: c(3.5),
            during: &[],
            next: -1,
            intermediate: false,
            on_timeout: TimeoutOutcome::Fail,
        },
        AutoNode {
            id: "return-lane",
            kind: NodeKind::Pose,
            goal: goal(3.2, 2.4, 1.1, 0.2),
            timeout: 8.0,
            action: "",
            constraints: c(1.2),
            during: &[],
            next: 3,
            intermediate: true,
            on_timeout: TimeoutOutcome::Fail,
        },
        AutoNode {
            id: "score",
            kind: NodeKind::Pose,
            goal: goal(3.2, 5.6, 1.1, 0.0),
            timeout: 8.0,
            action: "",
            constraints: c(3.5),
            during: &[],
            next: -1,
            intermediate: false,
            on_timeout: TimeoutOutcome::Fail,
        },
        AutoNode {
            id: "shoot",
            kind: NodeKind::Action,
            goal: Goal::DEFAULT,
            timeout: 5.0,
            action: "shooter.fire",
            constraints: c(3.5),
            during: &[],
            next: -1,
            intermediate: false,
            on_timeout: TimeoutOutcome::Fail,
        },
        AutoNode {
            id: "done",
            kind: NodeKind::Finish,
            goal: Goal::DEFAULT,
            timeout: 1.0,
            action: "",
            constraints: c(3.5),
            during: &[],
            next: -1,
            intermediate: false,
            on_timeout: TimeoutOutcome::Fail,
        },
    ];
    pub static TRANSITIONS: [AutoTransition; 5] = [
        AutoTransition {
            id: "at-pickup",
            from: "pickup",
            to: "collect",
            guard: Some(guard_0),
            interrupt: false,
        },
        AutoTransition {
            id: "has-piece",
            from: "collect",
            to: "return-lane",
            guard: Some(guard_1),
            interrupt: false,
        },
        AutoTransition {
            id: "lane-reached",
            from: "return-lane",
            to: "score",
            guard: Some(guard_2),
            interrupt: false,
        },
        AutoTransition {
            id: "at-score",
            from: "score",
            to: "shoot",
            guard: Some(guard_3),
            interrupt: false,
        },
        AutoTransition {
            id: "shot",
            from: "shoot",
            to: "done",
            guard: Some(guard_4),
            interrupt: false,
        },
    ];
    pub static SIGNAL_KEYS: [&str; 3] = ["pieceDetected", "shooterReady", "shotComplete"];
    pub const ROUTINE: RoutineView<'static> = RoutineView {
        id: "collect-score",
        initial: "pickup",
        nodes: Cow::Borrowed(&NODES),
        transitions: &TRANSITIONS,
        signals: &SIGNAL_KEYS,
    };
    pub static PREVIEW: [Pose; 88] = [
        p(1.4, 2.4, 0.0),
        p(1.509, 2.4, -0.0076),
        p(1.628, 2.4, -0.0182),
        p(1.731, 2.4, -0.0255),
        p(1.854, 2.4, -0.0352),
        p(1.958, 2.4, -0.0433),
        p(2.073, 2.4, -0.0523),
        p(2.199, 2.4, -0.0621),
        p(2.336, 2.4, -0.0727),
        p(2.484, 2.4, -0.0842),
        p(2.588, 2.4, -0.0923),
        p(2.697, 2.4, -0.1008),
        p(2.811, 2.4, -0.1096),
        p(2.93, 2.4, -0.1189),
        p(3.054, 2.4, -0.1285),
        p(3.182, 2.4, -0.1385),
        p(3.315, 2.4, -0.1488),
        p(3.453, 2.4, -0.1595),
        p(3.593, 2.4, -0.1706),
        p(3.733, 2.4, -0.1817),
        p(3.872, 2.4, -0.1929),
        p(4.007, 2.4, -0.2038),
        p(4.137, 2.4, -0.2144),
        p(4.263, 2.4, -0.2246),
        p(4.383, 2.4, -0.2345),
        p(4.499, 2.4, -0.2439),
        p(4.61, 2.4, -0.2529),
        p(4.716, 2.4, -0.2616),
        p(4.817, 2.4, -0.2698),
        p(4.96, 2.4, -0.2815),
        p(5.092, 2.4, -0.2922),
        p(5.213, 2.4, -0.3021),
        p(5.324, 2.4, -0.3111),
        p(5.454, 2.4, -0.3218),
        p(5.565, 2.4, -0.3308),
        p(5.678, 2.4, -0.34),
        p(5.784, 2.4, -0.35),
        p(5.674, 2.4, -0.2892),
        p(5.572, 2.4, -0.2398),
        p(5.452, 2.4, -0.1775),
        p(5.332, 2.4, -0.1113),
        p(5.212, 2.4, -0.0444),
        p(5.092, 2.4, 0.0225),
        p(4.972, 2.4, 0.0894),
        p(4.852, 2.4, 0.1563),
        p(4.732, 2.4, 0.2232),
        p(4.612, 2.4, 0.2901),
        p(4.492, 2.4, 0.3571),
        p(4.372, 2.4, 0.424),
        p(4.252, 2.4, 0.4909),
        p(4.132, 2.4, 0.5578),
        p(4.012, 2.4, 0.6248),
        p(3.892, 2.4, 0.6917),
        p(3.772, 2.4, 0.7586),
        p(3.652, 2.4, 0.8255),
        p(3.532, 2.4, 0.8925),
        p(3.412, 2.4, 0.9594),
        p(3.295, 2.412, 1.0258),
        p(3.188, 2.452, 1.085),
        p(3.09, 2.52, 1.0813),
        p(3.02, 2.595, 1.0857),
        p(2.957, 2.687, 1.0858),
        p(2.902, 2.797, 1.0863),
        p(2.867, 2.891, 1.0873),
        p(2.836, 2.994, 1.0851),
        p(2.811, 3.107, 1.0879),
        p(2.792, 3.229, 1.0872),
        p(2.779, 3.36, 1.0885),
        p(2.771, 3.5, 1.0888),
        p(2.77, 3.648, 1.089),
        p(2.773, 3.752, 1.0902),
        p(2.78, 3.859, 1.0889),
        p(2.79, 3.969, 1.0929),
        p(2.805, 4.082, 1.0931),
        p(2.823, 4.196, 1.0923),
        p(2.847, 4.31, 1.0917),
        p(2.874, 4.421, 1.0946),
        p(2.902, 4.527, 1.0938),
        p(2.93, 4.629, 1.0942),
        p(2.957, 4.726, 1.0946),
        p(2.995, 4.863, 1.0973),
        p(3.03, 4.989, 1.0959),
        p(3.062, 5.105, 1.0986),
        p(3.092, 5.21, 1.0972),
        p(3.126, 5.335, 1.0981),
        p(3.156, 5.441, 1.0985),
        p(3.185, 5.547, 1.1),
        p(3.2, 5.6, 1.1),
    ];
    pub const INFO: RoutineInfo<'static> = RoutineInfo {
        name: NAME,
        routine: ROUTINE,
        start_pose: START_POSE,
        preview: &PREVIEW,
    };
}

pub static ROUTINES: [RoutineInfo<'static>; 1] = [routine_0::INFO];

pub mod autonomous {
    pub static MANIFEST_PARTS: [&str; 1] = ["{\"format\":\"mayhem-machine\",\"id\":\"Autonomous\",\"initial\":\"pickup\",\"inputs\":[{\"initial\":false,\"key\":\"pieceDetected\",\"name\":\"Piece detected\",\"type\":\"boolean\"},{\"initial\":false,\"key\":\"shooterReady\",\"name\":\"Shooter ready\",\"type\":\"boolean\"},{\"initial\":false,\"key\":\"shotComplete\",\"name\":\"Shot complete\",\"type\":\"boolean\"}],\"name\":\"Autonomous\",\"states\":[{\"description\":\"Reach the pickup pose using measured position.\",\"id\":\"pickup\",\"name\":\"Approach pickup\"},{\"description\":\"Robot code owns the intake. Wait for the sensor.\",\"id\":\"collect\",\"name\":\"Confirm possession\"},{\"id\":\"return-lane\",\"name\":\"Return through lane\"},{\"id\":\"score\",\"name\":\"Approach scoring\"},{\"id\":\"shoot\",\"name\":\"Score when ready\"},{\"id\":\"done\",\"name\":\"Auto complete\"}],\"transitions\":[{\"condition\":{\"kind\":\"always\"},\"from\":\"pickup\",\"id\":\"collect-score/at-pickup\",\"to\":\"collect\"},{\"condition\":{\"key\":\"pieceDetected\",\"kind\":\"signal\",\"op\":\"eq\",\"value\":true},\"from\":\"collect\",\"id\":\"collect-score/has-piece\",\"to\":\"return-lane\"},{\"condition\":{\"kind\":\"always\"},\"from\":\"return-lane\",\"id\":\"collect-score/lane-reached\",\"to\":\"score\"},{\"condition\":{\"key\":\"shooterReady\",\"kind\":\"signal\",\"op\":\"eq\",\"value\":true},\"from\":\"score\",\"id\":\"collect-score/at-score\",\"to\":\"shoot\"},{\"condition\":{\"key\":\"shotComplete\",\"kind\":\"signal\",\"op\":\"eq\",\"value\":true},\"from\":\"shoot\",\"id\":\"collect-score/shot\",\"to\":\"done\"}],\"version\":1}"];
    pub const MANIFEST: mayhem::ManifestView<'static> = mayhem::ManifestView {
        parts: &MANIFEST_PARTS,
    };
}

pub mod intake {
    use super::*;
    pub const ID: &str = "Intake";
    pub fn guard_0(h: &dyn SignalSource) -> bool {
        compare(
            h.signal("intake.requested"),
            CompareOp::Eq,
            SignalValue::Bool(true),
        )
        .unwrap_or(false)
    }
    pub fn guard_1(h: &dyn SignalSource) -> bool {
        compare(
            h.signal("intake.hasPiece"),
            CompareOp::Eq,
            SignalValue::Bool(true),
        )
        .unwrap_or(false)
    }
    pub fn guard_2(h: &dyn SignalSource) -> bool {
        compare(
            h.signal("intake.release"),
            CompareOp::Eq,
            SignalValue::Bool(true),
        )
        .unwrap_or(false)
    }
    pub static STATES: [MachineState; 3] = [
        MachineState { id: "Idle" },
        MachineState { id: "Acquiring" },
        MachineState { id: "Holding" },
    ];
    pub static TRANSITIONS: [MachineTransition; 3] = [
        MachineTransition {
            id: "acquire",
            from: "Idle",
            to: "Acquiring",
            guard: Some(guard_0),
            except: &[],
        },
        MachineTransition {
            id: "captured",
            from: "Acquiring",
            to: "Holding",
            guard: Some(guard_1),
            except: &[],
        },
        MachineTransition {
            id: "release",
            from: "Holding",
            to: "Idle",
            guard: Some(guard_2),
            except: &[],
        },
    ];
    pub static INPUTS: [MachineInput; 3] = [
        MachineInput {
            key: "intake.requested",
            channel: "",
            input_type: InputType::Boolean,
            event: false,
            initial: SignalValue::Bool(false),
        },
        MachineInput {
            key: "intake.hasPiece",
            channel: "",
            input_type: InputType::Boolean,
            event: false,
            initial: SignalValue::Bool(false),
        },
        MachineInput {
            key: "intake.release",
            channel: "",
            input_type: InputType::Boolean,
            event: false,
            initial: SignalValue::Bool(false),
        },
    ];
    pub static MANIFEST_PARTS: [&str; 1] = ["{\"format\":\"mayhem-machine\",\"id\":\"Intake\",\"initial\":\"Idle\",\"inputs\":[{\"initial\":false,\"key\":\"intake.requested\",\"name\":\"Intake requested\",\"type\":\"boolean\"},{\"initial\":false,\"key\":\"intake.hasPiece\",\"name\":\"Piece detected\",\"type\":\"boolean\"},{\"initial\":false,\"key\":\"intake.release\",\"name\":\"Release requested\",\"type\":\"boolean\"}],\"name\":\"Intake state machine\",\"states\":[{\"description\":\"Wait for a request from the robot coordinator.\",\"id\":\"Idle\",\"name\":\"Idle\"},{\"description\":\"Run the intake until a piece is detected.\",\"id\":\"Acquiring\",\"name\":\"Acquiring\"},{\"description\":\"Hold the piece until the scoring request.\",\"id\":\"Holding\",\"name\":\"Holding\"}],\"transitions\":[{\"condition\":{\"key\":\"intake.requested\",\"kind\":\"signal\",\"op\":\"eq\",\"value\":true},\"from\":\"Idle\",\"id\":\"acquire\",\"to\":\"Acquiring\"},{\"condition\":{\"key\":\"intake.hasPiece\",\"kind\":\"signal\",\"op\":\"eq\",\"value\":true},\"from\":\"Acquiring\",\"id\":\"captured\",\"to\":\"Holding\"},{\"condition\":{\"key\":\"intake.release\",\"kind\":\"signal\",\"op\":\"eq\",\"value\":true},\"from\":\"Holding\",\"id\":\"release\",\"to\":\"Idle\"}],\"version\":1}"];
    pub static MACHINE: MachineView<'static> = MachineView {
        id: ID,
        initial: "Idle",
        states: &STATES,
        transitions: &TRANSITIONS,
        manifest: ManifestView {
            parts: &MANIFEST_PARTS,
        },
        priority_select: false,
        inputs: &INPUTS,
    };
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum State {
        Idle,
        Acquiring,
        Holding,
    }
    #[derive(Clone, Debug, Default)]
    pub struct Inputs {
        pub intake_requested: bool,
        pub intake_has_piece: bool,
        pub intake_release: bool,
    }
    pub struct Def;
    impl MachineDef for Def {
        type State = State;
        type Inputs = Inputs;
        fn view() -> &'static MachineView<'static> {
            &MACHINE
        }
        fn guard(inputs: &Inputs, transition: usize, _state_time: f64) -> bool {
            match transition {
                0 => compare_typed_bool(inputs.intake_requested, CompareOp::Eq, true)
                    .unwrap_or(false),
                1 => compare_typed_bool(inputs.intake_has_piece, CompareOp::Eq, true)
                    .unwrap_or(false),
                2 => {
                    compare_typed_bool(inputs.intake_release, CompareOp::Eq, true).unwrap_or(false)
                }
                _ => false,
            }
        }
        fn signal<'i>(inputs: &'i Inputs, key: &str) -> SignalValue<'i> {
            match key {
                "intake.requested" => SignalValue::Bool(inputs.intake_requested),
                "intake.hasPiece" => SignalValue::Bool(inputs.intake_has_piece),
                "intake.release" => SignalValue::Bool(inputs.intake_release),
                _ => SignalValue::None,
            }
        }
        fn clear_events(_inputs: &mut Inputs) {}
        fn state_from_index(index: usize) -> Option<State> {
            [State::Idle, State::Acquiring, State::Holding]
                .get(index)
                .copied()
        }
        fn state_index(state: State) -> usize {
            state as usize
        }
    }
    pub type Machine = TypedMachine<Def>;
}

pub static MACHINES: [&MachineView<'static>; 1] = [&intake::MACHINE];

/// Integrates a command for one 0.02 s tick (the tests' ideal plant).
pub fn integrate(pose: &mut Pose, v: Velocity) {
    pose.x += v.vx * 0.02;
    pose.y += v.vy * 0.02;
    pose.heading = wrap(pose.heading + v.omega * 0.02);
}
