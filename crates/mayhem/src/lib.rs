//! The Mayhem runtime (`src/main/include/mayhem/*.hpp`): state machines, the autonomous routine
//! runner with its path follower, the framework-free pose driver, alliance transforms, typed
//! guard signals and observers. Pure Rust with no platform dependency; units are SI (metres,
//! radians, seconds) and field-relative.

pub mod alliance;
pub mod auto_runner;
pub mod networktables_observer;
pub mod pose_controller;
pub mod pose_driver;
pub mod signals;
pub mod state_machine;
pub mod state_observer;
pub mod version;
pub mod wpilib;
pub mod wpilib_log;

pub use alliance::{
    preview_path, transform_goal, transform_heading, transform_marker, transform_marker_on_field,
    transform_point, transform_pose, AllianceRoutine, FieldTransform,
};
pub use auto_runner::{
    find_routine, flip_pose, instant, mirror_pose, Action, ActionStatus, AutoGuard, AutoNode,
    AutoRunner, AutoTransition, DtOverrun, NoHooks, NodeKind, RobotHooks, RoutineInfo, RoutineView,
    RunStatus, RunnerOptions, StopQuery, TimeoutOutcome, UnboundId,
};
pub use networktables_observer::CombinedObserver;
pub use pose_controller::{
    marker_passed, wrap, Constraints, ControlResult, ControlState, Goal, HeadingMode, MarkerKind,
    MarkerTrigger, PathFollower, PathMarker, Pose, PoseController, Velocity,
};
pub use pose_driver::{PoseCommandStatus, PoseDriver};
pub use signals::{
    all, any, compare, compare_typed_bool, compare_typed_number, compare_typed_str, not, CompareOp,
    InputType, MachineInput, ManifestView, SignalSource, SignalValue,
};
pub use state_machine::{
    InputLogging, MachineDef, MachineGuard, MachineState, MachineTransition, MachineView,
    StateMachine, TypedMachine, UntypedMachine, ANY_STATE, DEFAULT_SETTLE_STEPS, STATE_TIME_SIGNAL,
};
pub use state_observer::{
    qualified_transition_id, Clock, StateObserver, AUTONOMOUS_MACHINE, GUARD_INPUT,
};
pub use version::CPP_VERSION;
