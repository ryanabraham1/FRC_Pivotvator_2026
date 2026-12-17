//! PLATFORM STAND-IN: the few `frc` (WPILib framework, `frc::logging`) and `phoenix6` items the
//! robot's decision logic uses, so it builds and tests before those crates land.
//!
//! Every item is named as the real crate will name it (crates/PORTING.md), and everything else in
//! this crate reaches them only through `crate::platform::...`. At integration this file becomes
//! re-exports, e.g.
//!
//! ```text
//! pub use frc::{driver_station, timer, logging, Alert, AlertType, XboxController, FieldObject2d,
//!               report_warning};
//! pub use frc::apriltag;
//! pub mod phoenix6 { pub use ::phoenix6::configs; pub use ::phoenix6::swerve; }
//! ```
//!
//! The stand-ins keep their state thread-local (one robot per test thread, PORTING.md "Global
//! state") and expose setters that tests use in place of WPILib's simulation hooks
//! (`frc::sim::DriverStationSim`, `XboxControllerSim`, `SimHooks::StepTiming`).

/// `frc::Timer` (static functions).
pub mod timer {
    use std::cell::Cell;

    thread_local! {
        static NOW: Cell<f64> = const { Cell::new(0.0) };
    }

    /// `frc::Timer::GetFPGATimestamp()` (s). Stand-in: a thread-local clock that only
    /// [`set_fpga_timestamp`] / [`step`] move (stepped simulated time).
    pub fn get_fpga_timestamp() -> f64 {
        NOW.with(|t| t.get())
    }
    /// Stand-in test hook (`frc::sim::SetRuntime`-like): sets the clock.
    pub fn set_fpga_timestamp(seconds: f64) {
        NOW.with(|t| t.set(seconds));
    }
    /// Stand-in test hook (`frc::sim::StepTiming`): advances the clock.
    pub fn step(seconds: f64) {
        NOW.with(|t| t.set(t.get() + seconds));
    }
}

/// `frc::DriverStation` (static functions).
pub mod driver_station {
    use std::cell::Cell;

    /// `frc::DriverStation::Alliance`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum Alliance {
        Red,
        Blue,
    }

    #[derive(Clone, Copy)]
    struct State {
        enabled: bool,
        autonomous: bool,
        alliance: Option<Alliance>,
        joysticks: [bool; 6],
    }

    thread_local! {
        static STATE: Cell<State> = const {
            Cell::new(State { enabled: false, autonomous: false, alliance: None, joysticks: [false; 6] })
        };
    }

    pub fn is_enabled() -> bool {
        STATE.with(|s| s.get().enabled)
    }
    pub fn is_disabled() -> bool {
        !is_enabled()
    }
    pub fn is_autonomous() -> bool {
        STATE.with(|s| s.get().autonomous)
    }
    /// Empty until the Driver Station has said.
    pub fn get_alliance() -> Option<Alliance> {
        STATE.with(|s| s.get().alliance)
    }
    pub fn is_joystick_connected(port: i32) -> bool {
        STATE.with(|s| {
            usize::try_from(port)
                .ok()
                .and_then(|p| s.get().joysticks.get(p).copied())
                .unwrap_or(false)
        })
    }

    /// Stand-in test hook (`frc::sim::DriverStationSim::SetEnabled`).
    pub fn set_enabled(enabled: bool) {
        STATE.with(|s| s.set(State { enabled, ..s.get() }));
    }
    /// Stand-in test hook (`frc::sim::DriverStationSim::SetAutonomous`).
    pub fn set_autonomous(autonomous: bool) {
        STATE.with(|s| {
            s.set(State {
                autonomous,
                ..s.get()
            })
        });
    }
    /// Stand-in test hook (`frc::sim::DriverStationSim::SetAllianceStationId`).
    pub fn set_alliance(alliance: Option<Alliance>) {
        STATE.with(|s| {
            s.set(State {
                alliance,
                ..s.get()
            })
        });
    }
    /// Stand-in test hook: a controller plugged into `port`.
    pub fn set_joystick_connected(port: i32, connected: bool) {
        STATE.with(|s| {
            let mut st = s.get();
            if let Some(j) = usize::try_from(port)
                .ok()
                .and_then(|p| st.joysticks.get_mut(p))
            {
                *j = connected;
            }
            s.set(st);
        });
    }
}

/// `frc::XboxController` on a thread-local HID state (the stand-in's `XboxControllerSim`).
pub mod xbox {
    use std::cell::RefCell;

    /// One controller's buttons and axes (what `frc::sim::XboxControllerSim` sets).
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct XboxState {
        pub a: bool,
        pub b: bool,
        pub x: bool,
        pub y: bool,
        pub left_bumper: bool,
        pub right_bumper: bool,
        pub left_stick: bool,
        pub right_stick: bool,
        pub back: bool,
        pub start: bool,
        pub left_trigger: f64,
        pub right_trigger: f64,
        pub left_x: f64,
        pub left_y: f64,
        pub right_x: f64,
        pub right_y: f64,
        /// -1 untouched (a real controller), else 0, 45, ..., 315.
        pub pov: i32,
    }
    impl Default for XboxState {
        fn default() -> Self {
            XboxState {
                a: false,
                b: false,
                x: false,
                y: false,
                left_bumper: false,
                right_bumper: false,
                left_stick: false,
                right_stick: false,
                back: false,
                start: false,
                left_trigger: 0.0,
                right_trigger: 0.0,
                left_x: 0.0,
                left_y: 0.0,
                right_x: 0.0,
                right_y: 0.0,
                pov: -1,
            }
        }
    }

    thread_local! {
        static PORTS: RefCell<[XboxState; 6]> = RefCell::new([XboxState::default(); 6]);
    }

    /// Stand-in test hook (`frc::sim::XboxControllerSim`): change controller `port`'s state.
    pub fn with_sim<R>(port: i32, f: impl FnOnce(&mut XboxState) -> R) -> R {
        PORTS.with(|p| f(&mut p.borrow_mut()[port as usize]))
    }

    /// `frc::XboxController`.
    #[derive(Clone, Copy, Debug)]
    pub struct XboxController {
        port: i32,
    }
    impl XboxController {
        pub fn new(port: i32) -> Self {
            XboxController { port }
        }
        fn get(&self) -> XboxState {
            PORTS.with(|p| p.borrow()[self.port as usize])
        }
        pub fn get_a_button(&self) -> bool {
            self.get().a
        }
        pub fn get_b_button(&self) -> bool {
            self.get().b
        }
        pub fn get_x_button(&self) -> bool {
            self.get().x
        }
        pub fn get_y_button(&self) -> bool {
            self.get().y
        }
        pub fn get_left_bumper_button(&self) -> bool {
            self.get().left_bumper
        }
        pub fn get_right_bumper_button(&self) -> bool {
            self.get().right_bumper
        }
        pub fn get_left_stick_button(&self) -> bool {
            self.get().left_stick
        }
        pub fn get_right_stick_button(&self) -> bool {
            self.get().right_stick
        }
        pub fn get_back_button(&self) -> bool {
            self.get().back
        }
        pub fn get_start_button(&self) -> bool {
            self.get().start
        }
        pub fn get_left_trigger_axis(&self) -> f64 {
            self.get().left_trigger
        }
        pub fn get_right_trigger_axis(&self) -> f64 {
            self.get().right_trigger
        }
        pub fn get_left_x(&self) -> f64 {
            self.get().left_x
        }
        pub fn get_left_y(&self) -> f64 {
            self.get().left_y
        }
        pub fn get_right_x(&self) -> f64 {
            self.get().right_x
        }
        pub fn get_pov(&self) -> i32 {
            self.get().pov
        }
    }
}
pub use xbox::XboxController;

/// `frc::Alert` (a dashboard alert; the stand-in only keeps its text and whether it is active).
pub mod alert {
    /// `frc::Alert::AlertType`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum AlertType {
        Error,
        Warning,
        Info,
    }

    #[derive(Clone, Debug)]
    pub struct Alert {
        text: String,
        kind: AlertType,
        active: bool,
    }
    impl Alert {
        pub fn new(text: &str, kind: AlertType) -> Self {
            Alert {
                text: text.to_string(),
                kind,
                active: false,
            }
        }
        pub fn set(&mut self, active: bool) {
            self.active = active;
        }
        pub fn set_text(&mut self, text: &str) {
            self.text = text.to_string();
        }
        pub fn get(&self) -> bool {
            self.active
        }
        pub fn get_text(&self) -> &str {
            &self.text
        }
        pub fn get_type(&self) -> AlertType {
            self.kind
        }
    }
}
pub use alert::{Alert, AlertType};

/// `FRC_ReportWarning`: a warning on the Driver Station console.
pub fn report_warning(message: &str) {
    eprintln!("Warning: {message}");
}

/// `frc::FieldObject2d` (a Field2d object, e.g. Field2d::GetObject("AlignTarget")). The real one
/// publishes to NetworkTables; the stand-in keeps the poses.
#[derive(Clone, Debug, Default)]
pub struct FieldObject2d {
    name: String,
    poses: Vec<wpimath::Pose2d>,
}
impl FieldObject2d {
    pub fn new(name: &str) -> Self {
        FieldObject2d {
            name: name.to_string(),
            poses: Vec::new(),
        }
    }
    pub fn set_pose(&mut self, pose: wpimath::Pose2d) {
        self.poses.clear();
        self.poses.push(pose);
    }
    pub fn set_poses(&mut self, poses: &[wpimath::Pose2d]) {
        self.poses.clear();
        self.poses.extend_from_slice(poses);
    }
    pub fn get_poses(&self) -> &[wpimath::Pose2d] {
        &self.poses
    }
    pub fn name(&self) -> &str {
        &self.name
    }
}

/// `frc::AprilTagFieldLayout` (only the field size, which is all Vision reads).
pub mod apriltag {
    /// `frc::AprilTagField`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum AprilTagField {
        K2025ReefscapeWelded,
    }
    #[derive(Clone, Debug)]
    pub struct AprilTagFieldLayout {
        field_length: f64,
        field_width: f64,
    }
    impl AprilTagFieldLayout {
        /// `AprilTagFieldLayout::LoadField`. Stand-in: the field size of
        /// `2025-reefscape-welded.json` ("field": {"length": 17.548, "width": 8.052}).
        pub fn load_field(field: AprilTagField) -> Self {
            match field {
                AprilTagField::K2025ReefscapeWelded => AprilTagFieldLayout {
                    field_length: 17.548,
                    field_width: 8.052,
                },
            }
        }
        /// (m)
        pub fn get_field_length(&self) -> f64 {
            self.field_length
        }
        /// (m)
        pub fn get_field_width(&self) -> f64 {
            self.field_width
        }
    }
}

/// `frc::logging` (`src/main/include/logging/Logger.h`, `LoggedTracer.h`). The real values go to
/// the .wpilog file and NetworkTables; the stand-in only keeps the last value of each, so a test
/// can read it back (`Output::get`).
pub mod logging {
    /// One logged value under its full key (`logging::LogValue<T>`).
    #[derive(Clone, Debug)]
    pub struct LogValue<T> {
        key: String,
        last: Option<T>,
    }
    impl<T> LogValue<T> {
        /// `key`: the full key, e.g. "Pivot/position".
        pub fn new(key: &str) -> Self {
            LogValue {
                key: key.to_string(),
                last: None,
            }
        }
        pub fn set(&mut self, value: impl Into<T>) {
            self.last = Some(value.into());
        }
        pub fn key(&self) -> &str {
            &self.key
        }
        /// Stand-in: the last value set.
        pub fn get(&self) -> Option<&T> {
            self.last.as_ref()
        }
    }

    /// An output value ("RealOutputs/<key>"), the equivalent of Logger.recordOutput
    /// (`logging::Output<T>`).
    #[derive(Clone, Debug)]
    pub struct Output<T> {
        value: LogValue<T>,
    }
    impl<T> Output<T> {
        pub fn new(key: &str) -> Self {
            Output {
                value: LogValue::new(&format!("RealOutputs/{key}")),
            }
        }
        pub fn set(&mut self, value: impl Into<T>) {
            self.value.set(value);
        }
        pub fn key(&self) -> &str {
            self.value.key()
        }
        /// Stand-in: the last value set.
        pub fn get(&self) -> Option<&T> {
            self.value.get()
        }
    }

    /// `logging::LoggedTracer`: per-loop timing of each part of the loop.
    pub struct LoggedTracer;
    impl LoggedTracer {
        /// Records the time since the last record under `name`.
        pub fn record(_name: &str) {}
    }
}

/// The `phoenix6` crate's items this crate names.
pub mod phoenix6 {
    /// `phoenix6::configs`.
    pub mod configs {
        /// `phoenix6::configs::SoftwareLimitSwitchConfigs` (the fields JointSpec touches).
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        pub struct SoftwareLimitSwitchConfigs {
            pub forward_soft_limit_enable: bool,
            pub forward_soft_limit_threshold: f64,
            pub reverse_soft_limit_enable: bool,
            pub reverse_soft_limit_threshold: f64,
        }
        /// `phoenix6::configs::TalonFXConfiguration` (stand-in: only the soft limits; the real
        /// one carries every config group).
        #[derive(Clone, Copy, Debug, Default, PartialEq)]
        pub struct TalonFXConfiguration {
            pub software_limit_switch: SoftwareLimitSwitchConfigs,
        }
    }
    /// `phoenix6::swerve`.
    pub mod swerve {
        /// `phoenix6::swerve::DriveRequestType`.
        #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
        pub enum DriveRequestType {
            #[default]
            OpenLoopVoltage,
            Velocity,
        }
        /// `phoenix6::swerve::requests`.
        pub mod requests {
            use super::DriveRequestType;

            /// `phoenix6::swerve::requests::FieldCentric` (the fields DriverControls sets).
            #[derive(Clone, Copy, Debug, Default, PartialEq)]
            pub struct FieldCentric {
                /// (m/s)
                pub velocity_x: f64,
                pub velocity_y: f64,
                /// (rad/s)
                pub rotational_rate: f64,
                /// (m/s)
                pub deadband: f64,
                /// (rad/s)
                pub rotational_deadband: f64,
                pub drive_request_type: DriveRequestType,
            }
            impl FieldCentric {
                pub fn new() -> Self {
                    Self::default()
                }
            }
        }
    }
}
