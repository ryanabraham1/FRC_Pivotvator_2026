//! `frc::TimedRobot` / `frc::IterativeRobotBase` / `frc::RobotBase`: the robot loop.
//!
//! The robot program implements [`TimedRobot`] (the C++ virtual methods; every one has WPILib's
//! default). The framework state that the C++ base classes hold is a separate
//! [`TimedRobotBase`], so a test harness can own both and run one loop at a time with
//! [`TimedRobotBase::loop_func`] (C++ `IterativeRobotBase::LoopFunc`), while a real robot calls
//! [`start_robot`], which runs `StartCompetition`'s 20 ms notifier loop forever.

use std::cell::{Cell, RefCell};

use crate::errors::{err, report_error};
use crate::nt::{BooleanPublisher, NetworkTableInstance};
use crate::{driver_station, hal, robot_base, smart_dashboard, watchdog::Watchdog};

thread_local! {
    static FIRST_RUN: RefCell<[bool; 6]> = const { RefCell::new([true; 6]) };
    static LIVE_WINDOW: RefCell<Option<BooleanPublisher>> = const { RefCell::new(None) };
    static BASE_CONSTRUCTED: Cell<bool> = const { Cell::new(false) };
}

/// The "Default XxxPeriodic() method... Override me!" message, once per method (per thread).
fn override_me(index: usize, name: &str) {
    let first = FIRST_RUN.with(|f| std::mem::replace(&mut f.borrow_mut()[index], false));
    if first {
        println!("Default {name}() method... Override me!");
    }
}

/// The robot program's callbacks (the virtual methods of `frc::IterativeRobotBase`). The
/// defaults are WPILib's: empty, except the periodic ones, which print "Override me!" once.
pub trait TimedRobot {
    /// Robot-wide initialization (called once by `StartCompetition`, before the loop).
    fn robot_init(&mut self) {}
    /// Called once when the Driver Station first connects.
    fn driver_station_connected(&mut self) {}
    /// Simulation-only initialization (after `robot_init`).
    fn simulation_init(&mut self) {}
    /// On entering disabled mode.
    fn disabled_init(&mut self) {}
    /// On entering autonomous mode.
    fn autonomous_init(&mut self) {}
    /// On entering teleop mode.
    fn teleop_init(&mut self) {}
    /// On entering test mode.
    fn test_init(&mut self) {}
    /// Every loop, in every mode (after the mode's periodic).
    fn robot_periodic(&mut self) {
        override_me(0, "RobotPeriodic");
    }
    /// Every loop in simulation (after `robot_periodic` and the dashboards).
    fn simulation_periodic(&mut self) {
        override_me(1, "SimulationPeriodic");
    }
    /// Every loop while disabled.
    fn disabled_periodic(&mut self) {
        override_me(2, "DisabledPeriodic");
    }
    /// Every loop in autonomous.
    fn autonomous_periodic(&mut self) {
        override_me(3, "AutonomousPeriodic");
    }
    /// Every loop in teleop.
    fn teleop_periodic(&mut self) {
        override_me(4, "TeleopPeriodic");
    }
    /// Every loop in test.
    fn test_periodic(&mut self) {
        override_me(5, "TestPeriodic");
    }
    /// On leaving disabled mode.
    fn disabled_exit(&mut self) {}
    /// On leaving autonomous mode.
    fn autonomous_exit(&mut self) {}
    /// On leaving teleop mode.
    fn teleop_exit(&mut self) {}
    /// On leaving test mode.
    fn test_exit(&mut self) {}
}

/// `IterativeRobotBase::Mode`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Mode {
    #[default]
    None,
    Disabled,
    Autonomous,
    Teleop,
    Test,
}

/// What the `frc::RobotBase` constructor does: start the NetworkTables server (with the
/// persistent-values file on a robot) and publish LiveWindow's status ("LW Enabled" = false).
pub fn robot_base_init() {
    let inst = NetworkTableInstance::get_default();
    if robot_base::is_real() {
        inst.start_server("/home/lvuser/networktables.json");
    } else {
        inst.start_server("networktables.json");
    }
    // LiveWindow::SetEnabled(false): its instance publishes the status on creation.
    LIVE_WINDOW.with(|lw| {
        let mut lw = lw.borrow_mut();
        if lw.is_none() {
            let p = inst
                .get_table("LiveWindow")
                .get_sub_table(".status")
                .get_boolean_topic("LW Enabled")
                .publish();
            p.set(false);
            *lw = Some(p);
        }
    });
    BASE_CONSTRUCTED.with(|b| b.set(true));
}

/// A periodic callback (`TimedRobot::Callback`): times in µs on the FPGA clock.
struct Callback {
    func: Box<dyn FnMut()>,
    period: u64,
    expiration_time: u64,
}

/// The framework half of a timed robot: `RobotBase` + `IterativeRobotBase` + `TimedRobot` state.
pub struct TimedRobotBase {
    period: f64,
    last_mode: Mode,
    called_ds_connected: bool,
    nt_flush_enabled: bool,
    lw_enabled_in_test: bool,
    watchdog: Watchdog,
    start_time: u64,
    callbacks: Vec<Callback>,
    notifier: Option<hal::Notifier>,
}

impl std::fmt::Debug for TimedRobotBase {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TimedRobotBase")
            .field("period", &self.period)
            .field("last_mode", &self.last_mode)
            .finish()
    }
}

impl TimedRobotBase {
    /// `TimedRobot::kDefaultPeriod` (s).
    pub const DEFAULT_PERIOD: f64 = 0.02;

    /// The base of a robot whose loop runs every `period` seconds (`TimedRobot(period)`): runs
    /// the `RobotBase` constructor's work (NetworkTables server, LiveWindow status) and notes the
    /// start time. Construct it before the robot (C++ base classes are constructed first).
    pub fn new(period: f64) -> Self {
        robot_base_init();
        let start_time = hal::get_fpga_time();
        TimedRobotBase {
            period,
            last_mode: Mode::None,
            called_ds_connected: false,
            nt_flush_enabled: true,
            lw_enabled_in_test: false,
            watchdog: Watchdog::new(period),
            start_time,
            callbacks: Vec::new(),
            notifier: None,
        }
    }

    /// `GetPeriod` (s).
    pub fn get_period(&self) -> f64 {
        self.period
    }

    /// `SetNetworkTablesFlushEnabled`: flush NetworkTables at the end of every loop (default on).
    pub fn set_network_tables_flush_enabled(&mut self, enabled: bool) {
        self.nt_flush_enabled = enabled;
    }

    /// `EnableLiveWindowInTest`.
    pub fn enable_live_window_in_test(&mut self, test_lw: bool) {
        if driver_station::is_test_enabled() {
            report_error(
                err::INCOMPATIBLE_MODE,
                "",
                "Can't configure test mode while in test mode!",
            );
            return;
        }
        self.lw_enabled_in_test = test_lw;
    }

    /// `IsLiveWindowEnabledInTest`.
    pub fn is_live_window_enabled_in_test(&self) -> bool {
        self.lw_enabled_in_test
    }

    /// `PrintWatchdogEpochs`.
    pub fn print_watchdog_epochs(&mut self) {
        self.watchdog.print_epochs();
    }

    /// `IterativeRobotBase::LoopFunc`: one robot loop. Refreshes the Driver Station data, picks
    /// the mode from its control word (disabled unless enabled with the DS attached), calls
    /// `driver_station_connected` the first time the DS is attached, on a mode change the old
    /// mode's exit and the new mode's init, then the mode's periodic, `robot_periodic`,
    /// SmartDashboard's update and (in simulation) `simulation_periodic`, and flushes
    /// NetworkTables.
    pub fn loop_func(&mut self, robot: &mut dyn TimedRobot) {
        driver_station::refresh_data();
        self.watchdog.reset();

        // Get current mode
        let word = hal::get_control_word();
        let mode = if !(word.enabled && word.ds_attached) {
            Mode::Disabled
        } else if word.autonomous {
            Mode::Autonomous
        } else if !(word.autonomous || word.test) {
            Mode::Teleop
        } else if word.test {
            Mode::Test
        } else {
            Mode::None
        };

        if !self.called_ds_connected && word.ds_attached {
            self.called_ds_connected = true;
            robot.driver_station_connected();
        }

        // If mode changed, call mode exit and entry functions
        if self.last_mode != mode {
            // Call last mode's exit function
            match self.last_mode {
                Mode::Disabled => robot.disabled_exit(),
                Mode::Autonomous => robot.autonomous_exit(),
                Mode::Teleop => robot.teleop_exit(),
                Mode::Test => robot.test_exit(),
                Mode::None => {}
            }
            // Call current mode's entry function
            match mode {
                Mode::Disabled => {
                    robot.disabled_init();
                    self.watchdog.add_epoch("DisabledInit()");
                }
                Mode::Autonomous => {
                    robot.autonomous_init();
                    self.watchdog.add_epoch("AutonomousInit()");
                }
                Mode::Teleop => {
                    robot.teleop_init();
                    self.watchdog.add_epoch("TeleopInit()");
                }
                Mode::Test => {
                    robot.test_init();
                    self.watchdog.add_epoch("TestInit()");
                }
                Mode::None => {}
            }
            self.last_mode = mode;
        }

        // Call the appropriate function depending upon the current robot mode
        match mode {
            Mode::Disabled => {
                hal::observe_user_program_disabled();
                robot.disabled_periodic();
                self.watchdog.add_epoch("DisabledPeriodic()");
            }
            Mode::Autonomous => {
                hal::observe_user_program_autonomous();
                robot.autonomous_periodic();
                self.watchdog.add_epoch("AutonomousPeriodic()");
            }
            Mode::Teleop => {
                hal::observe_user_program_teleop();
                robot.teleop_periodic();
                self.watchdog.add_epoch("TeleopPeriodic()");
            }
            Mode::Test => {
                hal::observe_user_program_test();
                robot.test_periodic();
                self.watchdog.add_epoch("TestPeriodic()");
            }
            Mode::None => {}
        }

        robot.robot_periodic();
        self.watchdog.add_epoch("RobotPeriodic()");

        smart_dashboard::update_values();
        self.watchdog.add_epoch("SmartDashboard::UpdateValues()");
        // LiveWindow::UpdateValues() and Shuffleboard::Update() do nothing for this robot
        // (LiveWindow is off, no Shuffleboard layouts).
        self.watchdog.add_epoch("LiveWindow::UpdateValues()");
        self.watchdog.add_epoch("Shuffleboard::Update()");

        if robot_base::is_simulation() {
            robot.simulation_periodic();
            self.watchdog.add_epoch("SimulationPeriodic()");
        }

        let overrun = self.watchdog.disable();
        if overrun {
            // The C++ watchdog calls PrintLoopOverrunMessage when the period runs out.
            report_error(
                err::ERROR,
                "",
                &format!("Loop time of {:.6}s overrun", self.period),
            );
        }

        // Flush NetworkTables
        if self.nt_flush_enabled {
            NetworkTableInstance::get_default().flush_local();
        }

        // Warn on loop time overruns
        if self.watchdog.is_expired() {
            self.watchdog.print_epochs();
        }
    }

    /// `AddPeriodic(callback, period, offset)`: another callback on the main loop's timer
    /// (`period` and `offset` in seconds).
    pub fn add_periodic(&mut self, func: impl FnMut() + 'static, period: f64, offset: f64) {
        let period_us = (period * 1e6) as u64;
        let offset_us = (offset * 1e6) as u64;
        let now = hal::get_fpga_time();
        let expiration_time = self.start_time
            + offset_us
            + period_us
            + (now - self.start_time) / period_us * period_us;
        self.callbacks.push(Callback {
            func: Box::new(func),
            period: period_us,
            expiration_time,
        });
    }

    /// `TimedRobot::StartCompetition`: `robot_init`, `simulation_init` (in simulation), "Robot
    /// program startup complete", then the loop every period on the FPGA clock until
    /// [`TimedRobotBase::end_competition`].
    pub fn start_competition(&mut self, robot: &mut dyn TimedRobot) {
        robot.robot_init();
        if robot_base::is_simulation() {
            robot.simulation_init();
        }
        // Tell the DS that the robot is ready to be enabled
        println!("\n********** Robot program startup complete **********");
        hal::observe_user_program_starting();

        let period_us = (self.period * 1e6) as u64;
        let now = hal::get_fpga_time();
        // The main loop is callback 0 (TimedRobot's constructor adds it first).
        let mut loop_expiration =
            self.start_time + period_us + (now - self.start_time) / period_us * period_us;
        let mut notifier = self
            .notifier
            .take()
            .unwrap_or_else(|| hal::Notifier::new("TimedRobot"));
        loop {
            // The earliest callback.
            let mut next = loop_expiration;
            for c in &self.callbacks {
                next = next.min(c.expiration_time);
            }
            notifier.update_alarm(next);
            let current_time = notifier.wait_for_alarm();
            if current_time == 0 {
                break;
            }
            if loop_expiration <= current_time {
                self.loop_func(robot);
                // Increment the expiration time by the number of full periods it's behind plus
                // one to avoid rapid repeat fires from a large loop overrun.
                loop_expiration +=
                    period_us + (current_time - loop_expiration) / period_us * period_us;
            }
            for c in &mut self.callbacks {
                if c.expiration_time <= current_time {
                    (c.func)();
                    c.expiration_time +=
                        c.period + (current_time - c.expiration_time) / c.period * c.period;
                }
            }
        }
        self.notifier = Some(notifier);
    }

    /// `TimedRobot::EndCompetition`: stops the loop.
    pub fn end_competition(&mut self) {
        if let Some(n) = &mut self.notifier {
            n.stop();
        }
    }
}

/// `frc::StartRobot<Robot>()`: initializes the HAL, constructs the framework base and then the
/// robot (`make`), and runs `StartCompetition`. Returns when the competition ends (never on a
/// robot).
pub fn start_robot<R: TimedRobot>(make: impl FnOnce() -> R) -> i32 {
    // RunHALInitialization
    if !hal::initialize(500, 0) {
        eprintln!("FATAL ERROR: HAL could not be initialized");
        return -1;
    }
    // Usage reporting has no Rust language code; this reports the framework as C++
    // (kResourceType_Language, kLanguage_CPlusPlus), which is what it emulates.
    hal::report(2, 2, 0, "");
    println!("\n********** Robot program starting **********");
    let mut base = TimedRobotBase::new(TimedRobotBase::DEFAULT_PERIOD);
    let mut robot = make();
    base.start_competition(&mut robot);
    0
}
