//! Logging that replaces AdvantageKit (which has no C++ version), ported from the robot's
//! `src/main/include/logging/Logger.h` and `LoggedTracer.h`.
//!
//! Every value goes to two places:
//!  - the on-robot .wpilog file (USB stick at /U/wpilogs, else /home/lvuser/wpilogs), written by
//!    the [`crate::data_log_manager`] log. Keys match what AdvantageKit wrote ("/RealOutputs/..."
//!    for outputs, "/<Subsystem>/<field>" for IO inputs), so existing AdvantageScope layouts work.
//!  - NetworkTables under "/AdvantageKit/...", like AdvantageKit's NT4Publisher. Publishing is
//!    skipped on a real robot while the FMS is attached (the old NT4PublisherNoFMS behaviour).
//!
//! Loop-time notes: entries are created once (members of the structs that log), so a loop does no
//! string building or map lookups. DataLog "update" only appends when a value changed.
//!
//! The logger's state is thread-local (one robot per test thread).

mod tracer;

use std::cell::RefCell;

use wpilog::{
    BooleanLogEntry, DataLog, DoubleArrayLogEntry, DoubleLogEntry, IntegerArrayLogEntry,
    IntegerLogEntry, StringLogEntry, StructArrayLogEntry, StructLogEntry,
};

pub use tracer::LoggedTracer;

use crate::nt::{self, NetworkTableInstance};

#[derive(Default)]
struct LoggerState {
    log: Option<DataLog>,
    nt_loggers: Vec<nt::DataLoggerHandle>,
    nt_connection_logger: Option<nt::ConnectionDataLoggerHandle>,
    nt_active: Option<bool>,
}

thread_local! {
    static STATE: RefCell<LoggerState> = RefCell::new(LoggerState::default());
}

/// `logging::Logger` (static functions).
pub struct Logger;

impl Logger {
    /// Starts file logging into `dir` (empty = no file, NetworkTables only). Call once, before
    /// anything creates log entries; entries made earlier only publish to NetworkTables.
    pub fn start(dir: &str) {
        if STATE.with(|s| s.borrow().log.is_some()) || dir.is_empty() {
            return;
        }
        let _ = std::fs::create_dir_all(dir);
        crate::data_log_manager::start(dir, "", 0.25);
        // Our values are written straight to the log; only mirror the NetworkTables data that
        // does not come from this logger (dashboard toggles, choosers, Mayhem telemetry).
        crate::data_log_manager::log_network_tables(false);
        let Some(log) = crate::data_log_manager::get_log() else {
            return;
        };
        let inst = NetworkTableInstance::get_default();
        let a = inst.start_entry_data_log(&log, "/SmartDashboard/", "NT:/SmartDashboard/");
        let b = inst.start_entry_data_log(&log, "/Mayhem/", "NT:/Mayhem/");
        let c = inst.start_connection_data_log(&log, "NTConnection");
        STATE.with(|s| {
            let mut s = s.borrow_mut();
            s.log = Some(log.clone());
            s.nt_loggers.push(a);
            s.nt_loggers.push(b);
            s.nt_connection_logger = Some(c);
        });
        // Driver Station state and joysticks (AdvantageKit logged these too).
        crate::driver_station::start_data_log(&log, true);
    }

    /// Call at the start of every robot loop.
    pub fn periodic() {
        // Same rule as the old NT4PublisherNoFMS: keep NetworkTables quiet on the field.
        let active = !(crate::robot_base::is_real() && crate::driver_station::is_fms_attached());
        STATE.with(|s| s.borrow_mut().nt_active = Some(active));
    }

    /// The data log, or None when file logging is off.
    pub fn get_log() -> Option<DataLog> {
        STATE.with(|s| s.borrow().log.clone())
    }

    /// True when values should also be published to NetworkTables this loop.
    pub fn nt_active() -> bool {
        STATE.with(|s| s.borrow().nt_active.unwrap_or(true))
    }

    /// Forces NetworkTables publishing on/off (tests).
    pub fn set_nt_active(active: bool) {
        STATE.with(|s| s.borrow_mut().nt_active = Some(active));
    }

    /// Writes a message to the log's "messages" entry and stdout.
    pub fn message(message: &str) {
        if Self::get_log().is_some() {
            crate::data_log_manager::log(message);
        } else {
            println!("{message}");
        }
    }

    /// The data log key of `key` ("/" + key).
    pub fn log_key(key: &str) -> String {
        format!("/{key}")
    }

    /// The NetworkTables key of `key` ("/AdvantageKit/" + key).
    pub fn nt_key(key: &str) -> String {
        format!("/AdvantageKit/{key}")
    }

    /// The NetworkTables instance values are published on.
    pub fn nt() -> NetworkTableInstance {
        NetworkTableInstance::get_default()
    }

    /// Stops mirroring NetworkTables into the log (what the C++ does at exit, before the log is
    /// destroyed).
    pub fn detach_network_tables_loggers() {
        let (loggers, conn) = STATE.with(|s| {
            let mut s = s.borrow_mut();
            (
                std::mem::take(&mut s.nt_loggers),
                s.nt_connection_logger.take(),
            )
        });
        for h in loggers {
            NetworkTableInstance::stop_entry_data_log(h);
        }
        if let Some(c) = conn {
            NetworkTableInstance::stop_connection_data_log(c);
        }
    }
}

/// A type a [`LogValue`] can log (`logging::detail::Traits<T>`): double, bool, int64, string,
/// double[], int64[], a WPILib struct (Pose2d, ChassisSpeeds, ...) or a `Vec` of one.
pub trait LogType: Clone {
    /// The data log entry (`wpi::log::DoubleLogEntry`, ...).
    type Entry;
    /// The NetworkTables publisher (`nt::DoublePublisher`, ...).
    type Pub;
    /// Starts the entry `key` in `log`.
    fn make_entry(log: &DataLog, key: &str) -> Self::Entry;
    /// Publishes the topic `key`.
    fn make_pub(key: &str) -> Self::Pub;
    /// `entry.Update(value)`: appends if it changed.
    fn update(entry: &mut Self::Entry, value: &Self);
    /// `pub.Set(value)`.
    fn publish(publisher: &Self::Pub, value: &Self);
}

macro_rules! log_type_scalar {
    ($t:ty, $entry:ty, $nt:ty, $topic:ident) => {
        impl LogType for $t {
            type Entry = $entry;
            type Pub = nt::Publisher<$nt>;
            fn make_entry(log: &DataLog, key: &str) -> Self::Entry {
                <$entry>::new(log, key)
            }
            fn make_pub(key: &str) -> Self::Pub {
                Logger::nt().$topic(key).publish()
            }
            fn update(entry: &mut Self::Entry, value: &Self) {
                entry.update(value.clone(), 0);
            }
            fn publish(publisher: &Self::Pub, value: &Self) {
                publisher.set(value.clone());
            }
        }
    };
}
log_type_scalar!(f64, DoubleLogEntry, f64, get_double_topic);
log_type_scalar!(bool, BooleanLogEntry, bool, get_boolean_topic);
log_type_scalar!(i64, IntegerLogEntry, i64, get_integer_topic);

impl LogType for String {
    type Entry = StringLogEntry;
    type Pub = nt::StringPublisher;
    fn make_entry(log: &DataLog, key: &str) -> Self::Entry {
        StringLogEntry::new(log, key)
    }
    fn make_pub(key: &str) -> Self::Pub {
        Logger::nt().get_string_topic(key).publish()
    }
    fn update(entry: &mut Self::Entry, value: &Self) {
        entry.update(value, 0);
    }
    fn publish(publisher: &Self::Pub, value: &Self) {
        publisher.set(value.as_str());
    }
}

impl LogType for Vec<f64> {
    type Entry = DoubleArrayLogEntry;
    type Pub = nt::DoubleArrayPublisher;
    fn make_entry(log: &DataLog, key: &str) -> Self::Entry {
        DoubleArrayLogEntry::new(log, key)
    }
    fn make_pub(key: &str) -> Self::Pub {
        Logger::nt().get_double_array_topic(key).publish()
    }
    fn update(entry: &mut Self::Entry, value: &Self) {
        entry.update(value, 0);
    }
    fn publish(publisher: &Self::Pub, value: &Self) {
        publisher.set(value.as_slice());
    }
}

impl LogType for Vec<i64> {
    type Entry = IntegerArrayLogEntry;
    type Pub = nt::IntegerArrayPublisher;
    fn make_entry(log: &DataLog, key: &str) -> Self::Entry {
        IntegerArrayLogEntry::new(log, key)
    }
    fn make_pub(key: &str) -> Self::Pub {
        Logger::nt().get_integer_array_topic(key).publish()
    }
    fn update(entry: &mut Self::Entry, value: &Self) {
        entry.update(value, 0);
    }
    fn publish(publisher: &Self::Pub, value: &Self) {
        publisher.set(value.as_slice());
    }
}

macro_rules! log_type_struct {
    ($($t:ty),* $(,)?) => {
        $(
            impl LogType for $t {
                type Entry = StructLogEntry<$t>;
                type Pub = nt::StructPublisher<$t>;
                fn make_entry(log: &DataLog, key: &str) -> Self::Entry {
                    StructLogEntry::new(log, key)
                }
                fn make_pub(key: &str) -> Self::Pub {
                    Logger::nt().get_struct_topic::<$t>(key).publish()
                }
                fn update(entry: &mut Self::Entry, value: &Self) {
                    entry.update(value, 0);
                }
                fn publish(publisher: &Self::Pub, value: &Self) {
                    publisher.set(value);
                }
            }

            impl LogType for Vec<$t> {
                type Entry = StructArrayLogEntry<$t>;
                type Pub = nt::StructArrayPublisher<$t>;
                fn make_entry(log: &DataLog, key: &str) -> Self::Entry {
                    StructArrayLogEntry::new(log, key)
                }
                fn make_pub(key: &str) -> Self::Pub {
                    Logger::nt().get_struct_array_topic::<$t>(key).publish()
                }
                fn update(entry: &mut Self::Entry, value: &Self) {
                    entry.update(value, 0);
                }
                fn publish(publisher: &Self::Pub, value: &Self) {
                    publisher.set(value);
                }
            }
        )*
    };
}
log_type_struct!(
    wpimath::Translation2d,
    wpimath::Rotation2d,
    wpimath::Pose2d,
    wpimath::Transform2d,
    wpimath::Twist2d,
    wpimath::ChassisSpeeds,
    wpimath::SwerveModuleState,
    wpimath::SwerveModulePosition,
    wpimath::Translation3d,
    wpimath::Quaternion,
    wpimath::Rotation3d,
    wpimath::Pose3d,
    wpimath::Transform3d,
);

/// One logged value (`logging::LogValue<T>`). Vector types are set from a slice, strings from a
/// `&str`.
pub struct LogValue<T: LogType> {
    key: String,
    entry: Option<T::Entry>,
    publisher: T::Pub,
    last: Option<T>,
}

impl<T: LogType> std::fmt::Debug for LogValue<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LogValue").field("key", &self.key).finish()
    }
}

impl<T: LogType> LogValue<T> {
    /// `key`: the full key, e.g. "RealOutputs/Superstructure/Goal" or "Pivot/position".
    pub fn new(key: &str) -> Self {
        let publisher = T::make_pub(&Logger::nt_key(key));
        let entry = Logger::get_log().map(|log| T::make_entry(&log, &Logger::log_key(key)));
        LogValue {
            key: key.to_string(),
            entry,
            publisher,
            last: None,
        }
    }

    /// `Set(value)`: to the log (if it changed) and to NetworkTables (when active).
    pub fn set(&mut self, value: impl Into<T>) {
        let v: T = value.into();
        if let Some(e) = &mut self.entry {
            T::update(e, &v);
        }
        if Logger::nt_active() {
            T::publish(&self.publisher, &v);
        }
        self.last = Some(v);
    }

    /// The full key.
    pub fn key(&self) -> &str {
        &self.key
    }

    /// The last value set (for tests).
    pub fn get(&self) -> Option<&T> {
        self.last.as_ref()
    }
}

/// An output value ("RealOutputs/<key>"), the equivalent of Logger.recordOutput
/// (`logging::Output<T>`).
pub struct Output<T: LogType> {
    value: LogValue<T>,
}

impl<T: LogType> std::fmt::Debug for Output<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Output")
            .field("key", &self.value.key)
            .finish()
    }
}

impl<T: LogType> Output<T> {
    /// The output `key` (logged as "RealOutputs/<key>").
    pub fn new(key: &str) -> Self {
        Output {
            value: LogValue::new(&format!("RealOutputs/{key}")),
        }
    }
    /// `Set(value)`.
    pub fn set(&mut self, value: impl Into<T>) {
        self.value.set(value);
    }
    /// The full key ("RealOutputs/...").
    pub fn key(&self) -> &str {
        self.value.key()
    }
    /// The last value set (for tests).
    pub fn get(&self) -> Option<&T> {
        self.value.get()
    }
}

type DoubleField<I> = (Box<dyn Fn(&I) -> f64>, LogValue<f64>);
type BoolField<I> = (Box<dyn Fn(&I) -> bool>, LogValue<bool>);
type ArrayField<I> = (Box<dyn Fn(&I) -> Vec<f64>>, LogValue<Vec<f64>>);

/// Logs a subsystem's IO inputs (the equivalent of Logger.processInputs). Register each field once
/// with an accessor; [`InputsLogger::publish`] then logs the current values of an inputs struct
/// under "<prefix>/<name>": the doubles, then the bools, then the arrays (the C++ order).
///
/// (The C++ registers pointers to the fields; Rust registers how to read them.)
pub struct InputsLogger<I> {
    prefix: String,
    doubles: Vec<DoubleField<I>>,
    bools: Vec<BoolField<I>>,
    arrays: Vec<ArrayField<I>>,
}

impl<I> std::fmt::Debug for InputsLogger<I> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("InputsLogger")
            .field("prefix", &self.prefix)
            .finish()
    }
}

impl<I> InputsLogger<I> {
    /// Inputs logged under `prefix` ("Pivot", "EndEffector", ...).
    pub fn new(prefix: &str) -> Self {
        InputsLogger {
            prefix: prefix.to_string(),
            doubles: Vec::new(),
            bools: Vec::new(),
            arrays: Vec::new(),
        }
    }
    fn key(&self, name: &str) -> String {
        format!("{}/{}", self.prefix, name)
    }
    /// `Add(name, const double*)`.
    pub fn add_double(&mut self, name: &str, get: impl Fn(&I) -> f64 + 'static) {
        let v = LogValue::new(&self.key(name));
        self.doubles.push((Box::new(get), v));
    }
    /// `Add(name, const bool*)`.
    pub fn add_bool(&mut self, name: &str, get: impl Fn(&I) -> bool + 'static) {
        let v = LogValue::new(&self.key(name));
        self.bools.push((Box::new(get), v));
    }
    /// `Add(name, std::span<const double>)`.
    pub fn add_array(&mut self, name: &str, get: impl Fn(&I) -> Vec<f64> + 'static) {
        let v = LogValue::new(&self.key(name));
        self.arrays.push((Box::new(get), v));
    }
    /// `Publish()`: logs `inputs`' current values.
    pub fn publish(&mut self, inputs: &I) {
        for (get, entry) in &mut self.doubles {
            entry.set(get(inputs));
        }
        for (get, entry) in &mut self.bools {
            entry.set(get(inputs));
        }
        for (get, entry) in &mut self.arrays {
            entry.set(get(inputs));
        }
    }
}
