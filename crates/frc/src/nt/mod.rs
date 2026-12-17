//! NetworkTables (`nt::`, ntcore 2026): topics, typed publishers and subscribers, entries, tables
//! and the data loggers that mirror topics into a `.wpilog`.
//!
//! This is ntcore's *local storage* (`LocalStorage.cpp`) in Rust: the instance's topics, their last
//! values, publishers, subscriber queues and data loggers, with ntcore's rules (a value of the wrong
//! type or older than the last one is ignored; a publisher's duplicate value is dropped; a new data
//! logger logs every matching topic's current value; a topic is reset when its last publisher goes
//! away unless it is retained).
//!
//! The default instance is thread-local (one per test thread). In simulation the store is all there
//! is: tests read what the robot published with [`NetworkTableInstance::get_entry`] or a
//! subscriber. On the roboRIO (feature `roborio`) every topic, publisher and value is also sent to
//! ntcore through its C API (`real.rs`), which serves it to dashboards, and values the dashboards
//! set come back into the store when a subscriber reads.

use std::cell::RefCell;
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::marker::PhantomData;

use wpilog::{DataLog, WpiStruct};

#[cfg(feature = "roborio")]
mod real;
#[cfg(feature = "roborio")]
use real as remote;

#[cfg(not(feature = "roborio"))]
mod remote {
    //! Simulation: no network, so nothing to forward.
    use super::{Kind, Value};
    pub(super) fn topic(_name: &str) -> u32 {
        0
    }
    pub(super) fn publish(_topic: u32, _kind: Kind, _type_str: &str, _props: &str) -> u32 {
        0
    }
    pub(super) fn unpublish(_pub: u32) {}
    pub(super) fn set(_pub: u32, _value: &Value, _time: i64) {}
    pub(super) fn set_default(_pub: u32, _value: &Value) {}
    pub(super) fn set_property(_topic: u32, _name: &str, _json: &str) {}
    pub(super) fn subscribe(
        _topic: u32,
        _kind: Kind,
        _type_str: &str,
        _options: &super::PubSubOptions,
    ) -> u32 {
        0
    }
    pub(super) fn unsubscribe(_sub: u32) {}
    pub(super) fn read_queue(_sub: u32) -> Vec<(Value, i64)> {
        Vec::new()
    }
    pub(super) fn start_server(_persist_filename: &str) {}
    pub(super) fn flush_local() {}
    pub(super) fn flush() {}
}

/// `nt::Now()`: the time NetworkTables stamps values with (µs). WPILib makes it the FPGA clock
/// (the simulated one in simulation).
pub fn now() -> i64 {
    crate::hal::get_fpga_time() as i64
}

// ---- Values --------------------------------------------------------------------------------

/// `NT_Type`: the kind of value a topic holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Kind {
    Unassigned,
    Boolean,
    Double,
    String,
    Raw,
    BooleanArray,
    DoubleArray,
    StringArray,
    Integer,
    Float,
    IntegerArray,
    FloatArray,
}

impl Kind {
    /// The default type string for this kind ("double", "int[]", ...).
    pub fn type_string(self) -> &'static str {
        match self {
            Kind::Unassigned => "",
            Kind::Boolean => "boolean",
            Kind::Double => "double",
            Kind::String => "string",
            Kind::Raw => "raw",
            Kind::BooleanArray => "boolean[]",
            Kind::DoubleArray => "double[]",
            Kind::StringArray => "string[]",
            Kind::Integer => "int",
            Kind::Float => "float",
            Kind::IntegerArray => "int[]",
            Kind::FloatArray => "float[]",
        }
    }

    /// The kind a type string carries (`nt::GetTypeFromString`; struct and other custom types are
    /// raw, "json" is a string).
    pub fn from_type_string(s: &str) -> Kind {
        match s {
            "" => Kind::Unassigned,
            "boolean" => Kind::Boolean,
            "double" => Kind::Double,
            "int" => Kind::Integer,
            "float" => Kind::Float,
            "string" | "json" => Kind::String,
            "boolean[]" => Kind::BooleanArray,
            "double[]" => Kind::DoubleArray,
            "int[]" => Kind::IntegerArray,
            "float[]" => Kind::FloatArray,
            "string[]" => Kind::StringArray,
            _ => Kind::Raw,
        }
    }
}

/// `nt::Value`: a NetworkTables value (without its timestamps; see [`TimestampedValue`]).
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    Boolean(bool),
    Integer(i64),
    Float(f32),
    Double(f64),
    String(String),
    Raw(Vec<u8>),
    BooleanArray(Vec<bool>),
    IntegerArray(Vec<i64>),
    FloatArray(Vec<f32>),
    DoubleArray(Vec<f64>),
    StringArray(Vec<String>),
}

impl Value {
    /// The value's kind.
    pub fn kind(&self) -> Kind {
        match self {
            Value::Boolean(_) => Kind::Boolean,
            Value::Integer(_) => Kind::Integer,
            Value::Float(_) => Kind::Float,
            Value::Double(_) => Kind::Double,
            Value::String(_) => Kind::String,
            Value::Raw(_) => Kind::Raw,
            Value::BooleanArray(_) => Kind::BooleanArray,
            Value::IntegerArray(_) => Kind::IntegerArray,
            Value::FloatArray(_) => Kind::FloatArray,
            Value::DoubleArray(_) => Kind::DoubleArray,
            Value::StringArray(_) => Kind::StringArray,
        }
    }
}

/// A value and the times it was set (`nt::Value::time()` / `server_time()`), µs.
#[derive(Clone, Debug, PartialEq)]
pub struct TimestampedValue {
    pub value: Value,
    pub time: i64,
    pub server_time: i64,
}

/// A typed value and its time (`nt::Timestamped<T>`).
#[derive(Clone, Debug, PartialEq)]
pub struct Timestamped<T> {
    pub time: i64,
    pub server_time: i64,
    pub value: T,
}

/// A Rust type a typed topic carries (`nt::DoubleTopic` ↔ `f64`, ...).
pub trait NtValue: Sized + Clone {
    /// The value kind.
    const KIND: Kind;
    /// Wraps the value.
    fn into_value(self) -> Value;
    /// Unwraps a value of this kind.
    fn from_value(v: &Value) -> Option<Self>;
}

macro_rules! nt_value {
    ($t:ty, $kind:ident) => {
        impl NtValue for $t {
            const KIND: Kind = Kind::$kind;
            fn into_value(self) -> Value {
                Value::$kind(self)
            }
            fn from_value(v: &Value) -> Option<Self> {
                match v {
                    Value::$kind(x) => Some(x.clone()),
                    _ => None,
                }
            }
        }
    };
}
nt_value!(bool, Boolean);
nt_value!(i64, Integer);
nt_value!(f32, Float);
nt_value!(f64, Double);
nt_value!(String, String);
nt_value!(Vec<u8>, Raw);
nt_value!(Vec<bool>, BooleanArray);
nt_value!(Vec<i64>, IntegerArray);
nt_value!(Vec<f32>, FloatArray);
nt_value!(Vec<f64>, DoubleArray);
nt_value!(Vec<String>, StringArray);

/// `nt::PubSubOptions` (the options this port honours).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PubSubOptions {
    /// How many values a subscriber keeps for `read_queue` (0 = the ntcore default: 20 with
    /// `send_all`, else 1). Older values are dropped.
    pub poll_storage: u32,
    /// How often the network sends changes, seconds (0 = the ntcore default, 0.1). Only the
    /// roboRIO's network side uses it.
    pub periodic: f64,
    /// Send every value over the network, not only the latest each period (and keep 20 by
    /// default).
    pub send_all: bool,
    /// Keep a publisher's duplicate values (they are dropped by default).
    pub keep_duplicates: bool,
    /// Don't queue values the publisher with this handle sets (SendableBuilder uses it so a
    /// property's setter doesn't see its own getter's values).
    pub exclude_publisher: Option<u32>,
}

// ---- The store ------------------------------------------------------------------------------

struct DataLogEntry {
    logger: u32,
    log: DataLog,
    entry: i32,
}

struct TopicData {
    name: String,
    kind: Kind,
    type_str: String,
    /// Property name -> JSON text, sorted by name (wpi::json objects are sorted maps).
    properties: BTreeMap<String, String>,
    last: Option<TimestampedValue>,
    local_publishers: usize,
    datalogs: Vec<DataLogEntry>,
    datalog_kind: Kind,
    remote: u32,
}

impl TopicData {
    fn properties_json(&self) -> String {
        let body: Vec<String> = self
            .properties
            .iter()
            .map(|(k, v)| format!("{}:{}", json_string(k), v))
            .collect();
        format!("{{{}}}", body.join(","))
    }
    fn retained(&self) -> bool {
        self.properties.get("retained").map(String::as_str) == Some("true")
    }
}

struct PublisherData {
    topic: usize,
    kind: Kind,
    options: PubSubOptions,
    remote: u32,
}

impl PubSubOptions {
    /// The subscriber queue length (`PubSubConfig`: pollStorage 0 means 20 with sendAll, else 1).
    fn queue_capacity(&self) -> usize {
        match self.poll_storage {
            0 if self.send_all => 20,
            0 => 1,
            n => n as usize,
        }
    }
}

struct SubscriberData {
    topic: usize,
    kind: Kind,
    options: PubSubOptions,
    queue: VecDeque<TimestampedValue>,
    remote: u32,
}

struct DataLoggerData {
    id: u32,
    log: DataLog,
    prefix: String,
    log_prefix: String,
}

struct ConnectionLoggerData {
    id: u32,
    log: DataLog,
    entry: i32,
}

#[derive(Default)]
struct Store {
    /// Bumped by `reset_instance`, so handles from before it do nothing.
    generation: u32,
    topics: Vec<TopicData>,
    by_name: HashMap<String, usize>,
    publishers: HashMap<u32, PublisherData>,
    subscribers: HashMap<u32, SubscriberData>,
    next_handle: u32,
    data_loggers: Vec<DataLoggerData>,
    connection_loggers: Vec<ConnectionLoggerData>,
    schemas: HashMap<String, u32>,
    server_started: bool,
}

thread_local! {
    static STORE: RefCell<Store> = RefCell::new(Store::default());
}

fn with_store<R>(f: impl FnOnce(&mut Store) -> R) -> R {
    STORE.with(|s| f(&mut s.borrow_mut()))
}

/// JSON string literal for `s`.
pub(crate) fn json_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// Splits a flat JSON object's text (`{"a":1,"b":"x"}`) into (key, value text) pairs. Enough for
/// the property objects this crate and WPILib write (no nested objects with commas in strings).
fn parse_flat_json_object(json: &str) -> Vec<(String, String)> {
    let s = json.trim();
    let Some(inner) = s.strip_prefix('{').and_then(|s| s.strip_suffix('}')) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let bytes = inner.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        // key
        while i < bytes.len() && bytes[i] != b'"' {
            i += 1;
        }
        if i >= bytes.len() {
            break;
        }
        let key_start = i + 1;
        i += 1;
        while i < bytes.len() && !(bytes[i] == b'"' && bytes[i - 1] != b'\\') {
            i += 1;
        }
        let key = inner[key_start..i].to_string();
        i += 1;
        while i < bytes.len() && bytes[i] != b':' {
            i += 1;
        }
        i += 1;
        // value up to the next top-level comma
        let value_start = i;
        let mut depth = 0i32;
        let mut in_str = false;
        while i < bytes.len() {
            let c = bytes[i];
            if in_str {
                if c == b'"' && bytes[i - 1] != b'\\' {
                    in_str = false;
                }
            } else if c == b'"' {
                in_str = true;
            } else if c == b'{' || c == b'[' {
                depth += 1;
            } else if c == b'}' || c == b']' {
                depth -= 1;
            } else if c == b',' && depth == 0 {
                break;
            }
            i += 1;
        }
        out.push((key, inner[value_start..i].trim().to_string()));
        i += 1;
    }
    out
}

/// The data log type for an NT type string (`int` is `int64` in a log).
fn log_type_string(type_str: &str) -> &str {
    match type_str {
        "int" => "int64",
        "int[]" => "int64[]",
        other => other,
    }
}

fn append_to_log(log: &DataLog, entry: i32, v: &TimestampedValue) {
    let t = v.time;
    match &v.value {
        Value::Boolean(b) => log.append_boolean(entry, *b, t),
        Value::Integer(x) => log.append_integer(entry, *x, t),
        Value::Float(x) => log.append_float(entry, *x, t),
        Value::Double(x) => log.append_double(entry, *x, t),
        Value::String(s) => log.append_string(entry, s, t),
        Value::Raw(r) => log.append_raw(entry, r, t),
        Value::BooleanArray(a) => log.append_boolean_array(entry, a, t),
        Value::IntegerArray(a) => log.append_integer_array(entry, a, t),
        Value::FloatArray(a) => log.append_float_array(entry, a, t),
        Value::DoubleArray(a) => log.append_double_array(entry, a, t),
        Value::StringArray(a) => log.append_string_array(entry, a, t),
    }
}

impl Store {
    fn handle(&mut self) -> u32 {
        self.next_handle += 1;
        self.next_handle
    }

    fn topic_index(&mut self, name: &str) -> usize {
        if let Some(&i) = self.by_name.get(name) {
            return i;
        }
        let i = self.topics.len();
        self.topics.push(TopicData {
            name: name.to_string(),
            kind: Kind::Unassigned,
            type_str: String::new(),
            properties: BTreeMap::new(),
            last: None,
            local_publishers: 0,
            datalogs: Vec::new(),
            datalog_kind: Kind::Unassigned,
            remote: remote::topic(name),
        });
        self.by_name.insert(name.to_string(), i);
        i
    }

    /// `DataLoggerData::Start`: starts the topic's entry in a logger's log.
    fn start_topic_log(topic: &mut TopicData, dl: &DataLoggerData, time: i64) {
        let suffix = topic.name.strip_prefix(dl.prefix.as_str()).unwrap_or("");
        let name = format!("{}{}", dl.log_prefix, suffix);
        let metadata = format!(
            "{{\"properties\":{},\"source\":\"NT\"}}",
            topic.properties_json()
        );
        let entry = dl
            .log
            .start(&name, log_type_string(&topic.type_str), &metadata, time);
        topic.datalogs.push(DataLogEntry {
            logger: dl.id,
            log: dl.log.clone(),
            entry,
        });
        topic.datalog_kind = topic.kind;
    }

    /// `NotifyTopic(NT_EVENT_PUBLISH)`: matching data loggers start logging the topic.
    fn on_publish(&mut self, ti: usize) {
        if self.data_loggers.is_empty() {
            return;
        }
        let time = now();
        let topic = &mut self.topics[ti];
        for dl in &self.data_loggers {
            if topic.name.starts_with(dl.prefix.as_str())
                && !topic.datalogs.iter().any(|d| d.logger == dl.id)
            {
                Self::start_topic_log(topic, dl, time);
            }
        }
    }

    /// The last local publisher went away: finish its log entries, and forget the topic's value,
    /// type and properties unless it is retained (`ResetIfDoesNotExist`).
    fn on_unpublish(&mut self, ti: usize) {
        let time = now();
        let topic = &mut self.topics[ti];
        for d in topic.datalogs.drain(..) {
            d.log.finish(d.entry, time);
        }
        if !topic.retained() {
            topic.last = None;
            topic.kind = Kind::Unassigned;
            topic.type_str.clear();
            topic.properties.clear();
        }
    }

    fn add_publisher(
        &mut self,
        ti: usize,
        kind: Kind,
        type_str: &str,
        properties: &str,
        options: PubSubOptions,
    ) -> u32 {
        let first = self.topics[ti].local_publishers == 0;
        {
            let topic = &mut self.topics[ti];
            if topic.kind == Kind::Unassigned {
                topic.kind = kind;
                topic.type_str = type_str.to_string();
            } else if topic.kind != kind || topic.type_str != type_str {
                crate::errors::report_warning(&format!(
                    "NT: type mismatch publishing '{}' as {} (it is {})",
                    topic.name, type_str, topic.type_str
                ));
            }
            if first {
                for (k, v) in parse_flat_json_object(properties) {
                    topic.properties.insert(k, v);
                }
            }
            topic.local_publishers += 1;
        }
        let topic_remote = self.topics[ti].remote;
        let r = remote::publish(topic_remote, kind, type_str, properties);
        let h = self.handle();
        self.publishers.insert(
            h,
            PublisherData {
                topic: ti,
                kind,
                options,
                remote: r,
            },
        );
        if first {
            self.on_publish(ti);
        }
        h
    }

    fn remove_publisher(&mut self, h: u32) {
        if let Some(p) = self.publishers.remove(&h) {
            remote::unpublish(p.remote);
            let topic = &mut self.topics[p.topic];
            topic.local_publishers = topic.local_publishers.saturating_sub(1);
            if topic.local_publishers == 0 {
                self.on_unpublish(p.topic);
            }
        }
    }

    fn add_subscriber(
        &mut self,
        ti: usize,
        kind: Kind,
        type_str: &str,
        options: PubSubOptions,
    ) -> u32 {
        let mut queue = VecDeque::new();
        // A new subscriber starts with the topic's current value.
        if let Some(last) = &self.topics[ti].last {
            if kind == Kind::Unassigned || last.value.kind() == kind {
                queue.push_back(last.clone());
            }
        }
        let r = remote::subscribe(self.topics[ti].remote, kind, type_str, &options);
        let h = self.handle();
        self.subscribers.insert(
            h,
            SubscriberData {
                topic: ti,
                kind,
                options,
                queue,
                remote: r,
            },
        );
        h
    }

    /// `LSImpl::SetValue`.
    fn set_value(
        &mut self,
        ti: usize,
        value: TimestampedValue,
        suppress_if_duplicate: bool,
        publisher: Option<u32>,
    ) -> bool {
        let topic = &mut self.topics[ti];
        let is_duplicate = topic.last.as_ref().map(|l| l.value == value.value) == Some(true);
        if topic.kind != Kind::Unassigned && topic.kind != value.value.kind() {
            return false;
        }
        // Make sure the value isn't older than the last one.
        let newer = match &topic.last {
            None => true,
            Some(l) => l.time == 0 || value.time >= l.time,
        };
        if newer && !(suppress_if_duplicate && is_duplicate) {
            if topic.kind == Kind::Unassigned {
                topic.kind = value.value.kind();
                topic.type_str = topic.kind.type_string().to_string();
            }
            if topic.datalog_kind == value.value.kind() {
                for d in &topic.datalogs {
                    append_to_log(&d.log, d.entry, &value);
                }
            }
            topic.last = Some(value.clone());
            for s in self.subscribers.values_mut() {
                if s.topic != ti {
                    continue;
                }
                if publisher.is_some() && s.options.exclude_publisher == publisher {
                    continue;
                }
                if s.kind != Kind::Unassigned && s.kind != value.value.kind() {
                    continue;
                }
                if s.queue.len() >= s.options.queue_capacity() {
                    s.queue.pop_front();
                }
                s.queue.push_back(value.clone());
            }
        }
        true
    }

    fn publisher_set(&mut self, h: u32, value: Value, time: i64) {
        let Some(p) = self.publishers.get(&h) else {
            return;
        };
        if value.kind() != p.kind {
            return;
        }
        let (ti, suppress, r) = (p.topic, !p.options.keep_duplicates, p.remote);
        let time = if time == 0 { now() } else { time };
        remote::set(r, &value, time);
        self.set_value(
            ti,
            TimestampedValue {
                value,
                time,
                server_time: 0,
            },
            suppress,
            Some(h),
        );
    }

    /// `SetDefaultEntryValue`: sets the value (with time 0) only if the topic has none.
    fn publisher_set_default(&mut self, h: u32, value: Value) {
        let Some(p) = self.publishers.get(&h) else {
            return;
        };
        let (ti, r) = (p.topic, p.remote);
        remote::set_default(r, &value);
        let topic = &self.topics[ti];
        if topic.last.is_none() && (topic.kind == Kind::Unassigned || topic.kind == value.kind()) {
            self.set_value(
                ti,
                TimestampedValue {
                    value,
                    time: 0,
                    server_time: 0,
                },
                false,
                Some(h),
            );
        }
    }

    /// On the roboRIO: values dashboards set arrive here when subscribers are read.
    fn poll_remote(&mut self) {
        if cfg!(not(feature = "roborio")) {
            return;
        }
        let subs: Vec<(usize, u32)> = self
            .subscribers
            .values()
            .filter(|s| s.remote != 0)
            .map(|s| (s.topic, s.remote))
            .collect();
        for (ti, r) in subs {
            for (value, time) in remote::read_queue(r) {
                self.set_value(
                    ti,
                    TimestampedValue {
                        value,
                        time,
                        server_time: time,
                    },
                    false,
                    None,
                );
            }
        }
    }
}

/// A handle into the thread-local store that is ignored after `reset_instance`.
#[derive(Debug)]
struct Handle {
    generation: u32,
    id: u32,
}

impl Handle {
    fn new(id: u32) -> Self {
        Handle {
            generation: with_store(|s| s.generation),
            id,
        }
    }
    /// Runs `f` on the store if this handle is still live. Also `None` when the thread's store
    /// is already destroyed: publishers held by other thread-locals (SmartDashboard's builders)
    /// are dropped at thread exit, after it may be gone.
    fn with<R>(&self, f: impl FnOnce(&mut Store, u32) -> R) -> Option<R> {
        STORE
            .try_with(|s| {
                let mut s = s.borrow_mut();
                if s.generation == self.generation {
                    Some(f(&mut s, self.id))
                } else {
                    None
                }
            })
            .ok()
            .flatten()
    }
}

// ---- Instance -------------------------------------------------------------------------------

/// `nt::NetworkTableInstance`: the (thread-local) default instance.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NetworkTableInstance;

/// `nt::GetDefaultInstance()`.
pub fn get_default_instance() -> NetworkTableInstance {
    NetworkTableInstance
}

/// `nt::ResetInstance`: destroys every topic, publisher, subscriber and data logger (their
/// handles stop doing anything), as the test harness does before each robot.
pub fn reset_instance(_inst: NetworkTableInstance) {
    with_store(|s| {
        let time = now();
        for t in &mut s.topics {
            for d in t.datalogs.drain(..) {
                d.log.finish(d.entry, time);
            }
        }
        for c in s.connection_loggers.drain(..) {
            c.log.finish(c.entry, time);
        }
        let generation = s.generation + 1;
        let server = s.server_started;
        *s = Store::default();
        s.generation = generation;
        s.server_started = server;
    });
}

/// A data logger started by [`NetworkTableInstance::start_entry_data_log`] (`NT_DataLogger`).
pub type DataLoggerHandle = u32;
/// A connection logger (`NT_ConnectionDataLogger`).
pub type ConnectionDataLoggerHandle = u32;

impl NetworkTableInstance {
    /// `NetworkTableInstance::GetDefault()`.
    pub fn get_default() -> Self {
        NetworkTableInstance
    }

    /// A topic by full name.
    pub fn get_topic(&self, name: &str) -> Topic {
        Topic::new(name)
    }
    /// `GetBooleanTopic`.
    pub fn get_boolean_topic(&self, name: &str) -> BooleanTopic {
        TypedTopic::new(name)
    }
    /// `GetIntegerTopic`.
    pub fn get_integer_topic(&self, name: &str) -> IntegerTopic {
        TypedTopic::new(name)
    }
    /// `GetFloatTopic`.
    pub fn get_float_topic(&self, name: &str) -> FloatTopic {
        TypedTopic::new(name)
    }
    /// `GetDoubleTopic`.
    pub fn get_double_topic(&self, name: &str) -> DoubleTopic {
        TypedTopic::new(name)
    }
    /// `GetStringTopic`.
    pub fn get_string_topic(&self, name: &str) -> StringTopic {
        TypedTopic::new(name)
    }
    /// `GetRawTopic`.
    pub fn get_raw_topic(&self, name: &str) -> RawTopic {
        TypedTopic::new(name)
    }
    /// `GetBooleanArrayTopic`.
    pub fn get_boolean_array_topic(&self, name: &str) -> BooleanArrayTopic {
        TypedTopic::new(name)
    }
    /// `GetIntegerArrayTopic`.
    pub fn get_integer_array_topic(&self, name: &str) -> IntegerArrayTopic {
        TypedTopic::new(name)
    }
    /// `GetFloatArrayTopic`.
    pub fn get_float_array_topic(&self, name: &str) -> FloatArrayTopic {
        TypedTopic::new(name)
    }
    /// `GetDoubleArrayTopic`.
    pub fn get_double_array_topic(&self, name: &str) -> DoubleArrayTopic {
        TypedTopic::new(name)
    }
    /// `GetStringArrayTopic`.
    pub fn get_string_array_topic(&self, name: &str) -> StringArrayTopic {
        TypedTopic::new(name)
    }
    /// `GetStructTopic<T>`.
    pub fn get_struct_topic<T: WpiStruct>(&self, name: &str) -> StructTopic<T> {
        StructTopic {
            topic: Topic::new(name),
            _t: PhantomData,
        }
    }
    /// `GetStructArrayTopic<T>`.
    pub fn get_struct_array_topic<T: WpiStruct>(&self, name: &str) -> StructArrayTopic<T> {
        StructArrayTopic {
            topic: Topic::new(name),
            _t: PhantomData,
        }
    }

    /// `GetTable`: "SmartDashboard" and "/SmartDashboard" are the same table.
    pub fn get_table(&self, key: &str) -> NetworkTable {
        if key.is_empty() || key == "/" {
            NetworkTable::new("")
        } else if key.starts_with('/') {
            NetworkTable::new(key)
        } else {
            NetworkTable::new(&format!("/{key}"))
        }
    }

    /// `GetEntry`: a generic entry on a topic by full name.
    pub fn get_entry(&self, name: &str) -> NetworkTableEntry {
        NetworkTableEntry::new(name)
    }

    /// The names of every topic that has a type (`GetTopics`), in creation order.
    pub fn get_topic_names(&self) -> Vec<String> {
        with_store(|s| {
            s.topics
                .iter()
                .filter(|t| t.kind != Kind::Unassigned)
                .map(|t| t.name.clone())
                .collect()
        })
    }

    /// `AddSchema`: publishes `/.schema/<name>` (retained, the schema as its raw value) once.
    pub fn add_schema(&self, name: &str, type_str: &str, schema: &[u8]) {
        let full = format!("/.schema/{name}");
        with_store(|s| {
            if s.schemas.contains_key(&full) {
                return;
            }
            let ti = s.topic_index(&full);
            let h = s.add_publisher(
                ti,
                Kind::Raw,
                type_str,
                "{\"retained\":true}",
                PubSubOptions::default(),
            );
            s.schemas.insert(full, h);
            s.publisher_set_default(h, Value::Raw(schema.to_vec()));
        });
    }

    /// `HasSchema`.
    pub fn has_schema(&self, name: &str) -> bool {
        with_store(|s| s.schemas.contains_key(&format!("/.schema/{name}")))
    }

    /// `AddStructSchema<T>`: the schemas of `T` and every struct it nests (nested first).
    pub fn add_struct_schema<T: WpiStruct>(&self) {
        let mut schemas: Vec<(String, String)> = Vec::new();
        wpilog::for_each_struct_schema::<T>(&mut |type_string, schema| {
            schemas.push((type_string.to_string(), schema.to_string()));
        });
        for (type_string, schema) in schemas {
            self.add_schema(&type_string, "structschema", schema.as_bytes());
        }
    }

    /// `StartEntryDataLog`: logs every topic whose name starts with `prefix` to `log`, under
    /// `log_prefix` + the rest of its name. Topics that already have a value log it now.
    pub fn start_entry_data_log(
        &self,
        log: &DataLog,
        prefix: &str,
        log_prefix: &str,
    ) -> DataLoggerHandle {
        with_store(|s| {
            let id = s.handle();
            let dl = DataLoggerData {
                id,
                log: log.clone(),
                prefix: prefix.to_string(),
                log_prefix: log_prefix.to_string(),
            };
            let time = now();
            for topic in s.topics.iter_mut() {
                if !topic.name.starts_with(prefix)
                    || topic.kind == Kind::Unassigned
                    || topic.type_str.is_empty()
                {
                    continue;
                }
                Store::start_topic_log(topic, &dl, time);
                if let Some(last) = &topic.last {
                    let d = topic.datalogs.last().unwrap();
                    append_to_log(&d.log, d.entry, last);
                }
            }
            s.data_loggers.push(dl);
            id
        })
    }

    /// `StopEntryDataLog`: finishes the logger's entries.
    pub fn stop_entry_data_log(logger: DataLoggerHandle) {
        with_store(|s| {
            let time = now();
            s.data_loggers.retain(|d| d.id != logger);
            for t in s.topics.iter_mut() {
                t.datalogs.retain(|d| {
                    if d.logger == logger {
                        d.log.finish(d.entry, time);
                        false
                    } else {
                        true
                    }
                });
            }
        });
    }

    /// `StartConnectionDataLog`: a "json" entry of client connections (none in simulation; on the
    /// roboRIO this port does not record connections either, see the crate notes).
    pub fn start_connection_data_log(
        &self,
        log: &DataLog,
        name: &str,
    ) -> ConnectionDataLoggerHandle {
        with_store(|s| {
            let id = s.handle();
            let entry = log.start(
                name,
                "json",
                "{\"schema\":\"NTConnectionInfo\",\"source\":\"NT\"}",
                now(),
            );
            s.connection_loggers.push(ConnectionLoggerData {
                id,
                log: log.clone(),
                entry,
            });
            id
        })
    }

    /// `StopConnectionDataLog`.
    pub fn stop_connection_data_log(logger: ConnectionDataLoggerHandle) {
        with_store(|s| {
            let time = now();
            s.connection_loggers.retain(|c| {
                if c.id == logger {
                    c.log.finish(c.entry, time);
                    false
                } else {
                    true
                }
            });
        });
    }

    /// `StartServer` (the robot is the NetworkTables server). On the roboRIO this starts ntcore's
    /// server with `persist_filename` for persistent values; in simulation there is no network.
    pub fn start_server(&self, persist_filename: &str) {
        let start = with_store(|s| {
            let first = !s.server_started;
            s.server_started = true;
            first
        });
        if start {
            remote::start_server(persist_filename);
        }
    }

    /// `FlushLocal`: makes local values visible to local subscribers right away (they already are
    /// here) and, on the roboRIO, to ntcore's local subscribers.
    pub fn flush_local(&self) {
        remote::flush_local();
    }

    /// `Flush`: sends pending values to the network now.
    pub fn flush(&self) {
        remote::flush();
    }
}

// ---- Topics ---------------------------------------------------------------------------------

/// `nt::Topic`: a topic by name (created on first use).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Topic {
    name: String,
}

impl Topic {
    fn new(name: &str) -> Self {
        with_store(|s| {
            s.topic_index(name);
        });
        Topic {
            name: name.to_string(),
        }
    }
    fn index(&self) -> usize {
        with_store(|s| s.topic_index(&self.name))
    }
    /// `GetName`.
    pub fn get_name(&self) -> &str {
        &self.name
    }
    /// `GetTypeString` ("" when nothing published it).
    pub fn get_type_string(&self) -> String {
        let i = self.index();
        with_store(|s| s.topics[i].type_str.clone())
    }
    /// `Exists`: something publishes it (or it is retained with a type).
    pub fn exists(&self) -> bool {
        let i = self.index();
        with_store(|s| {
            let t = &s.topics[i];
            t.local_publishers > 0 || (t.retained() && t.kind != Kind::Unassigned)
        })
    }
    /// `GetProperty`: the property's JSON text ("null" when unset).
    pub fn get_property(&self, name: &str) -> String {
        let i = self.index();
        with_store(|s| {
            s.topics[i]
                .properties
                .get(name)
                .cloned()
                .unwrap_or_else(|| "null".to_string())
        })
    }
    /// `GetProperties`: every property as a JSON object.
    pub fn get_properties(&self) -> String {
        let i = self.index();
        with_store(|s| s.topics[i].properties_json())
    }
    /// `SetProperty` (`json`: the value's JSON text).
    pub fn set_property(&self, name: &str, json: &str) {
        let i = self.index();
        with_store(|s| {
            let t = &mut s.topics[i];
            t.properties.insert(name.to_string(), json.to_string());
            let time = now();
            let md = format!(
                "{{\"properties\":{},\"source\":\"NT\"}}",
                t.properties_json()
            );
            for d in &t.datalogs {
                d.log.set_metadata(d.entry, &md, time);
            }
            remote::set_property(t.remote, name, json);
        });
    }
    /// `SetRetained`.
    pub fn set_retained(&self, retained: bool) {
        self.set_property("retained", if retained { "true" } else { "false" });
    }
    /// `SetPersistent`.
    pub fn set_persistent(&self, persistent: bool) {
        self.set_property("persistent", if persistent { "true" } else { "false" });
    }
    /// The topic's current value and its time (`GetEntryValue`), if it has one.
    pub fn get_last_value(&self) -> Option<TimestampedValue> {
        let i = self.index();
        with_store(|s| {
            s.poll_remote();
            s.topics[i].last.clone()
        })
    }
    /// `GenericPublish`/`PublishEx`: a publisher of any type string with properties (JSON object).
    pub fn generic_publish_ex(&self, type_str: &str, properties: &str) -> GenericPublisher {
        let i = self.index();
        let kind = Kind::from_type_string(type_str);
        let h = with_store(|s| {
            s.add_publisher(i, kind, type_str, properties, PubSubOptions::default())
        });
        GenericPublisher {
            handle: Handle::new(h),
        }
    }
}

/// A publisher of untyped values (`nt::GenericPublisher`).
#[derive(Debug)]
pub struct GenericPublisher {
    handle: Handle,
}

impl GenericPublisher {
    /// `Set(value, time)` (time 0 = now).
    pub fn set(&self, value: Value, time: i64) {
        self.handle.with(|s, h| s.publisher_set(h, value, time));
    }
    /// `SetDefault`.
    pub fn set_default(&self, value: Value) {
        self.handle.with(|s, h| s.publisher_set_default(h, value));
    }
}

impl Drop for GenericPublisher {
    fn drop(&mut self) {
        self.handle.with(|s, h| s.remove_publisher(h));
    }
}

/// A topic of one value type (`nt::DoubleTopic` and friends).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TypedTopic<T: NtValue> {
    topic: Topic,
    _t: PhantomData<T>,
}

/// `nt::BooleanTopic`.
pub type BooleanTopic = TypedTopic<bool>;
/// `nt::IntegerTopic`.
pub type IntegerTopic = TypedTopic<i64>;
/// `nt::FloatTopic`.
pub type FloatTopic = TypedTopic<f32>;
/// `nt::DoubleTopic`.
pub type DoubleTopic = TypedTopic<f64>;
/// `nt::StringTopic`.
pub type StringTopic = TypedTopic<String>;
/// `nt::RawTopic`.
pub type RawTopic = TypedTopic<Vec<u8>>;
/// `nt::BooleanArrayTopic`.
pub type BooleanArrayTopic = TypedTopic<Vec<bool>>;
/// `nt::IntegerArrayTopic`.
pub type IntegerArrayTopic = TypedTopic<Vec<i64>>;
/// `nt::FloatArrayTopic`.
pub type FloatArrayTopic = TypedTopic<Vec<f32>>;
/// `nt::DoubleArrayTopic`.
pub type DoubleArrayTopic = TypedTopic<Vec<f64>>;
/// `nt::StringArrayTopic`.
pub type StringArrayTopic = TypedTopic<Vec<String>>;

/// `nt::BooleanPublisher`.
pub type BooleanPublisher = Publisher<bool>;
/// `nt::IntegerPublisher`.
pub type IntegerPublisher = Publisher<i64>;
/// `nt::FloatPublisher`.
pub type FloatPublisher = Publisher<f32>;
/// `nt::DoublePublisher`.
pub type DoublePublisher = Publisher<f64>;
/// `nt::StringPublisher`.
pub type StringPublisher = Publisher<String>;
/// `nt::RawPublisher`.
pub type RawPublisher = Publisher<Vec<u8>>;
/// `nt::BooleanArrayPublisher`.
pub type BooleanArrayPublisher = Publisher<Vec<bool>>;
/// `nt::IntegerArrayPublisher`.
pub type IntegerArrayPublisher = Publisher<Vec<i64>>;
/// `nt::FloatArrayPublisher`.
pub type FloatArrayPublisher = Publisher<Vec<f32>>;
/// `nt::DoubleArrayPublisher`.
pub type DoubleArrayPublisher = Publisher<Vec<f64>>;
/// `nt::StringArrayPublisher`.
pub type StringArrayPublisher = Publisher<Vec<String>>;

/// `nt::BooleanSubscriber`.
pub type BooleanSubscriber = Subscriber<bool>;
/// `nt::IntegerSubscriber`.
pub type IntegerSubscriber = Subscriber<i64>;
/// `nt::FloatSubscriber`.
pub type FloatSubscriber = Subscriber<f32>;
/// `nt::DoubleSubscriber`.
pub type DoubleSubscriber = Subscriber<f64>;
/// `nt::StringSubscriber`.
pub type StringSubscriber = Subscriber<String>;
/// `nt::RawSubscriber`.
pub type RawSubscriber = Subscriber<Vec<u8>>;
/// `nt::BooleanArraySubscriber`.
pub type BooleanArraySubscriber = Subscriber<Vec<bool>>;
/// `nt::IntegerArraySubscriber`.
pub type IntegerArraySubscriber = Subscriber<Vec<i64>>;
/// `nt::FloatArraySubscriber`.
pub type FloatArraySubscriber = Subscriber<Vec<f32>>;
/// `nt::DoubleArraySubscriber`.
pub type DoubleArraySubscriber = Subscriber<Vec<f64>>;
/// `nt::StringArraySubscriber`.
pub type StringArraySubscriber = Subscriber<Vec<String>>;

impl<T: NtValue> TypedTopic<T> {
    /// The topic `name` (full path).
    pub fn new(name: &str) -> Self {
        TypedTopic {
            topic: Topic::new(name),
            _t: PhantomData,
        }
    }
    /// The untyped topic.
    pub fn get_topic(&self) -> &Topic {
        &self.topic
    }
    /// `Publish`.
    pub fn publish(&self) -> Publisher<T> {
        self.publish_ex(T::KIND.type_string(), "{}", PubSubOptions::default())
    }
    /// `Publish(options)`.
    pub fn publish_with_options(&self, options: PubSubOptions) -> Publisher<T> {
        self.publish_ex(T::KIND.type_string(), "{}", options)
    }
    /// `PublishEx(typeString, properties)`: e.g. a string topic of type "json", or with
    /// `{"SmartDashboard":"Field2d"}`.
    pub fn publish_ex(
        &self,
        type_str: &str,
        properties: &str,
        options: PubSubOptions,
    ) -> Publisher<T> {
        let i = self.topic.index();
        let h = with_store(|s| s.add_publisher(i, T::KIND, type_str, properties, options));
        Publisher {
            handle: Handle::new(h),
            topic: self.topic.clone(),
            _t: PhantomData,
        }
    }
    /// `Subscribe(defaultValue)`.
    pub fn subscribe(&self, default_value: T) -> Subscriber<T> {
        self.subscribe_with_options(default_value, PubSubOptions::default())
    }
    /// `Subscribe(defaultValue, options)`.
    pub fn subscribe_with_options(
        &self,
        default_value: T,
        options: PubSubOptions,
    ) -> Subscriber<T> {
        self.subscribe_ex(T::KIND.type_string(), default_value, options)
    }
    /// `SubscribeEx(typeString, defaultValue, options)`: subscribes with a custom type string
    /// (e.g. PhotonVision's raw "photonstruct:PhotonPipelineResult:<hash>"); ntcore only sends a
    /// subscriber values whose publisher has the same type string.
    pub fn subscribe_ex(
        &self,
        type_str: &str,
        default_value: T,
        options: PubSubOptions,
    ) -> Subscriber<T> {
        let i = self.topic.index();
        let h = with_store(|s| s.add_subscriber(i, T::KIND, type_str, options));
        Subscriber {
            handle: Handle::new(h),
            topic: self.topic.clone(),
            default: default_value,
        }
    }
}

/// A typed publisher (`nt::DoublePublisher` and friends). Dropping it unpublishes.
#[derive(Debug)]
pub struct Publisher<T: NtValue> {
    handle: Handle,
    topic: Topic,
    _t: PhantomData<T>,
}

impl<T: NtValue> Publisher<T> {
    /// `Set(value)`, stamped with [`now`].
    pub fn set(&self, value: impl Into<T>) {
        self.set_with_time(value, 0);
    }
    /// `Set(value, time)` (time 0 = now, µs).
    pub fn set_with_time(&self, value: impl Into<T>, time: i64) {
        let v = value.into().into_value();
        self.handle.with(|s, h| s.publisher_set(h, v, time));
    }
    /// `SetDefault`: the value until something sets one.
    pub fn set_default(&self, value: impl Into<T>) {
        let v = value.into().into_value();
        self.handle.with(|s, h| s.publisher_set_default(h, v));
    }
    /// `GetTopic`.
    pub fn get_topic(&self) -> &Topic {
        &self.topic
    }
    /// The publisher handle (for [`PubSubOptions::exclude_publisher`]).
    pub fn get_handle(&self) -> u32 {
        self.handle.id
    }
}

impl<T: NtValue> Drop for Publisher<T> {
    fn drop(&mut self) {
        self.handle.with(|s, h| s.remove_publisher(h));
    }
}

/// A typed subscriber (`nt::DoubleSubscriber` and friends).
#[derive(Debug)]
pub struct Subscriber<T: NtValue> {
    handle: Handle,
    topic: Topic,
    default: T,
}

impl<T: NtValue> Subscriber<T> {
    /// `Get()`: the topic's value, or the subscriber's default.
    pub fn get(&self) -> T {
        self.get_or(self.default.clone())
    }
    /// `Get(defaultValue)`.
    pub fn get_or(&self, default_value: T) -> T {
        self.get_atomic_or(default_value).value
    }
    /// `GetAtomic()`: the value with its time (time 0 when it is the default).
    pub fn get_atomic(&self) -> Timestamped<T> {
        self.get_atomic_or(self.default.clone())
    }
    fn get_atomic_or(&self, default_value: T) -> Timestamped<T> {
        let i = self.topic.index();
        let v = with_store(|s| {
            s.poll_remote();
            s.topics[i].last.clone()
        });
        match v.and_then(|tv| T::from_value(&tv.value).map(|x| (x, tv.time, tv.server_time))) {
            Some((value, time, server_time)) => Timestamped {
                time,
                server_time,
                value,
            },
            None => Timestamped {
                time: 0,
                server_time: 0,
                value: default_value,
            },
        }
    }
    /// `ReadQueue()`: every value set since the last read, oldest first.
    pub fn read_queue(&self) -> Vec<Timestamped<T>> {
        self.handle
            .with(|s, h| {
                s.poll_remote();
                let Some(sub) = s.subscribers.get_mut(&h) else {
                    return Vec::new();
                };
                sub.queue
                    .drain(..)
                    .filter_map(|tv| {
                        T::from_value(&tv.value).map(|value| Timestamped {
                            time: tv.time,
                            server_time: tv.server_time,
                            value,
                        })
                    })
                    .collect()
            })
            .unwrap_or_default()
    }
    /// `Exists`.
    pub fn exists(&self) -> bool {
        self.topic.exists()
    }
    /// `GetTopic`.
    pub fn get_topic(&self) -> &Topic {
        &self.topic
    }
}

impl<T: NtValue> Drop for Subscriber<T> {
    fn drop(&mut self) {
        self.handle.with(|s, h| {
            if let Some(sub) = s.subscribers.remove(&h) {
                remote::unsubscribe(sub.remote);
            }
        });
    }
}

// ---- Struct topics --------------------------------------------------------------------------

/// `nt::StructTopic<T>`: a raw topic of type "struct:<Name>" carrying `T` packed as WPILib does.
#[derive(Clone, Debug)]
pub struct StructTopic<T: WpiStruct> {
    topic: Topic,
    _t: PhantomData<T>,
}

impl<T: WpiStruct> StructTopic<T> {
    /// `Publish`: also publishes `T`'s schemas.
    pub fn publish(&self) -> StructPublisher<T> {
        NetworkTableInstance.add_struct_schema::<T>();
        let i = self.topic.index();
        let type_str = T::type_string();
        let h = with_store(|s| {
            s.add_publisher(i, Kind::Raw, &type_str, "{}", PubSubOptions::default())
        });
        StructPublisher {
            handle: Handle::new(h),
            _t: PhantomData,
        }
    }
    /// `Subscribe(defaultValue)`.
    pub fn subscribe(&self, default_value: T) -> StructSubscriber<T> {
        let i = self.topic.index();
        let type_str = T::type_string();
        let h = with_store(|s| s.add_subscriber(i, Kind::Raw, &type_str, PubSubOptions::default()));
        StructSubscriber {
            handle: Handle::new(h),
            topic: self.topic.clone(),
            default: default_value,
        }
    }
}

/// `nt::StructPublisher<T>`.
#[derive(Debug)]
pub struct StructPublisher<T: WpiStruct> {
    handle: Handle,
    _t: PhantomData<T>,
}

impl<T: WpiStruct> StructPublisher<T> {
    /// `Set(value)`.
    pub fn set(&self, value: &T) {
        self.set_with_time(value, 0);
    }
    /// `Set(value, time)`.
    pub fn set_with_time(&self, value: &T, time: i64) {
        let mut buf = Vec::with_capacity(T::SIZE);
        value.pack(&mut buf);
        self.handle
            .with(|s, h| s.publisher_set(h, Value::Raw(buf), time));
    }
    /// `SetDefault`.
    pub fn set_default(&self, value: &T) {
        let mut buf = Vec::with_capacity(T::SIZE);
        value.pack(&mut buf);
        self.handle
            .with(|s, h| s.publisher_set_default(h, Value::Raw(buf)));
    }
}

impl<T: WpiStruct> Drop for StructPublisher<T> {
    fn drop(&mut self) {
        self.handle.with(|s, h| s.remove_publisher(h));
    }
}

/// `nt::StructSubscriber<T>`.
#[derive(Debug)]
pub struct StructSubscriber<T: WpiStruct> {
    handle: Handle,
    topic: Topic,
    default: T,
}

impl<T: WpiStruct + Clone> StructSubscriber<T> {
    /// `Get()`.
    pub fn get(&self) -> T {
        let raw = self.topic.get_last_value();
        match raw {
            Some(TimestampedValue {
                value: Value::Raw(r),
                ..
            }) if r.len() >= T::SIZE => T::unpack(&r[..T::SIZE]),
            _ => self.default.clone(),
        }
    }
}

impl<T: WpiStruct> Drop for StructSubscriber<T> {
    fn drop(&mut self) {
        self.handle.with(|s, h| {
            if let Some(sub) = s.subscribers.remove(&h) {
                remote::unsubscribe(sub.remote);
            }
        });
    }
}

/// `nt::StructArrayTopic<T>`: a raw topic of type "struct:<Name>[]".
#[derive(Clone, Debug)]
pub struct StructArrayTopic<T: WpiStruct> {
    topic: Topic,
    _t: PhantomData<T>,
}

impl<T: WpiStruct> StructArrayTopic<T> {
    /// `Publish`: also publishes `T`'s schemas.
    pub fn publish(&self) -> StructArrayPublisher<T> {
        NetworkTableInstance.add_struct_schema::<T>();
        let i = self.topic.index();
        let type_str = format!("{}[]", T::type_string());
        let h = with_store(|s| {
            s.add_publisher(i, Kind::Raw, &type_str, "{}", PubSubOptions::default())
        });
        StructArrayPublisher {
            handle: Handle::new(h),
            _t: PhantomData,
        }
    }
    /// The topic.
    pub fn get_topic(&self) -> &Topic {
        &self.topic
    }
}

/// `nt::StructArrayPublisher<T>`.
#[derive(Debug)]
pub struct StructArrayPublisher<T: WpiStruct> {
    handle: Handle,
    _t: PhantomData<T>,
}

impl<T: WpiStruct> StructArrayPublisher<T> {
    /// `Set(values)`.
    pub fn set(&self, values: &[T]) {
        self.set_with_time(values, 0);
    }
    /// `Set(values, time)`.
    pub fn set_with_time(&self, values: &[T], time: i64) {
        let mut buf = Vec::with_capacity(values.len() * T::SIZE);
        wpilog::pack_array(values, &mut buf);
        self.handle
            .with(|s, h| s.publisher_set(h, Value::Raw(buf), time));
    }
    /// `SetDefault`.
    pub fn set_default(&self, values: &[T]) {
        let mut buf = Vec::with_capacity(values.len() * T::SIZE);
        wpilog::pack_array(values, &mut buf);
        self.handle
            .with(|s, h| s.publisher_set_default(h, Value::Raw(buf)));
    }
}

impl<T: WpiStruct> Drop for StructArrayPublisher<T> {
    fn drop(&mut self) {
        self.handle.with(|s, h| s.remove_publisher(h));
    }
}

// ---- Entries and tables ---------------------------------------------------------------------

/// `nt::NetworkTableEntry`: reads any value of a topic and publishes (with the value's own type)
/// on first set.
#[derive(Debug)]
pub struct NetworkTableEntry {
    sub: Handle,
    publisher: RefCell<Option<(Handle, Kind)>>,
    topic: Topic,
}

impl NetworkTableEntry {
    fn new(name: &str) -> Self {
        let topic = Topic::new(name);
        let i = topic.index();
        let h = with_store(|s| s.add_subscriber(i, Kind::Unassigned, "", PubSubOptions::default()));
        NetworkTableEntry {
            sub: Handle::new(h),
            publisher: RefCell::new(None),
            topic,
        }
    }

    /// `GetName`.
    pub fn get_name(&self) -> &str {
        self.topic.get_name()
    }
    /// `GetTopic`.
    pub fn get_topic(&self) -> &Topic {
        &self.topic
    }
    /// `Exists`: the topic has a value.
    pub fn exists(&self) -> bool {
        self.topic.get_last_value().is_some()
    }
    /// `GetValue`.
    pub fn get_value(&self) -> Option<TimestampedValue> {
        self.topic.get_last_value()
    }
    fn get_typed<T: NtValue>(&self, default_value: T) -> T {
        self.get_value()
            .and_then(|v| T::from_value(&v.value))
            .unwrap_or(default_value)
    }
    /// `GetBoolean(default)`.
    pub fn get_boolean(&self, default_value: bool) -> bool {
        self.get_typed(default_value)
    }
    /// `GetInteger(default)`.
    pub fn get_integer(&self, default_value: i64) -> i64 {
        self.get_typed(default_value)
    }
    /// `GetFloat(default)`.
    pub fn get_float(&self, default_value: f32) -> f32 {
        self.get_typed(default_value)
    }
    /// `GetDouble(default)`.
    pub fn get_double(&self, default_value: f64) -> f64 {
        self.get_typed(default_value)
    }
    /// `GetString(default)`.
    pub fn get_string(&self, default_value: &str) -> String {
        self.get_typed(default_value.to_string())
    }
    /// `GetRaw(default)`.
    pub fn get_raw(&self, default_value: &[u8]) -> Vec<u8> {
        self.get_typed(default_value.to_vec())
    }
    /// `GetBooleanArray(default)`.
    pub fn get_boolean_array(&self, default_value: &[bool]) -> Vec<bool> {
        self.get_typed(default_value.to_vec())
    }
    /// `GetIntegerArray(default)`.
    pub fn get_integer_array(&self, default_value: &[i64]) -> Vec<i64> {
        self.get_typed(default_value.to_vec())
    }
    /// `GetDoubleArray(default)`.
    pub fn get_double_array(&self, default_value: &[f64]) -> Vec<f64> {
        self.get_typed(default_value.to_vec())
    }
    /// `GetStringArray(default)`.
    pub fn get_string_array(&self, default_value: &[String]) -> Vec<String> {
        self.get_typed(default_value.to_vec())
    }
    /// `ReadQueue`: every value set since the last read.
    pub fn read_queue(&self) -> Vec<TimestampedValue> {
        self.sub
            .with(|s, h| {
                s.poll_remote();
                s.subscribers
                    .get_mut(&h)
                    .map(|sub| sub.queue.drain(..).collect())
                    .unwrap_or_default()
            })
            .unwrap_or_default()
    }

    fn publisher_for(&self, kind: Kind) -> Option<u32> {
        let mut p = self.publisher.borrow_mut();
        if p.is_none() {
            let i = self.topic.index();
            let h = with_store(|s| {
                let t = &s.topics[i];
                let type_str = if t.kind == kind {
                    t.type_str.clone()
                } else {
                    kind.type_string().to_string()
                };
                s.add_publisher(i, kind, &type_str, "{}", PubSubOptions::default())
            });
            *p = Some((Handle::new(h), kind));
        }
        p.as_ref().filter(|(_, k)| *k == kind).map(|(h, _)| h.id)
    }

    /// `SetValue(value)` (time 0 = now). False if the topic has another type.
    pub fn set_value(&self, value: Value, time: i64) -> bool {
        let Some(h) = self.publisher_for(value.kind()) else {
            return false;
        };
        let kind = value.kind();
        with_store(|s| {
            let i = s.publishers.get(&h).map(|p| p.topic);
            match i {
                Some(i) if s.topics[i].kind == kind || s.topics[i].kind == Kind::Unassigned => {
                    s.publisher_set(h, value, time);
                    true
                }
                _ => false,
            }
        })
    }
    /// `SetDefaultValue`.
    pub fn set_default_value(&self, value: Value) -> bool {
        let Some(h) = self.publisher_for(value.kind()) else {
            return false;
        };
        with_store(|s| s.publisher_set_default(h, value));
        true
    }
    /// `SetBoolean`.
    pub fn set_boolean(&self, value: bool) -> bool {
        self.set_value(Value::Boolean(value), 0)
    }
    /// `SetInteger`.
    pub fn set_integer(&self, value: i64) -> bool {
        self.set_value(Value::Integer(value), 0)
    }
    /// `SetDouble`.
    pub fn set_double(&self, value: f64) -> bool {
        self.set_value(Value::Double(value), 0)
    }
    /// `SetString`.
    pub fn set_string(&self, value: &str) -> bool {
        self.set_value(Value::String(value.to_string()), 0)
    }
    /// `SetBooleanArray`.
    pub fn set_boolean_array(&self, value: &[bool]) -> bool {
        self.set_value(Value::BooleanArray(value.to_vec()), 0)
    }
    /// `SetDoubleArray`.
    pub fn set_double_array(&self, value: &[f64]) -> bool {
        self.set_value(Value::DoubleArray(value.to_vec()), 0)
    }
    /// `SetStringArray`.
    pub fn set_string_array(&self, value: &[String]) -> bool {
        self.set_value(Value::StringArray(value.to_vec()), 0)
    }
    /// `SetDefaultString`.
    pub fn set_default_string(&self, value: &str) -> bool {
        self.set_default_value(Value::String(value.to_string()))
    }
    /// `SetDefaultDouble`.
    pub fn set_default_double(&self, value: f64) -> bool {
        self.set_default_value(Value::Double(value))
    }
    /// `SetDefaultBoolean`.
    pub fn set_default_boolean(&self, value: bool) -> bool {
        self.set_default_value(Value::Boolean(value))
    }
    /// `Unpublish`.
    pub fn unpublish(&self) {
        if let Some((h, _)) = self.publisher.borrow_mut().take() {
            h.with(|s, id| s.remove_publisher(id));
        }
    }
}

impl Drop for NetworkTableEntry {
    fn drop(&mut self) {
        self.unpublish();
        self.sub.with(|s, h| {
            if let Some(sub) = s.subscribers.remove(&h) {
                remote::unsubscribe(sub.remote);
            }
        });
    }
}

/// `nt::NetworkTable`: topics under a path ("/SmartDashboard").
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NetworkTable {
    path: String,
}

impl NetworkTable {
    fn new(path: &str) -> Self {
        NetworkTable {
            path: path.to_string(),
        }
    }
    /// `GetPath`.
    pub fn get_path(&self) -> &str {
        &self.path
    }
    fn key(&self, key: &str) -> String {
        format!("{}/{}", self.path, key)
    }
    /// `GetSubTable`.
    pub fn get_sub_table(&self, key: &str) -> NetworkTable {
        NetworkTable::new(&self.key(key))
    }
    /// `GetTopic`.
    pub fn get_topic(&self, key: &str) -> Topic {
        Topic::new(&self.key(key))
    }
    /// `GetEntry`.
    pub fn get_entry(&self, key: &str) -> NetworkTableEntry {
        NetworkTableEntry::new(&self.key(key))
    }
    /// `GetBooleanTopic`.
    pub fn get_boolean_topic(&self, key: &str) -> BooleanTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetIntegerTopic`.
    pub fn get_integer_topic(&self, key: &str) -> IntegerTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetFloatTopic`.
    pub fn get_float_topic(&self, key: &str) -> FloatTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetDoubleTopic`.
    pub fn get_double_topic(&self, key: &str) -> DoubleTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetStringTopic`.
    pub fn get_string_topic(&self, key: &str) -> StringTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetRawTopic`.
    pub fn get_raw_topic(&self, key: &str) -> RawTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetBooleanArrayTopic`.
    pub fn get_boolean_array_topic(&self, key: &str) -> BooleanArrayTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetIntegerArrayTopic`.
    pub fn get_integer_array_topic(&self, key: &str) -> IntegerArrayTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetFloatArrayTopic`.
    pub fn get_float_array_topic(&self, key: &str) -> FloatArrayTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetDoubleArrayTopic`.
    pub fn get_double_array_topic(&self, key: &str) -> DoubleArrayTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetStringArrayTopic`.
    pub fn get_string_array_topic(&self, key: &str) -> StringArrayTopic {
        TypedTopic::new(&self.key(key))
    }
    /// `GetStructTopic<T>`.
    pub fn get_struct_topic<T: WpiStruct>(&self, key: &str) -> StructTopic<T> {
        NetworkTableInstance.get_struct_topic(&self.key(key))
    }
    /// `GetStructArrayTopic<T>`.
    pub fn get_struct_array_topic<T: WpiStruct>(&self, key: &str) -> StructArrayTopic<T> {
        NetworkTableInstance.get_struct_array_topic(&self.key(key))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flat_json_objects_split_into_properties() {
        let p = parse_flat_json_object("{\"SmartDashboard\":\"Field2d\",\"retained\":true}");
        assert_eq!(
            p,
            vec![
                ("SmartDashboard".to_string(), "\"Field2d\"".to_string()),
                ("retained".to_string(), "true".to_string())
            ]
        );
        assert!(parse_flat_json_object("{}").is_empty());
    }

    #[test]
    fn json_strings_escape() {
        assert_eq!(json_string("a\"b\\c"), "\"a\\\"b\\\\c\"");
    }
}
