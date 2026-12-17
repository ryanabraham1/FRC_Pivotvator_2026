//! The `.wpilog` writer: `wpi::log::DataLog` and its typed entries (`DoubleLogEntry`, ...).
//!
//! WPILib writes from a background thread (DataLogBackgroundWriter); here records are encoded into
//! an in-memory buffer by the caller and written to the file when the buffer passes 64 KiB, when
//! the flush period (default 0.25 s, as WPILib) has passed since the last write, on
//! [`DataLog::flush`], and when the log is dropped. The bytes in the file are the same.

use std::collections::HashMap;
use std::fs::File;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};
use std::time::{Duration, Instant};

use crate::control;
use crate::structs::{for_each_struct_schema, WpiStruct};

/// The clock a log stamps records with when they are given timestamp 0 ("now"), in microseconds.
/// WPILib uses `wpi::Now()`, which the HAL points at the FPGA clock; `frc` sets this to its
/// FPGA time so records line up with the robot's (possibly simulated, stepped) clock.
pub type TimeSource = Arc<dyn Fn() -> i64 + Send + Sync>;

/// Microseconds on a monotonic clock since it was first read (the default [`TimeSource`]).
pub fn default_now() -> i64 {
    static START: OnceLock<Instant> = OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_micros() as i64
}

/// Bytes buffered before they are written out.
const FLUSH_BYTES: usize = 64 * 1024;

enum Sink {
    File {
        dir: PathBuf,
        filename: String,
        file: File,
    },
    Memory(Vec<u8>),
}

struct EntryInfo {
    id: i32,
    type_name: String,
}

struct EntryIdInfo {
    count: u32,
}

struct Inner {
    buf: Vec<u8>,
    sink: Sink,
    entries: HashMap<String, EntryInfo>,
    entry_ids: HashMap<i32, EntryIdInfo>,
    last_id: i32,
    active: bool,
    paused: bool,
    now: TimeSource,
    period: Duration,
    last_write: Instant,
}

/// A data log (`wpi::log::DataLog`). Cheap to clone: clones share the same log, so entries can
/// keep a handle to it. Thread-safe.
#[derive(Clone)]
pub struct DataLog {
    inner: Arc<Mutex<Inner>>,
}

impl std::fmt::Debug for DataLog {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DataLog")
            .field("path", &self.path())
            .finish()
    }
}

fn write_var_int(buf: &mut Vec<u8>, mut val: u64) -> u8 {
    let mut len = 0u8;
    loop {
        buf.push((val & 0xff) as u8);
        len += 1;
        val >>= 8;
        if val == 0 {
            return len;
        }
    }
}

impl Inner {
    fn new(sink: Sink, extra_header: &str) -> Inner {
        let mut inner = Inner {
            buf: Vec::with_capacity(FLUSH_BYTES * 2),
            sink,
            entries: HashMap::new(),
            entry_ids: HashMap::new(),
            last_id: 0,
            active: true,
            paused: false,
            now: Arc::new(default_now),
            period: Duration::from_millis(250),
            last_write: Instant::now(),
        };
        // File header (version 1.0).
        inner.buf.extend_from_slice(b"WPILOG");
        inner.buf.extend_from_slice(&crate::VERSION.to_le_bytes());
        inner
            .buf
            .extend_from_slice(&(extra_header.len() as u32).to_le_bytes());
        inner.buf.extend_from_slice(extra_header.as_bytes());
        inner
    }

    fn timestamp(&self, timestamp: i64) -> i64 {
        if timestamp == 0 {
            (self.now)()
        } else {
            timestamp
        }
    }

    /// Writes a record header (min 4, max 17 bytes).
    fn start_record(&mut self, entry: u32, timestamp: i64, payload_size: u32) {
        let timestamp = self.timestamp(timestamp);
        let header_pos = self.buf.len();
        self.buf.push(0);
        let entry_len = write_var_int(&mut self.buf, entry as u64);
        let size_len = write_var_int(&mut self.buf, payload_size as u64);
        let ts_len = write_var_int(&mut self.buf, timestamp as u64);
        self.buf[header_pos] = ((ts_len - 1) << 4) | ((size_len - 1) << 2) | (entry_len - 1);
    }

    fn append_string_impl(&mut self, s: &str) {
        self.buf.extend_from_slice(&(s.len() as u32).to_le_bytes());
        self.buf.extend_from_slice(s.as_bytes());
    }

    fn start_impl(&mut self, name: &str, type_name: &str, metadata: &str, timestamp: i64) -> i32 {
        let id = match self.entries.get(name) {
            Some(info) => info.id,
            None => {
                self.last_id += 1;
                let id = self.last_id;
                self.entries.insert(
                    name.to_string(),
                    EntryInfo {
                        id,
                        type_name: type_name.to_string(),
                    },
                );
                id
            }
        };
        let info2 = self.entry_ids.entry(id).or_insert(EntryIdInfo { count: 0 });
        info2.count += 1;
        if info2.count > 1 {
            let existing = &self.entries[name].type_name;
            if existing != type_name {
                eprintln!(
                    "DataLog: type mismatch for '{name}': was '{existing}', requested '{type_name}'; ignoring"
                );
                return 0;
            }
            return id;
        }
        if let Some(info) = self.entries.get_mut(name) {
            info.type_name = type_name.to_string();
        }
        if !self.active {
            return id;
        }
        let size = name.len() + type_name.len() + metadata.len();
        self.start_record(0, timestamp, (5 + 12 + size) as u32);
        self.buf.push(control::START);
        self.buf.extend_from_slice(&(id as u32).to_le_bytes());
        self.append_string_impl(name);
        self.append_string_impl(type_name);
        self.append_string_impl(metadata);
        id
    }

    fn can_append(&self, entry: i32) -> bool {
        entry > 0 && self.active && !self.paused
    }

    fn write_out(&mut self) {
        if self.buf.is_empty() {
            return;
        }
        match &mut self.sink {
            Sink::File {
                file,
                dir,
                filename,
            } => {
                if let Err(e) = file.write_all(&self.buf) {
                    eprintln!(
                        "DataLog: could not write {}: {e}",
                        dir.join(filename.as_str()).display()
                    );
                }
            }
            Sink::Memory(bytes) => bytes.extend_from_slice(&self.buf),
        }
        self.buf.clear();
        self.last_write = Instant::now();
    }

    fn after_append(&mut self) {
        if self.buf.len() >= FLUSH_BYTES || self.last_write.elapsed() >= self.period {
            self.write_out();
        }
    }
}

impl DataLog {
    /// A log written to `dir/filename` (the directory is created if needed), flushed at least
    /// every `period` seconds. `extra_header` is free-form text stored in the file header.
    pub fn new_file(
        dir: impl AsRef<Path>,
        filename: &str,
        period: f64,
        extra_header: &str,
    ) -> std::io::Result<DataLog> {
        let dir = dir.as_ref().to_path_buf();
        std::fs::create_dir_all(&dir)?;
        let file = File::create(dir.join(filename))?;
        let mut inner = Inner::new(
            Sink::File {
                dir,
                filename: filename.to_string(),
                file,
            },
            extra_header,
        );
        inner.period = Duration::from_secs_f64(period.max(0.0));
        Ok(DataLog {
            inner: Arc::new(Mutex::new(inner)),
        })
    }

    /// A log kept in memory (tests; read it back with [`DataLog::contents`]).
    pub fn new_memory(extra_header: &str) -> DataLog {
        DataLog {
            inner: Arc::new(Mutex::new(Inner::new(
                Sink::Memory(Vec::new()),
                extra_header,
            ))),
        }
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        self.inner.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Sets the clock used for timestamp 0 ("now"), in microseconds.
    pub fn set_time_source(&self, now: TimeSource) {
        self.lock().now = now;
    }

    /// The current time of this log's clock (microseconds), as `wpi::Now()`.
    pub fn now(&self) -> i64 {
        (self.lock().now)()
    }

    /// Whether two handles are the same log.
    pub fn same_log(&self, other: &DataLog) -> bool {
        Arc::ptr_eq(&self.inner, &other.inner)
    }

    /// The file path, for a file log.
    pub fn path(&self) -> Option<PathBuf> {
        match &self.lock().sink {
            Sink::File { dir, filename, .. } => Some(dir.join(filename)),
            Sink::Memory(_) => None,
        }
    }

    /// Renames the log file (DataLogBackgroundWriter::SetFilename): writing continues into it.
    pub fn set_filename(&self, filename: &str) {
        let mut inner = self.lock();
        inner.write_out();
        if let Sink::File {
            dir, filename: old, ..
        } = &mut inner.sink
        {
            let from = dir.join(old.as_str());
            let to = dir.join(filename);
            match std::fs::rename(&from, &to) {
                Ok(()) => *old = filename.to_string(),
                Err(e) => eprintln!(
                    "DataLog: could not rename {} to {}: {e}",
                    from.display(),
                    to.display()
                ),
            }
        }
    }

    /// Writes everything buffered so far (to the file, or to memory).
    pub fn flush(&self) {
        let mut inner = self.lock();
        inner.write_out();
        if let Sink::File { file, .. } = &mut inner.sink {
            let _ = file.flush();
        }
    }

    /// Everything written so far (memory logs; for a file log, the file's bytes).
    pub fn contents(&self) -> Vec<u8> {
        self.flush();
        let path = {
            let inner = self.lock();
            match &inner.sink {
                Sink::Memory(bytes) => return bytes.clone(),
                Sink::File { dir, filename, .. } => dir.join(filename),
            }
        };
        std::fs::read(path).unwrap_or_default()
    }

    /// Pauses appending (records are dropped until [`DataLog::resume`]); entries still start.
    pub fn pause(&self) {
        self.lock().paused = true;
    }

    /// Resumes appending after [`DataLog::pause`].
    pub fn resume(&self) {
        self.lock().paused = false;
    }

    /// Stops the log: writes what is buffered and ignores everything after.
    pub fn stop(&self) {
        let mut inner = self.lock();
        inner.write_out();
        inner.active = false;
    }

    /// Whether a schema named `name` (e.g. `struct:Pose2d`) has been added.
    pub fn has_schema(&self, name: &str) -> bool {
        self.lock()
            .entries
            .contains_key(&format!("/.schema/{name}"))
    }

    /// Adds a schema under `/.schema/<name>` (once; duplicates are ignored).
    pub fn add_schema(&self, name: &str, type_name: &str, schema: &[u8], timestamp: i64) {
        let mut inner = self.lock();
        let full = format!("/.schema/{name}");
        if inner.entries.contains_key(&full) {
            return; // don't add duplicates
        }
        let entry = inner.start_impl(&full, type_name, "", timestamp);
        if entry <= 0 || !inner.active {
            return;
        }
        inner.start_record(entry as u32, timestamp, schema.len() as u32);
        inner.buf.extend_from_slice(schema);
        inner.after_append();
    }

    /// Adds the schemas of struct type `T` and of the structs it contains (nested first), as
    /// `DataLog::AddStructSchema<T>`.
    pub fn add_struct_schema<T: WpiStruct>(&self, timestamp: i64) {
        let timestamp = if timestamp == 0 {
            self.now()
        } else {
            timestamp
        };
        for_each_struct_schema::<T>(&mut |type_string, schema| {
            self.add_schema(type_string, "structschema", schema.as_bytes(), timestamp);
        });
    }

    /// Starts an entry and returns its id. Starting a name again (with the same type) returns
    /// the same id (reference counted with [`DataLog::finish`]); a different type returns 0,
    /// which the append functions ignore.
    pub fn start(&self, name: &str, type_name: &str, metadata: &str, timestamp: i64) -> i32 {
        let mut inner = self.lock();
        let id = inner.start_impl(name, type_name, metadata, timestamp);
        inner.after_append();
        id
    }

    /// Finishes an entry (once every start of it has been finished).
    pub fn finish(&self, entry: i32, timestamp: i64) {
        if entry <= 0 {
            return;
        }
        let mut inner = self.lock();
        let Some(info) = inner.entry_ids.get_mut(&entry) else {
            return;
        };
        if info.count == 0 {
            return;
        }
        info.count -= 1;
        if info.count != 0 {
            return;
        }
        inner.entry_ids.remove(&entry);
        if !inner.active {
            return;
        }
        inner.start_record(0, timestamp, 5);
        inner.buf.push(control::FINISH);
        inner.buf.extend_from_slice(&(entry as u32).to_le_bytes());
        inner.after_append();
    }

    /// Updates an entry's metadata.
    pub fn set_metadata(&self, entry: i32, metadata: &str, timestamp: i64) {
        if entry <= 0 {
            return;
        }
        let mut inner = self.lock();
        if !inner.active {
            return;
        }
        inner.start_record(0, timestamp, (5 + 4 + metadata.len()) as u32);
        inner.buf.push(control::SET_METADATA);
        inner.buf.extend_from_slice(&(entry as u32).to_le_bytes());
        inner.append_string_impl(metadata);
        inner.after_append();
    }

    fn append_with(&self, entry: i32, timestamp: i64, size: usize, f: impl FnOnce(&mut Vec<u8>)) {
        let mut inner = self.lock();
        if !inner.can_append(entry) {
            return;
        }
        inner.start_record(entry as u32, timestamp, size as u32);
        f(&mut inner.buf);
        inner.after_append();
    }

    /// Appends raw bytes.
    pub fn append_raw(&self, entry: i32, data: &[u8], timestamp: i64) {
        self.append_with(entry, timestamp, data.len(), |b| b.extend_from_slice(data));
    }

    /// Appends a boolean (1 byte).
    pub fn append_boolean(&self, entry: i32, value: bool, timestamp: i64) {
        self.append_with(entry, timestamp, 1, |b| b.push(value as u8));
    }

    /// Appends an int64.
    pub fn append_integer(&self, entry: i32, value: i64, timestamp: i64) {
        self.append_with(entry, timestamp, 8, |b| {
            b.extend_from_slice(&value.to_le_bytes())
        });
    }

    /// Appends a float.
    pub fn append_float(&self, entry: i32, value: f32, timestamp: i64) {
        self.append_with(entry, timestamp, 4, |b| {
            b.extend_from_slice(&value.to_le_bytes())
        });
    }

    /// Appends a double.
    pub fn append_double(&self, entry: i32, value: f64, timestamp: i64) {
        self.append_with(entry, timestamp, 8, |b| {
            b.extend_from_slice(&value.to_le_bytes())
        });
    }

    /// Appends a string (UTF-8 bytes, no length prefix).
    pub fn append_string(&self, entry: i32, value: &str, timestamp: i64) {
        self.append_raw(entry, value.as_bytes(), timestamp);
    }

    /// Appends a boolean array (1 byte per value).
    pub fn append_boolean_array(&self, entry: i32, arr: &[bool], timestamp: i64) {
        self.append_with(entry, timestamp, arr.len(), |b| {
            b.extend(arr.iter().map(|&v| v as u8))
        });
    }

    /// Appends an int64 array.
    pub fn append_integer_array(&self, entry: i32, arr: &[i64], timestamp: i64) {
        self.append_with(entry, timestamp, arr.len() * 8, |b| {
            for v in arr {
                b.extend_from_slice(&v.to_le_bytes());
            }
        });
    }

    /// Appends a float array.
    pub fn append_float_array(&self, entry: i32, arr: &[f32], timestamp: i64) {
        self.append_with(entry, timestamp, arr.len() * 4, |b| {
            for v in arr {
                b.extend_from_slice(&v.to_le_bytes());
            }
        });
    }

    /// Appends a double array.
    pub fn append_double_array(&self, entry: i32, arr: &[f64], timestamp: i64) {
        self.append_with(entry, timestamp, arr.len() * 8, |b| {
            for v in arr {
                b.extend_from_slice(&v.to_le_bytes());
            }
        });
    }

    /// Appends a string array: a u32 count, then each string with a u32 length prefix.
    pub fn append_string_array<S: AsRef<str>>(&self, entry: i32, arr: &[S], timestamp: i64) {
        let size = 4 + arr.iter().map(|s| 4 + s.as_ref().len()).sum::<usize>();
        self.append_with(entry, timestamp, size, |b| {
            b.extend_from_slice(&(arr.len() as u32).to_le_bytes());
            for s in arr {
                let s = s.as_ref();
                b.extend_from_slice(&(s.len() as u32).to_le_bytes());
                b.extend_from_slice(s.as_bytes());
            }
        });
    }
}

impl Drop for Inner {
    fn drop(&mut self) {
        self.write_out();
        if let Sink::File { file, .. } = &mut self.sink {
            let _ = file.flush();
        }
    }
}

/// What every entry type shares (`wpi::log::DataLogEntry`): the log and the entry id. An entry
/// made with `Default` is not attached to a log and ignores appends. Dropping an entry finishes
/// it, as the C++ destructor does.
#[derive(Default)]
struct EntryHandle {
    log: Option<DataLog>,
    entry: i32,
}

impl EntryHandle {
    fn start(log: &DataLog, name: &str, type_name: &str, metadata: &str, timestamp: i64) -> Self {
        EntryHandle {
            log: Some(log.clone()),
            entry: log.start(name, type_name, metadata, timestamp),
        }
    }
}

impl Drop for EntryHandle {
    fn drop(&mut self) {
        if let Some(log) = &self.log {
            log.finish(self.entry, 0);
        }
    }
}

macro_rules! entry_common {
    () => {
        /// Whether this entry is attached to a log.
        pub fn is_valid(&self) -> bool {
            self.handle.log.is_some() && self.handle.entry > 0
        }
        /// The entry id in the log (0 when not started).
        pub fn entry_id(&self) -> i32 {
            self.handle.entry
        }
        /// Updates the entry's metadata.
        pub fn set_metadata(&self, metadata: &str, timestamp: i64) {
            if let Some(log) = &self.handle.log {
                log.set_metadata(self.handle.entry, metadata, timestamp);
            }
        }
        /// Whether `update` has recorded a value.
        pub fn has_last_value(&self) -> bool {
            self.last.is_some()
        }
    };
}

macro_rules! scalar_entry {
    ($(#[$doc:meta])* $name:ident, $t:ty, $type_str:expr, $append:ident) => {
        $(#[$doc])*
        #[derive(Default)]
        pub struct $name {
            handle: EntryHandle,
            last: Option<$t>,
        }

        impl $name {
            /// The data type string this entry is logged with.
            pub const DATA_TYPE: &'static str = $type_str;

            /// Starts the entry `name` in `log` (no metadata, timestamp now).
            pub fn new(log: &DataLog, name: &str) -> Self {
                Self::with_metadata(log, name, "", 0)
            }

            /// Starts the entry with metadata, at `timestamp` (0 = now).
            pub fn with_metadata(log: &DataLog, name: &str, metadata: &str, timestamp: i64) -> Self {
                Self { handle: EntryHandle::start(log, name, $type_str, metadata, timestamp), last: None }
            }

            /// Appends a record (timestamp 0 = now).
            pub fn append(&self, value: $t, timestamp: i64) {
                if let Some(log) = &self.handle.log {
                    log.$append(self.handle.entry, value, timestamp);
                }
            }

            /// Appends a record only if the value differs from the last one given to `update`.
            pub fn update(&mut self, value: $t, timestamp: i64) {
                if self.last != Some(value) {
                    self.last = Some(value);
                    self.append(value, timestamp);
                }
            }

            /// The last value given to `update`.
            pub fn get_last_value(&self) -> Option<$t> {
                self.last
            }

            entry_common!();
        }
    };
}

scalar_entry!(
    /// A boolean entry (`wpi::log::BooleanLogEntry`, type "boolean").
    BooleanLogEntry, bool, "boolean", append_boolean
);
scalar_entry!(
    /// An int64 entry (`wpi::log::IntegerLogEntry`, type "int64").
    IntegerLogEntry, i64, "int64", append_integer
);
scalar_entry!(
    /// A float entry (`wpi::log::FloatLogEntry`, type "float").
    FloatLogEntry, f32, "float", append_float
);
scalar_entry!(
    /// A double entry (`wpi::log::DoubleLogEntry`, type "double").
    DoubleLogEntry, f64, "double", append_double
);

macro_rules! array_entry {
    ($(#[$doc:meta])* $name:ident, $t:ty, $type_str:expr, $append:ident) => {
        $(#[$doc])*
        #[derive(Default)]
        pub struct $name {
            handle: EntryHandle,
            last: Option<Vec<$t>>,
        }

        impl $name {
            /// The data type string this entry is logged with.
            pub const DATA_TYPE: &'static str = $type_str;

            /// Starts the entry `name` in `log` (no metadata, timestamp now).
            pub fn new(log: &DataLog, name: &str) -> Self {
                Self::with_metadata(log, name, "", 0)
            }

            /// Starts the entry with metadata, at `timestamp` (0 = now).
            pub fn with_metadata(log: &DataLog, name: &str, metadata: &str, timestamp: i64) -> Self {
                Self { handle: EntryHandle::start(log, name, $type_str, metadata, timestamp), last: None }
            }

            /// Appends a record (timestamp 0 = now).
            pub fn append(&self, value: &[$t], timestamp: i64) {
                if let Some(log) = &self.handle.log {
                    log.$append(self.handle.entry, value, timestamp);
                }
            }

            /// Appends a record only if the value differs from the last one given to `update`.
            pub fn update(&mut self, value: &[$t], timestamp: i64) {
                if self.last.as_deref() != Some(value) {
                    match &mut self.last {
                        Some(v) => {
                            v.clear();
                            v.extend_from_slice(value);
                        }
                        None => self.last = Some(value.to_vec()),
                    }
                    self.append(value, timestamp);
                }
            }

            /// The last value given to `update`.
            pub fn get_last_value(&self) -> Option<&[$t]> {
                self.last.as_deref()
            }

            entry_common!();
        }
    };
}

array_entry!(
    /// A boolean array entry (`wpi::log::BooleanArrayLogEntry`, type "boolean[]").
    BooleanArrayLogEntry, bool, "boolean[]", append_boolean_array
);
array_entry!(
    /// An int64 array entry (`wpi::log::IntegerArrayLogEntry`, type "int64[]").
    IntegerArrayLogEntry, i64, "int64[]", append_integer_array
);
array_entry!(
    /// A float array entry (`wpi::log::FloatArrayLogEntry`, type "float[]").
    FloatArrayLogEntry, f32, "float[]", append_float_array
);
array_entry!(
    /// A double array entry (`wpi::log::DoubleArrayLogEntry`, type "double[]").
    DoubleArrayLogEntry, f64, "double[]", append_double_array
);

/// A raw bytes entry (`wpi::log::RawLogEntry`, type "raw" unless given another).
#[derive(Default)]
pub struct RawLogEntry {
    handle: EntryHandle,
    last: Option<Vec<u8>>,
}

impl RawLogEntry {
    /// The default data type string.
    pub const DATA_TYPE: &'static str = "raw";

    /// Starts the entry `name` with type "raw".
    pub fn new(log: &DataLog, name: &str) -> Self {
        Self::with_type(log, name, "", Self::DATA_TYPE, 0)
    }

    /// Starts the entry with metadata and a custom type string.
    pub fn with_type(
        log: &DataLog,
        name: &str,
        metadata: &str,
        type_name: &str,
        timestamp: i64,
    ) -> Self {
        Self {
            handle: EntryHandle::start(log, name, type_name, metadata, timestamp),
            last: None,
        }
    }

    /// Appends a record.
    pub fn append(&self, value: &[u8], timestamp: i64) {
        if let Some(log) = &self.handle.log {
            log.append_raw(self.handle.entry, value, timestamp);
        }
    }

    /// Appends a record only if the bytes differ from the last ones given to `update`.
    pub fn update(&mut self, value: &[u8], timestamp: i64) {
        if self.last.as_deref() != Some(value) {
            self.last = Some(value.to_vec());
            self.append(value, timestamp);
        }
    }

    /// The last value given to `update`.
    pub fn get_last_value(&self) -> Option<&[u8]> {
        self.last.as_deref()
    }

    entry_common!();
}

/// A string entry (`wpi::log::StringLogEntry`, type "string" unless given another, e.g. "json").
#[derive(Default)]
pub struct StringLogEntry {
    handle: EntryHandle,
    last: Option<String>,
}

impl StringLogEntry {
    /// The default data type string.
    pub const DATA_TYPE: &'static str = "string";

    /// Starts the entry `name` with type "string".
    pub fn new(log: &DataLog, name: &str) -> Self {
        Self::with_type(log, name, "", Self::DATA_TYPE, 0)
    }

    /// Starts the entry with metadata (type "string").
    pub fn with_metadata(log: &DataLog, name: &str, metadata: &str, timestamp: i64) -> Self {
        Self::with_type(log, name, metadata, Self::DATA_TYPE, timestamp)
    }

    /// Starts the entry with metadata and a custom type string.
    pub fn with_type(
        log: &DataLog,
        name: &str,
        metadata: &str,
        type_name: &str,
        timestamp: i64,
    ) -> Self {
        Self {
            handle: EntryHandle::start(log, name, type_name, metadata, timestamp),
            last: None,
        }
    }

    /// Appends a record.
    pub fn append(&self, value: &str, timestamp: i64) {
        if let Some(log) = &self.handle.log {
            log.append_string(self.handle.entry, value, timestamp);
        }
    }

    /// Appends a record only if the string differs from the last one given to `update`.
    pub fn update(&mut self, value: &str, timestamp: i64) {
        if self.last.as_deref() != Some(value) {
            match &mut self.last {
                Some(s) => {
                    s.clear();
                    s.push_str(value);
                }
                None => self.last = Some(value.to_string()),
            }
            self.append(value, timestamp);
        }
    }

    /// The last value given to `update`.
    pub fn get_last_value(&self) -> Option<&str> {
        self.last.as_deref()
    }

    entry_common!();
}

/// A string array entry (`wpi::log::StringArrayLogEntry`, type "string[]").
#[derive(Default)]
pub struct StringArrayLogEntry {
    handle: EntryHandle,
    last: Option<Vec<String>>,
}

impl StringArrayLogEntry {
    /// The data type string.
    pub const DATA_TYPE: &'static str = "string[]";

    /// Starts the entry `name`.
    pub fn new(log: &DataLog, name: &str) -> Self {
        Self::with_metadata(log, name, "", 0)
    }

    /// Starts the entry with metadata.
    pub fn with_metadata(log: &DataLog, name: &str, metadata: &str, timestamp: i64) -> Self {
        Self {
            handle: EntryHandle::start(log, name, Self::DATA_TYPE, metadata, timestamp),
            last: None,
        }
    }

    /// Appends a record.
    pub fn append<S: AsRef<str>>(&self, value: &[S], timestamp: i64) {
        if let Some(log) = &self.handle.log {
            log.append_string_array(self.handle.entry, value, timestamp);
        }
    }

    /// Appends a record only if the strings differ from the last ones given to `update`.
    pub fn update<S: AsRef<str>>(&mut self, value: &[S], timestamp: i64) {
        let same = self.last.as_ref().is_some_and(|last| {
            last.len() == value.len() && last.iter().zip(value).all(|(a, b)| a == b.as_ref())
        });
        if !same {
            self.last = Some(value.iter().map(|s| s.as_ref().to_string()).collect());
            self.append(value, timestamp);
        }
    }

    /// The last value given to `update`.
    pub fn get_last_value(&self) -> Option<&[String]> {
        self.last.as_deref()
    }

    entry_common!();
}

/// A WPILib struct entry (`wpi::log::StructLogEntry<T>`, type "struct:<Name>"). Creating it adds
/// the struct's schemas to the log.
pub struct StructLogEntry<T: WpiStruct> {
    handle: EntryHandle,
    last: Option<Vec<u8>>,
    buf: Vec<u8>,
    _t: std::marker::PhantomData<T>,
}

impl<T: WpiStruct> Default for StructLogEntry<T> {
    fn default() -> Self {
        Self {
            handle: EntryHandle::default(),
            last: None,
            buf: Vec::new(),
            _t: std::marker::PhantomData,
        }
    }
}

impl<T: WpiStruct> StructLogEntry<T> {
    /// Starts the entry `name` (and adds T's schemas).
    pub fn new(log: &DataLog, name: &str) -> Self {
        Self::with_metadata(log, name, "", 0)
    }

    /// Starts the entry with metadata.
    pub fn with_metadata(log: &DataLog, name: &str, metadata: &str, timestamp: i64) -> Self {
        log.add_struct_schema::<T>(timestamp);
        Self {
            handle: EntryHandle::start(log, name, &T::type_string(), metadata, timestamp),
            last: None,
            buf: Vec::with_capacity(T::SIZE),
            _t: std::marker::PhantomData,
        }
    }

    /// Appends a record.
    pub fn append(&mut self, value: &T, timestamp: i64) {
        if let Some(log) = &self.handle.log {
            self.buf.clear();
            value.pack(&mut self.buf);
            log.append_raw(self.handle.entry, &self.buf, timestamp);
        }
    }

    /// Appends a record only if the packed bytes differ from the last value given to `update`.
    pub fn update(&mut self, value: &T, timestamp: i64) {
        self.buf.clear();
        value.pack(&mut self.buf);
        if self.last.as_deref() != Some(&self.buf[..]) {
            self.last = Some(self.buf.clone());
            if let Some(log) = &self.handle.log {
                log.append_raw(self.handle.entry, &self.buf, timestamp);
            }
        }
    }

    /// The last value given to `update`.
    pub fn get_last_value(&self) -> Option<T> {
        self.last.as_deref().map(T::unpack)
    }

    entry_common!();
}

/// An array of WPILib structs (`wpi::log::StructArrayLogEntry<T>`, type "struct:<Name>[]").
pub struct StructArrayLogEntry<T: WpiStruct> {
    handle: EntryHandle,
    last: Option<Vec<u8>>,
    buf: Vec<u8>,
    _t: std::marker::PhantomData<T>,
}

impl<T: WpiStruct> Default for StructArrayLogEntry<T> {
    fn default() -> Self {
        Self {
            handle: EntryHandle::default(),
            last: None,
            buf: Vec::new(),
            _t: std::marker::PhantomData,
        }
    }
}

impl<T: WpiStruct> StructArrayLogEntry<T> {
    /// Starts the entry `name` (and adds T's schemas).
    pub fn new(log: &DataLog, name: &str) -> Self {
        Self::with_metadata(log, name, "", 0)
    }

    /// Starts the entry with metadata.
    pub fn with_metadata(log: &DataLog, name: &str, metadata: &str, timestamp: i64) -> Self {
        log.add_struct_schema::<T>(timestamp);
        Self {
            handle: EntryHandle::start(
                log,
                name,
                &format!("{}[]", T::type_string()),
                metadata,
                timestamp,
            ),
            last: None,
            buf: Vec::new(),
            _t: std::marker::PhantomData,
        }
    }

    /// Appends a record.
    pub fn append(&mut self, values: &[T], timestamp: i64) {
        if let Some(log) = &self.handle.log {
            self.buf.clear();
            for v in values {
                v.pack(&mut self.buf);
            }
            log.append_raw(self.handle.entry, &self.buf, timestamp);
        }
    }

    /// Appends a record only if the packed bytes differ from the last value given to `update`.
    pub fn update(&mut self, values: &[T], timestamp: i64) {
        self.buf.clear();
        for v in values {
            v.pack(&mut self.buf);
        }
        if self.last.as_deref() != Some(&self.buf[..]) {
            self.last = Some(self.buf.clone());
            if let Some(log) = &self.handle.log {
                log.append_raw(self.handle.entry, &self.buf, timestamp);
            }
        }
    }

    /// The last value given to `update`.
    pub fn get_last_value(&self) -> Option<Vec<T>> {
        self.last.as_deref().map(crate::structs::unpack_array::<T>)
    }

    entry_common!();
}
