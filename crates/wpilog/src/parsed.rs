//! A whole log read into memory and indexed by entry name, so tests and tools can read typed
//! values back by key (`log.doubles("/RealOutputs/LoopTimeMS")`).

use std::collections::BTreeMap;
use std::collections::HashMap;

use crate::reader::{DataLogReader, DataLogRecord};
use crate::structs::{unpack_array, WpiStruct};

/// A value decoded by its entry's type string.
#[derive(Clone, Debug, PartialEq)]
pub enum LogValue {
    /// "boolean"
    Boolean(bool),
    /// "int64"
    Integer(i64),
    /// "float"
    Float(f32),
    /// "double"
    Double(f64),
    /// "string" (and "json")
    String(String),
    /// "boolean[]"
    BooleanArray(Vec<bool>),
    /// "int64[]"
    IntegerArray(Vec<i64>),
    /// "float[]"
    FloatArray(Vec<f32>),
    /// "double[]"
    DoubleArray(Vec<f64>),
    /// "string[]"
    StringArray(Vec<String>),
    /// Anything else ("raw", "struct:...", "structschema", ...): the bytes.
    Raw(Vec<u8>),
}

/// One entry name's data (all the times it was started, in order).
#[derive(Clone, Debug, Default)]
pub struct ParsedEntry {
    /// Entry name.
    pub name: String,
    /// Type string of the last start.
    pub type_name: String,
    /// Metadata of the last start (or SetMetadata).
    pub metadata: String,
    /// (timestamp µs, payload) for every data record.
    pub records: Vec<(i64, Vec<u8>)>,
}

/// A log indexed by entry name.
#[derive(Clone, Debug, Default)]
pub struct ParsedLog {
    /// The extra header string.
    pub extra_header: String,
    entries: Vec<ParsedEntry>,
    by_name: BTreeMap<String, usize>,
}

impl ParsedLog {
    /// Parses a log's bytes; `None` when the header is not a valid `.wpilog` header.
    pub fn from_bytes(bytes: Vec<u8>) -> Option<ParsedLog> {
        let reader = DataLogReader::new(bytes);
        if !reader.is_valid() {
            return None;
        }
        let mut log = ParsedLog {
            extra_header: reader.get_extra_header().to_string(),
            ..Default::default()
        };
        let mut active: HashMap<i32, usize> = HashMap::new();
        for rec in reader.records() {
            if let Some(start) = rec.get_start_data() {
                let index = match log.by_name.get(start.name) {
                    Some(&i) => i,
                    None => {
                        log.entries.push(ParsedEntry {
                            name: start.name.to_string(),
                            ..Default::default()
                        });
                        log.by_name
                            .insert(start.name.to_string(), log.entries.len() - 1);
                        log.entries.len() - 1
                    }
                };
                let e = &mut log.entries[index];
                e.type_name = start.type_name.to_string();
                e.metadata = start.metadata.to_string();
                active.insert(start.entry, index);
            } else if let Some(entry) = rec.get_finish_entry() {
                active.remove(&entry);
            } else if let Some(md) = rec.get_set_metadata_data() {
                if let Some(&i) = active.get(&md.entry) {
                    log.entries[i].metadata = md.metadata.to_string();
                }
            } else if !rec.is_control() {
                if let Some(&i) = active.get(&rec.get_entry()) {
                    log.entries[i]
                        .records
                        .push((rec.get_timestamp(), rec.get_raw().to_vec()));
                }
            }
        }
        Some(log)
    }

    /// Reads and parses a log file.
    pub fn from_file(path: impl AsRef<std::path::Path>) -> std::io::Result<ParsedLog> {
        let bytes = std::fs::read(path)?;
        ParsedLog::from_bytes(bytes)
            .ok_or_else(|| std::io::Error::new(std::io::ErrorKind::InvalidData, "not a .wpilog"))
    }

    /// Every entry, in the order first started.
    pub fn entries(&self) -> &[ParsedEntry] {
        &self.entries
    }

    /// Every entry name, sorted.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.by_name.keys().map(String::as_str)
    }

    /// The entry named `name`.
    pub fn entry(&self, name: &str) -> Option<&ParsedEntry> {
        self.by_name.get(name).map(|&i| &self.entries[i])
    }

    /// Decodes every record of `name` with `f` (records `f` rejects are skipped).
    pub fn typed<T>(
        &self,
        name: &str,
        f: impl Fn(&DataLogRecord<'_>) -> Option<T>,
    ) -> Vec<(i64, T)> {
        let Some(entry) = self.entry(name) else {
            return Vec::new();
        };
        entry
            .records
            .iter()
            .filter_map(|(ts, data)| {
                // A record view, so every decoding rule (sizes, string arrays) is the reader's.
                let rec = DataLogRecord::from_parts(1, *ts, data);
                f(&rec).map(|v| (*ts, v))
            })
            .collect()
    }

    /// Every value of `name`, decoded by the entry's type.
    pub fn values(&self, name: &str) -> Vec<(i64, LogValue)> {
        let Some(entry) = self.entry(name) else {
            return Vec::new();
        };
        let type_name = entry.type_name.clone();
        self.typed(name, move |r| decode(&type_name, r))
    }

    /// The booleans of a "boolean" entry.
    pub fn booleans(&self, name: &str) -> Vec<(i64, bool)> {
        self.typed(name, |r| r.get_boolean())
    }

    /// The values of an "int64" entry.
    pub fn integers(&self, name: &str) -> Vec<(i64, i64)> {
        self.typed(name, |r| r.get_integer())
    }

    /// The values of a "float" entry.
    pub fn floats(&self, name: &str) -> Vec<(i64, f32)> {
        self.typed(name, |r| r.get_float())
    }

    /// The values of a "double" entry.
    pub fn doubles(&self, name: &str) -> Vec<(i64, f64)> {
        self.typed(name, |r| r.get_double())
    }

    /// The values of a "string" entry.
    pub fn strings(&self, name: &str) -> Vec<(i64, String)> {
        self.typed(name, |r| r.get_string().map(str::to_string))
    }

    /// The values of a "double[]" entry.
    pub fn double_arrays(&self, name: &str) -> Vec<(i64, Vec<f64>)> {
        self.typed(name, |r| r.get_double_array())
    }

    /// The values of an "int64[]" entry.
    pub fn integer_arrays(&self, name: &str) -> Vec<(i64, Vec<i64>)> {
        self.typed(name, |r| r.get_integer_array())
    }

    /// The values of a "boolean[]" entry.
    pub fn boolean_arrays(&self, name: &str) -> Vec<(i64, Vec<bool>)> {
        self.typed(name, |r| Some(r.get_boolean_array()))
    }

    /// The values of a "struct:<T>" entry.
    pub fn structs<T: WpiStruct>(&self, name: &str) -> Vec<(i64, T)> {
        self.typed(name, |r| {
            (r.get_size() >= T::SIZE).then(|| T::unpack(r.get_raw()))
        })
    }

    /// The values of a "struct:<T>[]" entry.
    pub fn struct_arrays<T: WpiStruct>(&self, name: &str) -> Vec<(i64, Vec<T>)> {
        self.typed(name, |r| Some(unpack_array::<T>(r.get_raw())))
    }

    /// The last double logged under `name`.
    pub fn last_double(&self, name: &str) -> Option<f64> {
        self.doubles(name).last().map(|v| v.1)
    }

    /// The last boolean logged under `name`.
    pub fn last_boolean(&self, name: &str) -> Option<bool> {
        self.booleans(name).last().map(|v| v.1)
    }

    /// The last string logged under `name`.
    pub fn last_string(&self, name: &str) -> Option<String> {
        self.strings(name).last().map(|v| v.1.clone())
    }

    /// The struct schemas in the log: type string ("struct:Pose2d") → schema.
    pub fn schemas(&self) -> BTreeMap<String, String> {
        self.entries
            .iter()
            .filter(|e| e.type_name == "structschema")
            .filter_map(|e| {
                let name = e.name.strip_prefix("/.schema/")?;
                let schema = e.records.last()?;
                Some((
                    name.to_string(),
                    String::from_utf8_lossy(&schema.1).into_owned(),
                ))
            })
            .collect()
    }
}

/// Decodes a record by type string.
pub fn decode(type_name: &str, r: &DataLogRecord<'_>) -> Option<LogValue> {
    Some(match type_name {
        "boolean" => LogValue::Boolean(r.get_boolean()?),
        "int64" | "int" => LogValue::Integer(r.get_integer()?),
        "float" => LogValue::Float(r.get_float()?),
        "double" => LogValue::Double(r.get_double()?),
        "string" | "json" => LogValue::String(r.get_string()?.to_string()),
        "boolean[]" => LogValue::BooleanArray(r.get_boolean_array()),
        "int64[]" | "int[]" => LogValue::IntegerArray(r.get_integer_array()?),
        "float[]" => LogValue::FloatArray(r.get_float_array()?),
        "double[]" => LogValue::DoubleArray(r.get_double_array()?),
        "string[]" => LogValue::StringArray(
            r.get_string_array()?
                .into_iter()
                .map(str::to_string)
                .collect(),
        ),
        _ => LogValue::Raw(r.get_raw().to_vec()),
    })
}
