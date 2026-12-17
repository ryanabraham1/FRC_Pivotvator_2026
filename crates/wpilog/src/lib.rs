//! WPILib's data log (`wpi::log`): the `.wpilog` file format v1.0, a writer ([`DataLog`] and its
//! typed entries, e.g. [`DoubleLogEntry`]), a reader ([`DataLogReader`]) and a convenience index
//! that reads typed values back by entry name ([`ParsedLog`]).
//!
//! The format (WPILib `wpiutil/doc/datalog.adoc`):
//!
//! * Header: the 6 bytes `WPILOG`, a little-endian u16 version (`0x0100` = 1.0), a little-endian
//!   u32 extra-header length and that many bytes of UTF-8 extra header.
//! * Records: one header byte giving the byte lengths (1-4, 1-4, 1-8) of the variable-length
//!   little-endian integers that follow (entry id, payload size, timestamp in microseconds), then
//!   the payload. Entry id 0 is a control record: Start (0), Finish (1) or SetMetadata (2).
//! * Values: boolean (1 byte), int64 (8 bytes LE), float (4), double (8), string (UTF-8 bytes),
//!   arrays of those packed back to back, `string[]` as a u32 count then u32-length-prefixed
//!   strings, and WPILib structs (`struct:Pose2d`, `struct:Pose2d[]`) packed as WPILib does, with
//!   their schemas logged once under `/.schema/struct:<Name>` (type `structschema`).
//!
//! Logs written here read in AdvantageScope and WPILib's tools, and logs written by the C++ robot
//! read here, so the two can be compared with the same tools.

pub mod datalog;
pub mod parsed;
pub mod reader;
pub mod structs;

pub use datalog::{
    BooleanArrayLogEntry, BooleanLogEntry, DataLog, DoubleArrayLogEntry, DoubleLogEntry,
    FloatArrayLogEntry, FloatLogEntry, IntegerArrayLogEntry, IntegerLogEntry, RawLogEntry,
    StringArrayLogEntry, StringLogEntry, StructArrayLogEntry, StructLogEntry,
};
pub use parsed::{LogValue, ParsedEntry, ParsedLog};
pub use reader::{DataLogReader, DataLogRecord, MetadataRecordData, StartRecordData};
pub use structs::{for_each_struct_schema, pack_array, unpack_array, WpiStruct};

/// Control record types (the first payload byte of a record with entry id 0).
pub mod control {
    /// Start an entry: entry id, name, type, metadata.
    pub const START: u8 = 0;
    /// Finish an entry: entry id.
    pub const FINISH: u8 = 1;
    /// Set an entry's metadata: entry id, metadata.
    pub const SET_METADATA: u8 = 2;
}

/// The file format version this crate writes (1.0).
pub const VERSION: u16 = 0x0100;
