//! The `.wpilog` reader (`wpi::log::DataLogReader`, `DataLogRecord`), with WPILib's validity
//! rules: a record whose header or payload runs past the end of the data ends iteration.

use crate::control;

/// The data of a Start control record.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StartRecordData<'a> {
    /// The entry id being started.
    pub entry: i32,
    /// Entry name.
    pub name: &'a str,
    /// Data type string ("double", "struct:Pose2d", ...).
    pub type_name: &'a str,
    /// Metadata string (often JSON).
    pub metadata: &'a str,
}

/// The data of a SetMetadata control record.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MetadataRecordData<'a> {
    /// The entry id.
    pub entry: i32,
    /// The new metadata.
    pub metadata: &'a str,
}

/// One record of a log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DataLogRecord<'a> {
    entry: i32,
    timestamp: i64,
    data: &'a [u8],
}

fn read_string<'a>(buf: &mut &'a [u8]) -> Option<&'a str> {
    if buf.len() < 4 {
        return None;
    }
    let len = u32::from_le_bytes(buf[..4].try_into().ok()?) as usize;
    if len > buf.len() - 4 {
        return None;
    }
    let s = std::str::from_utf8(&buf[4..4 + len]).ok()?;
    *buf = &buf[4 + len..];
    Some(s)
}

fn read_u32(data: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(data[at..at + 4].try_into().expect("4 bytes"))
}

impl<'a> DataLogRecord<'a> {
    /// A record made from its parts (entry id, timestamp µs, payload).
    pub fn from_parts(entry: i32, timestamp: i64, data: &'a [u8]) -> Self {
        DataLogRecord {
            entry,
            timestamp,
            data,
        }
    }

    /// The entry id (0 for control records).
    pub fn get_entry(&self) -> i32 {
        self.entry
    }

    /// The timestamp in microseconds.
    pub fn get_timestamp(&self) -> i64 {
        self.timestamp
    }

    /// The payload.
    pub fn get_raw(&self) -> &'a [u8] {
        self.data
    }

    /// Payload size in bytes.
    pub fn get_size(&self) -> usize {
        self.data.len()
    }

    /// A control record (entry id 0).
    pub fn is_control(&self) -> bool {
        self.entry == 0
    }

    /// A Start control record.
    pub fn is_start(&self) -> bool {
        self.entry == 0 && self.data.len() >= 17 && self.data[0] == control::START
    }

    /// A Finish control record.
    pub fn is_finish(&self) -> bool {
        self.entry == 0 && self.data.len() == 5 && self.data[0] == control::FINISH
    }

    /// A SetMetadata control record.
    pub fn is_set_metadata(&self) -> bool {
        self.entry == 0 && self.data.len() >= 9 && self.data[0] == control::SET_METADATA
    }

    /// The Start record's data.
    pub fn get_start_data(&self) -> Option<StartRecordData<'a>> {
        if !self.is_start() {
            return None;
        }
        let entry = read_u32(self.data, 1) as i32;
        let mut buf = &self.data[5..];
        let name = read_string(&mut buf)?;
        let type_name = read_string(&mut buf)?;
        let metadata = read_string(&mut buf)?;
        Some(StartRecordData {
            entry,
            name,
            type_name,
            metadata,
        })
    }

    /// The entry a Finish record finishes.
    pub fn get_finish_entry(&self) -> Option<i32> {
        self.is_finish().then(|| read_u32(self.data, 1) as i32)
    }

    /// The SetMetadata record's data.
    pub fn get_set_metadata_data(&self) -> Option<MetadataRecordData<'a>> {
        if !self.is_set_metadata() {
            return None;
        }
        let entry = read_u32(self.data, 1) as i32;
        let mut buf = &self.data[5..];
        Some(MetadataRecordData {
            entry,
            metadata: read_string(&mut buf)?,
        })
    }

    /// A boolean (payload of exactly 1 byte).
    pub fn get_boolean(&self) -> Option<bool> {
        (self.data.len() == 1).then(|| self.data[0] != 0)
    }

    /// An int64 (exactly 8 bytes).
    pub fn get_integer(&self) -> Option<i64> {
        Some(i64::from_le_bytes(self.data.try_into().ok()?))
    }

    /// A float (exactly 4 bytes).
    pub fn get_float(&self) -> Option<f32> {
        Some(f32::from_le_bytes(self.data.try_into().ok()?))
    }

    /// A double (exactly 8 bytes).
    pub fn get_double(&self) -> Option<f64> {
        Some(f64::from_le_bytes(self.data.try_into().ok()?))
    }

    /// A string (the payload as UTF-8).
    pub fn get_string(&self) -> Option<&'a str> {
        std::str::from_utf8(self.data).ok()
    }

    /// A boolean array (one byte per value).
    pub fn get_boolean_array(&self) -> Vec<bool> {
        self.data.iter().map(|&b| b != 0).collect()
    }

    /// An int64 array.
    pub fn get_integer_array(&self) -> Option<Vec<i64>> {
        let (chunks, rest) = self.data.as_chunks::<8>();
        rest.is_empty()
            .then(|| chunks.iter().map(|c| i64::from_le_bytes(*c)).collect())
    }

    /// A float array.
    pub fn get_float_array(&self) -> Option<Vec<f32>> {
        let (chunks, rest) = self.data.as_chunks::<4>();
        rest.is_empty()
            .then(|| chunks.iter().map(|c| f32::from_le_bytes(*c)).collect())
    }

    /// A double array.
    pub fn get_double_array(&self) -> Option<Vec<f64>> {
        let (chunks, rest) = self.data.as_chunks::<8>();
        rest.is_empty()
            .then(|| chunks.iter().map(|c| f64::from_le_bytes(*c)).collect())
    }

    /// A string array (u32 count, then u32-length-prefixed strings, nothing after).
    pub fn get_string_array(&self) -> Option<Vec<&'a str>> {
        if self.data.len() < 4 {
            return None;
        }
        let size = read_u32(self.data, 0) as usize;
        if size > (self.data.len() - 4) / 4 {
            return None;
        }
        let mut buf = &self.data[4..];
        let mut out = Vec::with_capacity(size);
        for _ in 0..size {
            out.push(read_string(&mut buf)?);
        }
        buf.is_empty().then_some(out)
    }
}

/// Reads a `.wpilog` held in memory.
#[derive(Clone, Debug)]
pub struct DataLogReader {
    buf: Vec<u8>,
}

impl DataLogReader {
    /// A reader over the log's bytes.
    pub fn new(buf: Vec<u8>) -> Self {
        DataLogReader { buf }
    }

    /// Reads a log file.
    pub fn from_file(path: impl AsRef<std::path::Path>) -> std::io::Result<Self> {
        Ok(DataLogReader::new(std::fs::read(path)?))
    }

    /// The header says "WPILOG" with version 1.0 or later.
    pub fn is_valid(&self) -> bool {
        self.buf.len() >= 12 && &self.buf[..6] == b"WPILOG" && self.get_version() >= 0x0100
    }

    /// The format version (0x0100 = 1.0), 0 when there is no header.
    pub fn get_version(&self) -> u16 {
        if self.buf.len() < 12 {
            return 0;
        }
        u16::from_le_bytes([self.buf[6], self.buf[7]])
    }

    /// The extra header string.
    pub fn get_extra_header(&self) -> &str {
        if self.buf.len() < 8 {
            return "";
        }
        let mut buf = &self.buf[8..];
        read_string(&mut buf).unwrap_or("")
    }

    /// The records, in file order.
    pub fn records(&self) -> RecordIter<'_> {
        let mut pos = self.buf.len();
        if self.buf.len() >= 12 {
            let size = read_u32(&self.buf, 8) as usize;
            if self.buf.len() >= 12 + size {
                pos = 12 + size;
            }
        }
        RecordIter {
            buf: &self.buf,
            pos,
        }
    }
}

impl<'a> IntoIterator for &'a DataLogReader {
    type Item = DataLogRecord<'a>;
    type IntoIter = RecordIter<'a>;
    fn into_iter(self) -> RecordIter<'a> {
        self.records()
    }
}

/// Iterates over a log's records.
pub struct RecordIter<'a> {
    buf: &'a [u8],
    pos: usize,
}

fn read_var_int(buf: &[u8]) -> u64 {
    buf.iter()
        .enumerate()
        .fold(0u64, |val, (i, &b)| val | ((b as u64) << (8 * i)))
}

impl<'a> Iterator for RecordIter<'a> {
    type Item = DataLogRecord<'a>;

    fn next(&mut self) -> Option<DataLogRecord<'a>> {
        let buf = self.buf.get(self.pos..)?;
        if buf.len() < 4 {
            return None;
        }
        let entry_len = (buf[0] & 0x3) as usize + 1;
        let size_len = ((buf[0] >> 2) & 0x3) as usize + 1;
        let ts_len = ((buf[0] >> 4) & 0x7) as usize + 1;
        let header_len = 1 + entry_len + size_len + ts_len;
        if buf.len() < header_len {
            return None;
        }
        let entry = read_var_int(&buf[1..1 + entry_len]) as i32;
        let size = read_var_int(&buf[1 + entry_len..1 + entry_len + size_len]) as usize;
        if size > buf.len() - header_len {
            return None;
        }
        let timestamp = read_var_int(&buf[1 + entry_len + size_len..header_len]) as i64;
        self.pos += header_len + size;
        Some(DataLogRecord {
            entry,
            timestamp,
            data: &buf[header_len..header_len + size],
        })
    }
}
