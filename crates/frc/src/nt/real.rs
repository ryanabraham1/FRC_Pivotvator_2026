//! The roboRIO side of NetworkTables: the store's topics, publishers and values forwarded to
//! ntcore (`libntcore.so`, 2026.2.1) through its C API (`ntcore_c.h`), declared by hand. ntcore
//! serves them to dashboards; values the dashboards set are read back through subscribers.

#![allow(non_camel_case_types, non_snake_case)]

use std::ffi::c_char;

use super::{Kind, Value};

#[repr(C)]
struct WPI_String {
    str_: *const c_char,
    len: usize,
}

impl WPI_String {
    fn from_str(s: &str) -> Self {
        WPI_String {
            str_: s.as_ptr() as *const c_char,
            len: s.len(),
        }
    }
    /// # Safety
    /// `self` must point at `len` valid bytes.
    unsafe fn to_string(&self) -> String {
        if self.str_.is_null() || self.len == 0 {
            return String::new();
        }
        let bytes = std::slice::from_raw_parts(self.str_ as *const u8, self.len);
        String::from_utf8_lossy(bytes).into_owned()
    }
}

#[repr(C)]
struct NT_PubSubOptions {
    struct_size: u32,
    poll_storage: u32,
    periodic: f64,
    exclude_publisher: u32,
    send_all: i32,
    topics_only: i32,
    prefix_match: i32,
    keep_duplicates: i32,
    disable_remote: i32,
    disable_local: i32,
    exclude_self: i32,
    hidden: i32,
}

impl NT_PubSubOptions {
    fn new() -> Self {
        NT_PubSubOptions {
            struct_size: std::mem::size_of::<NT_PubSubOptions>() as u32,
            poll_storage: 0,
            periodic: 0.1,
            exclude_publisher: 0,
            send_all: 0,
            topics_only: 0,
            prefix_match: 0,
            keep_duplicates: 0,
            disable_remote: 0,
            disable_local: 0,
            exclude_self: 0,
            hidden: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
struct NT_Array {
    arr: *mut u8,
    size: usize,
}

#[repr(C)]
union NT_ValueData {
    v_boolean: i32,
    v_int: i64,
    v_float: f32,
    v_double: f64,
    v_array: NT_Array,
}

#[repr(C)]
struct NT_Value {
    type_: u32,
    last_change: i64,
    server_time: i64,
    data: NT_ValueData,
}

const NT_BOOLEAN: u32 = 0x01;
const NT_DOUBLE: u32 = 0x02;
const NT_STRING: u32 = 0x04;
const NT_RAW: u32 = 0x08;
const NT_BOOLEAN_ARRAY: u32 = 0x10;
const NT_DOUBLE_ARRAY: u32 = 0x20;
const NT_STRING_ARRAY: u32 = 0x40;
const NT_INTEGER: u32 = 0x100;
const NT_FLOAT: u32 = 0x200;
const NT_INTEGER_ARRAY: u32 = 0x400;
const NT_FLOAT_ARRAY: u32 = 0x800;

fn nt_type(kind: Kind) -> u32 {
    match kind {
        Kind::Unassigned => 0,
        Kind::Boolean => NT_BOOLEAN,
        Kind::Double => NT_DOUBLE,
        Kind::String => NT_STRING,
        Kind::Raw => NT_RAW,
        Kind::BooleanArray => NT_BOOLEAN_ARRAY,
        Kind::DoubleArray => NT_DOUBLE_ARRAY,
        Kind::StringArray => NT_STRING_ARRAY,
        Kind::Integer => NT_INTEGER,
        Kind::Float => NT_FLOAT,
        Kind::IntegerArray => NT_INTEGER_ARRAY,
        Kind::FloatArray => NT_FLOAT_ARRAY,
    }
}

#[link(name = "ntcore")]
extern "C" {
    fn NT_GetDefaultInstance() -> u32;
    fn NT_GetTopic(inst: u32, name: *const WPI_String) -> u32;
    fn NT_PublishEx(
        topic: u32,
        type_: u32,
        type_str: *const WPI_String,
        properties: *const WPI_String,
        options: *const NT_PubSubOptions,
    ) -> u32;
    fn NT_Unpublish(pubentry: u32);
    fn NT_Subscribe(
        topic: u32,
        type_: u32,
        type_str: *const WPI_String,
        options: *const NT_PubSubOptions,
    ) -> u32;
    fn NT_Unsubscribe(sub: u32);
    fn NT_SetTopicProperty(topic: u32, name: *const WPI_String, value: *const WPI_String) -> i32;
    fn NT_SetBoolean(pubentry: u32, time: i64, value: i32) -> i32;
    fn NT_SetInteger(pubentry: u32, time: i64, value: i64) -> i32;
    fn NT_SetFloat(pubentry: u32, time: i64, value: f32) -> i32;
    fn NT_SetDouble(pubentry: u32, time: i64, value: f64) -> i32;
    fn NT_SetString(pubentry: u32, time: i64, value: *const WPI_String) -> i32;
    fn NT_SetRaw(pubentry: u32, time: i64, value: *const u8, len: usize) -> i32;
    fn NT_SetBooleanArray(pubentry: u32, time: i64, value: *const i32, len: usize) -> i32;
    fn NT_SetIntegerArray(pubentry: u32, time: i64, value: *const i64, len: usize) -> i32;
    fn NT_SetFloatArray(pubentry: u32, time: i64, value: *const f32, len: usize) -> i32;
    fn NT_SetDoubleArray(pubentry: u32, time: i64, value: *const f64, len: usize) -> i32;
    fn NT_SetStringArray(pubentry: u32, time: i64, value: *const WPI_String, len: usize) -> i32;
    fn NT_SetDefaultBoolean(pubentry: u32, value: i32) -> i32;
    fn NT_SetDefaultInteger(pubentry: u32, value: i64) -> i32;
    fn NT_SetDefaultFloat(pubentry: u32, value: f32) -> i32;
    fn NT_SetDefaultDouble(pubentry: u32, value: f64) -> i32;
    fn NT_SetDefaultString(pubentry: u32, value: *const WPI_String) -> i32;
    fn NT_SetDefaultRaw(pubentry: u32, value: *const u8, len: usize) -> i32;
    fn NT_ReadQueueValue(subentry: u32, count: *mut usize) -> *mut NT_Value;
    fn NT_DisposeValueArray(arr: *mut NT_Value, count: usize);
    fn NT_StartServer(
        inst: u32,
        persist_filename: *const WPI_String,
        listen_address: *const WPI_String,
        port3: u32,
        port4: u32,
    );
    fn NT_GetNetworkMode(inst: u32) -> u32;
    fn NT_SubscribeMultiple(
        inst: u32,
        prefixes: *const WPI_String,
        prefixes_len: usize,
        options: *const NT_PubSubOptions,
    ) -> u32;
    fn NT_FlushLocal(inst: u32);
    fn NT_Flush(inst: u32);
}

pub(super) fn topic(name: &str) -> u32 {
    let n = WPI_String::from_str(name);
    unsafe { NT_GetTopic(NT_GetDefaultInstance(), &n) }
}

pub(super) fn publish(topic: u32, kind: Kind, type_str: &str, props: &str) -> u32 {
    let t = WPI_String::from_str(type_str);
    let p = WPI_String::from_str(props);
    let o = NT_PubSubOptions::new();
    unsafe { NT_PublishEx(topic, nt_type(kind), &t, &p, &o) }
}

pub(super) fn unpublish(pubentry: u32) {
    if pubentry != 0 {
        unsafe { NT_Unpublish(pubentry) }
    }
}

pub(super) fn set_property(topic: u32, name: &str, json: &str) {
    let n = WPI_String::from_str(name);
    let v = WPI_String::from_str(json);
    unsafe { NT_SetTopicProperty(topic, &n, &v) };
}

pub(super) fn set(pubentry: u32, value: &Value, time: i64) {
    if pubentry == 0 {
        return;
    }
    unsafe {
        match value {
            Value::Boolean(b) => NT_SetBoolean(pubentry, time, *b as i32),
            Value::Integer(x) => NT_SetInteger(pubentry, time, *x),
            Value::Float(x) => NT_SetFloat(pubentry, time, *x),
            Value::Double(x) => NT_SetDouble(pubentry, time, *x),
            Value::String(s) => NT_SetString(pubentry, time, &WPI_String::from_str(s)),
            Value::Raw(r) => NT_SetRaw(pubentry, time, r.as_ptr(), r.len()),
            Value::BooleanArray(a) => {
                let ints: Vec<i32> = a.iter().map(|&b| b as i32).collect();
                NT_SetBooleanArray(pubentry, time, ints.as_ptr(), ints.len())
            }
            Value::IntegerArray(a) => NT_SetIntegerArray(pubentry, time, a.as_ptr(), a.len()),
            Value::FloatArray(a) => NT_SetFloatArray(pubentry, time, a.as_ptr(), a.len()),
            Value::DoubleArray(a) => NT_SetDoubleArray(pubentry, time, a.as_ptr(), a.len()),
            Value::StringArray(a) => {
                let strs: Vec<WPI_String> = a.iter().map(|s| WPI_String::from_str(s)).collect();
                NT_SetStringArray(pubentry, time, strs.as_ptr(), strs.len())
            }
        };
    }
}

pub(super) fn set_default(pubentry: u32, value: &Value) {
    if pubentry == 0 {
        return;
    }
    unsafe {
        match value {
            Value::Boolean(b) => NT_SetDefaultBoolean(pubentry, *b as i32),
            Value::Integer(x) => NT_SetDefaultInteger(pubentry, *x),
            Value::Float(x) => NT_SetDefaultFloat(pubentry, *x),
            Value::Double(x) => NT_SetDefaultDouble(pubentry, *x),
            Value::String(s) => NT_SetDefaultString(pubentry, &WPI_String::from_str(s)),
            Value::Raw(r) => NT_SetDefaultRaw(pubentry, r.as_ptr(), r.len()),
            // Array defaults are only set locally (the first Set publishes them).
            _ => 0,
        };
    }
}

pub(super) fn subscribe(
    topic: u32,
    kind: Kind,
    type_str: &str,
    options: &super::PubSubOptions,
) -> u32 {
    let t = WPI_String::from_str(type_str);
    let mut o = NT_PubSubOptions::new();
    o.poll_storage = options.poll_storage;
    if options.periodic > 0.0 {
        o.periodic = options.periodic;
    }
    o.send_all = options.send_all as i32;
    o.keep_duplicates = options.keep_duplicates as i32;
    // Local values are already in the store: only take what the network sends.
    o.disable_local = 1;
    unsafe { NT_Subscribe(topic, nt_type(kind), &t, &o) }
}

pub(super) fn unsubscribe(sub: u32) {
    if sub != 0 {
        unsafe { NT_Unsubscribe(sub) }
    }
}

/// # Safety
/// `v` must be a value ntcore returned.
unsafe fn convert(v: &NT_Value) -> Option<Value> {
    let arr = v.data.v_array;
    Some(match v.type_ {
        NT_BOOLEAN => Value::Boolean(v.data.v_boolean != 0),
        NT_INTEGER => Value::Integer(v.data.v_int),
        NT_FLOAT => Value::Float(v.data.v_float),
        NT_DOUBLE => Value::Double(v.data.v_double),
        NT_STRING => Value::String(
            WPI_String {
                str_: arr.arr as *const c_char,
                len: arr.size,
            }
            .to_string(),
        ),
        NT_RAW => Value::Raw(std::slice::from_raw_parts(arr.arr, arr.size).to_vec()),
        NT_BOOLEAN_ARRAY => Value::BooleanArray(
            std::slice::from_raw_parts(arr.arr as *const i32, arr.size)
                .iter()
                .map(|&b| b != 0)
                .collect(),
        ),
        NT_INTEGER_ARRAY => Value::IntegerArray(
            std::slice::from_raw_parts(arr.arr as *const i64, arr.size).to_vec(),
        ),
        NT_FLOAT_ARRAY => {
            Value::FloatArray(std::slice::from_raw_parts(arr.arr as *const f32, arr.size).to_vec())
        }
        NT_DOUBLE_ARRAY => {
            Value::DoubleArray(std::slice::from_raw_parts(arr.arr as *const f64, arr.size).to_vec())
        }
        NT_STRING_ARRAY => Value::StringArray(
            std::slice::from_raw_parts(arr.arr as *const WPI_String, arr.size)
                .iter()
                .map(|s| s.to_string())
                .collect(),
        ),
        _ => return None,
    })
}

pub(super) fn read_queue(sub: u32) -> Vec<(Value, i64)> {
    if sub == 0 {
        return Vec::new();
    }
    let mut count = 0usize;
    unsafe {
        let arr = NT_ReadQueueValue(sub, &mut count);
        if arr.is_null() {
            return Vec::new();
        }
        let out = std::slice::from_raw_parts(arr, count)
            .iter()
            .filter_map(|v| convert(v).map(|x| (x, v.last_change)))
            .collect();
        NT_DisposeValueArray(arr, count);
        out
    }
}

/// What `frc::RobotBase`'s constructor does on a robot: subscribe to everything (so persistent
/// values reach the robot), start the server with the persistent file and wait (up to 1 s) for it.
pub(super) fn start_server(persist_filename: &str) {
    unsafe {
        let inst = NT_GetDefaultInstance();
        let empty = WPI_String::from_str("");
        let o = NT_PubSubOptions::new();
        NT_SubscribeMultiple(inst, &empty, 1, &o);
        let persist = WPI_String::from_str(persist_filename);
        let any = WPI_String::from_str("");
        NT_StartServer(inst, &persist, &any, 1735, 5810);
        let mut count = 0;
        while NT_GetNetworkMode(inst) & 0x08 != 0 {
            std::thread::sleep(std::time::Duration::from_millis(10));
            count += 1;
            if count > 100 {
                eprintln!("timed out while waiting for NT server to start");
                break;
            }
        }
    }
}

pub(super) fn flush_local() {
    unsafe { NT_FlushLocal(NT_GetDefaultInstance()) }
}

pub(super) fn flush() {
    unsafe { NT_Flush(NT_GetDefaultInstance()) }
}
