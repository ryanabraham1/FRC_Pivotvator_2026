//! `frc::SmartDashboard`: values and [`Sendable`] widgets under "/SmartDashboard" in
//! NetworkTables, and the widgets the robot puts there ([`Field2d`], [`Mechanism2d`]).
//!
//! The registry of put Sendables is thread-local (like the rest of the simulated robot).

mod field2d;
mod mechanism2d;
mod sendable;

use std::cell::RefCell;
use std::collections::BTreeMap;

pub use field2d::{Field2d, FieldObject2d};
pub use mechanism2d::{Color8Bit, Mechanism2d, MechanismLigament2d, MechanismRoot2d};
pub use sendable::{Sendable, SendableBuilder};

use crate::nt::{NetworkTable, NetworkTableEntry, NetworkTableInstance, Value};

struct Registered {
    id: Option<usize>,
    builder: Option<SendableBuilder>,
}

#[derive(Default)]
struct Instance {
    /// key -> the Sendable put there (`tablesToData`, a sorted map in WPILib 2026).
    tables_to_data: BTreeMap<String, Registered>,
    entries: BTreeMap<String, NetworkTableEntry>,
}

thread_local! {
    static INSTANCE: RefCell<Instance> = RefCell::new(Instance::default());
}

fn table() -> NetworkTable {
    NetworkTableInstance::get_default().get_table("SmartDashboard")
}

/// `SmartDashboard::PutData(key, data)`: publishes `data` under "/SmartDashboard/<key>": runs its
/// `init_sendable`, publishes its values, starts its listeners and sets ".name" to `key`. Putting
/// the same object (same [`Sendable::sendable_id`]) under the key again does nothing.
pub fn put_data(key: &str, data: &dyn Sendable) {
    let id = data.sendable_id();
    let same = INSTANCE.with(|i| {
        i.borrow()
            .tables_to_data
            .get(key)
            .map(|r| id.is_some() && r.id == id)
            .unwrap_or(false)
    });
    if same {
        return;
    }
    let data_table = table().get_sub_table(key);
    let mut builder = SendableBuilder::new(data_table.clone());
    // SendableRegistry::Publish: ClearProperties, InitSendable, Update.
    builder.clear_properties();
    data.init_sendable(&mut builder);
    builder.update();
    builder.start_listeners();
    let name_entry = data_table.get_entry(".name");
    name_entry.set_string(key);
    INSTANCE.with(|i| {
        let mut i = i.borrow_mut();
        i.tables_to_data.insert(
            key.to_string(),
            Registered {
                id,
                builder: Some(builder),
            },
        );
        i.entries.insert(format!("{key}/.name"), name_entry);
    });
}

/// Whether something is put under `key` (`GetData` without the object).
pub fn has_data(key: &str) -> bool {
    INSTANCE.with(|i| i.borrow().tables_to_data.contains_key(key))
}

/// The id of the Sendable put under `key` (what `GetData` compares).
pub fn get_data_id(key: &str) -> Option<usize> {
    INSTANCE.with(|i| i.borrow().tables_to_data.get(key).and_then(|r| r.id))
}

/// `SmartDashboard::UpdateValues()`: every put Sendable publishes its values and applies what the
/// dashboard set (in key order). TimedRobot calls this after `RobotPeriodic`.
pub fn update_values() {
    let keys: Vec<String> = INSTANCE.with(|i| i.borrow().tables_to_data.keys().cloned().collect());
    for key in keys {
        // Take the builder out while it runs: its callbacks may use SmartDashboard.
        let builder = INSTANCE.with(|i| {
            i.borrow_mut()
                .tables_to_data
                .get_mut(&key)
                .and_then(|r| r.builder.take())
        });
        if let Some(mut b) = builder {
            b.update();
            INSTANCE.with(|i| {
                if let Some(r) = i.borrow_mut().tables_to_data.get_mut(&key) {
                    if r.builder.is_none() {
                        r.builder = Some(b);
                    }
                }
            });
        }
    }
}

fn with_entry<R>(key: &str, f: impl FnOnce(&NetworkTableEntry) -> R) -> R {
    let exists = INSTANCE.with(|i| i.borrow().entries.contains_key(key));
    if !exists {
        let e = table().get_entry(key);
        INSTANCE.with(|i| i.borrow_mut().entries.insert(key.to_string(), e));
    }
    INSTANCE.with(|i| f(i.borrow().entries.get(key).unwrap()))
}

/// `SmartDashboard::GetEntry(key)` (by name; the entry lives as long as the program).
pub fn get_entry_value(key: &str) -> Option<Value> {
    with_entry(key, |e| e.get_value().map(|v| v.value))
}

/// `SmartDashboard::ContainsKey`.
pub fn contains_key(key: &str) -> bool {
    with_entry(key, |e| e.exists())
}

/// `SmartDashboard::PutBoolean`.
pub fn put_boolean(key: &str, value: bool) -> bool {
    with_entry(key, |e| e.set_boolean(value))
}
/// `SmartDashboard::SetDefaultBoolean`.
pub fn set_default_boolean(key: &str, value: bool) -> bool {
    with_entry(key, |e| e.set_default_boolean(value))
}
/// `SmartDashboard::GetBoolean`.
pub fn get_boolean(key: &str, default_value: bool) -> bool {
    with_entry(key, |e| e.get_boolean(default_value))
}
/// `SmartDashboard::PutNumber`.
pub fn put_number(key: &str, value: f64) -> bool {
    with_entry(key, |e| e.set_double(value))
}
/// `SmartDashboard::SetDefaultNumber`.
pub fn set_default_number(key: &str, value: f64) -> bool {
    with_entry(key, |e| e.set_default_double(value))
}
/// `SmartDashboard::GetNumber`.
pub fn get_number(key: &str, default_value: f64) -> f64 {
    with_entry(key, |e| e.get_double(default_value))
}
/// `SmartDashboard::PutString`.
pub fn put_string(key: &str, value: &str) -> bool {
    with_entry(key, |e| e.set_string(value))
}
/// `SmartDashboard::SetDefaultString`.
pub fn set_default_string(key: &str, value: &str) -> bool {
    with_entry(key, |e| e.set_default_string(value))
}
/// `SmartDashboard::GetString`.
pub fn get_string(key: &str, default_value: &str) -> String {
    with_entry(key, |e| e.get_string(default_value))
}
/// `SmartDashboard::PutNumberArray`.
pub fn put_number_array(key: &str, value: &[f64]) -> bool {
    with_entry(key, |e| e.set_double_array(value))
}
/// `SmartDashboard::GetNumberArray`.
pub fn get_number_array(key: &str, default_value: &[f64]) -> Vec<f64> {
    with_entry(key, |e| e.get_double_array(default_value))
}
/// `SmartDashboard::PutStringArray`.
pub fn put_string_array(key: &str, value: &[String]) -> bool {
    with_entry(key, |e| e.set_string_array(value))
}
/// `SmartDashboard::GetStringArray`.
pub fn get_string_array(key: &str, default_value: &[String]) -> Vec<String> {
    with_entry(key, |e| e.get_string_array(default_value))
}
/// `SmartDashboard::PutBooleanArray`.
pub fn put_boolean_array(key: &str, value: &[bool]) -> bool {
    with_entry(key, |e| e.set_boolean_array(value))
}
/// `SmartDashboard::GetBooleanArray`.
pub fn get_boolean_array(key: &str, default_value: &[bool]) -> Vec<bool> {
    with_entry(key, |e| e.get_boolean_array(default_value))
}
