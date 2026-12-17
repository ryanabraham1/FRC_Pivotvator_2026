//! `wpi::Sendable` and `wpi::SendableBuilder` (`frc::SendableBuilderImpl`): an object that
//! describes itself to a dashboard as a table of properties.
//!
//! A [`Sendable`] adds properties in `init_sendable`; each has a getter (published every
//! [`SendableBuilder::update`]) and/or a setter (called with the values a dashboard sets, once the
//! builder's listeners are started). In C++ the callbacks capture `this`; in Rust they are
//! `'static` closures, so a Sendable keeps the state they read behind an `Rc` (see
//! [`crate::smart_dashboard::Field2d`]).

use crate::nt::{
    self, BooleanPublisher, NetworkTable, NtValue, PubSubOptions, Publisher, StringPublisher,
    Subscriber, TypedTopic,
};

/// `wpi::Sendable`.
pub trait Sendable {
    /// `InitSendable`: add this object's properties to `builder`.
    fn init_sendable(&self, builder: &mut SendableBuilder);

    /// Identifies the object for `SmartDashboard::PutData` (C++ compares pointers): putting the
    /// same object under a key again does nothing. Handles over shared state return the address
    /// of that state; the default is `None` (every put rebuilds).
    fn sendable_id(&self) -> Option<usize> {
        None
    }
}

trait Property {
    fn update(&mut self, controllable: bool, time: i64);
}

/// Publishes a property's getter value at a time.
type UpdateNetwork<T> = Box<dyn FnMut(&Publisher<T>, i64)>;
/// Hands the dashboard's values to a property's setter.
type UpdateLocal<T> = Box<dyn FnMut(&Subscriber<T>)>;

/// `SendableBuilderImpl::PropertyImpl<Topic>`.
struct PropertyImpl<T: NtValue> {
    publisher: Option<Publisher<T>>,
    subscriber: Option<Subscriber<T>>,
    update_network: Option<UpdateNetwork<T>>,
    update_local: Option<UpdateLocal<T>>,
}

impl<T: NtValue> Property for PropertyImpl<T> {
    fn update(&mut self, controllable: bool, time: i64) {
        if controllable {
            if let (Some(sub), Some(f)) = (&self.subscriber, &mut self.update_local) {
                f(sub);
            }
        }
        if let (Some(p), Some(f)) = (&self.publisher, &mut self.update_network) {
            f(p, time);
        }
    }
}

/// `frc::SendableBuilderImpl` (also `nt::NTSendableBuilder`): builds a Sendable's NetworkTables
/// table.
pub struct SendableBuilder {
    table: NetworkTable,
    properties: Vec<Box<dyn Property>>,
    type_publisher: Option<StringPublisher>,
    controllable_publisher: Option<BooleanPublisher>,
    actuator_publisher: Option<BooleanPublisher>,
    update_tables: Vec<Box<dyn FnMut()>>,
    controllable: bool,
    actuator: bool,
}

impl SendableBuilder {
    /// A builder on `table` (`SetTable`): publishes ".controllable" (default false).
    pub fn new(table: NetworkTable) -> Self {
        let controllable = table.get_boolean_topic(".controllable").publish();
        controllable.set_default(false);
        SendableBuilder {
            table,
            properties: Vec::new(),
            type_publisher: None,
            controllable_publisher: Some(controllable),
            actuator_publisher: None,
            update_tables: Vec::new(),
            controllable: false,
            actuator: false,
        }
    }

    /// `GetTable`.
    pub fn get_table(&self) -> &NetworkTable {
        &self.table
    }

    /// `IsPublished`.
    pub fn is_published(&self) -> bool {
        true
    }

    /// `IsActuator`.
    pub fn is_actuator(&self) -> bool {
        self.actuator
    }

    /// `Update`: every getter publishes its value (stamped with one `nt::Now()`); setters see the
    /// values set since the last update (once listeners started).
    pub fn update(&mut self) {
        let time = nt::now();
        for p in &mut self.properties {
            p.update(self.controllable, time);
        }
        for f in &mut self.update_tables {
            f();
        }
    }

    /// `StartListeners`: setters start receiving values; ".controllable" becomes true.
    pub fn start_listeners(&mut self) {
        self.controllable = true;
        if let Some(p) = &self.controllable_publisher {
            p.set(true);
        }
    }

    /// `StopListeners`.
    pub fn stop_listeners(&mut self) {
        self.controllable = false;
        if let Some(p) = &self.controllable_publisher {
            p.set(false);
        }
    }

    /// `ClearProperties`.
    pub fn clear_properties(&mut self) {
        self.properties.clear();
    }

    /// `SetSmartDashboardType`: ".type", with property {"SmartDashboard": type}.
    pub fn set_smart_dashboard_type(&mut self, type_: &str) {
        if self.type_publisher.is_none() {
            let topic: TypedTopic<String> = self.table.get_string_topic(".type");
            self.type_publisher = Some(topic.publish_ex(
                "string",
                &format!("{{\"SmartDashboard\":{}}}", nt::json_string(type_)),
                PubSubOptions::default(),
            ));
        }
        if let Some(p) = &self.type_publisher {
            p.set(type_);
        }
    }

    /// `SetActuator`: ".actuator".
    pub fn set_actuator(&mut self, value: bool) {
        if self.actuator_publisher.is_none() {
            self.actuator_publisher = Some(self.table.get_boolean_topic(".actuator").publish());
        }
        if let Some(p) = &self.actuator_publisher {
            p.set(value);
        }
        self.actuator = value;
    }

    /// `SetUpdateTable`: `f` runs at every update.
    pub fn set_update_table(&mut self, f: impl FnMut() + 'static) {
        self.update_tables.push(Box::new(f));
    }

    fn add_property<T: NtValue + 'static>(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> T>>,
        setter: Option<Box<dyn Fn(T)>>,
    ) {
        let topic: TypedTopic<T> = TypedTopic::new(&format!("{}/{}", self.table.get_path(), key));
        let mut prop = PropertyImpl::<T> {
            publisher: None,
            subscriber: None,
            update_network: None,
            update_local: None,
        };
        if let Some(getter) = getter {
            prop.publisher = Some(topic.publish());
            prop.update_network = Some(Box::new(move |p: &Publisher<T>, time| {
                p.set_with_time(getter(), time)
            }));
        }
        if let Some(setter) = setter {
            let exclude = prop.publisher.as_ref().map(|p| p.get_handle());
            let default = default_value::<T>();
            prop.subscriber = Some(topic.subscribe_with_options(
                default,
                PubSubOptions {
                    exclude_publisher: exclude,
                    ..Default::default()
                },
            ));
            prop.update_local = Some(Box::new(move |s: &Subscriber<T>| {
                for v in s.read_queue() {
                    setter(v.value);
                }
            }));
        }
        self.properties.push(Box::new(prop));
    }

    fn publish_const<T: NtValue + 'static>(&mut self, key: &str, value: T) {
        let topic: TypedTopic<T> = TypedTopic::new(&format!("{}/{}", self.table.get_path(), key));
        let p = topic.publish();
        p.set(value);
        self.properties.push(Box::new(PropertyImpl::<T> {
            publisher: Some(p),
            subscriber: None,
            update_network: None,
            update_local: None,
        }));
    }

    /// `AddBooleanProperty`.
    pub fn add_boolean_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> bool>>,
        setter: Option<Box<dyn Fn(bool)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `AddIntegerProperty`.
    pub fn add_integer_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> i64>>,
        setter: Option<Box<dyn Fn(i64)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `AddFloatProperty`.
    pub fn add_float_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> f32>>,
        setter: Option<Box<dyn Fn(f32)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `AddDoubleProperty`.
    pub fn add_double_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> f64>>,
        setter: Option<Box<dyn Fn(f64)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `AddStringProperty`.
    pub fn add_string_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> String>>,
        setter: Option<Box<dyn Fn(String)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `AddBooleanArrayProperty`.
    pub fn add_boolean_array_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> Vec<bool>>>,
        setter: Option<Box<dyn Fn(Vec<bool>)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `AddIntegerArrayProperty`.
    pub fn add_integer_array_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> Vec<i64>>>,
        setter: Option<Box<dyn Fn(Vec<i64>)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `AddDoubleArrayProperty`.
    pub fn add_double_array_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> Vec<f64>>>,
        setter: Option<Box<dyn Fn(Vec<f64>)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `AddStringArrayProperty`.
    pub fn add_string_array_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> Vec<String>>>,
        setter: Option<Box<dyn Fn(Vec<String>)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `AddRawProperty`.
    pub fn add_raw_property(
        &mut self,
        key: &str,
        getter: Option<Box<dyn Fn() -> Vec<u8>>>,
        setter: Option<Box<dyn Fn(Vec<u8>)>>,
    ) {
        self.add_property(key, getter, setter);
    }
    /// `PublishConstBoolean`.
    pub fn publish_const_boolean(&mut self, key: &str, value: bool) {
        self.publish_const(key, value);
    }
    /// `PublishConstInteger`.
    pub fn publish_const_integer(&mut self, key: &str, value: i64) {
        self.publish_const(key, value);
    }
    /// `PublishConstDouble`.
    pub fn publish_const_double(&mut self, key: &str, value: f64) {
        self.publish_const(key, value);
    }
    /// `PublishConstString`.
    pub fn publish_const_string(&mut self, key: &str, value: &str) {
        self.publish_const(key, value.to_string());
    }
    /// `PublishConstStringArray`.
    pub fn publish_const_string_array(&mut self, key: &str, value: Vec<String>) {
        self.publish_const(key, value);
    }
    /// `PublishConstDoubleArray`.
    pub fn publish_const_double_array(&mut self, key: &str, value: Vec<f64>) {
        self.publish_const(key, value);
    }
}

fn default_value<T: NtValue>() -> T {
    use nt::{Kind, Value};
    let v = match T::KIND {
        Kind::Boolean => Value::Boolean(false),
        Kind::Integer => Value::Integer(0),
        Kind::Float => Value::Float(0.0),
        Kind::Double => Value::Double(0.0),
        Kind::String => Value::String(String::new()),
        Kind::BooleanArray => Value::BooleanArray(Vec::new()),
        Kind::IntegerArray => Value::IntegerArray(Vec::new()),
        Kind::FloatArray => Value::FloatArray(Vec::new()),
        Kind::DoubleArray => Value::DoubleArray(Vec::new()),
        Kind::StringArray => Value::StringArray(Vec::new()),
        Kind::Raw | Kind::Unassigned => Value::Raw(Vec::new()),
    };
    T::from_value(&v).expect("default of the topic's own kind")
}
