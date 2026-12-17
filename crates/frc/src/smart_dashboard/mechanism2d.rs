//! `frc::Mechanism2d`, `frc::MechanismRoot2d`, `frc::MechanismLigament2d` and `frc::Color8Bit`: a
//! 2D stick-figure view of a mechanism for dashboards.
//!
//! Layout in NetworkTables (under the Mechanism2d's table): "dims" `[w, h]`, "backgroundColor"
//! "#RRGGBB", then one subtable per root ("x", "y") holding one subtable per ligament (".type"
//! "line", "color", "angle" in degrees, "weight", "length"), nested as appended. Roots and
//! children are kept in name order (WPILib's `StringMap` is a sorted map).
//!
//! Angles here are degrees, as `MechanismLigament2d` stores and publishes them.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use super::{Sendable, SendableBuilder};
use crate::nt::{DoublePublisher, NetworkTable, PubSubOptions, StringPublisher};

/// `frc::Color8Bit`: an RGB color, each 0-255.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Color8Bit {
    pub red: i32,
    pub green: i32,
    pub blue: i32,
}

impl Color8Bit {
    /// Clamps each component to 0-255.
    pub const fn new(r: i32, g: i32, b: i32) -> Self {
        const fn clamp(v: i32) -> i32 {
            if v < 0 {
                0
            } else if v > 255 {
                255
            } else {
                v
            }
        }
        Color8Bit {
            red: clamp(r),
            green: clamp(g),
            blue: clamp(b),
        }
    }

    /// `HexString`: "#RRGGBB" (uppercase).
    pub fn hex_string(&self) -> String {
        format!("#{:02X}{:02X}{:02X}", self.red, self.green, self.blue)
    }

    /// `FromHexString("#RRGGBB")` (None if it isn't one).
    pub fn from_hex_string(hex: &str) -> Option<Self> {
        if hex.len() != 7 || !hex.starts_with('#') {
            return None;
        }
        let r = i32::from_str_radix(&hex[1..3], 16).ok()?;
        let g = i32::from_str_radix(&hex[3..5], 16).ok()?;
        let b = i32::from_str_radix(&hex[5..7], 16).ok()?;
        Some(Color8Bit::new(r, g, b))
    }
}

struct LigamentEntries {
    _type: StringPublisher,
    color: StringPublisher,
    angle: DoublePublisher,
    weight: DoublePublisher,
    length: DoublePublisher,
}

struct LigamentState {
    name: String,
    length: f64,
    angle: f64,
    weight: f64,
    color: String,
    entries: Option<LigamentEntries>,
    table: Option<NetworkTable>,
    children: BTreeMap<String, MechanismLigament2d>,
}

/// `frc::MechanismLigament2d`: a line segment from its parent's end. A cheap handle: clones
/// share the ligament.
#[derive(Clone)]
pub struct MechanismLigament2d {
    state: Rc<RefCell<LigamentState>>,
}

impl std::fmt::Debug for MechanismLigament2d {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = self.state.borrow();
        f.debug_struct("MechanismLigament2d")
            .field("name", &s.name)
            .field("length", &s.length)
            .field("angle", &s.angle)
            .finish()
    }
}

fn append_child(
    children: &mut BTreeMap<String, MechanismLigament2d>,
    table: &Option<NetworkTable>,
    name: &str,
    length: f64,
    angle_deg: f64,
    line_width: f64,
    color: Color8Bit,
) -> MechanismLigament2d {
    if children.contains_key(name) {
        panic!("MechanismObject names must be unique! `{name}` was inserted twice!");
    }
    let lig = MechanismLigament2d::new(name, length, angle_deg, line_width, color);
    children.insert(name.to_string(), lig.clone());
    if let Some(t) = table {
        lig.update(t.get_sub_table(name));
    }
    lig
}

impl MechanismLigament2d {
    fn new(name: &str, length: f64, angle_deg: f64, line_weight: f64, color: Color8Bit) -> Self {
        MechanismLigament2d {
            state: Rc::new(RefCell::new(LigamentState {
                name: name.to_string(),
                length,
                angle: angle_deg,
                weight: line_weight,
                color: color.hex_string(),
                entries: None,
                table: None,
                children: BTreeMap::new(),
            })),
        }
    }

    /// `MechanismObject2d::Update`: (re)publish under `table`, then the children.
    fn update(&self, table: NetworkTable) {
        let children: Vec<(String, MechanismLigament2d)> = {
            let mut s = self.state.borrow_mut();
            // UpdateEntries
            let type_pub = table.get_string_topic(".type").publish_ex(
                "string",
                "{\"SmartDashboard\":\"line\"}",
                PubSubOptions::default(),
            );
            type_pub.set("line");
            let color = table.get_string_topic("color").publish();
            color.set(s.color.clone());
            let angle = table.get_double_topic("angle").publish();
            angle.set(s.angle);
            let weight = table.get_double_topic("weight").publish();
            weight.set(s.weight);
            let length = table.get_double_topic("length").publish();
            length.set(s.length);
            s.entries = Some(LigamentEntries {
                _type: type_pub,
                color,
                angle,
                weight,
                length,
            });
            s.table = Some(table.clone());
            s.children
                .iter()
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect()
        };
        for (name, child) in children {
            child.update(table.get_sub_table(&name));
        }
    }

    /// `GetName`.
    pub fn get_name(&self) -> String {
        self.state.borrow().name.clone()
    }

    /// `Append<MechanismLigament2d>(name, length, angle, lineWidth, color)`: a child ligament
    /// (angle in degrees, relative to this one). Names must be unique among siblings.
    pub fn append_ligament(
        &self,
        name: &str,
        length: f64,
        angle_deg: f64,
        line_width: f64,
        color: Color8Bit,
    ) -> MechanismLigament2d {
        let mut s = self.state.borrow_mut();
        let table = s.table.clone();
        append_child(
            &mut s.children,
            &table,
            name,
            length,
            angle_deg,
            line_width,
            color,
        )
    }

    /// `SetColor`.
    pub fn set_color(&self, color: Color8Bit) {
        let mut s = self.state.borrow_mut();
        s.color = color.hex_string();
        if let Some(e) = &s.entries {
            e.color.set(s.color.clone());
        }
    }
    /// `GetColor`.
    pub fn get_color(&self) -> Color8Bit {
        Color8Bit::from_hex_string(&self.state.borrow().color).unwrap_or_default()
    }
    /// `SetAngle` (degrees).
    pub fn set_angle(&self, angle_deg: f64) {
        let mut s = self.state.borrow_mut();
        s.angle = angle_deg;
        if let Some(e) = &s.entries {
            e.angle.set(angle_deg);
        }
    }
    /// `GetAngle` (degrees).
    pub fn get_angle(&self) -> f64 {
        self.state.borrow().angle
    }
    /// `SetLineWeight`.
    pub fn set_line_weight(&self, line_width: f64) {
        let mut s = self.state.borrow_mut();
        s.weight = line_width;
        if let Some(e) = &s.entries {
            e.weight.set(line_width);
        }
    }
    /// `GetLineWeight`.
    pub fn get_line_weight(&self) -> f64 {
        self.state.borrow().weight
    }
    /// `SetLength`.
    pub fn set_length(&self, length: f64) {
        let mut s = self.state.borrow_mut();
        s.length = length;
        if let Some(e) = &s.entries {
            e.length.set(length);
        }
    }
    /// `GetLength`.
    pub fn get_length(&self) -> f64 {
        self.state.borrow().length
    }
}

struct RootState {
    name: String,
    x: f64,
    y: f64,
    x_pub: Option<DoublePublisher>,
    y_pub: Option<DoublePublisher>,
    table: Option<NetworkTable>,
    children: BTreeMap<String, MechanismLigament2d>,
}

impl RootState {
    fn flush(&self) {
        if let Some(p) = &self.x_pub {
            p.set(self.x);
        }
        if let Some(p) = &self.y_pub {
            p.set(self.y);
        }
    }
}

/// `frc::MechanismRoot2d`: where a chain of ligaments starts. A cheap handle.
#[derive(Clone)]
pub struct MechanismRoot2d {
    state: Rc<RefCell<RootState>>,
}

impl std::fmt::Debug for MechanismRoot2d {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = self.state.borrow();
        f.debug_struct("MechanismRoot2d")
            .field("name", &s.name)
            .field("x", &s.x)
            .field("y", &s.y)
            .finish()
    }
}

impl MechanismRoot2d {
    fn update(&self, table: NetworkTable) {
        let children: Vec<(String, MechanismLigament2d)> = {
            let mut s = self.state.borrow_mut();
            s.x_pub = Some(table.get_double_topic("x").publish());
            s.y_pub = Some(table.get_double_topic("y").publish());
            s.flush();
            s.table = Some(table.clone());
            s.children
                .iter()
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect()
        };
        for (name, child) in children {
            child.update(table.get_sub_table(&name));
        }
    }

    /// `GetName`.
    pub fn get_name(&self) -> String {
        self.state.borrow().name.clone()
    }

    /// `SetPosition(x, y)`.
    pub fn set_position(&self, x: f64, y: f64) {
        let mut s = self.state.borrow_mut();
        s.x = x;
        s.y = y;
        s.flush();
    }

    /// `Append<MechanismLigament2d>(name, length, angle, lineWidth, color)` (angle in degrees).
    pub fn append_ligament(
        &self,
        name: &str,
        length: f64,
        angle_deg: f64,
        line_width: f64,
        color: Color8Bit,
    ) -> MechanismLigament2d {
        let mut s = self.state.borrow_mut();
        let table = s.table.clone();
        append_child(
            &mut s.children,
            &table,
            name,
            length,
            angle_deg,
            line_width,
            color,
        )
    }
}

struct MechState {
    width: f64,
    height: f64,
    color: String,
    roots: BTreeMap<String, MechanismRoot2d>,
    table: Option<NetworkTable>,
    dims_pub: Option<crate::nt::DoubleArrayPublisher>,
    color_pub: Option<StringPublisher>,
}

/// `frc::Mechanism2d`: the canvas (`width` x `height`) roots are placed on. A cheap handle.
#[derive(Clone)]
pub struct Mechanism2d {
    state: Rc<RefCell<MechState>>,
}

impl std::fmt::Debug for Mechanism2d {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = self.state.borrow();
        f.debug_struct("Mechanism2d")
            .field("width", &s.width)
            .field("height", &s.height)
            .field("roots", &s.roots)
            .finish()
    }
}

impl Mechanism2d {
    /// The default line width of a ligament (`MechanismLigament2d` lineWidth = 6).
    pub const DEFAULT_LINE_WIDTH: f64 = 6.0;
    /// The default ligament color ({235, 137, 52}).
    pub const DEFAULT_LIGAMENT_COLOR: Color8Bit = Color8Bit::new(235, 137, 52);
    /// The default background ({0, 0, 32}).
    pub const DEFAULT_BACKGROUND: Color8Bit = Color8Bit::new(0, 0, 32);

    /// `Mechanism2d(width, height)` with the default background.
    pub fn new(width: f64, height: f64) -> Self {
        Self::with_background(width, height, Self::DEFAULT_BACKGROUND)
    }

    /// `Mechanism2d(width, height, backgroundColor)`.
    pub fn with_background(width: f64, height: f64, background: Color8Bit) -> Self {
        Mechanism2d {
            state: Rc::new(RefCell::new(MechState {
                width,
                height,
                color: background.hex_string(),
                roots: BTreeMap::new(),
                table: None,
                dims_pub: None,
                color_pub: None,
            })),
        }
    }

    /// `GetRoot(name, x, y)`: the root named `name`, created at (x, y) on first use.
    pub fn get_root(&self, name: &str, x: f64, y: f64) -> MechanismRoot2d {
        let (root, table) = {
            let mut s = self.state.borrow_mut();
            if let Some(r) = s.roots.get(name) {
                return r.clone();
            }
            let r = MechanismRoot2d {
                state: Rc::new(RefCell::new(RootState {
                    name: name.to_string(),
                    x,
                    y,
                    x_pub: None,
                    y_pub: None,
                    table: None,
                    children: BTreeMap::new(),
                })),
            };
            s.roots.insert(name.to_string(), r.clone());
            (r, s.table.clone())
        };
        if let Some(t) = table {
            root.update(t.get_sub_table(name));
        }
        root
    }

    /// `SetBackgroundColor`.
    pub fn set_background_color(&self, color: Color8Bit) {
        let mut s = self.state.borrow_mut();
        s.color = color.hex_string();
        if let Some(p) = &s.color_pub {
            p.set(s.color.clone());
        }
    }
}

impl Sendable for Mechanism2d {
    fn init_sendable(&self, builder: &mut SendableBuilder) {
        builder.set_smart_dashboard_type("Mechanism2d");
        let table = builder.get_table().clone();
        let roots: Vec<(String, MechanismRoot2d)> = {
            let mut s = self.state.borrow_mut();
            let dims = table.get_double_array_topic("dims").publish();
            dims.set(vec![s.width, s.height]);
            let color = table.get_string_topic("backgroundColor").publish();
            color.set(s.color.clone());
            s.dims_pub = Some(dims);
            s.color_pub = Some(color);
            s.table = Some(table.clone());
            s.roots
                .iter()
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect()
        };
        for (name, root) in roots {
            root.update(table.get_sub_table(&name));
        }
    }

    fn sendable_id(&self) -> Option<usize> {
        Some(Rc::as_ptr(&self.state) as usize)
    }
}
