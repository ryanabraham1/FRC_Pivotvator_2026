//! `commands/AutoChooser.h` + `AutoChooser.cpp`.
//!
//! Rust shape: the C++ routine holds references to the drivetrain and superstructure; here the
//! routine is handed the robot's context `C` on every call ([`AutoRoutine::start`] and friends),
//! so the chooser is generic over it. The C++ chooser is a `wpi::Sendable` ("String Chooser");
//! the
//! dashboard's "selected" setter is [`AutoChooser::request_selection`], and the properties it
//! publishes are [`AutoChooser::instance`], [`AutoChooser::options`] and
//! [`AutoChooser::selected`] (default [`NONE_NAME`]).

use crate::platform::{driver_station, report_warning};
use frc::smart_dashboard::{Sendable, SendableBuilder};
use std::collections::BTreeMap;
use std::{
    cell::{Cell, RefCell},
    rc::Rc,
};

/// An autonomous routine. RobotContainer calls start() when autonomous is enabled, periodic()
/// every autonomous loop after that (starting with the same loop as start()), and stop() when
/// autonomous ends. While a routine runs, it owns the drivetrain.
pub trait AutoRoutine<C> {
    fn start(&mut self, ctx: &mut C);
    fn periodic(&mut self, ctx: &mut C);
    fn stop(&mut self, ctx: &mut C);
    /// The routine ran to its end (not failed, not still running).
    fn completed(&self) -> bool {
        false
    }
}

/// An option's routine builder; `None` for "Nothing".
pub type Generator<C> = Box<dyn FnMut() -> Option<Box<dyn AutoRoutine<C>>>>;

pub const NONE_NAME: &str = "Nothing";

thread_local! {
    static INSTANCES: Cell<i32> = const { Cell::new(0) };
}

/// Dashboard chooser for autonomous routines. The selected routine is built while disabled (so
/// the first autonomous loop does not pay for it).
pub struct AutoChooser<C> {
    generators: BTreeMap<String, Generator<C>>,
    order: Vec<String>,
    instance: i32,
    selected: String,
    built_for: String,
    built: Option<Box<dyn AutoRoutine<C>>>,
    requested: Rc<Cell<Option<String>>>,
    active: Rc<RefCell<String>>,
}

impl<C> Default for AutoChooser<C> {
    fn default() -> Self {
        Self::new()
    }
}

impl<C> AutoChooser<C> {
    pub const NONE_NAME: &'static str = NONE_NAME;

    pub fn new() -> Self {
        let instance = INSTANCES.with(|n| {
            let i = n.get();
            n.set(i + 1);
            i
        });
        let mut generators: BTreeMap<String, Generator<C>> = BTreeMap::new();
        generators.insert(NONE_NAME.to_string(), Box::new(|| None));
        // TODO(frc): wpi::SendableRegistry::Add(this, "AutoChooser", instance).
        AutoChooser {
            generators,
            order: vec![NONE_NAME.to_string()],
            instance,
            selected: NONE_NAME.to_string(),
            built_for: NONE_NAME.to_string(),
            built: None,
            requested: Default::default(),
            active: Rc::new(RefCell::new(NONE_NAME.into())),
        }
    }

    /// Adds an option; `generator` runs only when this option is selected.
    pub fn add_routine(
        &mut self,
        name: &str,
        generator: impl FnMut() -> Option<Box<dyn AutoRoutine<C>>> + 'static,
    ) -> &mut Self {
        if !self.generators.contains_key(name) {
            self.order.push(name.to_string());
        }
        self.generators
            .insert(name.to_string(), Box::new(generator));
        self
    }

    /// Selects an option by name, as the dashboard would. Unknown names are ignored.
    pub fn select(&mut self, name: &str) {
        if !self.generators.contains_key(name) {
            report_warning(&format!("AutoChooser has no option named '{name}'"));
            return;
        }
        self.selected = name.to_string();
        self.active.borrow_mut().clone_from(&self.selected);
        if driver_station::is_disabled() {
            self.build();
        }
    }

    /// Applies the dashboard's selection. Call every loop (not from a Sendable callback).
    pub fn periodic(&mut self) {
        if let Some(name) = self.requested.take() {
            self.select(&name);
        }
    }

    pub fn selected(&self) -> &str {
        &self.selected
    }
    pub fn options(&self) -> Vec<String> {
        self.order.clone()
    }
    /// The dashboard property `.instance`.
    pub fn instance(&self) -> i32 {
        self.instance
    }

    /// The routine for the selected option, building it if the selection changed; `None` for
    /// "Nothing". Stays valid until the next call after the selection changes.
    pub fn selected_routine(&mut self) -> Option<&mut (dyn AutoRoutine<C> + 'static)> {
        self.build();
        self.built.as_deref_mut()
    }

    /// The dashboard's "selected" setter (C++ InitSendable). Only recorded here: in C++ this runs
    /// inside SmartDashboard::UpdateValues(), which holds the SmartDashboard lock, and building a
    /// routine creates frc::Alerts, which take that lock too (deadlock). periodic() applies it.
    pub fn request_selection(&mut self, name: &str) {
        self.requested.set(Some(name.to_string()));
    }

    fn build(&mut self) {
        if self.selected != self.built_for {
            self.built = None; // first: routines publish to the same NT/log entries
            let generator = self
                .generators
                .get_mut(&self.selected)
                .expect("selected is always an option");
            self.built = generator();
            self.built_for.clone_from(&self.selected);
        }
    }
}

impl<C> Sendable for AutoChooser<C> {
    fn init_sendable(&self, b: &mut SendableBuilder) {
        b.set_smart_dashboard_type("String Chooser");
        b.publish_const_integer(".instance", self.instance as i64);
        b.publish_const_string("default", NONE_NAME);
        b.publish_const_string_array("options", self.options());
        let active = self.active.clone();
        let requested = self.requested.clone();
        b.add_string_property(
            "active",
            Some(Box::new(move || active.borrow().clone())),
            None,
        );
        b.add_string_property(
            "selected",
            None,
            Some(Box::new(move |name| requested.set(Some(name)))),
        );
    }
}
impl<C> AutoChooser<C> {
    pub(crate) fn take_selected(&mut self) -> Option<Box<dyn AutoRoutine<C>>> {
        self.build();
        self.built_for.clear();
        self.built.take()
    }
}
