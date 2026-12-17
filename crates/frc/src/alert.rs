//! `frc::Alert`: a persistent message on the dashboard ("Alerts" in Elastic / Shuffleboard).
//!
//! Alerts of one group are published by one "Alerts" Sendable on SmartDashboard (the group name is
//! its key) as three `string[]` properties: "errors", "warnings" and "infos". Each lists the active
//! alerts newest first (then by text), as WPILib's `std::set<PublishedAlert>` orders them. An alert
//! is active from `set(true)` until `set(false)` or until it is dropped.

use std::cell::RefCell;
use std::cmp::Reverse;
use std::collections::{BTreeSet, HashMap};
use std::rc::Rc;

use crate::smart_dashboard::{self, Sendable, SendableBuilder};

/// `Alert::AlertType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum AlertType {
    /// High priority alert: something that will affect the match.
    Error,
    /// Medium priority alert: something that might affect the match.
    Warning,
    /// Low priority alert: information.
    Info,
}

impl AlertType {
    fn index(self) -> usize {
        // C++ order: kInfo = 0, kWarning = 1, kError = 2.
        match self {
            AlertType::Info => 0,
            AlertType::Warning => 1,
            AlertType::Error => 2,
        }
    }
}

/// `Alert::PublishedAlert`, ordered newest first, then by text.
type PublishedAlert = (Reverse<u64>, String);

#[derive(Default)]
struct SendableAlerts {
    alerts: [BTreeSet<PublishedAlert>; 3],
}

impl SendableAlerts {
    fn get_strings(&self, kind: AlertType) -> Vec<String> {
        self.alerts[kind.index()]
            .iter()
            .map(|(_, t)| t.clone())
            .collect()
    }
}

/// The group's Sendable (a handle on the shared sets).
struct AlertsSendable(Rc<RefCell<SendableAlerts>>);

impl Sendable for AlertsSendable {
    fn init_sendable(&self, builder: &mut SendableBuilder) {
        builder.set_smart_dashboard_type("Alerts");
        for (key, kind) in [
            ("errors", AlertType::Error),
            ("warnings", AlertType::Warning),
            ("infos", AlertType::Info),
        ] {
            let s = self.0.clone();
            builder.add_string_array_property(
                key,
                Some(Box::new(move || s.borrow().get_strings(kind))),
                None,
            );
        }
    }

    fn sendable_id(&self) -> Option<usize> {
        Some(Rc::as_ptr(&self.0) as usize)
    }
}

thread_local! {
    static GROUPS: RefCell<HashMap<String, Rc<RefCell<SendableAlerts>>>> = RefCell::new(HashMap::new());
}

/// `SendableAlerts::ForGroup`: the group's alerts, published on SmartDashboard on first use.
fn for_group(group: &str) -> Rc<RefCell<SendableAlerts>> {
    let existing = GROUPS.with(|g| g.borrow().get(group).cloned());
    if let Some(e) = existing {
        if smart_dashboard::get_data_id(group) == Some(Rc::as_ptr(&e) as usize) {
            return e;
        }
    }
    let alerts = Rc::new(RefCell::new(SendableAlerts::default()));
    smart_dashboard::put_data(group, &AlertsSendable(alerts.clone()));
    GROUPS.with(|g| g.borrow_mut().insert(group.to_string(), alerts.clone()));
    alerts
}

/// `frc::Alert`.
pub struct Alert {
    kind: AlertType,
    text: String,
    active_alerts: Rc<RefCell<SendableAlerts>>,
    active: bool,
    active_start_time: u64,
}

impl std::fmt::Debug for Alert {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Alert")
            .field("kind", &self.kind)
            .field("text", &self.text)
            .field("active", &self.active)
            .finish()
    }
}

impl Alert {
    /// An alert in the default group "Alerts" (inactive until [`Alert::set`]).
    pub fn new(text: &str, kind: AlertType) -> Self {
        Self::with_group("Alerts", text, kind)
    }

    /// An alert in `group` (a SmartDashboard key).
    pub fn with_group(group: &str, text: &str, kind: AlertType) -> Self {
        Alert {
            kind,
            text: text.to_string(),
            active_alerts: for_group(group),
            active: false,
            active_start_time: 0,
        }
    }

    /// `Set(active)`: shows or hides the alert. Activating it stamps it with the current time
    /// (`RobotController::GetTime`), which orders it among the group's alerts.
    pub fn set(&mut self, active: bool) {
        if active == self.active {
            return;
        }
        let mut sets = self.active_alerts.borrow_mut();
        let set = &mut sets.alerts[self.kind.index()];
        if active {
            self.active_start_time = crate::robot_controller::get_time();
            set.insert((Reverse(self.active_start_time), self.text.clone()));
        } else {
            set.remove(&(Reverse(self.active_start_time), self.text.clone()));
        }
        self.active = active;
    }

    /// `Get`: whether it is shown.
    pub fn get(&self) -> bool {
        self.active
    }

    /// `SetText`: changes the text (keeping its place if active).
    pub fn set_text(&mut self, text: &str) {
        if text == self.text {
            return;
        }
        let old = std::mem::replace(&mut self.text, text.to_string());
        if self.active {
            let mut sets = self.active_alerts.borrow_mut();
            let set = &mut sets.alerts[self.kind.index()];
            set.remove(&(Reverse(self.active_start_time), old));
            set.insert((Reverse(self.active_start_time), self.text.clone()));
        }
    }

    /// `GetText`.
    pub fn get_text(&self) -> &str {
        &self.text
    }

    /// `GetType`.
    pub fn get_type(&self) -> AlertType {
        self.kind
    }
}

impl Drop for Alert {
    /// The destructor hides the alert.
    fn drop(&mut self) {
        self.set(false);
    }
}
