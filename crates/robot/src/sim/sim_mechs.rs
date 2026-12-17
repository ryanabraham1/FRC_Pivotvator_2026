//! `sim/SimMechs.h` + `SimMechs.cpp`: Mechanism2d side view of the pivotvator ("Pivotvator" on
//! the dashboard): the measured arm and, faint, the goal pose. Robot frame, the frame centre at
//! x = 0.6 m.
//!
//! Rust: the C++ `GetInstance()` static is a thread-local (the frc crate's Mechanism2d is not
//! `Send`); reach it with [`with`].

use std::cell::RefCell;

use frc::{smart_dashboard, Color8Bit, Mechanism2d, MechanismLigament2d};

use crate::subsystems::arm::arm_kinematics as arm;

/// Frame centre in the drawing.
const ORIGIN_X: f64 = 0.6;

struct Arm {
    elevator: MechanismLigament2d,
    #[allow(dead_code)]
    offset: MechanismLigament2d,
    end_effector: MechanismLigament2d,
}

pub struct SimMechs {
    pub mech: Mechanism2d,
    measured: Arm,
    goal: Arm,
}

thread_local! {
    static INSTANCE: RefCell<Option<SimMechs>> = const { RefCell::new(None) };
}

/// `SimMechs::GetInstance()`: runs `f` on this thread's instance (made on first use).
pub fn with<R>(f: impl FnOnce(&mut SimMechs) -> R) -> R {
    INSTANCE.with(|i| {
        let mut i = i.borrow_mut();
        f(i.get_or_insert_with(SimMechs::new))
    })
}

impl SimMechs {
    fn new() -> Self {
        let mech = Mechanism2d::new(1.6, 2.6);
        mech.get_root("Frame", ORIGIN_X - 0.343, 0.10)
            .append_ligament("Chassis", 0.686, 0.0, 8.0, Color8Bit::new(90, 90, 90));
        let goal = Self::make(&mech, "Goal", Color8Bit::new(80, 80, 140), 3.0);
        let measured = Self::make(&mech, "Arm", Color8Bit::new(230, 160, 30), 7.0);
        Self {
            mech,
            measured,
            goal,
        }
    }

    fn make(mech: &Mechanism2d, name: &str, color: Color8Bit, width: f64) -> Arm {
        let root = mech.get_root(name, ORIGIN_X + arm::PIVOT_X, arm::PIVOT_Z);
        let elevator = root.append_ligament(
            &format!("{name} elevator"),
            arm::WRIST_ALONG_M,
            0.0,
            width,
            color,
        );
        let offset = elevator.append_ligament(
            &format!("{name} carriage"),
            arm::WRIST_BELOW_M,
            -90.0,
            width * 0.6,
            color,
        );
        let end_effector = offset.append_ligament(
            &format!("{name} end effector"),
            arm::CORAL_TIP_ALONG_M,
            90.0,
            width,
            color,
        );
        Arm {
            elevator,
            offset,
            end_effector,
        }
    }

    fn set(a: &Arm, s: &arm::ArmState) {
        a.elevator.set_angle(s.pivot / arm::DEG);
        a.elevator.set_length(arm::WRIST_ALONG_M + s.extension);
        a.end_effector.set_angle(90.0 + s.wrist / arm::DEG);
    }

    /// `Update(measured, goal, hasCoral, hasAlgae)`.
    pub fn update(
        &mut self,
        measured: &arm::ArmState,
        goal: &arm::ArmState,
        has_coral: bool,
        has_algae: bool,
    ) {
        Self::set(&self.measured, measured);
        Self::set(&self.goal, goal);
        self.measured.end_effector.set_color(if has_algae {
            Color8Bit::new(40, 200, 170)
        } else if has_coral {
            Color8Bit::new(240, 240, 240)
        } else {
            Color8Bit::new(230, 160, 30)
        });
    }

    /// `PublishToNT()`.
    pub fn publish_to_nt(&self) {
        smart_dashboard::put_data("Pivotvator", &self.mech);
    }
}
