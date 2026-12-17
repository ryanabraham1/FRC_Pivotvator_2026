//! Deterministic 20 ms Driver Station and robot loop for simulation tests.
use crate::{program::Robot, robot_container::RobotContainer, sim::physics_world as world};
use frc::{
    hal::AllianceStationId,
    sim::{self, DriverStationSim as Ds, XboxControllerSim},
    TimedRobotBase,
};
pub struct RobotHarness {
    pub robot: Robot,
    base: TimedRobotBase,
    pub driver: XboxControllerSim,
}
impl RobotHarness {
    pub fn new(red: bool, field: bool) -> Self {
        world::destroy();
        world::set_next_field_enabled(field);
        sim::pause_timing();
        frc::nt::reset_instance(frc::nt::NetworkTableInstance::get_default());
        sim::restart_timing();
        Ds::reset_data();
        Ds::set_ds_attached(true);
        Ds::set_alliance_station_id(if red {
            AllianceStationId::Red1
        } else {
            AllianceStationId::Blue1
        });
        Ds::set_enabled(false);
        Ds::notify_new_data();
        let base = TimedRobotBase::new(0.02);
        let robot = Robot::with_log_default("");
        let driver = XboxControllerSim::new(0);
        driver.set_pov(-1);
        XboxControllerSim::new(1).set_pov(-1);
        Ds::notify_new_data();
        Self {
            robot,
            base,
            driver,
        }
    }
    pub fn c(&mut self) -> &mut RobotContainer {
        &mut self.robot.container
    }
    pub fn step(&mut self, n: usize) {
        for _ in 0..n {
            sim::step_timing_async(0.02);
            Ds::notify_new_data();
            self.base.loop_func(&mut self.robot);
        }
    }
    pub fn step_until(
        &mut self,
        mut condition: impl FnMut(&mut RobotContainer) -> bool,
        max: usize,
    ) -> bool {
        for _ in 0..max {
            if condition(self.c()) {
                return true;
            }
            self.step(1);
        }
        condition(self.c())
    }
    fn mode(&self, enabled: bool, auto: bool) {
        Ds::set_autonomous(auto);
        Ds::set_test(false);
        Ds::set_enabled(enabled);
        Ds::notify_new_data();
    }
    pub fn teleop(&self) {
        self.mode(true, false)
    }
    pub fn autonomous(&self) {
        self.mode(true, true)
    }
    pub fn disable(&self) {
        self.mode(false, false)
    }
    pub fn driver(&self) -> &XboxControllerSim {
        &self.driver
    }
}
impl Drop for RobotHarness {
    fn drop(&mut self) {
        self.disable();
        self.step(1);
        crate::utils::phoenix_util::clear_registered_signals();
    }
}
