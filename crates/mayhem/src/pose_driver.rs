//! Framework-free drive-to-pose with a watchdog: what the WPILib DriveToPose command does,
//! for robots that run their own loop instead of the command scheduler
//! (`mayhem/pose_driver.hpp`).

use crate::pose_controller::{Constraints, Goal, Pose, PoseController, Velocity};

/// Where a PoseDriver is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PoseCommandStatus {
    #[default]
    Idle,
    Running,
    Reached,
    Failed,
    Cancelled,
}

/// Call start(now) once, then update(now) every loop with a monotonic time in seconds
/// (e.g. the FPGA timestamp). update drives `output` while Running and writes a zero velocity
/// once when the drive ends: reached, failed (watchdog elapsed, a non-positive or non-finite
/// watchdog, or an invalid controller result), or cancel(). A loop with dt == 0 is skipped.
/// update after the end does nothing and returns the status.
pub struct PoseDriver<'a> {
    pose: Box<dyn FnMut() -> Pose + 'a>,
    velocity: Box<dyn FnMut() -> Velocity + 'a>,
    output: Box<dyn FnMut(Velocity) + 'a>,
    goal: Goal,
    constraints: Constraints,
    watchdog: f64,
    start: f64,
    last: f64,
    controller: PoseController,
    status: PoseCommandStatus,
}

impl<'a> PoseDriver<'a> {
    pub fn new(
        pose: impl FnMut() -> Pose + 'a,
        velocity: impl FnMut() -> Velocity + 'a,
        output: impl FnMut(Velocity) + 'a,
        goal: Goal,
        constraints: Constraints,
        watchdog: f64,
    ) -> Self {
        PoseDriver {
            pose: Box::new(pose),
            velocity: Box::new(velocity),
            output: Box::new(output),
            goal,
            constraints,
            watchdog,
            start: 0.0,
            last: 0.0,
            controller: PoseController::default(),
            status: PoseCommandStatus::Idle,
        }
    }
    pub fn start(&mut self, now: f64) {
        self.start = now;
        self.last = now;
        let measured = (self.velocity)();
        self.controller.reset(measured);
        self.status = PoseCommandStatus::Running;
    }
    pub fn update(&mut self, now: f64) -> PoseCommandStatus {
        if self.status != PoseCommandStatus::Running {
            return self.status;
        }
        let dt = now - self.last;
        self.last = now;
        if now - self.start >= self.watchdog || self.watchdog <= 0.0 || !self.watchdog.is_finite() {
            return self.end(PoseCommandStatus::Failed);
        }
        if dt == 0.0 {
            return self.status;
        }
        let pose = (self.pose)();
        let velocity = (self.velocity)();
        let result = self
            .controller
            .calculate(pose, velocity, &self.goal, &self.constraints, dt);
        if !result.valid {
            return self.end(PoseCommandStatus::Failed);
        }
        (self.output)(result.command);
        if result.reached {
            self.end(PoseCommandStatus::Reached)
        } else {
            self.status
        }
    }
    /// Stops a running drive (status Cancelled) and always writes a zero velocity.
    pub fn cancel(&mut self) {
        if self.status == PoseCommandStatus::Running {
            self.status = PoseCommandStatus::Cancelled;
        }
        (self.output)(Velocity::default());
    }
    pub fn status(&self) -> PoseCommandStatus {
        self.status
    }
    pub fn running(&self) -> bool {
        self.status == PoseCommandStatus::Running
    }
    fn end(&mut self, status: PoseCommandStatus) -> PoseCommandStatus {
        self.status = status;
        (self.output)(Velocity::default());
        self.status
    }
}
