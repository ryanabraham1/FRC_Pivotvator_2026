//! `DriverControls.h` + `DriverControls.cpp`.
//!
//! The driver's Xbox controller (port 0), sampled once per loop so every part of the loop sees
//! the same presses, and the field-centric drive it commands.
//!
//! ```text
//!   left stick / right stick X   drive (field-centric) / turn
//!   left trigger (hold)          coral station intake          left bumper (hold)  ground coral
//!   A / B / X / Y                L1 / L2 / L3 / L4              right trigger (hold) score
//!   D-pad up / down / left       high / low reef algae, ground algae
//!   D-pad right                  processor                      left stick click    barge
//!   right bumper (hold)          auto-align to the goal's target
//!   right stick click (hold)     eject everything               back                stow
//!   start                        reset field-centric heading
//! ```

use crate::platform::driver_station;
use crate::platform::logging::Output;
use crate::platform::phoenix6::swerve::requests::FieldCentric;
use crate::platform::phoenix6::swerve::DriveRequestType;
use crate::platform::XboxController;
use crate::subsystems::superstructure::OperatorInputs;
use crate::subsystems::swerve::drive_api::DriveApi;
use crate::subsystems::swerve::swerve_constants as sc;
use crate::utils::edge_detector::EdgeDetector;
use wpimath::ChassisSpeeds;

/// sign(v) * v^2, inverted: the driver's squared stick response (stick forward is -1).
fn square_input(v: f64) -> f64 {
    -(v * v).copysign(v)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Buttons {
    pub a: EdgeDetector,
    pub b: EdgeDetector,
    pub x: EdgeDetector,
    pub y: EdgeDetector,
    pub left_trigger: EdgeDetector,
    pub right_trigger: EdgeDetector,
    pub left_bumper: EdgeDetector,
    pub right_bumper: EdgeDetector,
    pub pov_up: EdgeDetector,
    pub pov_down: EdgeDetector,
    pub pov_left: EdgeDetector,
    pub pov_right: EdgeDetector,
    pub left_stick: EdgeDetector,
    pub right_stick: EdgeDetector,
    pub back: EdgeDetector,
    pub start: EdgeDetector,
}

pub struct DriverControls {
    hid: XboxController,
    buttons: Buttons,
    /// Last translation command (operator frame, m/s), for the slew limit.
    last_vx: f64,
    last_vy: f64,
    request: FieldCentric,
    max_speed_log: Output<f64>,
}

impl Default for DriverControls {
    fn default() -> Self {
        Self::new()
    }
}

impl DriverControls {
    pub const PORT: i32 = 0;

    /// Takes a first sample, so a button already held at boot is not a press.
    pub fn new() -> Self {
        let mut request = FieldCentric::new();
        // The translation deadband is applied in drive_request(), before the slew and anti-tip
        // ramps: here it would zero the ramp's first small steps, so the wheels would never start.
        request.deadband = 0.0;
        request.rotational_deadband = sc::DEADBAND * sc::MAX_ANGULAR_RATE;
        request.drive_request_type = DriveRequestType::Velocity;
        let mut c = DriverControls {
            hid: XboxController::new(Self::PORT),
            buttons: Buttons::default(),
            last_vx: 0.0,
            last_vy: 0.0,
            request,
            max_speed_log: Output::new("Drive/ArmLimitedMaxSpeed"),
        };
        c.sample();
        c
    }

    pub fn connected(&self) -> bool {
        driver_station::is_joystick_connected(Self::PORT)
    }

    /// Reads every button. Call once per loop.
    pub fn sample(&mut self) {
        let hid = &self.hid;
        let b = &mut self.buttons;
        b.a.update(hid.get_a_button());
        b.b.update(hid.get_b_button());
        b.x.update(hid.get_x_button());
        b.y.update(hid.get_y_button());
        b.left_trigger.update(hid.get_left_trigger_axis() > 0.5);
        b.right_trigger.update(hid.get_right_trigger_axis() > 0.5);
        b.left_bumper.update(hid.get_left_bumper_button());
        b.right_bumper.update(hid.get_right_bumper_button());
        let pov = hid.get_pov();
        b.pov_up.update(pov == 0);
        b.pov_right.update(pov == 90);
        b.pov_down.update(pov == 180);
        b.pov_left.update(pov == 270);
        b.left_stick.update(hid.get_left_stick_button());
        b.right_stick.update(hid.get_right_stick_button());
        b.back.update(hid.get_back_button());
        b.start.update(hid.get_start_button());
    }

    pub fn get(&self) -> &Buttons {
        &self.buttons
    }

    /// The superstructure's inputs this loop; `score` is the (latched) right trigger.
    pub fn arm_inputs(&self, score: bool) -> OperatorInputs {
        let b = &self.buttons;
        OperatorInputs {
            station_pressed: b.left_trigger.rose(),
            station_released: b.left_trigger.fell(),
            ground_pressed: b.left_bumper.rose(),
            ground_released: b.left_bumper.fell(),
            l1_pressed: b.a.rose(),
            l2_pressed: b.b.rose(),
            l3_pressed: b.x.rose(),
            l4_pressed: b.y.rose(),
            algae_high_pressed: b.pov_up.rose(),
            algae_low_pressed: b.pov_down.rose(),
            algae_ground_pressed: b.pov_left.rose(),
            processor_pressed: b.pov_right.rose(),
            barge_pressed: b.left_stick.rose(),
            stow_pressed: b.back.rose(),
            score_held: score,
            eject_held: b.right_stick.get(),
        }
    }

    /// The sticks as a field-centric request: squared response, deadband, then a slew limit (the
    /// driver's acceleration, which falls with `max_speed`, the arm-height speed limit) and the
    /// drivetrain's anti-tip limit.
    pub fn drive_request(
        &mut self,
        drive: &mut dyn DriveApi,
        max_speed: f64,
        red: bool,
    ) -> &FieldCentric {
        use sc::arm_up as au;
        // The acceleration limit falls with the speed limit, from all of it to
        // ARM_UP_ACCEL_FRACTION.
        let accel_fraction = 1.0
            - (1.0 - max_speed / sc::MAX_SPEED) / (1.0 - au::ARM_UP_SPEED_FRACTION)
                * (1.0 - au::ARM_UP_ACCEL_FRACTION);
        let max_step = au::MAX_DRIVER_ACCEL * accel_fraction * 0.02;
        let mut vx = square_input(self.hid.get_left_y()) * max_speed;
        let mut vy = square_input(self.hid.get_left_x()) * max_speed;
        if vx.hypot(vy) < sc::DEADBAND * sc::MAX_SPEED {
            vx = 0.0;
            vy = 0.0;
        }
        let dx = vx - self.last_vx;
        let dy = vy - self.last_vy;
        let step = dx.hypot(dy);
        let scale = if step > max_step {
            max_step / step
        } else {
            1.0
        };
        self.last_vx += dx * scale;
        self.last_vy += dy * scale;
        // Anti-tip works in the field frame; the operator's frame is flipped for red.
        let sign = if red { -1.0 } else { 1.0 };
        let limited = drive.limit_for_tip(&ChassisSpeeds::new(
            sign * self.last_vx,
            sign * self.last_vy,
            0.0,
        ));
        self.last_vx = sign * limited.vx;
        self.last_vy = sign * limited.vy;
        self.max_speed_log.set(max_speed);
        self.request.velocity_x = self.last_vx;
        self.request.velocity_y = self.last_vy;
        self.request.rotational_rate = -self.hid.get_right_x() * sc::MAX_ANGULAR_RATE;
        &self.request
    }

    /// Where the slew starts from next time (operator frame, m/s): another control's last speed.
    pub fn reset_slew(&mut self, vx: f64, vy: f64) {
        self.last_vx = vx;
        self.last_vy = vy;
    }
}
