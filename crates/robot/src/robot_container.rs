//! Robot wiring and the fixed-order robot loop.
use crate::{
    alliance,
    auto_align::AutoAlign,
    commands::{
        auto_chooser::{AutoChooser, AutoRoutine},
        mayhem_autos as autos,
    },
    driver_controls::DriverControls,
    sim::{
        physics_world::{self, Mechanism},
        sim_mechs,
    },
    subsystems::{
        arm::{
            arm_setpoints, elevator_constants, joint::Joint, joint_spec::JointSpec,
            pivot_constants, wrist_constants,
        },
        endeffector::end_effector::EndEffector,
        reef_tracker::ReefTracker,
        scoring_side, station_clearance,
        superstructure::{Goal, Rollers, Superstructure},
        swerve::{
            drive_api::{DriveApi, KeepOut, TipState},
            drivetrain::Drivetrain,
            generated::tuner_constants,
            swerve_constants as sc,
        },
        vision::{vision::Vision, vision_constants::CAMERAS, vision_io::VisionIO},
    },
};
use frc::{
    driver_station as ds,
    logging::Output,
    smart_dashboard::{self, Field2d},
};
use std::f64::consts::TAU;
use wpimath::Pose2d;

fn joint(spec: JointSpec, mechanism: Mechanism) -> Joint {
    let io: Box<dyn crate::subsystems::arm::joint_io::JointIO> = if frc::robot_base::is_simulation()
    {
        Box::new(crate::sim::joint_io_sim::JointIOSim::new(
            spec.clone(),
            mechanism,
        ))
    } else {
        Box::new(crate::subsystems::arm::joint_io_talon_fx::JointIOTalonFX::new(spec.clone()))
    };
    Joint::new(&spec, io)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriveMode {
    Normal,
    Align,
}
pub struct RobotContainer {
    pub drivetrain: Drivetrain,
    pub superstructure: Superstructure,
    pub vision: Vision,
    pub auto_chooser: AutoChooser<Self>,
    controls: DriverControls,
    field: Field2d,
    align: AutoAlign,
    drive_mode: DriveMode,
    score_latched: bool,
    side_chosen_for: Goal,
    reef: ReefTracker,
    running: Option<Box<dyn AutoRoutine<Self>>>,
    auto_enabled: bool,
    preview: Option<(String, bool)>,
    start: Option<Pose2d>,
    at_start: bool,
    mode_log: Output<String>,
    lo: Output<f64>,
    hi: Output<f64>,
    distance: Output<f64>,
    heading: Output<f64>,
    at: Output<bool>,
}
impl mayhem::SignalSource for RobotContainer {}
impl mayhem::RobotHooks for RobotContainer {}
impl autos::AutoContext for RobotContainer {
    fn superstructure(&self) -> &Superstructure {
        &self.superstructure
    }
    fn superstructure_mut(&mut self) -> &mut Superstructure {
        &mut self.superstructure
    }
    fn drive(&self) -> &dyn DriveApi {
        &self.drivetrain
    }
    fn drive_mut(&mut self) -> &mut dyn DriveApi {
        &mut self.drivetrain
    }
}
impl Drop for RobotContainer {
    fn drop(&mut self) {
        self.drivetrain.shutdown();
        if frc::robot_base::is_simulation() {
            physics_world::destroy();
        }
    }
}
impl Default for RobotContainer {
    fn default() -> Self {
        Self::new()
    }
}
impl RobotContainer {
    pub const AUTO_START_TOLERANCE_METERS: f64 = 0.15;
    pub const AUTO_START_TOLERANCE_DEGREES: f64 = 5.0;
    pub fn new() -> Self {
        let sim = frc::robot_base::is_simulation();
        let pivot = joint(pivot_constants::spec(), Mechanism::Pivot);
        let elevator = joint(elevator_constants::spec(), Mechanism::Elevator);
        let wrist = joint(wrist_constants::spec(), Mechanism::Wrist);
        let ee = EndEffector::new(if sim {
            Box::new(crate::sim::end_effector_io_sim::EndEffectorIOSim::new())
        } else {
            Box::new(
                crate::subsystems::endeffector::end_effector_io_talon_fx::EndEffectorIOTalonFX::new(
                ),
            )
        });
        let drivetrain = tuner_constants::create_drivetrain();
        let vision=Vision::new(CAMERAS.iter().map(|c|->Box<dyn VisionIO>{
if sim{Box::new(crate::sim::vision_io_sim::VisionIOSim::new(c.robot_to_camera,Box::new(||physics_world::with(|w|w.true_pose())),physics_world::with(|w|w.get_perturbation().vision_noise)))}
else{Box::new(crate::subsystems::vision::vision_io_photon_vision::VisionIOPhotonVision::new(c.name,c.robot_to_camera))}
}).collect());
        let mut superstructure = Superstructure::new(pivot, elevator, wrist, ee);
        let stow = arm_setpoints::STOW.state();
        superstructure.pivot_mut().reset_position(stow.pivot / TAU);
        superstructure.elevator_mut().reset_position(stow.extension);
        superstructure.wrist_mut().reset_position(stow.wrist / TAU);
        let mut auto_chooser = AutoChooser::new();
        for def in &mayhem_project::ROUTINES {
            auto_chooser.add_routine(def.name, move || Some(autos::routine(def)));
        }
        let field = Field2d::new();
        field.get_object("AutoPath");
        field.get_object("AutoStart");
        let align = AutoAlign::new(field.get_object("AlignTarget"));
        smart_dashboard::put_data("Mayhem Auto Chooser", &auto_chooser);
        smart_dashboard::put_data("Field Visualize", &field);
        if sim {
            sim_mechs::with(|m| m.publish_to_nt());
        }
        Self {
            drivetrain,
            vision,
            superstructure,
            auto_chooser,
            controls: DriverControls::new(),
            field,
            align,
            drive_mode: DriveMode::Normal,
            score_latched: false,
            side_chosen_for: Goal::Stow,
            reef: ReefTracker::new(),
            running: None,
            auto_enabled: false,
            preview: None,
            start: None,
            at_start: false,
            mode_log: Output::new("Drive/Mode"),
            lo: Output::new("Superstructure/ReefFreeGap/Lo"),
            hi: Output::new("Superstructure/ReefFreeGap/Hi"),
            distance: Output::new("Auto/StartPoseErrorMeters"),
            heading: Output::new("Auto/StartPoseErrorDegrees"),
            at: Output::new("Auto/AtStartPose"),
        }
    }
    pub fn begin_loop(&self) {
        self.drivetrain.invalidate_state_cache();
    }
    pub fn get_drive_mode(&self) -> DriveMode {
        self.drive_mode
    }
    pub fn driver_connected(&self) -> bool {
        self.controls.connected()
    }
    pub fn is_auto_running(&self) -> bool {
        self.running.is_some()
    }
    pub fn is_auto_completed(&self) -> bool {
        self.running.as_ref().is_some_and(|a| a.completed())
    }
    pub fn get_auto_start_pose(&self) -> Option<Pose2d> {
        self.start
    }
    pub fn is_at_auto_start_pose(&self) -> bool {
        self.at_start
    }
    pub fn arm_limited_max_speed(&self) -> f64 {
        use sc::arm_up::*;
        let f = ((self.superstructure.arm_height() - ARM_HEIGHT_FULL_SPEED)
            / (ARM_HEIGHT_SLOW - ARM_HEIGHT_FULL_SPEED))
            .clamp(0., 1.);
        sc::MAX_SPEED * (1. - f * (1. - ARM_UP_SPEED_FRACTION))
    }
    pub fn periodic(&mut self) {
        let ss = &mut self.superstructure;
        ss.pivot_mut().periodic();
        ss.elevator_mut().periodic();
        ss.wrist_mut().periodic();
        ss.end_effector_mut().periodic();
        self.drivetrain.periodic();
        self.vision
            .periodic(&mut |p, t, d| self.drivetrain.add_vision_measurement(*p, t, *d));
        let red = alliance::is_red();
        let pose = self.drivetrain.state().pose;
        let bumper = self.controls.get().right_bumper.get();
        let goal = ss.get_goal();
        let auto = self.running.is_some();
        if let Some(back) = scoring_side::back_side(&scoring_side::Inputs {
            goal,
            chosen_for: self.side_chosen_for,
            back_side_now: ss.back_side(),
            auto_running: auto,
            auto_back_side: ss.auto_back_side(),
            aiming_or_scoring: bumper
                || self.score_latched
                || ss.get_rollers() == Rollers::ScoringAlgae,
            robot: pose,
            red,
        }) {
            ss.set_back_side(back);
        }
        self.side_chosen_for = goal;
        if let Some(staged) =
            scoring_side::staged_algae(goal, auto, bumper && self.align.target().is_some())
        {
            ss.set_staged_algae(staged);
        }
        self.align.update_target(ss, &pose, red);
        self.drivetrain.set_tip_state(TipState {
            mass: *ss.mass(),
            pivot_swinging: ss.pivot_swinging(),
            pivot_accel: ss.pivot_accel_rad(),
            goal_mass: ss.goal_mass(),
        });
        self.update_reef_context(pose, red);
        self.update_driver_requests();
        self.update_autonomous();
        self.update_drive(red);
        self.mode_log.set(if self.is_auto_running() {
            "Auto"
        } else if self.drive_mode == DriveMode::Align {
            "Align"
        } else {
            "Normal"
        });
        let ss = &mut self.superstructure;
        ss.periodic();
        self.field.set_robot_pose(self.drivetrain.state().pose);
        if frc::robot_base::is_simulation() {
            sim_mechs::with(|m| {
                m.update(
                    &ss.measured(),
                    &ss.current_setpoint().state(),
                    ss.has_coral(),
                    ss.has_algae(),
                )
            });
        }
        self.update_auto_preview(red);
    }
    fn update_reef_context(&mut self, pose: Pose2d, red: bool) {
        let ss = &mut self.superstructure;
        let reef = self.reef.update(&pose, red, ds::is_disabled());
        ss.set_reef_context(reef.gap, &reef.facing);
        if reef.near() && ss.reef_algae_displaced() {
            self.reef.algae_knocked_off(&reef);
        }
        let free = ss.reef_free_gap();
        self.drivetrain
            .set_reef_keep_out(ReefTracker::keep_out(&reef, &free));
        self.lo.set(free.lo.max(-1.));
        self.hi.set(free.hi.min(5.));
        if !station_clearance::nearest(pose.x(), pose.y()).active {
            self.drivetrain.set_station_keep_out(KeepOut::default());
            return;
        }
        let path = ss.remaining_arm_path();
        let mut poses = path.poses;
        poses.push(ss.measured());
        poses.push(ss.current_setpoint().state());
        for turn in path.turns {
            for i in 1..=4 {
                let mut at = turn.at;
                at.wrist += (turn.to_wrist - turn.at.wrist) * i as f64 / 4.;
                poses.push(at);
            }
        }
        let s = station_clearance::r#for(pose.x(), pose.y(), pose.rotation().radians(), &poses);
        self.drivetrain.set_station_keep_out(KeepOut {
            active: s.active,
            nx: s.nx,
            ny: s.ny,
            gap: s.gap,
            lo: s.lo,
            hi: 1e9,
            plan_for_goal: true,
        });
    }
    fn update_driver_requests(&mut self) {
        self.controls.sample();
        if !ds::is_enabled() || self.is_auto_running() {
            self.superstructure.set_operator_inputs(Default::default());
            self.drive_mode = DriveMode::Normal;
            self.score_latched = false;
            return;
        }
        let b = self.controls.get();
        let lining = b.right_bumper.get() && self.align.target().is_some();
        self.score_latched =
            b.right_trigger.get() && (self.score_latched || !lining || self.align.aligned());
        self.superstructure
            .set_operator_inputs(self.controls.arm_inputs(self.score_latched));
        if b.start.rose() {
            self.drivetrain.seed_field_centric(Default::default());
        }
        self.drive_mode = if lining {
            DriveMode::Align
        } else {
            DriveMode::Normal
        };
    }
    fn update_autonomous(&mut self) {
        self.auto_chooser.periodic();
        let enabled = ds::is_autonomous_enabled();
        if enabled && !self.auto_enabled {
            self.running = self.auto_chooser.take_selected();
        }
        if let Some(mut routine) = self.running.take() {
            if enabled {
                if !self.auto_enabled {
                    routine.start(self);
                }
                routine.periodic(self);
                self.running = Some(routine);
            } else {
                routine.stop(self);
            }
        }
        self.auto_enabled = enabled;
    }
    fn update_drive(&mut self, red: bool) {
        if !ds::is_enabled() || self.is_auto_running() {
            self.controls.reset_slew(0., 0.);
            return;
        }
        let speed = self.arm_limited_max_speed();
        if self.drive_mode == DriveMode::Align && self.align.target().is_some() {
            self.align.drive(
                &mut self.drivetrain,
                &self.superstructure,
                sc::align::MAX_SPEED.min(speed),
                red,
            );
            let v = self.drivetrain.get_field_relative_speeds();
            let sign = if red { -1. } else { 1. };
            self.controls.reset_slew(sign * v.vx, sign * v.vy);
        } else {
            self.align.release();
            let request = self
                .controls
                .drive_request(&mut self.drivetrain, speed, red);
            self.drivetrain.set_control(*request);
        }
    }
    fn update_auto_preview(&mut self, red: bool) {
        if !ds::is_disabled() {
            if self.preview.take().is_some() {
                self.field.get_object("AutoPath").set_poses(&[]);
                self.field.get_object("AutoStart").set_poses(&[]);
                self.start = None;
            }
            return;
        }
        let selected = self.auto_chooser.selected();
        if !self
            .preview
            .as_ref()
            .is_some_and(|(name, r)| name == selected && *r == red)
        {
            self.preview = Some((selected.into(), red));
            let def = autos::find(selected);
            self.start = def.map(|d| autos::to_wpi(autos::resolve(d.start_pose, red)));
            self.field
                .get_object("AutoPath")
                .set_poses(&def.map(|d| autos::preview(d, red)).unwrap_or_default());
            self.field
                .get_object("AutoStart")
                .set_poses(self.start.as_slice());
        }
        self.at_start = false;
        if let Some(start) = self.start {
            let p = self.drivetrain.state().pose;
            let distance = p.translation().distance(&start.translation());
            let heading = (p.rotation() - start.rotation()).degrees().abs();
            self.distance.set(distance);
            self.heading.set(heading);
            self.at_start = distance <= Self::AUTO_START_TOLERANCE_METERS
                && heading <= Self::AUTO_START_TOLERANCE_DEGREES;
            self.at.set(self.at_start);
        }
    }
}
