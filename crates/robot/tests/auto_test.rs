//! `src/test/cpp/AutoTest.cpp`: every Mayhem auto in robot.mayhem.json, both alliances, the whole
//! 15 s on the full REEFSCAPE field: it must score what it is built to, never touch a wall, the
//! reef or a station, stay upright and keep the battery up.
//! `every_auto_runs_on_fake_mechanisms` is Rust-only: it runs each routine through the robot's
//! real Superstructure and auto bindings on stand-in mechanisms, to catch what the Rust shape of
//! the autos could add (the callbacks share the routine's state through a RefCell).

use mayhem::{RobotHooks, SignalSource};
use robot::commands::mayhem_autos::{self as autos, AutoContext};
use robot::platform::phoenix6::configs::TalonFXConfiguration;
use robot::subsystems::arm::joint::Joint;
use robot::subsystems::arm::joint_io::{JointIO, JointInputs};
use robot::subsystems::arm::joint_spec::JointSpec;
use robot::subsystems::endeffector::end_effector::EndEffector;
use robot::subsystems::endeffector::end_effector_io::{EndEffectorIO, EndEffectorInputs};
use robot::subsystems::superstructure::Superstructure;
use robot::subsystems::swerve::drive_api::DriveApi;
use wpimath::{ChassisSpeeds, Pose2d, Rotation2d, Translation2d};

/// A joint that is wherever it was last asked to be.
struct InstantJoint {
    position: f64,
}
impl JointIO for InstantJoint {
    fn update_inputs(&mut self, inputs: &mut JointInputs) {
        inputs.position = self.position;
        inputs.velocity = 0.0;
        inputs.profile_position = self.position;
    }
    fn set_position(&mut self, position: f64, _ff: f64, _cruise: f64, _accel: f64) {
        self.position = position;
    }
    fn off(&mut self) {}
    fn reset_position(&mut self, position: f64) {
        self.position = position;
    }
}

/// An end effector that never holds anything.
struct EmptyEndEffector;
impl EndEffectorIO for EmptyEndEffector {
    fn update_inputs(&mut self, _inputs: &mut EndEffectorInputs) {}
    fn set_coral_voltage(&mut self, _volts: f64, _ignore_limits: bool) {}
    fn set_algae_voltage(&mut self, _volts: f64) {}
    fn off(&mut self) {}
}

/// A drivetrain that moves exactly as commanded.
#[derive(Default)]
struct PerfectDrive {
    pose: Pose2d,
    speeds: ChassisSpeeds,
}
impl DriveApi for PerfectDrive {
    fn pose(&self) -> Pose2d {
        self.pose
    }
    fn get_field_relative_speeds(&self) -> ChassisSpeeds {
        self.speeds
    }
    fn drive_to_pose(&mut self, target: &Pose2d, _: f64, _: f64, _: f64, _: f64) -> bool {
        self.pose = *target;
        true
    }
    fn apply_mayhem_speeds(&mut self, speeds: ChassisSpeeds) {
        self.speeds = speeds;
        self.pose = Pose2d::new(
            Translation2d::new(
                self.pose.x() + speeds.vx * 0.02,
                self.pose.y() + speeds.vy * 0.02,
            ),
            self.pose.rotation() + Rotation2d::from_radians(speeds.omega * 0.02),
        );
    }
    fn stop_brake(&mut self, _stop_at: &Translation2d) -> f64 {
        3.0
    }
    fn limit_for_tip(&mut self, field: &ChassisSpeeds) -> ChassisSpeeds {
        *field
    }
    fn reset_pose(&mut self, pose: &Pose2d) {
        self.pose = *pose;
    }
}

struct Robot {
    ss: Superstructure,
    drive: PerfectDrive,
}
impl SignalSource for Robot {}
impl RobotHooks for Robot {}
impl AutoContext for Robot {
    fn superstructure(&self) -> &Superstructure {
        &self.ss
    }
    fn superstructure_mut(&mut self) -> &mut Superstructure {
        &mut self.ss
    }
    fn drive(&self) -> &dyn DriveApi {
        &self.drive
    }
    fn drive_mut(&mut self) -> &mut dyn DriveApi {
        &mut self.drive
    }
}

fn spec(name: &str, min: f64, max: f64) -> JointSpec {
    JointSpec {
        name: name.to_string(),
        leader_id: 0,
        followers: Vec::new(),
        config: TalonFXConfiguration::default(),
        kraken_x44: false,
        foc: false,
        dynamic_profile_foc: false,
        update_frequency: 100.0,
        tolerance: 0.005,
        min_position: min,
        max_position: max,
    }
}

impl Robot {
    fn new() -> Self {
        let joint = |name: &str, min: f64, max: f64| {
            Joint::new(
                &spec(name, min, max),
                Box::new(InstantJoint { position: 0.0 }),
            )
        };
        Robot {
            ss: Superstructure::new(
                joint("Pivot", -1.0, 1.0),
                joint("Elevator", 0.0, 1.0),
                joint("Wrist", -1.0, 1.0),
                EndEffector::new(Box::new(EmptyEndEffector)),
            ),
            drive: PerfectDrive::default(),
        }
    }
}

use robot::{
    harness::RobotHarness,
    sim::physics_world as world,
    subsystems::superstructure::{ArmPhase, Goal},
};
mod auto_chooser_test {
    use super::*;

    #[test]
    fn every_auto_action_event_and_signal_is_handled() {
        for r in mayhem_project::ROUTINES.iter() {
            assert_eq!(autos::unbound_report::<Robot>(r), "", "{}", r.name);
        }
    }

    #[test]
    fn lists_every_routine_in_project_order() {
        let mut h = RobotHarness::new(false, false);
        let options = h.c().auto_chooser.options();
        assert_eq!(options.len(), mayhem_project::ROUTINES.len() + 1); // + "Nothing"
        for r in mayhem_project::ROUTINES.iter() {
            assert!(options.iter().any(|o| o == r.name));
        }
    }

    #[test]
    fn nothing_selected_does_nothing() {
        let mut h = RobotHarness::new(false, true);
        h.autonomous();
        h.step(100);
        let p = world::with(|w| w.true_pose());
        assert!((p.x() - 3.0).abs() < 0.02);
        assert!(!h.c().is_auto_running());
    }

    #[test]
    fn disabling_mid_auto_stops_everything() {
        let mut h = RobotHarness::new(false, true);
        h.c().auto_chooser.select("Center L4");
        h.step(5);
        h.autonomous();
        h.step(40); // driving, arm on its way up
        h.disable();
        h.step(5);
        assert!(!h.c().is_auto_running());
        assert_eq!(h.c().superstructure.get_goal(), Goal::Stow);
        assert_eq!(h.c().superstructure.get_arm_phase(), ArmPhase::Idle);
    }
}

mod auto_preview_test {
    use super::*;
    #[test]
    fn shows_the_selected_routine_for_each_alliance() {
        for red in [false, true] {
            let mut h = RobotHarness::new(red, false);
            h.c().auto_chooser.select("Left 3 Coral L4");
            h.step(3);
            let start = h.c().get_auto_start_pose().expect("a start pose");
            // Blue starts near x = 7.2 facing the reef; red is the same, rotated about the field
            // centre.
            assert!((start.x() - if red { 17.548 - 7.2 } else { 7.2 }).abs() < 0.01);
        }
    }
}

mod abba_test {
    use super::*;
    use mayhem::Pose;
    use robot::field_constants::staged;
    const GROUND_PICKUP_REACH_M: f64 = 19.9 * 0.0254;
    fn perturbed(i: i32) -> world::Perturbation {
        if i == 0 {
            return Default::default();
        }
        let s = if i % 2 == 1 { 1. } else { -1. };
        world::Perturbation {
            start_x: 0.04 * s * if (i / 2) % 2 == 1 { 1. } else { 0.5 },
            start_y: 0.03 * ((i % 3) - 1) as f64,
            start_yaw: 0.03 * ((i % 3) - 1) as f64 * s,
            mass_scale: 1. + 0.05 * (((i + 1) % 3) - 1) as f64,
            mu_scale: 1. + 0.10 * (((i + 2) % 3) - 1) as f64,
            ..Default::default()
        }
    }
    // The four-coral auto over perturbed runs (start pose, mass, carpet friction) on both
    // alliances: the staged-coral pickup on the move has to work every time, not only from the
    // nominal start.
    #[test]
    fn four_coral_under_perturbations() {
        let (mut total, mut all_four) = (0, 0);
        for red in [false, true] {
            for i in 0..6 {
                world::set_next_perturbation(perturbed(i));
                let mut h = RobotHarness::new(red, true);
                h.c().auto_chooser.select("ABBA 4 Coral");
                h.step(5);
                h.autonomous();
                h.step(750);
                h.disable();
                h.step(1);
                let m = world::with(|w| w.get_metrics());
                let coral = m.coral_scored[1] + m.coral_scored[2] + m.coral_scored[3];
                total += 1;
                all_four += (coral >= 4) as i32;
                assert_eq!(m.intaked, 3, "a staged coral was not taken");
                assert!(coral >= 3);
                assert_eq!(
                    m.wall_hits + m.reef_hits + m.obstacle_hits + m.arm_hits + m.arm_reef_hits,
                    0
                );
                assert!(m.max_tilt_deg < 2.0);
                assert_eq!(m.algae_pressed + m.coral_blocked_by_algae, 0);
                assert!(m.max_reach_m <= GROUND_PICKUP_REACH_M);
            }
        }
        world::set_next_perturbation(Default::default());
        // (A run may place its fourth coral just after the 15 s; most have to make it.)
        assert!(
            all_four >= total - 2,
            "{all_four} of {total} runs scored all four in auto"
        );
    }

    // A staged coral that is not there (another robot took it, or it fell): the auto notices at
    // once, goes on to the next one and scores what it has, without touching anything.
    #[test]
    fn carries_on_when_a_staged_coral_is_missing() {
        for red in [false, true] {
            for gone in 0..staged::Y.len() {
                let mut h = RobotHarness::new(red, true);
                let spot = autos::resolve(
                    Pose {
                        x: staged::X,
                        y: staged::Y[gone],
                        heading: 0.0,
                    },
                    red,
                );
                world::with(|w| w.remove_staged_coral(spot.x, spot.y));
                h.c().auto_chooser.select("ABBA 4 Coral");
                h.step(5);
                h.autonomous();
                h.step(750);
                h.disable();
                h.step(1);
                let m = world::with(|w| w.get_metrics());
                // The preload and at least one of the two that are there.
                assert!(m.coral_scored[1] + m.coral_scored[2] + m.coral_scored[3] >= 2);
                assert_eq!(m.algae_pressed + m.coral_blocked_by_algae, 0);
                assert!(m.max_reach_m <= GROUND_PICKUP_REACH_M);
                assert_eq!(
                    m.wall_hits + m.reef_hits + m.obstacle_hits + m.arm_hits + m.arm_reef_hits,
                    0
                );
                assert!(m.max_tilt_deg < 2.0);
                assert!(!m.tipped_over);
            }
        }
    }
}

// Drives the simulated Driver Station (frc::sim), so simulation only.
#[cfg(not(feature = "roborio"))]
mod rust_only {
    use super::*;
    use frc::hal::AllianceStationId;
    use frc::sim::DriverStationSim;

    fn station(red: bool) -> AllianceStationId {
        if red {
            AllianceStationId::Red1
        } else {
            AllianceStationId::Blue1
        }
    }

    /// What the C++ tests do with `DriverStationSim::Set*` + `NotifyNewData()` (which also
    /// refreshes the robot's Driver Station data).
    fn set_driver_station(station: AllianceStationId, enabled: bool, autonomous: bool) {
        DriverStationSim::set_alliance_station_id(station);
        DriverStationSim::set_enabled(enabled);
        DriverStationSim::set_autonomous(autonomous);
        DriverStationSim::notify_new_data();
    }

    /// Every routine, both alliances, 15 s of robot loops through the real Superstructure and
    /// auto bindings (on mechanisms that are wherever they are asked to be, an empty end effector
    /// and a drivetrain that moves exactly as commanded): nothing panics, and every routine that
    /// needs no piece runs to its end.
    #[test]
    fn every_auto_runs_on_fake_mechanisms() {
        for red in [false, true] {
            for info in mayhem_project::ROUTINES.iter() {
                frc::sim::pause_timing();
                set_driver_station(station(red), false, false);
                let mut robot = Robot::new();
                let mut routine = autos::routine::<Robot>(info);
                set_driver_station(station(red), true, true);
                routine.start(&mut robot);
                for _ in 0..750 {
                    frc::sim::step_timing(0.02);
                    robot.ss.pivot_mut().periodic();
                    robot.ss.elevator_mut().periodic();
                    robot.ss.wrist_mut().periodic();
                    robot.ss.end_effector_mut().periodic();
                    routine.periodic(&mut robot);
                    robot.ss.periodic();
                }
                // The station and reef-algae autos wait at the intake for a piece the empty end
                // effector never gets; the rest (the staged-coral ones give up on a missed pickup)
                // run to their end.
                let waits_for_a_piece = matches!(
                    info.name,
                    "Center L4 + 3 Barge" | "Left 3 Coral L4" | "Right 3 Coral L4"
                );
                assert_eq!(
                    routine.completed(),
                    !waits_for_a_piece,
                    "{} ({})",
                    info.name,
                    if red { "red" } else { "blue" }
                );
                routine.stop(&mut robot);
                set_driver_station(station(red), false, true);
            }
        }
    }
}
