//! The simulated robot (`src/main/include/sim`, `src/main/cpp/sim`), its sim IO, and the bridges
//! between the robot's vendor APIs and the Mayhem physics engine (`src/main/include/mayhem/sim`).
//!
//! [`physics_world`] owns the simulated world (the robot chassis, the arm, rollers, battery and the
//! REEFSCAPE field); Robot's `simulation_periodic` steps it with
//! `physics_world::with(|w| w.step(0.02))`. The IO sims ([`joint_io_sim`], [`end_effector_io_sim`],
//! [`vision_io_sim`]) send the robot's requests to its phoenix6 devices, which the world reads, and
//! return the world's sensors. [`drivetrain_sim`] is the drivetrain's simulated side.

pub mod drivetrain_sim;
pub mod end_effector_io_sim;
pub mod joint_io_sim;
pub mod phoenix6_robot;
pub mod phoenix_bridge;
pub mod physics_world;
pub mod sim_constants;
pub mod sim_mechs;
pub mod vision_io_sim;
pub mod wpilib_apriltag;
pub mod wpilib_sim;
