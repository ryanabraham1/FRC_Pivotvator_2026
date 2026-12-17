//! Mayhem sim, the game layer (`mayhem::sim` in C++, on top of `mayhem_sim`): camera models,
//! sphere game pieces, cylinder game pieces (coral, algae), mechanism collision, and the
//! REEFSCAPE 2025 game. A line-by-line port of `src/main/include/mayhem/sim/{camera,
//! game_pieces, cylinder_pieces, mechanism_collision}.hpp` and
//! `src/main/include/mayhem/games/reefscape2025.hpp`; see `mayhem_sim` for the porting rules
//! (operation order, `mayhem_sim::cpp` min/max/clamp semantics).

pub mod camera;
pub mod cylinder_pieces;
pub mod game_pieces;
pub mod games;
pub mod mechanism_collision;

pub use camera::{
    AprilTag, AprilTagCamera, CameraFrame, CameraParams, Occluder, RigidPose, TagSighting,
};
pub use cylinder_pieces::{
    Cylinder, CylinderParams, CylinderPieces, CylinderPose, CylinderState, MechanismCollider,
};
pub use game_pieces::{Ball, BallParams, GamePieces, GoalVolume, IntakeZone, PieceState};
pub use mechanism_collision::{
    blocking, ColliderShape, FieldSolids, MechanismBlock, MechanismBody, MechanismOverlap,
    WorldShape,
};
