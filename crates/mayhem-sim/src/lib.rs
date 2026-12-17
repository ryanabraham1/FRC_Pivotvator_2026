//! Mayhem's physics engine core (`mayhem::sim` in C++): field geometry, triangle meshes, DC
//! motors, the TalonFX firmware emulator, 1-DOF mechanism plants, the battery, the CANrange, the
//! deterministic RNG, sensor models, the 6-DOF swerve plant and Phoenix 6 swerve-request
//! emulation.
//!
//! A line-by-line port of `src/main/include/mayhem/sim/*.hpp` (pure C++17, no dependencies):
//! same algorithms, operation order, constants and iteration order, so a Rust run reproduces the
//! C++ run bit for bit (see `cpp` for the `std::min`/`std::max`/`std::clamp` semantics used
//! everywhere).
//!
//! One module per header. The C++ namespace `mayhem::sim::swerve` (swerve_requests.hpp) is the
//! module `swerve_requests` here, since `swerve` is swerve.hpp.

// Index loops, explicit rotations, `!(a > b)` and late initialization mirror the C++ line by
// line (and keep its NaN semantics), so these style lints are off for the port.
#![allow(
    clippy::needless_range_loop,
    clippy::manual_rotate,
    clippy::nonminimal_bool,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::needless_late_init
)]

pub mod battery;
pub mod canrange;
pub mod cpp;
pub mod field;
pub mod mechanisms;
pub mod mesh;
pub mod motor;
pub mod rng;
pub mod sensors;
pub mod swerve;
pub mod swerve_requests;
pub mod talonfx;

pub use battery::Battery;
pub use canrange::{CanRange, CanRangeConfig};
pub use field::{
    geometry, ContactEvent, Obstacles, OrientedBox, Penetration, SurfaceContact, Terrain, Vec2,
    Vec3,
};
pub use mechanisms::{Arm, Elevator, Flywheel, Roller, GRAVITY};
pub use mesh::{MeshSurface, TriangleMesh};
pub use motor::{DcMotor, PI, RPM_TO_RAD_PER_SEC};
pub use rng::Rng;
pub use sensors::{GyroModel, GyroParams, GyroReading, SampledSignal};
pub use swerve::{
    collide_robots, vec, Appendage, ChassisVelocity, ModuleState, Pose2, Pose3, SwerveParams,
    SwerveSim,
};
pub use swerve_requests::{SwerveRequest, SwerveRequestEmulator};
pub use talonfx::{
    profile, ControlRequest, HardwareLimitConfig, LimitSource, SlotGains, TalonFx, TalonFxConfig,
};
