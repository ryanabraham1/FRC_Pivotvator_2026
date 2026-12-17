//! `subsystems/arm/ArmKinematics.h`: the pivotvator's geometry and mass model, measured from the
//! Onshape CAD (00. Main Unconstrained.glb, robot frame: x forward, z up, origin at the frame
//! centre on the carpet; the CAD's -y is robot forward). Everything moves in the robot's x-z
//! plane.
//!
//! Joints:
//!  - pivot: the elevator's angle above horizontal (rad). 0 = stowed flat on the 3D-printed
//!    hardstops (CAD pose), positive raises the front.
//!  - extension: carriage travel along the elevator (m), 0 = fully retracted (CAD pose).
//!  - wrist: the end effector's angle relative to the elevator (rad), 0 = CAD pose (rollers
//!    pointing along the elevator), positive turns the rollers up.
//!
//! The end effector's angle in the robot frame is pivot + wrist.
//!
//! Units: the C++ is plain `double` here already (metres, radians, kg); every expression is kept
//! as written (inches as `x * 0.0254`, degrees as `x * PI / 180` or `x * DEG`).

use crate::cpp;

pub const PI: f64 = std::f64::consts::PI;
pub const DEG: f64 = PI / 180.0;

// ------------------------------------------------------------------------------------ geometry
/// Main Pivot Tube / 3/8" hex pivot shaft centre (CAD y 0.238, z 0.343).
pub const PIVOT_X: f64 = -0.238;
pub const PIVOT_Z: f64 = 0.343;
/// Wrist axis (the 15T spline shaft through both Thrifty cycloidals, CAD y -0.500, z 0.197) with
/// the elevator retracted: [`WRIST_ALONG_M`] along the elevator from the pivot and
/// [`WRIST_BELOW_M`] below its centre line.
pub const WRIST_ALONG_M: f64 = 0.738;
pub const WRIST_BELOW_M: f64 = 0.1455;
/// Elevator travel: 18 in per stage, from the CAD's configurations (stage 1 and carriage "Offset
/// Z" -18 in at L4). NOTE: the hardstop parts as placed in the CAD would stop stage 1 at 0.442 m
/// and the carriage at 0.371 m; check the real stops allow the full 18 in. Continuous
/// (belt-in-tube) rigging moves the carriage first.
pub const STAGE1_TRAVEL_M: f64 = 18.0 * 0.0254;
pub const CARRIAGE_TRAVEL_M: f64 = 18.0 * 0.0254;
pub const MAX_EXTENSION_M: f64 = STAGE1_TRAVEL_M + CARRIAGE_TRAVEL_M;

/// Where a coral sits in the end effector (end-effector frame: "along" the end effector from the
/// wrist axis, "up" perpendicular to it). The coral runs through the end effector perpendicular
/// to its plates, squeezed between the left and right stacks of 4 in compliant wheels (0.088 m
/// gap for its 4.5 in OD, wheel centres 0.131 m along). Those wheels' inner edges move along
/// "up", so they drive the coral along its own axis; it goes in and comes back out the same open
/// end, on the "down" side (team-confirmed).
pub const CORAL_LENGTH_M: f64 = 11.875 * 0.0254;
pub const CORAL_CENTER_ALONG_M: f64 = 0.131;
/// The open end (where a coral comes in and leaves to score) sits level with the wrist axis.
pub const CORAL_TIP_UP_M: f64 = 0.0;
pub const CORAL_CENTER_UP_M: f64 = CORAL_TIP_UP_M + CORAL_LENGTH_M / 2.0;
pub const CORAL_TIP_ALONG_M: f64 = CORAL_CENTER_ALONG_M;
/// Coral bore (ID) and the reef pipes' OD: a pipe fits in the coral with this much play.
pub const CORAL_BORE_RADIUS_M: f64 = 4.0 / 2.0 * 0.0254;
pub const PIPE_RADIUS_M: f64 = 1.66 / 2.0 * 0.0254;
/// The algae is held between two rows of 2 in flex wheels driven by the algae motor:
///  - the bottom row, on the shaft the CAD has (end-effector frame along 0.0545, up 0.2375), and
///  - a top row on a shaft through the 1/2 in hex bearing holes at the top of the two outer
///    plates (0308/0309, along -0.124, up 0.276). NOT IN THE CAD YET: the holes are there, the
///    roller is not; it is assumed to be the same 2 in flex wheels across the same width.
///
/// The wheels span the plates' inner width (lateral +-0.157 m).
pub const ALGAE_RADIUS_M: f64 = 16.25 / 2.0 * 0.0254;
pub const ALGAE_WHEEL_RADIUS_M: f64 = 1.0 * 0.0254;
pub const ALGAE_WHEEL_HALF_WIDTH_M: f64 = 0.157;
pub const ALGAE_BOTTOM_ROLLER_ALONG_M: f64 = 0.0545;
pub const ALGAE_BOTTOM_ROLLER_UP_M: f64 = 0.2375;
pub const ALGAE_TOP_ROLLER_ALONG_M: f64 = -0.124;
pub const ALGAE_TOP_ROLLER_UP_M: f64 = 0.276;
/// How far the ball squishes into the wheels when seated (m).
pub const ALGAE_SQUISH_M: f64 = 0.5 * 0.0254;
/// The seat: the ball touching both rows, squished by [`ALGAE_SQUISH_M`], on the open side of the
/// two rollers (solved from the roller positions above; ArmTest checks it).
pub const ALGAE_CENTER_ALONG_M: f64 = 0.00724;
pub const ALGAE_CENTER_UP_M: f64 = 0.45142;
/// The mouth: the direction (rad from the end effector's axis, end-effector frame) an algae comes
/// in against and leaves along, square to the line through the two rollers.
pub const ALGAE_MOUTH_ANGLE: f64 = 77.8285 * PI / 180.0;

// ---------------------------------------------------------------------------------- mass model
// Masses and centres of mass from the CAD (part volume x material density; COTS motors at their
// catalog weight), in the elevator frame at pivot = 0 (along the elevator from the pivot, and
// below its centre line).
//  - fixed stage (rails, gearbox, 2 Kraken X60, 64t pivot sprockets): rotates with the pivot only.
//  - stage 1: moves with the stage-1 travel.
//  - carriage (tube, wrist Kraken X44, belt, cycloidal housings): moves with the extension.
//    The two cycloidal plates (0301, 0351) turn with the wrist, so they count in the end effector.
//  - end effector (3 rollers, 2 X44 + 1 X60, plates): turns with the wrist; its CoM is given from
//    the wrist axis in the end-effector frame.
pub const FIXED_STAGE_MASS_KG: f64 = 5.25;
pub const FIXED_STAGE_ALONG_M: f64 = 0.092;
pub const FIXED_STAGE_BELOW_M: f64 = 0.112;
pub const STAGE1_MASS_KG: f64 = 1.18;
pub const STAGE1_ALONG_M: f64 = 0.290;
pub const STAGE1_BELOW_M: f64 = 0.144;
pub const CARRIAGE_MASS_KG: f64 = 2.31;
pub const CARRIAGE_ALONG_M: f64 = 0.447;
pub const CARRIAGE_BELOW_M: f64 = 0.122;
pub const END_EFFECTOR_MASS_KG: f64 = 4.63;
pub const END_EFFECTOR_COM_ALONG_M: f64 = 0.043;
pub const END_EFFECTOR_COM_UP_M: f64 = 0.1325;
/// End effector's own inertia about its CoM (plates and rollers, ~0.3 m x 0.3 m box).
pub const END_EFFECTOR_OWN_INERTIA: f64 = 0.06;
pub const GRAVITY: f64 = 9.80665;

/// One joint configuration.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ArmState {
    /// rad
    pub pivot: f64,
    /// m
    pub extension: f64,
    /// rad
    pub wrist: f64,
}

impl ArmState {
    pub const fn new(pivot: f64, extension: f64, wrist: f64) -> Self {
        Self {
            pivot,
            extension,
            wrist,
        }
    }
}

/// A point in the robot's x-z plane.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point {
    pub x: f64,
    pub z: f64,
}

impl Point {
    pub const fn new(x: f64, z: f64) -> Self {
        Self { x, z }
    }
}

/// How far stage 1 has travelled for a carriage extension (continuous rigging: the carriage
/// first).
pub fn stage1_travel(extension: f64) -> f64 {
    let e = cpp::clamp(extension, 0.0, MAX_EXTENSION_M);
    cpp::clamp(e - CARRIAGE_TRAVEL_M, 0.0, STAGE1_TRAVEL_M)
}

/// Robot-frame point of something at (along, below) in the elevator frame.
pub fn elevator_point(pivot: f64, along: f64, below: f64) -> Point {
    let (c, s) = (pivot.cos(), pivot.sin());
    Point {
        x: PIVOT_X + along * c + below * s,
        z: PIVOT_Z + along * s - below * c,
    }
}

/// The wrist axis, robot frame.
pub fn wrist(a: &ArmState) -> Point {
    elevator_point(a.pivot, WRIST_ALONG_M + a.extension, WRIST_BELOW_M)
}

/// End effector angle in the robot frame (rad above horizontal).
pub fn end_effector_angle(a: &ArmState) -> f64 {
    a.pivot + a.wrist
}

/// Robot-frame point of something at (along, up) in the end-effector frame.
pub fn end_effector_point(a: &ArmState, along: f64, up: f64) -> Point {
    let w = wrist(a);
    let b = end_effector_angle(a);
    let (c, s) = (b.cos(), b.sin());
    Point {
        x: w.x + along * c - up * s,
        z: w.z + along * s + up * c,
    }
}

pub fn coral_center(a: &ArmState) -> Point {
    end_effector_point(a, CORAL_CENTER_ALONG_M, CORAL_CENTER_UP_M)
}
pub fn coral_tip(a: &ArmState) -> Point {
    end_effector_point(a, CORAL_TIP_ALONG_M, CORAL_TIP_UP_M)
}
/// The coral's far end (it leaves here for the back-side levels).
pub fn coral_far_end(a: &ArmState) -> Point {
    end_effector_point(a, CORAL_TIP_ALONG_M, CORAL_TIP_UP_M + CORAL_LENGTH_M)
}
/// Direction a coral leaves the end effector (rad, robot frame): out of the open end.
pub fn coral_exit_angle(a: &ArmState) -> f64 {
    end_effector_angle(a) - PI / 2.0
}
pub fn algae_center(a: &ArmState) -> Point {
    end_effector_point(a, ALGAE_CENTER_ALONG_M, ALGAE_CENTER_UP_M)
}
/// Direction an algae leaves the end effector (rad, robot frame).
pub fn algae_mouth_angle(a: &ArmState) -> f64 {
    end_effector_angle(a) + ALGAE_MOUTH_ANGLE
}

/// Wrist placement for a goal point of the end effector: the joint angles that put the
/// end-effector point (along, up) at `target` with the end effector at `angle` (rad, robot
/// frame). `None` if the elevator cannot reach it.
pub fn solve(target: Point, angle: f64, along: f64, up: f64) -> Option<ArmState> {
    let (c, s) = (angle.cos(), angle.sin());
    let w = Point {
        x: target.x - along * c + up * s,
        z: target.z - along * s - up * c,
    };
    let (dx, dz) = (w.x - PIVOT_X, w.z - PIVOT_Z);
    let r2 = dx * dx + dz * dz;
    if r2 <= WRIST_BELOW_M * WRIST_BELOW_M {
        return None;
    }
    let length = (r2 - WRIST_BELOW_M * WRIST_BELOW_M).sqrt();
    let mut a = ArmState::default();
    a.extension = length - WRIST_ALONG_M;
    a.pivot = dz.atan2(dx) + WRIST_BELOW_M.atan2(length);
    a.wrist = angle - a.pivot;
    if a.extension < -1e-9 || a.extension > MAX_EXTENSION_M + 1e-9 {
        return None;
    }
    Some(a)
}

/// Game pieces (REEFSCAPE): coral 1.5 lb, algae 1.4 lb.
pub const CORAL_MASS_KG: f64 = 1.5 * 0.45359237;
pub const ALGAE_MASS_KG: f64 = 1.4 * 0.45359237;

/// A held game piece: its mass at a point in the end-effector frame (along, up).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Payload {
    pub mass: f64,
    pub along: f64,
    pub up: f64,
}

/// The held coral (centred, or `coral_offset` m toward the open end) and/or algae as one
/// payload. (C++ default: `coral_offset = 0.0`.)
pub fn held_payload(coral: bool, algae: bool, coral_offset: f64) -> Payload {
    let mut p = Payload::default();
    let (mut along, mut up) = (0.0, 0.0);
    if coral {
        p.mass += CORAL_MASS_KG;
        along += CORAL_MASS_KG * CORAL_CENTER_ALONG_M;
        up += CORAL_MASS_KG * (CORAL_CENTER_UP_M - coral_offset);
    }
    if algae {
        p.mass += ALGAE_MASS_KG;
        along += ALGAE_MASS_KG * ALGAE_CENTER_ALONG_M;
        up += ALGAE_MASS_KG * ALGAE_CENTER_UP_M;
    }
    if p.mass > 0.0 {
        p.along = along / p.mass;
        p.up = up / p.mass;
    }
    p
}

/// Centre of mass of everything the pivot carries: mass (kg), robot-frame point.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MassPoint {
    pub mass: f64,
    pub com: Point,
    /// Moment of inertia about the pivot axis (kg m^2).
    pub pivot_inertia: f64,
}

/// The arm's parts (and a held piece) as point masses, robot frame: for loads and dynamics.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ArmParts {
    pub at: [Point; 5],
    pub mass: [f64; 5],
}

/// The arm's parts at pose `a` (C++ default: `payload = {}`).
pub fn parts(a: &ArmState, payload: &Payload) -> ArmParts {
    let s1 = stage1_travel(a.extension);
    ArmParts {
        at: [
            elevator_point(a.pivot, FIXED_STAGE_ALONG_M, FIXED_STAGE_BELOW_M),
            elevator_point(a.pivot, STAGE1_ALONG_M + s1, STAGE1_BELOW_M),
            elevator_point(a.pivot, CARRIAGE_ALONG_M + a.extension, CARRIAGE_BELOW_M),
            end_effector_point(a, END_EFFECTOR_COM_ALONG_M, END_EFFECTOR_COM_UP_M),
            end_effector_point(a, payload.along, payload.up),
        ],
        mass: [
            FIXED_STAGE_MASS_KG,
            STAGE1_MASS_KG,
            CARRIAGE_MASS_KG,
            END_EFFECTOR_MASS_KG,
            payload.mass,
        ],
    }
}

/// Everything the pivot carries as one mass (C++ default: `payload = {}`).
pub fn pivot_load(a: &ArmState, payload: &Payload) -> MassPoint {
    let p = parts(a, payload);
    let parts = &p.at;
    let masses = &p.mass;
    let mut m = MassPoint::default();
    for i in 0..5 {
        m.mass += masses[i];
        m.com.x += masses[i] * parts[i].x;
        m.com.z += masses[i] * parts[i].z;
        let (dx, dz) = (parts[i].x - PIVOT_X, parts[i].z - PIVOT_Z);
        m.pivot_inertia += masses[i] * (dx * dx + dz * dz);
    }
    m.com.x /= m.mass;
    m.com.z /= m.mass;
    m.pivot_inertia += END_EFFECTOR_OWN_INERTIA;
    m
}

/// Gravity torque on the pivot (N m, positive raises the elevator) at robot pitch 0.
/// (C++ default: `payload = {}`.)
pub fn pivot_gravity_torque(a: &ArmState, payload: &Payload) -> f64 {
    let m = pivot_load(a, payload);
    -m.mass * GRAVITY * (m.com.x - PIVOT_X)
}

/// Mass the elevator lifts: carriage and end effector, plus stage 1 once it moves.
/// (C++ default: `payload_mass = 0.0`.)
pub fn elevator_moving_mass(extension: f64, payload_mass: f64) -> f64 {
    CARRIAGE_MASS_KG
        + END_EFFECTOR_MASS_KG
        + payload_mass
        + (if extension > CARRIAGE_TRAVEL_M {
            STAGE1_MASS_KG
        } else {
            0.0
        })
}
/// Gravity force along the elevator (N, positive extends) at robot pitch 0.
/// (C++ default: `payload = {}`.)
pub fn elevator_gravity_force(a: &ArmState, payload: &Payload) -> f64 {
    -elevator_moving_mass(a.extension, payload.mass) * GRAVITY * a.pivot.sin()
}

/// Angle of the end effector's CoM from the wrist axis, in the end-effector frame.
pub fn end_effector_com_angle() -> f64 {
    END_EFFECTOR_COM_UP_M.atan2(END_EFFECTOR_COM_ALONG_M)
}
pub fn end_effector_com_radius() -> f64 {
    END_EFFECTOR_COM_UP_M.hypot(END_EFFECTOR_COM_ALONG_M)
}
/// Gravity torque on the wrist (N m, positive turns the rollers up) at robot pitch 0.
/// (C++ default: `payload = {}`.)
pub fn wrist_gravity_torque(a: &ArmState, payload: &Payload) -> f64 {
    let payload_radius = payload.along.hypot(payload.up);
    let payload_angle = payload.up.atan2(payload.along);
    -END_EFFECTOR_MASS_KG
        * GRAVITY
        * end_effector_com_radius()
        * (end_effector_angle(a) + end_effector_com_angle()).cos()
        - payload.mass * GRAVITY * payload_radius * (end_effector_angle(a) + payload_angle).cos()
}

/// The end effector plus a held piece about the wrist axis: mass, CoM radius and angle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WristLoadResult {
    pub mass: f64,
    pub radius: f64,
    pub angle: f64,
    pub inertia: f64,
}
/// The end effector plus `payload` about the wrist axis (C++ default: `payload = {}`).
pub fn wrist_load(payload: &Payload) -> WristLoadResult {
    let m = END_EFFECTOR_MASS_KG + payload.mass;
    let along =
        (END_EFFECTOR_MASS_KG * END_EFFECTOR_COM_ALONG_M + payload.mass * payload.along) / m;
    let up = (END_EFFECTOR_MASS_KG * END_EFFECTOR_COM_UP_M + payload.mass * payload.up) / m;
    WristLoadResult {
        mass: m,
        radius: along.hypot(up),
        angle: up.atan2(along),
        inertia: END_EFFECTOR_MASS_KG
            * (END_EFFECTOR_COM_ALONG_M * END_EFFECTOR_COM_ALONG_M
                + END_EFFECTOR_COM_UP_M * END_EFFECTOR_COM_UP_M)
            + payload.mass * (payload.along * payload.along + payload.up * payload.up)
            + END_EFFECTOR_OWN_INERTIA,
    }
}
pub fn wrist_inertia() -> f64 {
    END_EFFECTOR_MASS_KG * end_effector_com_radius() * end_effector_com_radius()
        + END_EFFECTOR_OWN_INERTIA
}

// ----------------------------------------------------------------------------------- clearance
/// The end effector's outline in its own frame (along, up): the convex hull of every
/// end-effector part in the CAD, wheels and plates included (a held coral stays inside it).
pub const END_EFFECTOR_HULL: [[f64; 2]; 10] = [
    [-0.1439, 0.0906],
    [-0.0408, -0.0380],
    [0.0678, -0.0380],
    [0.0896, -0.0306],
    [0.1874, 0.0928],
    [0.1902, 0.1355],
    [0.1902, 0.1525],
    [0.1874, 0.1946],
    [0.1517, 0.3015],
    [-0.1439, 0.3015],
];
/// Distance from an end-effector-frame point (along, up) to the hull's outline: negative inside.
pub fn end_effector_hull_distance(along: f64, up: f64) -> f64 {
    let mut best = 1e9;
    let mut inside = true;
    for i in 0..END_EFFECTOR_HULL.len() {
        let p = &END_EFFECTOR_HULL[i];
        let q = &END_EFFECTOR_HULL[(i + 1) % END_EFFECTOR_HULL.len()];
        let (ex, ez) = (q[0] - p[0], q[1] - p[1]);
        let t = cpp::clamp(
            ((along - p[0]) * ex + (up - p[1]) * ez) / (ex * ex + ez * ez),
            0.0,
            1.0,
        );
        best = cpp::min(best, (along - p[0] - t * ex).hypot(up - p[1] - t * ez));
        // Counter-clockwise hull: inside is left of every edge.
        inside &= ex * (up - p[1]) - ez * (along - p[0]) >= 0.0;
    }
    if inside {
        -best
    } else {
        best
    }
}

/// The bumpers, as a keep-out box in the robot's x-z plane: +-(frame 0.343 + bumper) long, up to
/// the 2025 rules' bumper-zone top. NOT IN THE CAD (no bumpers): measure the real ones.
pub const BUMPER_HALF_LENGTH_M: f64 = 0.4065;
pub const BUMPER_TOP_M: f64 = 0.19;

/// How far the end effector (and a held algae) is from the carpet and the bumpers (m); negative
/// when it is inside them. Checks the hull's corners and points along its edges.
pub fn end_effector_clearance(a: &ArmState, holding_algae: bool) -> f64 {
    let mut clear = 1e9;
    let mut check = |p: Point, radius: f64| {
        clear = cpp::min(clear, p.z - radius);
        let (dx, dz) = (p.x.abs() - BUMPER_HALF_LENGTH_M, p.z - BUMPER_TOP_M);
        let outside = if dx > 0.0 && dz > 0.0 {
            dx.hypot(dz)
        } else {
            cpp::max(dx, dz)
        };
        clear = cpp::min(clear, outside - radius);
    };
    const PER_EDGE: i32 = 4;
    for i in 0..END_EFFECTOR_HULL.len() {
        let p = &END_EFFECTOR_HULL[i];
        let q = &END_EFFECTOR_HULL[(i + 1) % END_EFFECTOR_HULL.len()];
        for k in 0..PER_EDGE {
            let t = k as f64 / PER_EDGE as f64;
            check(
                end_effector_point(a, p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t),
                0.0,
            );
        }
    }
    if holding_algae {
        check(algae_center(a), ALGAE_RADIUS_M);
    }
    clear
}

// ----------------------------------------------------------------------------- extension limit
/// The frame perimeter: the drivebase tubes' outer edges, 27 in square (CAD), so +-0.343 m along
/// the robot's x. The bumpers are outside it and do not count.
pub const FRAME_HALF_LENGTH_M: f64 = 0.343;
/// 2025 G415 / R105: no part of the robot more than 1 ft 6 in beyond the vertical projection of
/// its frame perimeter, at any time in the match. A held coral or algae is not the robot.
pub const MAX_REACH_M: f64 = 18.0 * 0.0254;
/// What the CAD outline is good to (m): the ground pose, elevator in and end effector straight
/// down, comes out 1.3 mm over the limit and is taken as at it.
pub const REACH_TOLERANCE_M: f64 = 0.002;
/// How far the end effector reaches beyond the frame perimeter, front or back (m): the furthest
/// corner of its CAD outline. (The elevator's own tubes end short of the wrist axis.)
pub fn reach_beyond_frame(a: &ArmState) -> f64 {
    let mut reach = -1e9;
    for h in &END_EFFECTOR_HULL {
        reach = cpp::max(
            reach,
            end_effector_point(a, h[0], h[1]).x.abs() - FRAME_HALF_LENGTH_M,
        );
    }
    reach
}
/// The longest the elevator may be (m) with the pivot and wrist at these angles, for the end
/// effector to stay inside the extension limit less `margin`. Extending moves the end effector
/// cos(pivot) of the way forward (back, past vertical), so only the side the elevator points to
/// limits it. Below 0: over the limit at these angles even with the elevator all the way in.
/// (C++ default: `margin = 0.0`.)
pub fn max_legal_extension(pivot: f64, wrist: f64, margin: f64) -> f64 {
    let (mut front, mut back) = (-1e9, -1e9);
    for h in &END_EFFECTOR_HULL {
        let x = end_effector_point(&ArmState::new(pivot, 0.0, wrist), h[0], h[1]).x;
        front = cpp::max(front, x - FRAME_HALF_LENGTH_M);
        back = cpp::max(back, -x - FRAME_HALF_LENGTH_M);
    }
    let c = pivot.cos();
    if c.abs() < 0.02 {
        return MAX_EXTENSION_M;
    }
    (MAX_REACH_M - margin - (if c > 0.0 { front } else { back })) / c.abs()
}

/// Highest point of the arm (m above the carpet): robot height for the 3D view and clearances.
pub fn arm_top_height(a: &ArmState) -> f64 {
    let w = wrist(a);
    let mut top = cpp::max(w.z, PIVOT_Z + 0.07);
    for p in [
        end_effector_point(a, 0.35, 0.20),
        end_effector_point(a, 0.0, 0.30),
        end_effector_point(a, 0.35, 0.0),
        coral_tip(a),
    ] {
        top = cpp::max(top, p.z);
    }
    top
}
