//! mayhem::sim mechanism-vs-field collision: a robot's moving mechanisms (arm, elevator, wrist, a
//! held game piece) against every solid of the field. Port of `mayhem/sim/mechanism_collision.hpp`.
//!
//! The robot declares its mechanisms once, as a MechanismBody: components in the order of its
//! AdvantageScope robot model (joints.json / config.json components), each with collider shapes
//! in the component's own frame (ColliderShape: spheres, capsules, boxes, hull point sets). Every
//! step it gives the body the robot's world pose and the component poses it already computes and
//! logs (robot frame, the same Pose3ds AdvantageScope draws).
//!
//! A season's game gives a FieldSolids: every solid a mechanism can touch, each with a name
//! ("station_blue_right"), a group a person would call it by ("coral station", "alliance wall",
//! "reef") and tags. Solids are convex prisms (Obstacles' kind), capsules (pipes, bars), triangle
//! meshes (TriangleMesh, the field's CAD) and game-defined custom tests.
//!
//! MechanismBody::overlap(solids) finds, per solid, the deepest penetration of any shape and says
//! which component and shape it was. blocking(before, after, slop) compares the overlaps before
//! and after a motion (a joint step or a chassis step): the motion is blocked when it pushed a
//! mechanism deeper into a group of solids than both the slop and where it was before, so a
//! mechanism already touching can still move away. The robot sim applies a block the way the
//! swerve appendages stop at an obstacle: it rejects the motion (puts its joints, or its chassis,
//! back where they were and zeroes their speed), an inelastic contact at the last admissible pose.
//!
//! How shapes meet solids: each shape is a set of probe spheres (centre, radius) in its component's
//! frame, built once when the shape is set:
//!   Sphere   one probe.
//!   Capsule  probes along the segment, at most `spacing[0]` (and the radius) apart.
//!   Box      a lattice filling the box, at most `spacing` apart per axis, each probe of `radius`.
//!   Hull     the points given (a sampled outline or point cloud), each of `radius`.
//! A probe touches a solid when the sphere (radius + the solid's margin) overlaps it. Probes are
//! world-transformed only for shapes whose bounding sphere reaches a solid's bounding box, so a
//! mechanism away from everything costs one box test per shape and solid.
//!
//! Game options: a solid's `tags` and a shape's `passes` are bit sets; a shape goes through every
//! solid whose tags it passes (e.g. the channel of a coral path where a reef post may pass). A
//! custom solid (a game rule such as a coral's bore over a post) is tested only against shapes
//! whose `role` bits it lists, with the whole shape in world coordinates.
//!
//! Rust: names in contacts are owned `String`s (C++ `string_view`s into the solids and the body);
//! a mesh solid holds an `Rc<TriangleMesh>` (C++ keeps a raw pointer the caller must keep alive;
//! neither the REEFSCAPE game nor the robot adds meshes, so shared ownership costs nothing and
//! keeps FieldSolids free of a lifetime); a custom test is an `Rc<dyn Fn>` (C++ std::function) so
//! FieldSolids stays cloneable. MechanismBody's per-call scratch (C++ `mutable` members) is a
//! `RefCell`, so overlap() still takes `&self`.

use std::cell::RefCell;
use std::rc::Rc;

use mayhem_sim::cpp;
use mayhem_sim::field::{geometry, Obstacles, OrientedBox, SurfaceContact, Vec2, Vec3};
use mayhem_sim::mesh::TriangleMesh;
use mayhem_sim::swerve::{vec, Pose3};

use crate::camera::{rigid, RigidPose};

/// The kind of a ColliderShape (C++ `ColliderShape::Kind`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ColliderShapeKind {
    #[default]
    Sphere,
    Capsule,
    Box,
    Hull,
}

/// One collider shape of a mechanism component, in the component's frame (metres).
#[derive(Clone, Debug, PartialEq)]
pub struct ColliderShape {
    pub kind: ColliderShapeKind,
    /// Optional, for contact reports ("held coral").
    pub name: String,
    /// Sphere: centre a. Capsule: ends a and b. Box: centre a, half extents b (component axes).
    pub a: Vec3,
    pub b: Vec3,
    /// Sphere and capsule radius; for a box or hull, the radius of each probe (a skin).
    pub radius: f64,
    /// Largest gap between probes: a capsule uses spacing[0]; a box each axis's.
    pub spacing: Vec3,
    /// Hull: the probe points.
    pub points: Vec<Vec3>,
    /// Solid tags this shape goes through (game options, e.g. a coral path's open channel).
    pub passes: u32,
    /// Game-defined roles (e.g. a held coral) that custom solids test.
    pub role: u32,
    pub enabled: bool,
}

impl Default for ColliderShape {
    fn default() -> Self {
        Self {
            kind: ColliderShapeKind::Sphere,
            name: String::new(),
            a: [0.0, 0.0, 0.0],
            b: [0.0, 0.0, 0.0],
            radius: 0.0,
            spacing: [0.025, 0.025, 0.025],
            points: Vec::new(),
            passes: 0,
            role: 0,
            enabled: true,
        }
    }
}

impl ColliderShape {
    pub fn sphere(centre: Vec3, radius: f64) -> Self {
        Self {
            kind: ColliderShapeKind::Sphere,
            a: centre,
            radius,
            ..Self::default()
        }
    }
    pub fn capsule(a: Vec3, b: Vec3, radius: f64) -> Self {
        Self {
            kind: ColliderShapeKind::Capsule,
            a,
            b,
            radius,
            ..Self::default()
        }
    }
    /// A box from corner lo to corner hi (component frame), probes at most `spacing` apart.
    /// (C++ defaults: spacing {0.025, 0.025, 0.025}, radius 0.)
    pub fn box_shape(lo: Vec3, hi: Vec3, spacing: Vec3, radius: f64) -> Self {
        Self {
            kind: ColliderShapeKind::Box,
            a: [
                (lo[0] + hi[0]) / 2.0,
                (lo[1] + hi[1]) / 2.0,
                (lo[2] + hi[2]) / 2.0,
            ],
            b: [
                (hi[0] - lo[0]).abs() / 2.0,
                (hi[1] - lo[1]).abs() / 2.0,
                (hi[2] - lo[2]).abs() / 2.0,
            ],
            spacing,
            radius,
            ..Self::default()
        }
    }
    /// (C++ default radius: 0.)
    pub fn hull(points: Vec<Vec3>, radius: f64) -> Self {
        Self {
            kind: ColliderShapeKind::Hull,
            points,
            radius,
            ..Self::default()
        }
    }
}

/// A shape in world coordinates, as custom solids see it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WorldShape {
    pub kind: ColliderShapeKind,
    pub role: u32,
    /// Sphere: centre a. Capsule: ends a, b. Box: centre a. Hull: the first point.
    pub a: Vec3,
    pub b: Vec3,
    pub radius: f64,
}

/// The kind of a Solid (C++ `FieldSolids::Kind`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SolidKind {
    #[default]
    Prism,
    Capsule,
    Mesh,
    Custom,
}

/// A game rule's contact test (C++ `FieldSolids::CustomTest`, a std::function).
pub type CustomTest = Rc<dyn Fn(&WorldShape) -> SurfaceContact>;

/// One solid of a FieldSolids (C++ `FieldSolids::Solid`).
#[derive(Clone, Default)]
pub struct Solid {
    pub name: String,
    /// What a person calls it: "coral station", "alliance wall", "reef". Blocking compares groups.
    pub group: String,
    pub kind: SolidKind,
    pub tags: u32,
    /// Added to every probe's radius against this solid (a thin net, compliance if negative).
    pub margin: f64,
    pub enabled: bool,
    /// Bounding box, margin included.
    pub lo: Vec3,
    pub hi: Vec3,
    // Prism: convex CCW polygon from z_min to z_max.
    pub vertices: Vec<Vec2>,
    pub z_min: f64,
    pub z_max: f64,
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
    // Capsule.
    pub a: Vec3,
    pub b: Vec3,
    pub radius: f64,
    /// Mesh (shared; C++ holds a non-owning pointer).
    pub mesh: Option<Rc<TriangleMesh>>,
    /// Custom: tested against shapes whose role has any of these bits.
    pub roles: u32,
    pub custom: Option<CustomTest>,
}

impl std::fmt::Debug for Solid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Solid")
            .field("name", &self.name)
            .field("group", &self.group)
            .field("kind", &self.kind)
            .field("tags", &self.tags)
            .field("enabled", &self.enabled)
            .field("lo", &self.lo)
            .field("hi", &self.hi)
            .finish_non_exhaustive()
    }
}

impl Solid {
    fn new(name: String, group: String, kind: SolidKind, tags: u32, margin: f64) -> Self {
        Self {
            name,
            group,
            kind,
            tags,
            margin,
            enabled: true,
            ..Self::default()
        }
    }
}

/// Everything solid on a field that a mechanism can touch.
#[derive(Clone, Debug, Default)]
pub struct FieldSolids {
    solids: Vec<Solid>,
}

impl FieldSolids {
    pub fn new() -> Self {
        Self::default()
    }

    /// A convex polygon (any winding) from z_min to z_max. Returns its index. (C++ defaults:
    /// tags 0, margin 0.)
    #[allow(clippy::too_many_arguments)]
    pub fn add_prism(
        &mut self,
        name: &str,
        group: &str,
        mut vertices: Vec<Vec2>,
        z_min: f64,
        z_max: f64,
        tags: u32,
        margin: f64,
    ) -> i32 {
        geometry::make_ccw(&mut vertices);
        let mut s = Solid::new(
            name.to_string(),
            group.to_string(),
            SolidKind::Prism,
            tags,
            margin,
        );
        s.vertices = vertices;
        s.z_min = z_min;
        s.z_max = z_max;
        s.min_x = 1e300;
        s.min_y = 1e300;
        s.max_x = -1e300;
        s.max_y = -1e300;
        for v in &s.vertices {
            s.min_x = cpp::min(s.min_x, v[0]);
            s.max_x = cpp::max(s.max_x, v[0]);
            s.min_y = cpp::min(s.min_y, v[1]);
            s.max_y = cpp::max(s.max_y, v[1]);
        }
        s.lo = [s.min_x - margin, s.min_y - margin, z_min - margin];
        s.hi = [s.max_x + margin, s.max_y + margin, z_max + margin];
        self.push(s)
    }
    /// An lx by ly box centred at (cx, cy), turned by yaw, from z_min to z_max. (C++ defaults:
    /// tags 0, margin 0.)
    #[allow(clippy::too_many_arguments)]
    pub fn add_box(
        &mut self,
        name: &str,
        group: &str,
        cx: f64,
        cy: f64,
        yaw: f64,
        lx: f64,
        ly: f64,
        z_min: f64,
        z_max: f64,
        tags: u32,
        margin: f64,
    ) -> i32 {
        let corners = OrientedBox {
            cx,
            cy,
            yaw,
            half_x: lx / 2.0,
            half_y: ly / 2.0,
        }
        .corners();
        self.add_prism(name, group, corners.to_vec(), z_min, z_max, tags, margin)
    }
    /// Every enabled prism of `obstacles` whose name `group` maps to a group (an empty group skips
    /// it), with the same name. Perimeter walls are half-planes there; add walls as boxes instead.
    /// (C++ defaults: tags 0, margin 0.)
    pub fn add_obstacles(
        &mut self,
        obstacles: &Obstacles,
        group: &dyn Fn(&str) -> String,
        tags: u32,
        margin: f64,
    ) {
        for i in 0..obstacles.prisms().len() {
            let p = &obstacles.prisms()[i];
            if !obstacles.enabled(i) {
                continue;
            }
            let g = group(&p.name);
            if g.is_empty() {
                continue;
            }
            self.add_prism(
                &p.name,
                &g,
                p.vertices.clone(),
                p.z_min,
                p.z_max,
                tags,
                margin,
            );
        }
    }
    /// A capsule (a pipe, a bar) from a to b. (C++ defaults: tags 0, margin 0.)
    #[allow(clippy::too_many_arguments)]
    pub fn add_capsule(
        &mut self,
        name: &str,
        group: &str,
        a: Vec3,
        b: Vec3,
        radius: f64,
        tags: u32,
        margin: f64,
    ) -> i32 {
        let mut s = Solid::new(
            name.to_string(),
            group.to_string(),
            SolidKind::Capsule,
            tags,
            margin,
        );
        s.a = a;
        s.b = b;
        s.radius = radius;
        let r = radius + margin;
        for k in 0..3 {
            s.lo[k] = cpp::min(a[k], b[k]) - r;
            s.hi[k] = cpp::max(a[k], b[k]) + r;
        }
        self.push(s)
    }
    /// A triangle mesh (the field's CAD), shared with the caller. (C++ defaults: tags 0, margin 0.)
    pub fn add_mesh(
        &mut self,
        name: &str,
        group: &str,
        mesh: Rc<TriangleMesh>,
        tags: u32,
        margin: f64,
    ) -> i32 {
        let mut s = Solid::new(
            name.to_string(),
            group.to_string(),
            SolidKind::Mesh,
            tags,
            margin,
        );
        let lo = mesh.lo();
        let hi = mesh.hi();
        for k in 0..3 {
            s.lo[k] = lo[k] - margin;
            s.hi[k] = hi[k] + margin;
        }
        s.mesh = Some(mesh);
        self.push(s)
    }
    /// A game rule as a solid: `test` gets each shape (world coordinates) whose role has any of
    /// `roles` and whose bounding sphere reaches [lo, hi]; it returns the contact (depth > 0
    /// touching). (C++ default: tags 0.)
    #[allow(clippy::too_many_arguments)]
    pub fn add_custom(
        &mut self,
        name: &str,
        group: &str,
        lo: Vec3,
        hi: Vec3,
        roles: u32,
        test: impl Fn(&WorldShape) -> SurfaceContact + 'static,
        tags: u32,
    ) -> i32 {
        let mut s = Solid::new(
            name.to_string(),
            group.to_string(),
            SolidKind::Custom,
            tags,
            0.0,
        );
        s.lo = lo;
        s.hi = hi;
        s.roles = roles;
        s.custom = Some(Rc::new(test));
        self.push(s)
    }
    /// Panics on a bad index (C++ `std::vector::at` throws std::out_of_range).
    pub fn set_enabled(&mut self, i: i32, enabled: bool) {
        self.solids[i as usize].enabled = enabled;
    }
    pub fn solids(&self) -> &[Solid] {
        &self.solids
    }
    pub fn empty(&self) -> bool {
        self.solids.is_empty()
    }
    pub fn clear(&mut self) {
        self.solids.clear();
    }

    /// A probe sphere (centre p, radius r) against solid i (not custom ones): depth > 0 overlapping.
    pub fn sphere_contact(&self, i: usize, p: &Vec3, r: f64) -> SurfaceContact {
        let s = &self.solids[i];
        let mut c = SurfaceContact::default();
        if !s.enabled
            || p[0] + r < s.lo[0]
            || p[0] - r > s.hi[0]
            || p[1] + r < s.lo[1]
            || p[1] - r > s.hi[1]
            || p[2] + r < s.lo[2]
            || p[2] - r > s.hi[2]
        {
            return c; // (the bounds include the margin)
        }
        let r = r + s.margin;
        match s.kind {
            SolidKind::Prism => Self::prism_contact(s, p, r),
            SolidKind::Capsule => Self::capsule_contact(s, p, r),
            SolidKind::Mesh => {
                let mut q = *p;
                if let Some(mesh) = &s.mesh {
                    mesh.for_each_contact(&mut q, r, |_, m| {
                        if m.depth > c.depth {
                            c = *m;
                        }
                    });
                }
                c
            }
            SolidKind::Custom => c,
        }
    }

    fn push(&mut self, s: Solid) -> i32 {
        self.solids.push(s);
        self.solids.len() as i32 - 1
    }
    fn prism_contact(s: &Solid, p: &Vec3, r: f64) -> SurfaceContact {
        // The same closest-point test as Obstacles::sphere_vs_prism.
        let mut c = SurfaceContact::default();
        let (x, y, z) = (p[0], p[1], p[2]);
        let mut inside = false;
        let mut edge_normal = [0.0, 0.0];
        let q = geometry::closest_on_boundary(&s.vertices, [x, y], &mut inside, &mut edge_normal);
        if inside && z >= s.z_min && z <= s.z_max {
            let side = (x - q[0]).hypot(y - q[1]);
            let top = s.z_max - z;
            let bottom = z - s.z_min;
            if top <= side && top <= bottom {
                c.depth = r + top;
                c.normal = [0.0, 0.0, 1.0];
                c.point = [x, y, s.z_max];
            } else if bottom <= side {
                c.depth = r + bottom;
                c.normal = [0.0, 0.0, -1.0];
                c.point = [x, y, s.z_min];
            } else {
                c.depth = r + side;
                c.normal = [edge_normal[0], edge_normal[1], 0.0];
                c.point = [q[0], q[1], z];
            }
            return c;
        }
        let h = if inside { [x, y] } else { q };
        let cz = cpp::clamp(z, s.z_min, s.z_max);
        let dx = x - h[0];
        let dy = y - h[1];
        let dz = z - cz;
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        if dist < 1e-12 {
            c.depth = r;
            c.normal = [edge_normal[0], edge_normal[1], 0.0];
        } else {
            c.depth = r - dist;
            c.normal = [dx / dist, dy / dist, dz / dist];
        }
        c.point = [h[0], h[1], cz];
        c
    }
    fn capsule_contact(s: &Solid, p: &Vec3, r: f64) -> SurfaceContact {
        let ab = vec::sub(s.b, s.a);
        let len2 = vec::dot(ab, ab);
        let t = if len2 > 0.0 {
            cpp::clamp(vec::dot(vec::sub(*p, s.a), ab) / len2, 0.0, 1.0)
        } else {
            0.0
        };
        let q = vec::add(s.a, vec::scale(ab, t));
        let d = vec::sub(*p, q);
        let dist = vec::norm(d);
        let mut c = SurfaceContact {
            depth: r + s.radius - dist,
            ..SurfaceContact::default()
        };
        c.normal = if dist > 1e-12 {
            vec::scale(d, 1.0 / dist)
        } else {
            [0.0, 0.0, 1.0]
        };
        c.point = vec::add(q, vec::scale(c.normal, s.radius));
        c
    }
}

/// The deepest contact of a mechanism with one solid.
#[derive(Clone, Debug, PartialEq)]
pub struct MechanismContact {
    pub solid: i32,
    /// The FieldSolids names (C++ string_views into them).
    pub solid_name: String,
    pub group: String,
    pub component: i32,
    /// The MechanismBody's component name.
    pub component_name: String,
    pub shape: i32,
    pub shape_name: String,
    /// Penetration (m, > 0) and the normal pushing the mechanism out, world frame.
    pub depth: f64,
    pub normal: Vec3,
    pub point: Vec3,
}

impl Default for MechanismContact {
    fn default() -> Self {
        Self {
            solid: -1,
            solid_name: String::new(),
            group: String::new(),
            component: -1,
            component_name: String::new(),
            shape: -1,
            shape_name: String::new(),
            depth: 0.0,
            normal: [0.0, 0.0, 1.0],
            point: [0.0, 0.0, 0.0],
        }
    }
}

/// Every solid a mechanism overlaps (one contact each, the deepest).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MechanismOverlap {
    pub contacts: Vec<MechanismContact>,
}

impl MechanismOverlap {
    pub fn empty(&self) -> bool {
        self.contacts.is_empty()
    }
    /// Deepest penetration into solids of `group` (0 if none).
    pub fn group_depth(&self, group: &str) -> f64 {
        let mut d = 0.0;
        for c in &self.contacts {
            if c.group == group {
                d = cpp::max(d, c.depth);
            }
        }
        d
    }
    /// Deepest penetration into solid i (0 if none).
    pub fn solid_depth(&self, solid: i32) -> f64 {
        for c in &self.contacts {
            if c.solid == solid {
                return c.depth;
            }
        }
        0.0
    }
    /// The deepest contact overall (None if none; the first of equals).
    pub fn deepest(&self) -> Option<&MechanismContact> {
        let mut best: Option<&MechanismContact> = None;
        for c in &self.contacts {
            if best.is_none_or(|b| c.depth > b.depth) {
                best = Some(c);
            }
        }
        best
    }
}

/// Whether a motion pushed a mechanism into a solid, and the contacts that did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MechanismBlock {
    pub blocked: bool,
    /// The deepest contact that blocked.
    pub contact: MechanismContact,
    /// One contact per group the motion pushed into (its deepest), for counting and logging.
    pub contacts: Vec<MechanismContact>,
}

impl MechanismBlock {
    pub fn blocks(&self, group: &str) -> bool {
        self.contacts.iter().any(|c| c.group == group)
    }
}

/// A motion from `before` to `after` is blocked by a group of solids when it took the mechanism
/// deeper into that group than both `slop` and its depth there before: moving along or away from a
/// contact is allowed, pushing into one is not.
pub fn blocking(before: &MechanismOverlap, after: &MechanismOverlap, slop: f64) -> MechanismBlock {
    let mut out = MechanismBlock::default();
    for c in &after.contacts {
        if out.blocks(&c.group) {
            continue;
        }
        let now = after.group_depth(&c.group);
        if now <= cpp::max(slop, before.group_depth(&c.group)) {
            continue;
        }
        for d in &after.contacts {
            if d.group == c.group && d.depth == now {
                out.contacts.push(d.clone());
                if !out.blocked || d.depth > out.contact.depth {
                    out.contact = d.clone();
                }
                out.blocked = true;
                break;
            }
        }
    }
    out
}

#[derive(Clone, Debug, Default)]
struct Component {
    name: String,
    pose: RigidPose,
}

#[derive(Clone, Debug, Default)]
struct Shape {
    component: i32,
    shape: ColliderShape,
    probes: Vec<Vec3>,
    radii: Vec<f64>,
    /// bounding sphere, component frame
    centre: Vec3,
    reach: f64,
}

#[derive(Clone, Copy, Debug)]
struct Frame {
    position: Vec3,
    rotation: vec::Mat3,
}

impl Default for Frame {
    fn default() -> Self {
        Self {
            position: [0.0; 3],
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        }
    }
}

/// overlap()'s working storage (C++ `mutable` members).
#[derive(Clone, Debug, Default)]
struct Scratch {
    world: Vec<Frame>,
    probes: Vec<Vec3>,
    chunk_lo: Vec<Vec3>,
    chunk_hi: Vec<Vec3>,
    best: Vec<MechanismContact>,
}

const CHUNK: usize = 16;

/// A robot's moving mechanisms as collider shapes on its model's components.
#[derive(Clone, Debug, Default)]
pub struct MechanismBody {
    components: Vec<Component>,
    shapes: Vec<Shape>,
    robot: RigidPose,
    scratch: RefCell<Scratch>,
}

impl MechanismBody {
    pub fn new() -> Self {
        Self::default()
    }

    /// A component (in the robot model's order). Returns its index.
    pub fn add_component(&mut self, name: &str) -> i32 {
        self.components.push(Component {
            name: name.to_string(),
            pose: RigidPose::default(),
        });
        self.components.len() as i32 - 1
    }
    /// A collider shape on component c (its frame). Returns the shape's index. Panics if there is
    /// no such component (C++ throws std::out_of_range with the same message).
    pub fn add_shape(&mut self, component: i32, shape: ColliderShape) -> i32 {
        if component < 0 || component as usize >= self.components.len() {
            panic!("MechanismBody::AddShape: no such component");
        }
        self.shapes.push(Shape {
            component,
            ..Shape::default()
        });
        let i = self.shapes.len() as i32 - 1;
        self.set_shape(i, shape);
        i
    }
    /// Replaces shape i (e.g. a held piece that slides along its path); it stays on its component.
    pub fn set_shape(&mut self, i: i32, shape: ColliderShape) {
        let s = &mut self.shapes[i as usize];
        s.shape = shape;
        Self::build_probes(s);
    }
    pub fn set_shape_enabled(&mut self, i: i32, enabled: bool) {
        self.shapes[i as usize].shape.enabled = enabled;
    }
    pub fn get_shape(&self, i: i32) -> &ColliderShape {
        &self.shapes[i as usize].shape
    }
    pub fn component_count(&self) -> usize {
        self.components.len()
    }
    pub fn shape_count(&self) -> usize {
        self.shapes.len()
    }
    pub fn component_name(&self, c: i32) -> &str {
        &self.components[c as usize].name
    }
    /// Probes of shape i (component frame): centre and radius.
    pub fn probe_count(&self, i: i32) -> usize {
        self.shapes[i as usize].probes.len()
    }

    /// The robot's world pose and each component's pose in the robot frame (the poses logged for
    /// AdvantageScope's robot model), in component order. Missing components stay where they were.
    pub fn set_poses(&mut self, robot: &RigidPose, components: &[RigidPose]) {
        self.robot = *robot;
        for (component, pose) in self.components.iter_mut().zip(components) {
            component.pose = *pose;
        }
    }
    /// set_poses from a SwerveSim-style Pose3 (the C++ `SetPoses(const Pose3&, ...)` overload).
    pub fn set_poses_pose3(&mut self, robot: &Pose3, components: &[RigidPose]) {
        self.set_poses(
            &RigidPose {
                position: [robot.x, robot.y, robot.z],
                orientation: vec::from_euler(robot.roll, robot.pitch, robot.yaw),
            },
            components,
        );
    }
    /// One component's pose in the robot frame.
    pub fn set_component_pose(&mut self, c: i32, pose: &RigidPose) {
        self.components[c as usize].pose = *pose;
    }
    /// A component-frame point in world coordinates, at the poses last set.
    pub fn to_world(&self, c: i32, p: &Vec3) -> Vec3 {
        let w = rigid::compose(&self.robot, &self.components[c as usize].pose);
        vec::add(w.position, rigid::rotate(&w.orientation, *p))
    }

    /// Every solid the enabled shapes overlap at the poses last set (deepest contact per solid).
    pub fn overlap(&self, solids: &FieldSolids) -> MechanismOverlap {
        let mut out = MechanismOverlap::default();
        let list = solids.solids();
        if list.is_empty() || self.shapes.is_empty() {
            return out;
        }
        let mut guard = self.scratch.borrow_mut();
        let sc = &mut *guard;
        // World pose of each component.
        sc.world.resize(self.components.len(), Frame::default());
        for c in 0..self.components.len() {
            let w = rigid::compose(&self.robot, &self.components[c].pose);
            sc.world[c] = Frame {
                position: w.position,
                rotation: vec::to_matrix(&w.orientation),
            };
        }
        sc.best.clear();
        sc.best.resize(list.len(), MechanismContact::default());
        for (si, s) in self.shapes.iter().enumerate() {
            if !s.shape.enabled || s.probes.is_empty() {
                continue;
            }
            let f = sc.world[s.component as usize];
            let centre = vec::add(f.position, vec::mul(&f.rotation, s.centre));
            let mut transformed = false;
            for (i, solid) in list.iter().enumerate() {
                if !solid.enabled || (solid.tags & s.shape.passes) != 0 {
                    continue;
                }
                if solid.kind == SolidKind::Custom && (solid.roles & s.shape.role) == 0 {
                    continue;
                }
                if !Self::touches(&centre, s.reach, &solid.lo, &solid.hi) {
                    continue;
                }
                let mut deepest = SurfaceContact::default();
                if solid.kind == SolidKind::Custom {
                    if let Some(custom) = &solid.custom {
                        deepest = custom(&Self::world(s, &f));
                    }
                } else {
                    if !transformed {
                        // The probes in the world, and their box (each probe's radius included).
                        // In chunks of neighbouring probes, each with its box, so a thin solid (a
                        // pipe) is tested only against the probes near it.
                        sc.probes.resize(s.probes.len(), [0.0; 3]);
                        let chunks = s.probes.len().div_ceil(CHUNK);
                        sc.chunk_lo.clear();
                        sc.chunk_lo.resize(chunks + 1, [1e300, 1e300, 1e300]);
                        sc.chunk_hi.clear();
                        sc.chunk_hi.resize(chunks + 1, [-1e300, -1e300, -1e300]);
                        for k in 0..s.probes.len() {
                            sc.probes[k] = vec::add(f.position, vec::mul(&f.rotation, s.probes[k]));
                            for bx in [k / CHUNK, chunks] {
                                for a in 0..3 {
                                    sc.chunk_lo[bx][a] =
                                        cpp::min(sc.chunk_lo[bx][a], sc.probes[k][a] - s.radii[k]);
                                    sc.chunk_hi[bx][a] =
                                        cpp::max(sc.chunk_hi[bx][a], sc.probes[k][a] + s.radii[k]);
                                }
                            }
                        }
                        transformed = true;
                    }
                    let chunks = sc.chunk_lo.len() - 1;
                    if !Self::overlaps(
                        &sc.chunk_lo[chunks],
                        &sc.chunk_hi[chunks],
                        &solid.lo,
                        &solid.hi,
                    ) {
                        continue;
                    }
                    for bx in 0..chunks {
                        if !Self::overlaps(&sc.chunk_lo[bx], &sc.chunk_hi[bx], &solid.lo, &solid.hi)
                        {
                            continue;
                        }
                        let end = sc.probes.len().min((bx + 1) * CHUNK);
                        for k in bx * CHUNK..end {
                            let c = solids.sphere_contact(i, &sc.probes[k], s.radii[k]);
                            if c.depth > deepest.depth {
                                deepest = c;
                            }
                        }
                    }
                }
                if deepest.depth > 0.0 && deepest.depth > sc.best[i].depth {
                    let b = &mut sc.best[i];
                    b.solid = i as i32;
                    b.solid_name.clone_from(&solid.name);
                    b.group.clone_from(&solid.group);
                    b.component = s.component;
                    b.component_name
                        .clone_from(&self.components[s.component as usize].name);
                    b.shape = si as i32;
                    b.shape_name.clone_from(&s.shape.name);
                    b.depth = deepest.depth;
                    b.normal = deepest.normal;
                    b.point = deepest.point;
                }
            }
        }
        for b in &sc.best {
            if b.solid >= 0 {
                out.contacts.push(b.clone());
            }
        }
        out
    }

    fn overlaps(alo: &Vec3, ahi: &Vec3, blo: &Vec3, bhi: &Vec3) -> bool {
        ahi[0] >= blo[0]
            && alo[0] <= bhi[0]
            && ahi[1] >= blo[1]
            && alo[1] <= bhi[1]
            && ahi[2] >= blo[2]
            && alo[2] <= bhi[2]
    }
    fn touches(c: &Vec3, r: f64, lo: &Vec3, hi: &Vec3) -> bool {
        c[0] + r >= lo[0]
            && c[0] - r <= hi[0]
            && c[1] + r >= lo[1]
            && c[1] - r <= hi[1]
            && c[2] + r >= lo[2]
            && c[2] - r <= hi[2]
    }
    fn world(s: &Shape, f: &Frame) -> WorldShape {
        let at = |p: &Vec3| vec::add(f.position, vec::mul(&f.rotation, *p));
        let a = at(
            if s.shape.kind == ColliderShapeKind::Hull && !s.shape.points.is_empty() {
                &s.shape.points[0]
            } else {
                &s.shape.a
            },
        );
        WorldShape {
            kind: s.shape.kind,
            role: s.shape.role,
            radius: s.shape.radius,
            a,
            b: if s.shape.kind == ColliderShapeKind::Capsule {
                at(&s.shape.b)
            } else {
                a
            },
        }
    }
    #[allow(clippy::needless_range_loop)] // per-axis indexing, as in C++
    fn build_probes(s: &mut Shape) {
        let c = &s.shape;
        s.probes.clear();
        s.radii.clear();
        let mut add = |p: Vec3, r: f64| {
            s.probes.push(p);
            s.radii.push(r);
        };
        match c.kind {
            ColliderShapeKind::Sphere => add(c.a, c.radius),
            ColliderShapeKind::Capsule => {
                let len = vec::norm(vec::sub(c.b, c.a));
                let mut step = if c.spacing[0] > 0.0 {
                    c.spacing[0]
                } else {
                    0.025
                };
                if c.radius > 0.0 {
                    step = cpp::min(step, c.radius);
                }
                let n = 1.max((len / step - 1e-9).ceil() as i32);
                for k in 0..=n {
                    add(
                        vec::add(c.a, vec::scale(vec::sub(c.b, c.a), k as f64 / n as f64)),
                        c.radius,
                    );
                }
            }
            ColliderShapeKind::Box => {
                let mut n = [0i32; 3];
                for k in 0..3 {
                    let sp = if c.spacing[k] > 0.0 {
                        c.spacing[k]
                    } else {
                        0.025
                    };
                    n[k] = if c.b[k] > 0.0 {
                        1.max((2.0 * c.b[k] / sp - 1e-9).ceil() as i32)
                    } else {
                        0
                    };
                }
                let coord = |k: usize, i: i32| {
                    if n[k] == 0 {
                        c.a[k]
                    } else {
                        c.a[k] - c.b[k] + 2.0 * c.b[k] * i as f64 / n[k] as f64
                    }
                };
                for i in 0..=n[0] {
                    for j in 0..=n[1] {
                        for l in 0..=n[2] {
                            add([coord(0, i), coord(1, j), coord(2, l)], c.radius);
                        }
                    }
                }
            }
            ColliderShapeKind::Hull => {
                for p in &c.points {
                    add(*p, c.radius);
                }
            }
        }
        // Bounding sphere about the probes' box centre.
        let mut lo = [1e300, 1e300, 1e300];
        let mut hi = [-1e300, -1e300, -1e300];
        for p in &s.probes {
            for k in 0..3 {
                lo[k] = cpp::min(lo[k], p[k]);
                hi[k] = cpp::max(hi[k], p[k]);
            }
        }
        if s.probes.is_empty() {
            lo = [0.0, 0.0, 0.0];
            hi = [0.0, 0.0, 0.0];
        }
        s.centre = [
            (lo[0] + hi[0]) / 2.0,
            (lo[1] + hi[1]) / 2.0,
            (lo[2] + hi[2]) / 2.0,
        ];
        s.reach = 0.0;
        for k in 0..s.probes.len() {
            s.reach = cpp::max(
                s.reach,
                vec::norm(vec::sub(s.probes[k], s.centre)) + s.radii[k],
            );
        }
        // Custom solids see the shape itself: a capsule's or sphere's full radius.
        s.reach = cpp::max(s.reach, s.shape.radius);
    }
}
