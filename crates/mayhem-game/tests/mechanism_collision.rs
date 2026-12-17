//! Mechanism-vs-field collision: probe sampling, each solid kind's contact, margins, tags and
//! passes, custom roles, the overlap summaries and the blocking rule.

use std::rc::Rc;

use mayhem_game::camera::RigidPose;
use mayhem_game::mechanism_collision::{
    blocking, ColliderShape, ColliderShapeKind, FieldSolids, MechanismBody, MechanismOverlap,
    WorldShape,
};
use mayhem_sim::field::{Obstacles, SurfaceContact, Vec3};
use mayhem_sim::mesh::{MeshSurface, TriangleMesh};
use mayhem_sim::swerve::{vec, Pose3};

fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

fn at(x: f64, y: f64, z: f64) -> RigidPose {
    RigidPose {
        position: [x, y, z],
        ..RigidPose::default()
    }
}

/// One component holding one shape, with the robot at the origin and the component at `p`.
fn body_with(shape: ColliderShape) -> MechanismBody {
    let mut b = MechanismBody::new();
    let c = b.add_component("arm");
    b.add_shape(c, shape);
    b
}

fn place(b: &mut MechanismBody, p: Vec3) {
    b.set_poses(&RigidPose::default(), &[at(p[0], p[1], p[2])]);
}

/// A 1 m cube from z 0 to 1 centred on the origin, group "reef".
fn cube() -> FieldSolids {
    let mut s = FieldSolids::new();
    s.add_box("cube", "reef", 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0, 0.0);
    s
}

#[test]
fn probes_cover_each_shape() {
    let mut b = MechanismBody::new();
    let c = b.add_component("arm");
    let sphere = b.add_shape(c, ColliderShape::sphere([0.0; 3], 0.05));
    // Capsule 0.5 m long, radius 0.03: probes at most min(spacing 0.04, radius) = 0.03 apart.
    let mut cap = ColliderShape::capsule([0.0; 3], [0.5, 0.0, 0.0], 0.03);
    cap.spacing = [0.04, 0.0, 0.0];
    let capsule = b.add_shape(c, cap);
    // Box 0.15 x 0.2 x 0.05 at spacing (0.03, 0.05, 0.02): 5, 4 and 3 gaps.
    let bx = b.add_shape(
        c,
        ColliderShape::box_shape(
            [-0.05, -0.1, -0.02],
            [0.1, 0.1, 0.03],
            [0.03, 0.05, 0.02],
            0.005,
        ),
    );
    let flat = b.add_shape(
        c,
        ColliderShape::box_shape([0.0; 3], [0.1, 0.1, 0.0], [0.05; 3], 0.0),
    );
    let hull = b.add_shape(
        c,
        ColliderShape::hull(vec![[0.0; 3], [0.1, 0.0, 0.0], [0.0, 0.1, 0.0]], 0.01),
    );
    assert_eq!(b.probe_count(sphere), 1);
    assert_eq!(b.probe_count(capsule), 18);
    assert_eq!(b.probe_count(bx), 6 * 5 * 4);
    assert_eq!(
        b.probe_count(flat),
        3 * 3,
        "a zero-thickness axis gets one layer"
    );
    assert_eq!(b.probe_count(hull), 3);
    assert_eq!(b.shape_count(), 5);
    assert_eq!(b.get_shape(bx).kind, ColliderShapeKind::Box);
    let centre = b.get_shape(bx).a;
    assert!(
        near(centre[0], 0.025, 1e-15) && near(centre[2], 0.005, 1e-15),
        "box centre {centre:?}"
    );
}

#[test]
fn prism_top_side_and_outside() {
    let solids = cube();
    let mut b = body_with(ColliderShape::sphere([0.0; 3], 0.1));
    // Inside near the top: pushed up, depth radius + distance to the top.
    place(&mut b, [0.0, 0.0, 0.97]);
    let o = b.overlap(&solids);
    assert_eq!(o.contacts.len(), 1);
    let c = &o.contacts[0];
    assert!(
        near(c.depth, 0.13, 1e-12) && c.normal == [0.0, 0.0, 1.0],
        "top: {c:?}"
    );
    assert_eq!(
        (c.solid, c.solid_name.as_str(), c.group.as_str()),
        (0, "cube", "reef")
    );
    assert_eq!(
        (c.component, c.component_name.as_str(), c.shape),
        (0, "arm", 0)
    );
    // Outside beside the +x face, overlapping by 0.04.
    place(&mut b, [0.56, 0.0, 0.5]);
    let o = b.overlap(&solids);
    assert!(
        near(o.contacts[0].depth, 0.04, 1e-12),
        "side: {:?}",
        o.contacts[0]
    );
    assert!(near(o.contacts[0].normal[0], 1.0, 1e-12));
    // Clear of it.
    place(&mut b, [0.61, 0.0, 0.5]);
    assert!(b.overlap(&solids).empty());
}

#[test]
fn margin_and_disabled_solids() {
    let mut solids = FieldSolids::new();
    solids.add_box("net", "net", 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0, 0.02);
    let mut b = body_with(ColliderShape::sphere([0.0; 3], 0.1));
    place(&mut b, [0.61, 0.0, 0.5]); // 0.01 m clear of the face, inside the margin
    let o = b.overlap(&solids);
    assert!(
        near(o.solid_depth(0), 0.01, 1e-12),
        "margin adds to the radius: {:?}",
        o.contacts
    );
    solids.set_enabled(0, false);
    assert!(
        b.overlap(&solids).empty(),
        "a disabled solid is not touched"
    );
}

#[test]
fn capsule_solid() {
    let mut solids = FieldSolids::new();
    solids.add_capsule(
        "pipe",
        "reef",
        [0.0, -1.0, 1.0],
        [0.0, 1.0, 1.0],
        0.02,
        0,
        0.0,
    );
    let mut b = body_with(ColliderShape::sphere([0.0; 3], 0.05));
    place(&mut b, [0.0, 0.3, 1.06]);
    let o = b.overlap(&solids);
    let c = &o.contacts[0];
    assert!(
        near(c.depth, 0.01, 1e-12) && near(c.normal[2], 1.0, 1e-12),
        "{c:?}"
    );
    assert!(
        near(c.point[2], 1.02, 1e-12),
        "contact point on the pipe's surface: {:?}",
        c.point
    );
}

#[test]
fn mesh_solid() {
    let mut mesh = TriangleMesh::new("floor plate", MeshSurface::default());
    mesh.add_quad(
        &[-1.0, -1.0, 0.2],
        &[1.0, -1.0, 0.2],
        &[1.0, 1.0, 0.2],
        &[-1.0, 1.0, 0.2],
    );
    mesh.build(0.08);
    let mut solids = FieldSolids::new();
    let i = solids.add_mesh("plate", "plate", Rc::new(mesh), 0, 0.0);
    let mut b = body_with(ColliderShape::sphere([0.0; 3], 0.05));
    place(&mut b, [0.1, 0.1, 0.23]);
    let o = b.overlap(&solids);
    assert!(near(o.solid_depth(i), 0.02, 1e-9), "{:?}", o.contacts);
    place(&mut b, [0.1, 0.1, 0.3]);
    assert!(b.overlap(&solids).empty());
}

#[test]
fn passes_skip_tagged_solids() {
    let mut solids = cube();
    solids.add_capsule(
        "post",
        "post",
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 2.0],
        0.02,
        1,
        0.0,
    );
    let mut shape = ColliderShape::sphere([0.0; 3], 0.05);
    shape.passes = 1;
    let mut b = body_with(shape);
    place(&mut b, [0.0, 0.0, 1.03]);
    let o = b.overlap(&solids);
    assert_eq!(
        o.contacts.len(),
        1,
        "the tagged post is passed through: {:?}",
        o.contacts
    );
    assert_eq!(o.contacts[0].group, "reef");
    b.set_shape_enabled(0, false);
    assert!(
        b.overlap(&solids).empty(),
        "a disabled shape touches nothing"
    );
}

#[test]
fn custom_solids_see_matching_roles_in_world_coordinates() {
    let mut solids = FieldSolids::new();
    solids.add_custom(
        "bore",
        "post",
        [-1.0, -1.0, 0.0],
        [1.0, 1.0, 2.0],
        2,
        |w: &WorldShape| SurfaceContact {
            depth: 0.1 - w.a[0].hypot(w.a[1]),
            normal: [1.0, 0.0, 0.0],
            point: w.b,
        },
        0,
    );
    let mut held = ColliderShape::capsule([0.0; 3], [0.0, 0.0, 0.2], 0.03);
    held.role = 2;
    held.name = "coral".to_string();
    let mut b = MechanismBody::new();
    let c = b.add_component("wrist");
    b.add_shape(c, ColliderShape::sphere([0.0; 3], 0.05)); // role 0: never tested
    let coral = b.add_shape(c, held);
    b.set_poses(&at(0.5, 0.0, 0.0), &[at(-0.45, 0.0, 1.0)]);
    let o = b.overlap(&solids);
    assert_eq!(o.contacts.len(), 1);
    let k = &o.contacts[0];
    assert_eq!((k.shape, k.shape_name.as_str()), (coral, "coral"));
    assert!(near(k.depth, 0.05, 1e-12), "{k:?}");
    assert!(
        near(k.point[2], 1.2, 1e-12),
        "the capsule's far end in world coordinates: {:?}",
        k.point
    );
}

#[test]
fn add_obstacles_maps_names_to_groups() {
    let mut obs = Obstacles::new();
    obs.add_box("station_left", 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0);
    obs.add_box("floor_marking", 3.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.01);
    let mut solids = FieldSolids::new();
    let group = |name: &str| {
        if name.starts_with("station") {
            "coral station".to_string()
        } else {
            String::new()
        }
    };
    solids.add_obstacles(&obs, &group, 4, 0.0);
    assert_eq!(solids.solids().len(), 1, "an empty group skips the prism");
    let s = &solids.solids()[0];
    assert_eq!(
        (s.name.as_str(), s.group.as_str(), s.tags),
        ("station_left", "coral station", 4)
    );
    solids.clear();
    assert!(solids.empty());
}

#[test]
fn overlap_summaries() {
    let mut solids = cube();
    solids.add_box("cube2", "reef", 2.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0, 0.0);
    solids.add_box(
        "wall",
        "alliance wall",
        1.0,
        2.0,
        0.0,
        4.0,
        0.2,
        0.0,
        2.0,
        0,
        0.0,
    );
    let mut b = MechanismBody::new();
    let c = b.add_component("arm");
    b.add_shape(c, ColliderShape::sphere([0.0, 0.0, 0.0], 0.1)); // over cube, 0.05 deep
    b.add_shape(c, ColliderShape::sphere([2.0, 0.0, 0.0], 0.1)); // over cube2, 0.08 deep
    b.add_shape(c, ColliderShape::sphere([1.0, 1.85, 0.0], 0.1)); // beside the wall, 0.05 deep
    b.set_poses(&RigidPose::default(), &[at(0.0, 0.0, 1.05)]);
    b.set_component_pose(c, &at(0.0, 0.0, 1.02));
    let o = b.overlap(&solids);
    assert_eq!(o.contacts.len(), 3, "{:?}", o.contacts);
    assert!(near(o.solid_depth(0), 0.08, 1e-12) && near(o.solid_depth(1), 0.08, 1e-12));
    assert!(near(o.group_depth("alliance wall"), 0.05, 1e-12));
    assert_eq!(o.group_depth("barge"), 0.0);
    assert_eq!(o.deepest().map(|d| d.solid), Some(0), "the first of equals");
    assert!(MechanismOverlap::default().deepest().is_none());
}

#[test]
fn blocking_rejects_only_pushing_in() {
    let solids = cube();
    let mut b = body_with(ColliderShape::sphere([0.0; 3], 0.1));
    let depth_at = |b: &mut MechanismBody, z: f64| {
        place(b, [0.0, 0.0, z]);
        b.overlap(&solids)
    };
    let free = depth_at(&mut b, 1.2);
    let touching = depth_at(&mut b, 1.099); // 0.001 deep: within the slop
    let deep = depth_at(&mut b, 1.05);
    let deeper = depth_at(&mut b, 1.03);
    let slop = 0.005;
    assert!(
        !blocking(&free, &touching, slop).blocked,
        "touching within the slop is allowed"
    );
    let bl = blocking(&free, &deep, slop);
    assert!(
        bl.blocked && bl.blocks("reef") && !bl.blocks("wall"),
        "pushing in is blocked"
    );
    assert!(near(bl.contact.depth, 0.05, 1e-12));
    assert!(
        blocking(&deep, &deeper, slop).blocked,
        "pushing deeper is blocked"
    );
    assert!(
        !blocking(&deeper, &deep, slop).blocked,
        "moving out is allowed"
    );
    assert!(
        !blocking(&deep, &deep, slop).blocked,
        "staying put is allowed"
    );
    assert!(!blocking(&deep, &free, slop).blocked);
}

#[test]
fn blocking_reports_one_contact_per_group() {
    let mut solids = cube();
    solids.add_box("cube2", "reef", 2.0, 0.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0, 0.0);
    solids.add_box(
        "wall",
        "alliance wall",
        1.0,
        0.0,
        0.0,
        0.2,
        1.0,
        0.0,
        1.0,
        0,
        0.0,
    );
    let mut b = MechanismBody::new();
    let c = b.add_component("arm");
    b.add_shape(c, ColliderShape::sphere([0.0, 0.0, 0.0], 0.1));
    b.add_shape(c, ColliderShape::sphere([2.0, 0.0, -0.03], 0.1));
    b.add_shape(c, ColliderShape::sphere([1.0, 0.0, 0.01], 0.1));
    b.set_poses(&RigidPose::default(), &[at(0.0, 0.0, 1.05)]);
    let after = b.overlap(&solids);
    let bl = blocking(&MechanismOverlap::default(), &after, 0.005);
    assert!(bl.blocked);
    assert_eq!(
        bl.contacts.len(),
        2,
        "reef once, the wall once: {:?}",
        bl.contacts
    );
    assert_eq!(
        bl.contacts[0].solid_name, "cube2",
        "the reef's deepest solid"
    );
    assert_eq!(bl.contact.solid_name, "cube2", "the deepest overall");
}

#[test]
fn poses_compose_robot_and_component() {
    let mut b = MechanismBody::new();
    b.add_component("base");
    let arm = b.add_component("arm");
    let robot = Pose3 {
        x: 1.0,
        y: 2.0,
        z: 0.0,
        roll: 0.0,
        pitch: 0.0,
        yaw: std::f64::consts::FRAC_PI_2,
    };
    let arm_pose = RigidPose {
        position: [0.5, 0.0, 0.3],
        orientation: vec::from_euler(0.0, 0.0, 0.0),
    };
    b.set_poses_pose3(&robot, &[RigidPose::default(), arm_pose]);
    let w = b.to_world(arm, &[0.1, 0.0, 0.0]);
    assert!(
        near(w[0], 1.0, 1e-12) && near(w[1], 2.6, 1e-12) && near(w[2], 0.3, 1e-12),
        "{w:?}"
    );
    // Fewer poses than components: the rest stay where they were.
    b.set_poses(&RigidPose::default(), &[]);
    let w = b.to_world(arm, &[0.0; 3]);
    assert!(near(w[0], 0.5, 1e-12) && near(w[2], 0.3, 1e-12), "{w:?}");
    assert_eq!(b.component_count(), 2);
    assert_eq!(b.component_name(arm), "arm");
}

#[test]
fn set_shape_rebuilds_probes() {
    let mut b = body_with(ColliderShape::sphere([0.0; 3], 0.05));
    let solids = cube();
    place(&mut b, [0.0, 0.0, 1.3]);
    assert!(b.overlap(&solids).empty());
    // The held piece slides down its path: the new shape reaches the cube.
    b.set_shape(0, ColliderShape::capsule([0.0; 3], [0.0, 0.0, -0.4], 0.05));
    assert!(b.probe_count(0) > 2);
    assert!(near(b.overlap(&solids).solid_depth(0), 0.15, 1e-9));
}

#[test]
#[should_panic(expected = "MechanismBody::AddShape: no such component")]
fn add_shape_needs_a_component() {
    MechanismBody::new().add_shape(0, ColliderShape::sphere([0.0; 3], 0.1));
}
