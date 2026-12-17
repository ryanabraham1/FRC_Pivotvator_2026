//! mayhem::sim generic field geometry: Terrain (what robots and pieces drive and roll over) and
//! Obstacles (what they bump into). Port of `mayhem/sim/field.hpp`.
//!
//! Field frame: x, y on the carpet, z up, metres; yaw counter-clockwise from +x. A season builds
//! its field from these primitives (see docs/SIMULATION.md).
//!
//! Terrain is a composition of features over the z = 0 carpet:
//!   add_box      flat-topped block (an x-y rectangle at any yaw, from z = 0 up to `height`)
//!   add_ramp     a straight incline across a rectangle
//!   add_profile  any cross-section: a polyline of (distance along yaw, height) extruded over a
//!                width, e.g. a bump with ramps on both sides (add_bump is a shortcut)
//! height()/normal() answer the height field (the highest feature wins). sphere_contact() is the
//! exact distance from a sphere (wheel or ball) to the surface, so a wheel rolling over a crest
//! sees a smoothly rotating normal instead of a kink. Use boxes only for things that are driven
//! onto (platforms, low steps); anything taller than about a wheel radius that should stop a
//! robot belongs in Obstacles too, since a terrain step only ever pushes up.
//!
//! Obstacles are vertical prisms with a z range: the field perimeter (a rectangle with optional
//! chamfered corners and a wall height), and named convex polygons. A robot collides with a
//! prism only if their height ranges overlap, so a short robot drives under an overhead
//! structure whose z_min is above it. Contact geometry: separating-axis test between the robot's
//! bumper rectangle and each polygon (penetration depth, push-out normal, and the centroid of the
//! overlap as the contact point), and closest-point tests for spheres.

use crate::cpp;

pub type Vec2 = [f64; 2];
pub type Vec3 = [f64; 3];

/// One obstacle contact during a Step: total normal impulse (N*s) and the last contact point.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ContactEvent {
    /// The obstacle's (or a robot's) name. (A `string_view` into the Obstacles in C++.)
    pub name: String,
    pub impulse: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    /// The robot part that touched: empty for the bumpers, else an appendage's name.
    pub part: String,
}

/// Result of a sphere-vs-surface query: penetration depth (> 0 overlapping) and push-out normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceContact {
    pub depth: f64,
    pub normal: Vec3,
    /// Closest surface point.
    pub point: Vec3,
}

impl Default for SurfaceContact {
    fn default() -> Self {
        Self {
            depth: f64::NEG_INFINITY,
            normal: [0.0, 0.0, 1.0],
            point: [0.0, 0.0, 0.0],
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Kind {
    #[default]
    Box,
    Profile,
}

#[derive(Clone, Debug)]
struct Feature {
    kind: Kind,
    cx: f64,
    cy: f64,
    c: f64,
    s: f64,
    half_x: f64,
    half_y: f64,
    top: f64,
    points: Vec<Vec2>,
}

impl Default for Feature {
    fn default() -> Self {
        Self {
            kind: Kind::Box,
            cx: 0.0,
            cy: 0.0,
            c: 1.0,
            s: 0.0,
            half_x: 0.0,
            half_y: 0.0,
            top: 0.0,
            points: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Terrain {
    features: Vec<Feature>,
}

impl Terrain {
    pub fn new() -> Self {
        Self::default()
    }

    /// Flat block from z = 0 to height, lx by ly, centred at (cx, cy), rotated by yaw.
    pub fn add_box(&mut self, cx: f64, cy: f64, yaw: f64, lx: f64, ly: f64, height: f64) -> i32 {
        let mut f = Self::make(cx, cy, yaw, ly);
        f.kind = Kind::Box;
        f.half_x = lx / 2.0;
        f.top = height;
        self.push(f)
    }
    /// Straight incline over length (along yaw) by width, from h_start at the -yaw end to h_end.
    #[allow(clippy::too_many_arguments)]
    pub fn add_ramp(
        &mut self,
        cx: f64,
        cy: f64,
        yaw: f64,
        length: f64,
        width: f64,
        h_start: f64,
        h_end: f64,
    ) -> i32 {
        self.add_profile(
            cx,
            cy,
            yaw,
            width,
            vec![[-length / 2.0, h_start], [length / 2.0, h_end]],
        )
    }
    /// Arbitrary cross-section: points are (u, h) with u the distance from (cx, cy) along yaw,
    /// strictly increasing; extruded over `width` across yaw. Outside [u0, uN] the feature is
    /// absent (height 0), so start and end at h = 0 for a bump, or add a box for a raised floor.
    pub fn add_profile(
        &mut self,
        cx: f64,
        cy: f64,
        yaw: f64,
        width: f64,
        points: Vec<Vec2>,
    ) -> i32 {
        let mut f = Self::make(cx, cy, yaw, width);
        f.kind = Kind::Profile;
        f.points = points;
        f.half_x = cpp::max(f.points[0][0].abs(), f.points[f.points.len() - 1][0].abs());
        for p in &f.points {
            f.top = cpp::max(f.top, p[1]);
        }
        self.push(f)
    }
    /// Symmetric bump: ramps up over (depth - top_depth)/2, flat top of top_depth, ramps down.
    #[allow(clippy::too_many_arguments)]
    pub fn add_bump(
        &mut self,
        cx: f64,
        cy: f64,
        yaw: f64,
        depth: f64,
        width: f64,
        height: f64,
        top_depth: f64,
    ) -> i32 {
        self.add_profile(
            cx,
            cy,
            yaw,
            width,
            vec![
                [-depth / 2.0, 0.0],
                [-top_depth / 2.0, height],
                [top_depth / 2.0, height],
                [depth / 2.0, 0.0],
            ],
        )
    }
    pub fn clear(&mut self) {
        self.features.clear();
    }
    pub fn empty(&self) -> bool {
        self.features.is_empty()
    }

    /// Surface height at (x, y) (0 on the carpet).
    pub fn height(&self, x: f64, y: f64) -> f64 {
        let mut best = 0.0;
        for f in &self.features {
            if !Self::in_bounds(f, x, y, 0.0) {
                continue;
            }
            let mut slope = 0.0;
            best = cpp::max(best, Self::feature_height(f, x, y, &mut slope));
        }
        best
    }
    /// Unit surface normal at (x, y) of the highest feature there.
    pub fn normal(&self, x: f64, y: f64) -> Vec3 {
        let mut best = 0.0;
        let mut n = [0.0, 0.0, 1.0];
        for f in &self.features {
            if !Self::in_bounds(f, x, y, 0.0) {
                continue;
            }
            let mut slope = 0.0;
            let h = Self::feature_height(f, x, y, &mut slope);
            if h > best {
                best = h;
                let len = (1.0 + slope * slope).sqrt();
                n = [-slope * f.c / len, -slope * f.s / len, 1.0 / len];
            }
        }
        n
    }
    /// Sphere of radius r centred at (x, y, z) against the terrain: the deepest contact.
    pub fn sphere_contact(&self, x: f64, y: f64, z: f64, r: f64) -> SurfaceContact {
        let mut best = SurfaceContact {
            depth: r - z,
            normal: [0.0, 0.0, 1.0],
            point: [x, y, 0.0],
        };
        for f in &self.features {
            if !Self::in_bounds(f, x, y, r) || z - r > f.top {
                continue;
            }
            let c = if f.kind == Kind::Box {
                Self::box_contact(f, x, y, z, r)
            } else {
                Self::profile_contact(f, x, y, z, r)
            };
            if c.depth > best.depth {
                best = c;
            }
        }
        best
    }

    fn make(cx: f64, cy: f64, yaw: f64, width: f64) -> Feature {
        Feature {
            cx,
            cy,
            c: yaw.cos(),
            s: yaw.sin(),
            half_y: width / 2.0,
            ..Feature::default()
        }
    }
    fn push(&mut self, f: Feature) -> i32 {
        self.features.push(f);
        self.features.len() as i32 - 1
    }
    fn local(f: &Feature, x: f64, y: f64) -> (f64, f64) {
        let dx = x - f.cx;
        let dy = y - f.cy;
        (f.c * dx + f.s * dy, -f.s * dx + f.c * dy)
    }
    fn in_bounds(f: &Feature, x: f64, y: f64, margin: f64) -> bool {
        let (u, v) = Self::local(f, x, y);
        if v.abs() > f.half_y + margin {
            return false;
        }
        if f.kind == Kind::Box {
            return u.abs() <= f.half_x + margin;
        }
        u >= f.points[0][0] - margin && u <= f.points[f.points.len() - 1][0] + margin
    }
    fn feature_height(f: &Feature, x: f64, y: f64, slope: &mut f64) -> f64 {
        let (u, v) = Self::local(f, x, y);
        *slope = 0.0;
        if v.abs() > f.half_y {
            return 0.0;
        }
        if f.kind == Kind::Box {
            return if u.abs() <= f.half_x { f.top } else { 0.0 };
        }
        let p = &f.points;
        if u < p[0][0] || u > p[p.len() - 1][0] {
            return 0.0;
        }
        for i in 1..p.len() {
            if u <= p[i][0] {
                let du = p[i][0] - p[i - 1][0];
                *slope = if du > 0.0 {
                    (p[i][1] - p[i - 1][1]) / du
                } else {
                    0.0
                };
                return p[i - 1][1] + *slope * (u - p[i - 1][0]);
            }
        }
        p[p.len() - 1][1]
    }
    fn box_contact(f: &Feature, x: f64, y: f64, z: f64, r: f64) -> SurfaceContact {
        let (u, v) = Self::local(f, x, y);
        let cu = cpp::clamp(u, -f.half_x, f.half_x);
        let cv = cpp::clamp(v, -f.half_y, f.half_y);
        let cz = cpp::clamp(z, 0.0, f.top);
        let mut du = u - cu;
        let mut dv = v - cv;
        let mut dz = z - cz;
        let dist = (du * du + dv * dv + dz * dz).sqrt();
        let mut c = SurfaceContact::default();
        if dist > 1e-12 {
            c.depth = r - dist;
            du /= dist;
            dv /= dist;
            dz /= dist;
        } else {
            // centre inside: leave through the nearest face (top preferred on ties)
            let faces = [
                f.top - z,
                f.half_x - u,
                f.half_x + u,
                f.half_y - v,
                f.half_y + v,
            ];
            let mut k = 0;
            for i in 1..5 {
                if faces[i] < faces[k] {
                    k = i;
                }
            }
            c.depth = r + faces[k];
            du = if k == 1 {
                1.0
            } else if k == 2 {
                -1.0
            } else {
                0.0
            };
            dv = if k == 3 {
                1.0
            } else if k == 4 {
                -1.0
            } else {
                0.0
            };
            dz = if k == 0 { 1.0 } else { 0.0 };
        }
        c.normal = [f.c * du - f.s * dv, f.s * du + f.c * dv, dz];
        c.point = [f.cx + f.c * cu - f.s * cv, f.cy + f.s * cu + f.c * cv, cz];
        c
    }
    fn profile_contact(f: &Feature, x: f64, y: f64, z: f64, r: f64) -> SurfaceContact {
        let (u, v) = Self::local(f, x, y);
        let p = &f.points;
        let mut best_d2 = f64::INFINITY;
        let mut bu = 0.0;
        let mut bz = 0.0;
        for i in 1..p.len() {
            let ax = p[i - 1][0];
            let az = p[i - 1][1];
            let ex = p[i][0] - ax;
            let ez = p[i][1] - az;
            let len2 = ex * ex + ez * ez;
            let t = if len2 > 0.0 {
                cpp::clamp(((u - ax) * ex + (z - az) * ez) / len2, 0.0, 1.0)
            } else {
                0.0
            };
            let qu = ax + t * ex;
            let qz = az + t * ez;
            let d2 = (u - qu) * (u - qu) + (z - qz) * (z - qz);
            if d2 < best_d2 {
                best_d2 = d2;
                bu = qu;
                bz = qz;
            }
        }
        let cv = cpp::clamp(v, -f.half_y, f.half_y);
        let mut du = u - bu;
        let mut dv = v - cv;
        let mut dz = z - bz;
        let dist = (du * du + dv * dv + dz * dz).sqrt();
        let mut slope = 0.0;
        let surface = Self::feature_height(f, x, y, &mut slope);
        let below = v.abs() <= f.half_y && z < surface;
        let mut c = SurfaceContact::default();
        if dist < 1e-12 {
            let len = (1.0 + slope * slope).sqrt();
            du = -slope / len;
            dv = 0.0;
            dz = 1.0 / len;
            c.depth = r;
        } else {
            du /= dist;
            dv /= dist;
            dz /= dist;
            if below {
                du = -du;
                dv = -dv;
                dz = -dz;
            }
            c.depth = if below { r + dist } else { r - dist };
        }
        c.normal = [f.c * du - f.s * dv, f.s * du + f.c * dv, dz];
        c.point = [f.cx + f.c * bu - f.s * cv, f.cy + f.s * bu + f.c * cv, bz];
        c
    }
}

/// A rotated rectangle in the x-y plane (a robot's bumpers or frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientedBox {
    pub cx: f64,
    pub cy: f64,
    pub yaw: f64,
    pub half_x: f64,
    pub half_y: f64,
}

impl Default for OrientedBox {
    fn default() -> Self {
        Self {
            cx: 0.0,
            cy: 0.0,
            yaw: 0.0,
            half_x: 0.4,
            half_y: 0.4,
        }
    }
}

impl OrientedBox {
    /// The four corners, counter-clockwise.
    pub fn corners(&self) -> [Vec2; 4] {
        let c = self.yaw.cos();
        let s = self.yaw.sin();
        let mut out = [[0.0; 2]; 4];
        let sx = [1.0, -1.0, -1.0, 1.0];
        let sy = [1.0, 1.0, -1.0, -1.0];
        for i in 0..4 {
            out[i] = [
                self.cx + c * sx[i] * self.half_x - s * sy[i] * self.half_y,
                self.cy + s * sx[i] * self.half_x + c * sy[i] * self.half_y,
            ];
        }
        out // counter-clockwise
    }
}

/// Penetration of a body into an obstacle: depth (m), unit normal pushing the body out, point.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Penetration {
    pub hit: bool,
    pub depth: f64,
    pub normal: Vec2,
    pub point: Vec2,
}

pub mod geometry {
    use super::{Penetration, Vec2};
    use crate::cpp;

    #[inline]
    pub fn cross(a: Vec2, b: Vec2) -> f64 {
        a[0] * b[1] - a[1] * b[0]
    }
    #[inline]
    pub fn dot(a: Vec2, b: Vec2) -> f64 {
        a[0] * b[0] + a[1] * b[1]
    }

    /// Make a convex polygon counter-clockwise.
    pub fn make_ccw(poly: &mut [Vec2]) {
        let mut area = 0.0;
        for i in 0..poly.len() {
            area += cross(poly[i], poly[(i + 1) % poly.len()]);
        }
        if area < 0.0 {
            poly.reverse();
        }
    }

    /// Clip a convex polygon by another convex (CCW) polygon (Sutherland-Hodgman).
    pub fn clip(mut subject: Vec<Vec2>, clip: &[Vec2]) -> Vec<Vec2> {
        let mut i = 0;
        while i < clip.len() && !subject.is_empty() {
            let a = clip[i];
            let b = clip[(i + 1) % clip.len()];
            let e = [b[0] - a[0], b[1] - a[1]];
            let mut out = Vec::new();
            for j in 0..subject.len() {
                let p = subject[j];
                let q = subject[(j + 1) % subject.len()];
                let sp = cross(e, [p[0] - a[0], p[1] - a[1]]);
                let sq = cross(e, [q[0] - a[0], q[1] - a[1]]);
                if sp >= 0.0 {
                    out.push(p);
                }
                if (sp >= 0.0) != (sq >= 0.0) {
                    let t = sp / (sp - sq);
                    out.push([p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]);
                }
            }
            subject = out;
            i += 1;
        }
        subject
    }

    pub fn centroid(poly: &[Vec2]) -> Vec2 {
        let mut a = 0.0;
        let mut x = 0.0;
        let mut y = 0.0;
        for i in 0..poly.len() {
            let p = poly[i];
            let q = poly[(i + 1) % poly.len()];
            let c = cross(p, q);
            a += c;
            x += (p[0] + q[0]) * c;
            y += (p[1] + q[1]) * c;
        }
        if a.abs() < 1e-14 {
            let mut m = [0.0, 0.0];
            for p in poly {
                m[0] += p[0];
                m[1] += p[1];
            }
            let n = if poly.is_empty() {
                1.0
            } else {
                poly.len() as f64
            };
            return [m[0] / n, m[1] / n];
        }
        [x / (3.0 * a), y / (3.0 * a)]
    }

    fn overlap_on(body: &[Vec2], obstacle: &[Vec2], n: Vec2) -> (f64, f64) {
        let mut bmin = 1e300;
        let mut bmax = -1e300;
        let mut omin = 1e300;
        let mut omax = -1e300;
        for p in body {
            let d = dot(*p, n);
            bmin = cpp::min(bmin, d);
            bmax = cpp::max(bmax, d);
        }
        for p in obstacle {
            let d = dot(*p, n);
            omin = cpp::min(omin, d);
            omax = cpp::max(omax, d);
        }
        (omax - bmin, bmax - omin) // push body along +n, along -n
    }

    /// Separating-axis penetration of convex polygon `body` into convex polygon `obstacle` (both
    /// CCW). The normal points from the obstacle toward the body. `hint` (a previous contact
    /// normal, or {0,0}) is kept while it is within 2 cm of the minimum, so thin obstacles are not
    /// pushed through.
    pub fn polygons(body: &[Vec2], obstacle: &[Vec2], hint: Vec2) -> Penetration {
        let mut best = Penetration {
            depth: f64::INFINITY,
            ..Penetration::default()
        };
        let mut cb = [0.0, 0.0];
        let mut co = [0.0, 0.0];
        for p in body {
            cb[0] += p[0];
            cb[1] += p[1];
        }
        for p in obstacle {
            co[0] += p[0];
            co[1] += p[1];
        }
        cb = [cb[0] / body.len() as f64, cb[1] / body.len() as f64];
        co = [co[0] / obstacle.len() as f64, co[1] / obstacle.len() as f64];
        let mut test = |n: Vec2| -> bool {
            let (plus, minus) = overlap_on(body, obstacle, n);
            if plus <= 0.0 || minus <= 0.0 {
                return false;
            }
            // Prefer the side the body's centre is on.
            let toward_plus = dot([cb[0] - co[0], cb[1] - co[1]], n) >= 0.0;
            let depth = if toward_plus { plus } else { minus };
            if depth < best.depth {
                best.depth = depth;
                best.normal = if toward_plus { n } else { [-n[0], -n[1]] };
            }
            true
        };
        for poly in [body, obstacle] {
            for i in 0..poly.len() {
                let a = poly[i];
                let b = poly[(i + 1) % poly.len()];
                let n = [b[1] - a[1], a[0] - b[0]];
                let len = n[0].hypot(n[1]);
                if len < 1e-12 {
                    continue;
                }
                if !test([n[0] / len, n[1] / len]) {
                    return Penetration::default();
                }
            }
        }
        if hint[0] != 0.0 || hint[1] != 0.0 {
            let (plus, _minus) = overlap_on(body, obstacle, hint);
            if plus > 0.0 && plus < best.depth + 0.02 {
                best.depth = plus;
                best.normal = hint;
            }
        }
        best.hit = true;
        let overlap = clip(body.to_vec(), obstacle);
        best.point = if overlap.is_empty() {
            [(cb[0] + co[0]) / 2.0, (cb[1] + co[1]) / 2.0]
        } else {
            centroid(&overlap)
        };
        best
    }

    /// Closest point on a convex CCW polygon's boundary; `inside` reports whether p is inside.
    pub fn closest_on_boundary(
        poly: &[Vec2],
        p: Vec2,
        inside: &mut bool,
        edge_normal: &mut Vec2,
    ) -> Vec2 {
        *inside = true;
        let mut best = 1e300;
        let mut out = p;
        for i in 0..poly.len() {
            let a = poly[i];
            let b = poly[(i + 1) % poly.len()];
            let e = [b[0] - a[0], b[1] - a[1]];
            let len2 = dot(e, e);
            if cross(e, [p[0] - a[0], p[1] - a[1]]) < 0.0 {
                *inside = false;
            }
            let t = if len2 > 0.0 {
                cpp::clamp(dot([p[0] - a[0], p[1] - a[1]], e) / len2, 0.0, 1.0)
            } else {
                0.0
            };
            let q = [a[0] + t * e[0], a[1] + t * e[1]];
            let d2 = (p[0] - q[0]) * (p[0] - q[0]) + (p[1] - q[1]) * (p[1] - q[1]);
            if d2 < best {
                best = d2;
                out = q;
                let len = len2.sqrt();
                *edge_normal = if len > 0.0 {
                    [e[1] / len, -e[0] / len]
                } else {
                    [0.0, 0.0]
                };
            }
        }
        out
    }
}

/// A vertical prism: a convex CCW polygon occupying z_min..z_max.
#[derive(Clone, Debug, PartialEq)]
pub struct Prism {
    pub name: String,
    /// convex, CCW
    pub vertices: Vec<Vec2>,
    pub z_min: f64,
    pub z_max: f64,
    /// bounding box
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

/// A perimeter wall: the half-plane `dot(p - point, inward) >= 0` is inside.
#[derive(Clone, Debug, PartialEq)]
pub struct Wall {
    pub name: String,
    pub point: Vec2,
    pub inward: Vec2,
    pub height: f64,
}

impl Default for Wall {
    fn default() -> Self {
        Self {
            name: String::new(),
            point: [0.0, 0.0],
            inward: [0.0, 0.0],
            height: 0.5,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Obstacles {
    prisms: Vec<Prism>,
    walls: Vec<Wall>,
    disabled: Vec<bool>,
}

// kPiObs in C++ (3.14159265358979323846): the same double as std::f64::consts::PI.
const PI_OBS: f64 = std::f64::consts::PI;

impl Obstacles {
    pub fn new() -> Self {
        Self::default()
    }

    /// Field perimeter: the inside of [x_min, x_max] x [y_min, y_max] with 45-degree chamfers of
    /// leg `chamfer` at each corner (0 = square corners). Walls are wall_height tall (balls above
    /// them fly out; robots always hit them). (C++ defaults: chamfer 0, wall_height 0.5, name
    /// "perimeter".)
    #[allow(clippy::too_many_arguments)]
    pub fn set_perimeter(
        &mut self,
        x_min: f64,
        y_min: f64,
        x_max: f64,
        y_max: f64,
        chamfer: f64,
        wall_height: f64,
        name: &str,
    ) {
        self.walls.clear();
        let mut add = |n: String, p: Vec2, inward: Vec2| {
            let len = inward[0].hypot(inward[1]);
            self.walls.push(Wall {
                name: n,
                point: p,
                inward: [inward[0] / len, inward[1] / len],
                height: wall_height,
            });
        };
        add(format!("{name}/xmin"), [x_min, 0.0], [1.0, 0.0]);
        add(format!("{name}/xmax"), [x_max, 0.0], [-1.0, 0.0]);
        add(format!("{name}/ymin"), [0.0, y_min], [0.0, 1.0]);
        add(format!("{name}/ymax"), [0.0, y_max], [0.0, -1.0]);
        if chamfer > 0.0 {
            add(
                format!("{name}/corner_xmin_ymin"),
                [x_min + chamfer, y_min],
                [1.0, 1.0],
            );
            add(
                format!("{name}/corner_xmax_ymin"),
                [x_max - chamfer, y_min],
                [-1.0, 1.0],
            );
            add(
                format!("{name}/corner_xmin_ymax"),
                [x_min + chamfer, y_max],
                [1.0, -1.0],
            );
            add(
                format!("{name}/corner_xmax_ymax"),
                [x_max - chamfer, y_max],
                [-1.0, -1.0],
            );
        }
    }
    /// Convex polygon (any winding) occupying z_min..z_max. Returns its index. (C++ defaults:
    /// z_min 0, z_max infinity.)
    pub fn add_polygon(
        &mut self,
        name: &str,
        mut vertices: Vec<Vec2>,
        z_min: f64,
        z_max: f64,
    ) -> i32 {
        geometry::make_ccw(&mut vertices);
        let mut p = Prism {
            name: name.to_string(),
            vertices,
            z_min,
            z_max,
            min_x: 0.0,
            min_y: 0.0,
            max_x: 0.0,
            max_y: 0.0,
        };
        p.min_x = 1e300;
        p.min_y = 1e300;
        p.max_x = -1e300;
        p.max_y = -1e300;
        for v in &p.vertices {
            p.min_x = cpp::min(p.min_x, v[0]);
            p.max_x = cpp::max(p.max_x, v[0]);
            p.min_y = cpp::min(p.min_y, v[1]);
            p.max_y = cpp::max(p.max_y, v[1]);
        }
        self.prisms.push(p);
        self.prisms.len() as i32 - 1
    }
    #[allow(clippy::too_many_arguments)]
    pub fn add_box(
        &mut self,
        name: &str,
        cx: f64,
        cy: f64,
        yaw: f64,
        lx: f64,
        ly: f64,
        z_min: f64,
        z_max: f64,
    ) -> i32 {
        let corners = OrientedBox {
            cx,
            cy,
            yaw,
            half_x: lx / 2.0,
            half_y: ly / 2.0,
        }
        .corners();
        self.add_polygon(name, corners.to_vec(), z_min, z_max)
    }
    /// Vertical cylinder approximated by a regular polygon. (C++ default: 16 sides.)
    #[allow(clippy::too_many_arguments)]
    pub fn add_cylinder(
        &mut self,
        name: &str,
        cx: f64,
        cy: f64,
        radius: f64,
        z_min: f64,
        z_max: f64,
        sides: i32,
    ) -> i32 {
        let mut v = Vec::new();
        // Circumscribed so the flat faces sit at `radius`.
        let rr = radius / (PI_OBS / sides as f64).cos();
        for i in 0..sides {
            let a = 2.0 * PI_OBS * i as f64 / sides as f64;
            v.push([cx + rr * a.cos(), cy + rr * a.sin()]);
        }
        self.add_polygon(name, v, z_min, z_max)
    }
    pub fn clear(&mut self) {
        self.prisms.clear();
        self.walls.clear();
    }
    pub fn prisms(&self) -> &[Prism] {
        &self.prisms
    }
    pub fn walls(&self) -> &[Wall] {
        &self.walls
    }
    /// Enable or disable a prism (e.g. a gate that opens); disabled prisms are ignored.
    pub fn set_enabled(&mut self, index: i32, enabled: bool) {
        if index >= 0 && (index as usize) < self.prisms.len() {
            if self.disabled.len() < self.prisms.len() {
                self.disabled.resize(self.prisms.len(), false);
            }
            self.disabled[index as usize] = !enabled;
        }
    }
    pub fn enabled(&self, index: usize) -> bool {
        index >= self.disabled.len() || !self.disabled[index]
    }

    /// Penetration of a convex body polygon (CCW) spanning [z_lo, z_hi] into prism i.
    pub fn body_vs_prism(
        &self,
        body: &[Vec2],
        z_lo: f64,
        z_hi: f64,
        i: usize,
        hint: Vec2,
    ) -> Penetration {
        let p = &self.prisms[i];
        if !self.enabled(i) || p.z_min >= z_hi || p.z_max <= z_lo {
            return Penetration::default();
        }
        let mut bx0 = 1e300;
        let mut by0 = 1e300;
        let mut bx1 = -1e300;
        let mut by1 = -1e300;
        for v in body {
            bx0 = cpp::min(bx0, v[0]);
            bx1 = cpp::max(bx1, v[0]);
            by0 = cpp::min(by0, v[1]);
            by1 = cpp::max(by1, v[1]);
        }
        if bx1 < p.min_x || bx0 > p.max_x || by1 < p.min_y || by0 > p.max_y {
            return Penetration::default();
        }
        geometry::polygons(body, &p.vertices, hint)
    }
    /// Penetration of a body polygon through perimeter wall w (deepest corner).
    pub fn body_vs_wall(&self, body: &[Vec2], w: usize) -> Penetration {
        let wall = &self.walls[w];
        let mut out = Penetration::default();
        let mut sum = 0.0;
        let mut px = 0.0;
        let mut py = 0.0;
        for v in body {
            let d = -geometry::dot([v[0] - wall.point[0], v[1] - wall.point[1]], wall.inward);
            if d > 0.0 {
                out.hit = true;
                out.depth = cpp::max(out.depth, d);
                sum += d;
                px += d * v[0];
                py += d * v[1];
            }
        }
        if out.hit {
            out.normal = wall.inward;
            out.point = [px / sum, py / sum];
        }
        out
    }
    /// Sphere (centre x, y, z, radius r) vs prism i: depth > 0 overlapping, 3D push-out normal.
    pub fn sphere_vs_prism(&self, x: f64, y: f64, z: f64, r: f64, i: usize) -> SurfaceContact {
        let p = &self.prisms[i];
        let mut c = SurfaceContact::default();
        if !self.enabled(i)
            || x + r < p.min_x
            || x - r > p.max_x
            || y + r < p.min_y
            || y - r > p.max_y
            || z + r < p.z_min
            || z - r > p.z_max
        {
            return c;
        }
        let mut inside = false;
        let mut edge_normal = [0.0, 0.0];
        let q = geometry::closest_on_boundary(&p.vertices, [x, y], &mut inside, &mut edge_normal);
        if inside && z >= p.z_min && z <= p.z_max {
            // Centre inside: leave through the nearest side, top or bottom.
            let side = (x - q[0]).hypot(y - q[1]);
            let top = p.z_max - z;
            let bottom = z - p.z_min;
            if top <= side && top <= bottom {
                c.depth = r + top;
                c.normal = [0.0, 0.0, 1.0];
                c.point = [x, y, p.z_max];
            } else if bottom <= side {
                c.depth = r + bottom;
                c.normal = [0.0, 0.0, -1.0];
                c.point = [x, y, p.z_min];
            } else {
                c.depth = r + side;
                c.normal = [edge_normal[0], edge_normal[1], 0.0];
                c.point = [q[0], q[1], z];
            }
            return c;
        }
        let h = if inside { [x, y] } else { q };
        let cz = cpp::clamp(z, p.z_min, p.z_max);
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
    /// Sphere vs perimeter wall w (only below the wall top).
    pub fn sphere_vs_wall(&self, x: f64, y: f64, z: f64, r: f64, w: usize) -> SurfaceContact {
        let wall = &self.walls[w];
        let mut c = SurfaceContact::default();
        if z - r > wall.height {
            return c;
        }
        let d = geometry::dot([x - wall.point[0], y - wall.point[1]], wall.inward);
        c.depth = r - d;
        c.normal = [wall.inward[0], wall.inward[1], 0.0];
        c.point = [x - d * wall.inward[0], y - d * wall.inward[1], z];
        c
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn terrain_box_ramp_and_bump_heights() {
        let mut t = Terrain::new();
        t.add_box(1.0, 1.0, 0.0, 1.0, 1.0, 0.2);
        t.add_ramp(4.0, 0.0, 0.0, 2.0, 1.0, 0.0, 0.5);
        t.add_bump(8.0, 0.0, 0.0, 2.0, 1.0, 0.3, 0.0);
        assert_eq!(t.height(1.2, 1.2), 0.2);
        assert_eq!(t.height(2.0, 2.0), 0.0);
        assert!((t.height(4.0, 0.0) - 0.25).abs() < 1e-12);
        assert!((t.height(8.0, 0.0) - 0.3).abs() < 1e-12);
        assert!((t.height(7.5, 0.0) - 0.15).abs() < 1e-12);
        let n = t.normal(4.0, 0.0);
        assert!(n[0] < 0.0 && n[2] > 0.0);
        assert!((n[0] * n[0] + n[2] * n[2] - 1.0).abs() < 1e-12);
        // A sphere resting on the box top.
        let c = t.sphere_contact(1.0, 1.0, 0.25, 0.1);
        assert!((c.depth - 0.05).abs() < 1e-12);
        assert_eq!(c.normal, [0.0, 0.0, 1.0]);
        // On the carpet.
        let c = t.sphere_contact(3.0, 3.0, 0.08, 0.1);
        assert!((c.depth - 0.02).abs() < 1e-12);
    }

    #[test]
    fn polygon_penetration_pushes_out_the_short_way() {
        let body = OrientedBox {
            cx: 0.0,
            cy: 0.0,
            yaw: 0.0,
            half_x: 0.5,
            half_y: 0.5,
        }
        .corners();
        let obstacle = OrientedBox {
            cx: 0.9,
            cy: 0.0,
            yaw: 0.0,
            half_x: 0.5,
            half_y: 0.5,
        }
        .corners();
        let pen = geometry::polygons(&body, &obstacle, [0.0, 0.0]);
        assert!(pen.hit);
        assert!((pen.depth - 0.1).abs() < 1e-12);
        assert_eq!(pen.normal, [-1.0, 0.0]);
        assert!((pen.point[0] - 0.45).abs() < 1e-12 && pen.point[1].abs() < 1e-12);
        let far = OrientedBox {
            cx: 2.0,
            ..OrientedBox::default()
        }
        .corners();
        assert!(!geometry::polygons(&body, &far, [0.0, 0.0]).hit);
    }

    #[test]
    fn obstacles_walls_prisms_and_spheres() {
        let mut o = Obstacles::new();
        o.set_perimeter(0.0, 0.0, 10.0, 5.0, 0.5, 0.5, "perimeter");
        assert_eq!(o.walls().len(), 8);
        assert_eq!(o.walls()[4].name, "perimeter/corner_xmin_ymin");
        let i = o.add_box("post", 5.0, 2.5, 0.0, 1.0, 1.0, 0.0, f64::INFINITY) as usize;
        let body = OrientedBox {
            cx: 5.0,
            cy: 1.6,
            yaw: 0.0,
            half_x: 0.5,
            half_y: 0.5,
        }
        .corners();
        let pen = o.body_vs_prism(&body, 0.0, 1.0, i, [0.0, 0.0]);
        assert!(pen.hit && (pen.depth - 0.1).abs() < 1e-9 && pen.normal == [0.0, -1.0]);
        // Overhead: no contact below z_min.
        let j = o.add_box("arm", 2.0, 2.0, 0.0, 1.0, 1.0, 1.0, 2.0) as usize;
        let low = OrientedBox {
            cx: 2.0,
            cy: 2.0,
            ..OrientedBox::default()
        }
        .corners();
        assert!(!o.body_vs_prism(&low, 0.0, 0.9, j, [0.0, 0.0]).hit);
        o.set_enabled(i as i32, false);
        assert!(!o.body_vs_prism(&body, 0.0, 1.0, i, [0.0, 0.0]).hit);
        o.set_enabled(i as i32, true);
        let s = o.sphere_vs_prism(5.0, 1.95, 0.2, 0.1, i);
        assert!((s.depth - 0.05).abs() < 1e-12 && s.normal == [0.0, -1.0, 0.0]);
        let w = o.sphere_vs_wall(0.05, 2.0, 0.1, 0.1, 0);
        assert!((w.depth - 0.05).abs() < 1e-12 && w.normal == [1.0, 0.0, 0.0]);
        // Over the wall top: no contact.
        assert!(o.sphere_vs_wall(0.05, 2.0, 0.7, 0.1, 0).depth < 0.0);
        // Through a wall: the deepest corner.
        let out = OrientedBox {
            cx: 0.3,
            cy: 2.0,
            ..OrientedBox::default()
        }
        .corners();
        let pw = o.body_vs_wall(&out, 0);
        assert!(pw.hit && (pw.depth - 0.1).abs() < 1e-12 && pw.normal == [1.0, 0.0]);
        let cyl = o.add_cylinder("pole", 8.0, 2.0, 0.2, 0.0, f64::INFINITY, 16) as usize;
        let face = o.prisms()[cyl]
            .vertices
            .iter()
            .map(|v| v[0])
            .fold(f64::MIN, f64::max);
        assert!(face > 8.2);
    }
}
