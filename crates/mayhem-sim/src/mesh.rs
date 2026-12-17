//! mayhem::sim triangle-mesh collider for game pieces. Port of `mayhem/sim/mesh.hpp`.
//!
//! A TriangleMesh is a static set of triangles (field frame, metres) that spheres collide with on
//! either side: thin sheet-metal and polycarbonate panels, funnels, ramps, chutes, the inside of a
//! goal. Contact is the exact closest point on each triangle (Ericson, Real-Time Collision
//! Detection 5.1.5), pushed out along centre minus closest point, so a ball resting in a crease or
//! on an edge gets the right normal. Triangles are binned once into a uniform x-y grid (build);
//! a query visits only the cells under the sphere, after one bounding-box test for the whole mesh,
//! so a field full of balls costs nothing away from the mesh.
//!
//! Thin panels: a sphere is resolved on the side its centre is on, so a ball must not move more
//! than its radius per step (a 7.5 cm ball at 1 ms steps: 75 m/s).
//!
//! Rust: the C++ builds the grid lazily from const methods (`const_cast`) and keeps the query
//! stamps `mutable`; here the grid is a `RefCell` and the stamps a `RefCell`/`Cell`, so queries
//! still take `&self`.

use std::cell::{Cell, RefCell};

use crate::cpp;
use crate::field::{SurfaceContact, Vec3};

/// How a mesh's surface treats a ball that hits it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshSurface {
    /// normal, above the ball's rest speed
    pub restitution: f64,
    /// Coulomb, at impacts and while rolling
    pub friction: f64,
}

impl Default for MeshSurface {
    fn default() -> Self {
        Self {
            restitution: 0.25,
            friction: 0.4,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Tri {
    a: Vec3,
    ab: Vec3,
    ac: Vec3,
    n: Vec3,
    lo: [f64; 3],
    hi: [f64; 3],
}

#[derive(Clone, Debug)]
struct Grid {
    built: bool,
    cell: f64,
    lo: Vec3,
    hi: Vec3,
    nx: i32,
    ny: i32,
    start: Vec<u32>,
    items: Vec<u32>,
}

impl Default for Grid {
    fn default() -> Self {
        Self {
            built: false,
            cell: 0.08,
            lo: [0.0, 0.0, 0.0],
            hi: [0.0, 0.0, 0.0],
            nx: 1,
            ny: 1,
            start: Vec::new(),
            items: Vec::new(),
        }
    }
}

impl Grid {
    fn cell_x(&self, x: f64) -> i32 {
        cpp::clamp_i32(
            ((x - self.lo[0]) / self.cell).floor() as i32,
            0,
            self.nx - 1,
        )
    }
    fn cell_y(&self, y: f64) -> i32 {
        cpp::clamp_i32(
            ((y - self.lo[1]) / self.cell).floor() as i32,
            0,
            self.ny - 1,
        )
    }
}

#[derive(Clone, Debug)]
pub struct TriangleMesh {
    name: String,
    surface: MeshSurface,
    enabled: bool,
    tris: Vec<Tri>,
    // Grid.
    grid: RefCell<Grid>,
    stamp: RefCell<Vec<u32>>,
    query: Cell<u32>,
}

impl Default for TriangleMesh {
    fn default() -> Self {
        Self::new("mesh", MeshSurface::default())
    }
}

impl TriangleMesh {
    /// C++ defaults: name "mesh", the default MeshSurface.
    pub fn new(name: &str, surface: MeshSurface) -> Self {
        Self {
            name: name.to_string(),
            surface,
            enabled: true,
            tris: Vec::new(),
            grid: RefCell::new(Grid::default()),
            stamp: RefCell::new(Vec::new()),
            query: Cell::new(0),
        }
    }

    pub fn name(&self) -> &str {
        &self.name
    }
    pub fn surface(&self) -> &MeshSurface {
        &self.surface
    }
    pub fn set_surface(&mut self, s: MeshSurface) {
        self.surface = s;
    }
    /// A disabled mesh (a door that is open) is skipped. Wake resting balls after changing it.
    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
    }
    pub fn enabled(&self) -> bool {
        self.enabled
    }

    pub fn add_triangle(&mut self, a: &Vec3, b: &Vec3, c: &Vec3) {
        let ab = sub(b, a);
        let ac = sub(c, a);
        let n = cross(&ab, &ac);
        let len = dot(&n, &n).sqrt();
        if len < 1e-14 {
            return; // degenerate
        }
        let mut t = Tri {
            a: *a,
            ab,
            ac,
            n: [n[0] / len, n[1] / len, n[2] / len],
            lo: [0.0; 3],
            hi: [0.0; 3],
        };
        for k in 0..3 {
            t.lo[k] = cpp::min_of(&[a[k], b[k], c[k]]);
            t.hi[k] = cpp::max_of(&[a[k], b[k], c[k]]);
        }
        self.tris.push(t);
        self.grid.get_mut().built = false;
    }
    /// Quad a-b-c-d (in order around its edge) as two triangles.
    pub fn add_quad(&mut self, a: &Vec3, b: &Vec3, c: &Vec3, d: &Vec3) {
        self.add_triangle(a, b, c);
        self.add_triangle(a, c, d);
    }
    /// Indexed triangles: vertices x,y,z,... and indices i,j,k,..., moved by (dx, dy, dz) after
    /// turning by yaw about z.
    pub fn add_indexed(
        &mut self,
        vertices: &[f32],
        indices: &[u16],
        yaw: f64,
        dx: f64,
        dy: f64,
        dz: f64,
    ) {
        let c = yaw.cos();
        let s = yaw.sin();
        let vertex = |i: usize| -> Vec3 {
            let x = vertices[3 * i] as f64;
            let y = vertices[3 * i + 1] as f64;
            let z = vertices[3 * i + 2] as f64;
            [dx + c * x - s * y, dy + s * x + c * y, dz + z]
        };
        let mut i = 0;
        while i + 2 < indices.len() {
            let a = vertex(indices[i] as usize);
            let b = vertex(indices[i + 1] as usize);
            let cc = vertex(indices[i + 2] as usize);
            self.add_triangle(&a, &b, &cc);
            i += 3;
        }
    }
    pub fn size(&self) -> usize {
        self.tris.len()
    }
    /// Bounding box of the triangles (built on first use).
    pub fn lo(&self) -> Vec3 {
        self.ensure_built();
        self.grid.borrow().lo
    }
    pub fn hi(&self) -> Vec3 {
        self.ensure_built();
        self.grid.borrow().hi
    }

    /// Bin the triangles into an x-y grid of `cell` metres. Called by the first query if needed
    /// (C++ default cell: 0.08).
    pub fn build(&mut self, cell: f64) {
        self.build_grid(cell);
    }

    fn ensure_built(&self) {
        let (built, cell) = {
            let g = self.grid.borrow();
            (g.built, g.cell)
        };
        if !built {
            self.build_grid(cell);
        }
    }

    fn build_grid(&self, cell: f64) {
        let mut g = self.grid.borrow_mut();
        g.cell = cell;
        g.lo = [1e300, 1e300, 1e300];
        g.hi = [-1e300, -1e300, -1e300];
        for t in &self.tris {
            for k in 0..3 {
                g.lo[k] = cpp::min(g.lo[k], t.lo[k]);
                g.hi[k] = cpp::max(g.hi[k], t.hi[k]);
            }
        }
        if self.tris.is_empty() {
            g.lo = [0.0, 0.0, 0.0];
            g.hi = [0.0, 0.0, 0.0];
        }
        g.nx = 1.max(((g.hi[0] - g.lo[0]) / g.cell).ceil() as i32 + 1);
        g.ny = 1.max(((g.hi[1] - g.lo[1]) / g.cell).ceil() as i32 + 1);
        g.start = vec![0; (g.nx * g.ny) as usize + 1];
        for pass in 0..2 {
            let mut fill = g.start.clone();
            if pass == 1 {
                let total = g.start[g.start.len() - 1] as usize;
                g.items = vec![0; total];
            }
            for (i, t) in self.tris.iter().enumerate() {
                let x0 = g.cell_x(t.lo[0]);
                let x1 = g.cell_x(t.hi[0]);
                let y0 = g.cell_y(t.lo[1]);
                let y1 = g.cell_y(t.hi[1]);
                for x in x0..=x1 {
                    for y in y0..=y1 {
                        let c = (x * g.ny + y) as usize;
                        if pass == 0 {
                            g.start[c + 1] += 1;
                        } else {
                            g.items[fill[c] as usize] = i as u32;
                            fill[c] += 1;
                        }
                    }
                }
            }
            if pass == 0 {
                for c in 1..g.start.len() {
                    g.start[c] += g.start[c - 1];
                }
            }
        }
        *self.stamp.borrow_mut() = vec![0; self.tris.len()];
        self.query.set(0);
        g.built = true;
    }

    /// Whether a sphere at p of radius r could touch the mesh (its bounding box).
    pub fn near(&self, p: &Vec3, r: f64) -> bool {
        self.ensure_built();
        let g = self.grid.borrow();
        self.enabled
            && !self.tris.is_empty()
            && p[0] + r >= g.lo[0]
            && p[0] - r <= g.hi[0]
            && p[1] + r >= g.lo[1]
            && p[1] - r <= g.hi[1]
            && p[2] + r >= g.lo[2]
            && p[2] - r <= g.hi[2]
    }

    /// Calls `f(p, contact)` for every triangle the sphere (centre p, radius r) overlaps, deepest
    /// information per triangle: depth > 0, normal from the triangle toward the centre. p may be
    /// changed by f between calls (contacts are resolved one at a time); later triangles see the
    /// moved centre. (C++ passes only the contact; the callback there changes p through its own
    /// reference to it.)
    pub fn for_each_contact<F: FnMut(&mut Vec3, &SurfaceContact)>(
        &self,
        p: &mut Vec3,
        r: f64,
        mut f: F,
    ) {
        if !self.near(p, r) {
            return;
        }
        let q = self.query.get().wrapping_add(1);
        self.query.set(q);
        if q == 0 {
            // wrapped: clear the stamps
            self.stamp.borrow_mut().fill(0);
            self.query.set(1);
        }
        let query = self.query.get();
        let g = self.grid.borrow();
        let x0 = g.cell_x(p[0] - r);
        let x1 = g.cell_x(p[0] + r);
        let y0 = g.cell_y(p[1] - r);
        let y1 = g.cell_y(p[1] + r);
        for x in x0..=x1 {
            for y in y0..=y1 {
                let c = (x * g.ny + y) as usize;
                for s in g.start[c]..g.start[c + 1] {
                    let i = g.items[s as usize] as usize;
                    {
                        let mut stamp = self.stamp.borrow_mut();
                        if stamp[i] == query {
                            continue;
                        }
                        stamp[i] = query;
                    }
                    let t = &self.tris[i];
                    if p[0] + r < t.lo[0]
                        || p[0] - r > t.hi[0]
                        || p[1] + r < t.lo[1]
                        || p[1] - r > t.hi[1]
                        || p[2] + r < t.lo[2]
                        || p[2] - r > t.hi[2]
                    {
                        continue;
                    }
                    let qp = closest(t, p);
                    let d = sub(p, &qp);
                    let dist2 = dot(&d, &d);
                    if dist2 >= r * r {
                        continue;
                    }
                    let mut contact = SurfaceContact::default();
                    let dist = dist2.sqrt();
                    if dist > 1e-9 {
                        contact.normal = [d[0] / dist, d[1] / dist, d[2] / dist];
                    } else {
                        contact.normal = t.n; // centre on the surface: either side will do
                    }
                    contact.depth = r - dist;
                    contact.point = qp;
                    f(p, &contact);
                }
            }
        }
    }
}

fn sub(a: &Vec3, b: &Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: &Vec3, b: &Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: &Vec3, b: &Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Closest point on triangle t to p (Ericson 5.1.5, by Voronoi region).
fn closest(t: &Tri, p: &Vec3) -> Vec3 {
    let ap = sub(p, &t.a);
    let d1 = dot(&t.ab, &ap);
    let d2 = dot(&t.ac, &ap);
    let at = |u: f64, v: f64| -> Vec3 {
        [
            t.a[0] + u * t.ab[0] + v * t.ac[0],
            t.a[1] + u * t.ab[1] + v * t.ac[1],
            t.a[2] + u * t.ab[2] + v * t.ac[2],
        ]
    };
    if d1 <= 0.0 && d2 <= 0.0 {
        return t.a;
    }
    let bp = sub(&ap, &t.ab);
    let d3 = dot(&t.ab, &bp);
    let d4 = dot(&t.ac, &bp);
    if d3 >= 0.0 && d4 <= d3 {
        return at(1.0, 0.0);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return at(d1 / (d1 - d3), 0.0);
    }
    let cp = sub(&ap, &t.ac);
    let d5 = dot(&t.ab, &cp);
    let d6 = dot(&t.ac, &cp);
    if d6 >= 0.0 && d5 <= d6 {
        return at(0.0, 1.0);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return at(0.0, d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return at(1.0 - w, w);
    }
    let denom = 1.0 / (va + vb + vc);
    at(vb * denom, vc * denom)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sphere_on_a_panel_from_either_side_and_on_an_edge() {
        let mut m = TriangleMesh::new("panel", MeshSurface::default());
        m.add_quad(
            &[0.0, 0.0, 0.0],
            &[1.0, 0.0, 0.0],
            &[1.0, 1.0, 0.0],
            &[0.0, 1.0, 0.0],
        );
        assert_eq!(m.size(), 2);
        assert_eq!(m.lo(), [0.0, 0.0, 0.0]);
        assert_eq!(m.hi(), [1.0, 1.0, 0.0]);
        let mut hits = Vec::new();
        let mut p = [0.5, 0.25, 0.05];
        m.for_each_contact(&mut p, 0.1, |_, c| hits.push(*c));
        assert_eq!(hits.len(), 1);
        assert!((hits[0].depth - 0.05).abs() < 1e-12 && hits[0].normal == [0.0, 0.0, 1.0]);
        hits.clear();
        let mut p = [0.5, 0.25, -0.05];
        m.for_each_contact(&mut p, 0.1, |_, c| hits.push(*c));
        assert_eq!(hits[0].normal, [0.0, 0.0, -1.0]);
        // Past the edge at x = 1: the normal points from the edge to the centre.
        hits.clear();
        let mut p = [1.05, 0.5, 0.05];
        m.for_each_contact(&mut p, 0.1, |_, c| hits.push(*c));
        assert!(!hits.is_empty());
        let s = std::f64::consts::FRAC_1_SQRT_2;
        assert!((hits[0].normal[0] - s).abs() < 1e-12 && (hits[0].normal[2] - s).abs() < 1e-12);
        // The callback can move the centre: the next triangle sees it moved (the diagonal is shared).
        let mut count = 0;
        let mut p = [0.5, 0.5, 0.05];
        m.for_each_contact(&mut p, 0.1, |p, c| {
            count += 1;
            p[2] += c.depth;
        });
        assert_eq!(count, 1);
        assert!((p[2] - 0.1).abs() < 1e-12);
        // Far away, or disabled: nothing.
        let mut p = [3.0, 3.0, 0.0];
        m.for_each_contact(&mut p, 0.1, |_, _| panic!("far"));
        m.set_enabled(false);
        let mut p = [0.5, 0.5, 0.05];
        m.for_each_contact(&mut p, 0.1, |_, _| panic!("disabled"));
    }

    #[test]
    fn indexed_triangles_turn_and_move() {
        let mut m = TriangleMesh::default();
        let v: [f32; 9] = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        m.add_indexed(&v, &[0, 1, 2], std::f64::consts::FRAC_PI_2, 2.0, 0.0, 0.5);
        assert_eq!(m.size(), 1);
        let lo = m.lo();
        let hi = m.hi();
        assert!((lo[0] - 1.0).abs() < 1e-12 && (hi[0] - 2.0).abs() < 1e-12);
        assert!(lo[1].abs() < 1e-12 && (hi[1] - 1.0).abs() < 1e-12 && lo[2] == 0.5);
    }
}
