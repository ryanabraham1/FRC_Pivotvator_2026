//! frc::Translation3d, Quaternion, Rotation3d, Pose3d, Transform3d (WPILib 2026 semantics).

use crate::geometry::{Pose2d, Rotation2d, Translation2d};
use std::ops::{Add, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Translation3d {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Translation3d {
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }
    pub fn from_2d(t: Translation2d) -> Self {
        Self::new(t.x, t.y, 0.0)
    }
    pub fn norm(&self) -> f64 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }
    pub fn distance(&self, o: &Translation3d) -> f64 {
        (*o - *self).norm()
    }
    pub fn rotate_by(&self, r: &Rotation3d) -> Translation3d {
        let p = Quaternion::new(0.0, self.x, self.y, self.z);
        let q = r.quaternion();
        let qp = q * p * q.inverse();
        Translation3d::new(qp.x, qp.y, qp.z)
    }
    pub fn to_translation2d(&self) -> Translation2d {
        Translation2d::new(self.x, self.y)
    }
}

impl Add for Translation3d {
    type Output = Translation3d;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl Sub for Translation3d {
    type Output = Translation3d;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Neg for Translation3d {
    type Output = Translation3d;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}
impl Mul<f64> for Translation3d {
    type Output = Translation3d;
    fn mul(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quaternion {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Default for Quaternion {
    fn default() -> Self {
        Self {
            w: 1.0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }
    }
}

impl Quaternion {
    pub const fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
        Self { w, x, y, z }
    }
    pub fn norm(&self) -> f64 {
        (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }
    pub fn conjugate(&self) -> Quaternion {
        Quaternion::new(self.w, -self.x, -self.y, -self.z)
    }
    pub fn inverse(&self) -> Quaternion {
        let n2 = self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z;
        let c = self.conjugate();
        Quaternion::new(c.w / n2, c.x / n2, c.y / n2, c.z / n2)
    }
    pub fn normalize(&self) -> Quaternion {
        let n = self.norm();
        if n == 0.0 {
            Quaternion::default()
        } else {
            Quaternion::new(self.w / n, self.x / n, self.y / n, self.z / n)
        }
    }
}

impl Mul for Quaternion {
    type Output = Quaternion;
    fn mul(self, o: Quaternion) -> Quaternion {
        let (r1, v1) = (self.w, [self.x, self.y, self.z]);
        let (r2, v2) = (o.w, [o.x, o.y, o.z]);
        let cross = [
            v1[1] * v2[2] - v2[1] * v1[2],
            v2[0] * v1[2] - v1[0] * v2[2],
            v1[0] * v2[1] - v2[0] * v1[1],
        ];
        let v = [
            r1 * v2[0] + r2 * v1[0] + cross[0],
            r1 * v2[1] + r2 * v1[1] + cross[1],
            r1 * v2[2] + r2 * v1[2] + cross[2],
        ];
        let dot = v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
        Quaternion::new(r1 * r2 - dot, v[0], v[1], v[2])
    }
}

/// frc::Rotation3d, stored as a unit quaternion.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rotation3d {
    q: Quaternion,
}

impl Rotation3d {
    pub fn from_quaternion(q: Quaternion) -> Self {
        Self { q: q.normalize() }
    }
    /// Rotation3d(roll, pitch, yaw), extrinsic X-Y-Z (intrinsic Z-Y'-X'').
    pub fn new(roll: f64, pitch: f64, yaw: f64) -> Self {
        let (cr, sr) = ((roll * 0.5).cos(), (roll * 0.5).sin());
        let (cp, sp) = ((pitch * 0.5).cos(), (pitch * 0.5).sin());
        let (cy, sy) = ((yaw * 0.5).cos(), (yaw * 0.5).sin());
        Self {
            q: Quaternion::new(
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ),
        }
    }
    pub fn from_rotation2d(r: Rotation2d) -> Self {
        Self::new(0.0, 0.0, r.radians())
    }
    pub fn quaternion(&self) -> Quaternion {
        self.q
    }
    /// Roll (rad).
    pub fn x(&self) -> f64 {
        let Quaternion { w, x, y, z } = self.q;
        let cxcy = 1.0 - 2.0 * (x * x + y * y);
        let sxcy = 2.0 * (w * x + y * z);
        let cy_sq = cxcy * cxcy + sxcy * sxcy;
        if cy_sq > 1e-20 {
            sxcy.atan2(cxcy)
        } else {
            0.0
        }
    }
    /// Pitch (rad).
    pub fn y(&self) -> f64 {
        let Quaternion { w, x, y, z } = self.q;
        let ratio = 2.0 * (w * y - z * x);
        if ratio.abs() >= 1.0 {
            (std::f64::consts::PI / 2.0).copysign(ratio)
        } else {
            ratio.asin()
        }
    }
    /// Yaw (rad).
    pub fn z(&self) -> f64 {
        let Quaternion { w, x, y, z } = self.q;
        let cycp = 1.0 - 2.0 * (y * y + z * z);
        let sycp = 2.0 * (w * z + x * y);
        sycp.atan2(cycp)
    }
    pub fn rotate_by(&self, other: &Rotation3d) -> Rotation3d {
        Rotation3d::from_quaternion(other.q * self.q)
    }
    pub fn to_rotation2d(&self) -> Rotation2d {
        Rotation2d::from_radians(self.z())
    }
}

impl Add for Rotation3d {
    type Output = Rotation3d;
    fn add(self, o: Rotation3d) -> Rotation3d {
        self.rotate_by(&o)
    }
}
impl Neg for Rotation3d {
    type Output = Rotation3d;
    fn neg(self) -> Rotation3d {
        Rotation3d::from_quaternion(self.q.inverse())
    }
}
impl Sub for Rotation3d {
    type Output = Rotation3d;
    fn sub(self, o: Rotation3d) -> Rotation3d {
        self + (-o)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Transform3d {
    pub translation: Translation3d,
    pub rotation: Rotation3d,
}

impl Transform3d {
    pub fn new(translation: Translation3d, rotation: Rotation3d) -> Self {
        Self {
            translation,
            rotation,
        }
    }
    pub fn between(initial: &Pose3d, last: &Pose3d) -> Self {
        Self {
            translation: (last.translation - initial.translation).rotate_by(&-initial.rotation),
            rotation: last.rotation - initial.rotation,
        }
    }
    pub fn inverse(&self) -> Transform3d {
        Transform3d {
            translation: (-self.translation).rotate_by(&-self.rotation),
            rotation: -self.rotation,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose3d {
    pub translation: Translation3d,
    pub rotation: Rotation3d,
}

impl Pose3d {
    pub fn new(translation: Translation3d, rotation: Rotation3d) -> Self {
        Self {
            translation,
            rotation,
        }
    }
    pub fn from_pose2d(p: &Pose2d) -> Self {
        Self {
            translation: Translation3d::new(p.x(), p.y(), 0.0),
            rotation: Rotation3d::new(0.0, 0.0, p.rotation().radians()),
        }
    }
    pub fn x(&self) -> f64 {
        self.translation.x
    }
    pub fn y(&self) -> f64 {
        self.translation.y
    }
    pub fn z(&self) -> f64 {
        self.translation.z
    }
    pub fn transform_by(&self, t: &Transform3d) -> Pose3d {
        Pose3d {
            translation: self.translation + t.translation.rotate_by(&self.rotation),
            rotation: t.rotation + self.rotation,
        }
    }
    pub fn relative_to(&self, other: &Pose3d) -> Pose3d {
        let t = Transform3d::between(other, self);
        Pose3d {
            translation: t.translation,
            rotation: t.rotation,
        }
    }
    pub fn to_pose2d(&self) -> Pose2d {
        Pose2d::from_xyr(
            self.translation.x,
            self.translation.y,
            self.rotation.to_rotation2d(),
        )
    }
}

impl Add<Transform3d> for Pose3d {
    type Output = Pose3d;
    fn add(self, t: Transform3d) -> Pose3d {
        self.transform_by(&t)
    }
}
impl Sub for Pose3d {
    type Output = Transform3d;
    fn sub(self, o: Pose3d) -> Transform3d {
        Transform3d::between(&o, &self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rpy_round_trip() {
        let r = Rotation3d::new(0.1, -0.2, 2.5);
        assert!((r.x() - 0.1).abs() < 1e-12);
        assert!((r.y() + 0.2).abs() < 1e-12);
        assert!((r.z() - 2.5).abs() < 1e-12);
    }

    #[test]
    fn transform_round_trip() {
        let a = Pose3d::new(
            Translation3d::new(1.0, 2.0, 0.5),
            Rotation3d::new(0.1, 0.2, 0.3),
        );
        let b = Pose3d::new(
            Translation3d::new(-1.0, 0.5, 1.5),
            Rotation3d::new(-0.3, 0.1, 2.0),
        );
        let c = a + (b - a);
        assert!((c.translation - b.translation).norm() < 1e-9);
    }
}
