//! frc::Translation2d, Rotation2d, Pose2d, Transform2d, Twist2d with WPILib's exact semantics
//! (e.g. a Rotation2d made from radians keeps its unwrapped value; one made by adding two
//! rotations is wrapped to (-pi, pi]).

use std::ops::{Add, Div, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Translation2d {
    pub x: f64,
    pub y: f64,
}

impl Translation2d {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
    /// Translation2d(distance, angle).
    pub fn from_polar(distance: f64, angle: Rotation2d) -> Self {
        Self {
            x: distance * angle.cos(),
            y: distance * angle.sin(),
        }
    }
    pub fn x(&self) -> f64 {
        self.x
    }
    pub fn y(&self) -> f64 {
        self.y
    }
    pub fn norm(&self) -> f64 {
        self.x.hypot(self.y)
    }
    pub fn distance(&self, other: &Translation2d) -> f64 {
        (other.x - self.x).hypot(other.y - self.y)
    }
    pub fn angle(&self) -> Rotation2d {
        Rotation2d::from_xy(self.x, self.y)
    }
    pub fn rotate_by(&self, r: Rotation2d) -> Translation2d {
        Translation2d {
            x: self.x * r.cos() - self.y * r.sin(),
            y: self.x * r.sin() + self.y * r.cos(),
        }
    }
    pub fn rotate_around(&self, other: Translation2d, rot: Rotation2d) -> Translation2d {
        Translation2d {
            x: (self.x - other.x) * rot.cos() - (self.y - other.y) * rot.sin() + other.x,
            y: (self.x - other.x) * rot.sin() + (self.y - other.y) * rot.cos() + other.y,
        }
    }
    pub fn dot(&self, other: &Translation2d) -> f64 {
        self.x * other.x + self.y * other.y
    }
    pub fn cross(&self, other: &Translation2d) -> f64 {
        self.x * other.y - self.y * other.x
    }
    pub fn interpolate(&self, end: Translation2d, t: f64) -> Translation2d {
        let t = t.clamp(0.0, 1.0);
        Translation2d {
            x: self.x + (end.x - self.x) * t,
            y: self.y + (end.y - self.y) * t,
        }
    }
}

impl Add for Translation2d {
    type Output = Translation2d;
    fn add(self, o: Translation2d) -> Translation2d {
        Translation2d {
            x: self.x + o.x,
            y: self.y + o.y,
        }
    }
}
impl Sub for Translation2d {
    type Output = Translation2d;
    fn sub(self, o: Translation2d) -> Translation2d {
        Translation2d {
            x: self.x - o.x,
            y: self.y - o.y,
        }
    }
}
impl Neg for Translation2d {
    type Output = Translation2d;
    fn neg(self) -> Translation2d {
        Translation2d {
            x: -self.x,
            y: -self.y,
        }
    }
}
impl Mul<f64> for Translation2d {
    type Output = Translation2d;
    fn mul(self, s: f64) -> Translation2d {
        Translation2d {
            x: self.x * s,
            y: self.y * s,
        }
    }
}
impl Div<f64> for Translation2d {
    type Output = Translation2d;
    fn div(self, s: f64) -> Translation2d {
        Translation2d {
            x: self.x / s,
            y: self.y / s,
        }
    }
}

/// frc::Rotation2d: keeps the value it was made from and its cosine and sine.
#[derive(Clone, Copy, Debug)]
pub struct Rotation2d {
    value: f64,
    cos: f64,
    sin: f64,
}

impl Default for Rotation2d {
    fn default() -> Self {
        Self {
            value: 0.0,
            cos: 1.0,
            sin: 0.0,
        }
    }
}

impl PartialEq for Rotation2d {
    /// WPILib: equal when the unit vectors are within 1e-9.
    fn eq(&self, o: &Self) -> bool {
        (self.cos - o.cos).hypot(self.sin - o.sin) < 1e-9
    }
}

impl Rotation2d {
    pub fn from_radians(value: f64) -> Self {
        Self {
            value,
            cos: value.cos(),
            sin: value.sin(),
        }
    }
    pub fn from_degrees(deg: f64) -> Self {
        // units::degree_t -> radian_t: x * pi / 180 (in that order, as WPILib's units library does).
        Self::from_radians(deg * std::f64::consts::PI / 180.0)
    }
    pub fn from_rotations(rot: f64) -> Self {
        Self::from_radians(rot * std::f64::consts::TAU)
    }
    /// Rotation2d(x, y): the direction of (x, y); zero for a (near-)zero vector.
    pub fn from_xy(x: f64, y: f64) -> Self {
        let magnitude = x.hypot(y);
        let (cos, sin) = if magnitude > 1e-6 {
            (x / magnitude, y / magnitude)
        } else {
            (1.0, 0.0)
        };
        Self {
            value: sin.atan2(cos),
            cos,
            sin,
        }
    }
    pub fn radians(&self) -> f64 {
        self.value
    }
    pub fn degrees(&self) -> f64 {
        self.value * 180.0 / std::f64::consts::PI
    }
    pub fn rotations(&self) -> f64 {
        self.value / std::f64::consts::TAU
    }
    pub fn cos(&self) -> f64 {
        self.cos
    }
    pub fn sin(&self) -> f64 {
        self.sin
    }
    pub fn tan(&self) -> f64 {
        self.sin / self.cos
    }
    pub fn rotate_by(&self, o: Rotation2d) -> Rotation2d {
        Rotation2d::from_xy(
            self.cos * o.cos - self.sin * o.sin,
            self.cos * o.sin + self.sin * o.cos,
        )
    }
    pub fn interpolate(&self, end: Rotation2d, t: f64) -> Rotation2d {
        *self + (end - *self) * t.clamp(0.0, 1.0)
    }
}

impl Add for Rotation2d {
    type Output = Rotation2d;
    fn add(self, o: Rotation2d) -> Rotation2d {
        self.rotate_by(o)
    }
}
impl Sub for Rotation2d {
    type Output = Rotation2d;
    fn sub(self, o: Rotation2d) -> Rotation2d {
        self + (-o)
    }
}
impl Neg for Rotation2d {
    type Output = Rotation2d;
    fn neg(self) -> Rotation2d {
        Rotation2d::from_radians(-self.value)
    }
}
impl Mul<f64> for Rotation2d {
    type Output = Rotation2d;
    fn mul(self, s: f64) -> Rotation2d {
        Rotation2d::from_radians(self.value * s)
    }
}
impl Div<f64> for Rotation2d {
    type Output = Rotation2d;
    fn div(self, s: f64) -> Rotation2d {
        self * (1.0 / s)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Twist2d {
    pub dx: f64,
    pub dy: f64,
    pub dtheta: f64,
}

impl Mul<f64> for Twist2d {
    type Output = Twist2d;
    fn mul(self, s: f64) -> Twist2d {
        Twist2d {
            dx: self.dx * s,
            dy: self.dy * s,
            dtheta: self.dtheta * s,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Transform2d {
    pub translation: Translation2d,
    pub rotation: Rotation2d,
}

impl Transform2d {
    pub fn new(translation: Translation2d, rotation: Rotation2d) -> Self {
        Self {
            translation,
            rotation,
        }
    }
    pub fn from_xyr(x: f64, y: f64, rotation: Rotation2d) -> Self {
        Self {
            translation: Translation2d::new(x, y),
            rotation,
        }
    }
    /// Transform2d(initial, final): the transform that maps initial to final.
    pub fn between(initial: &Pose2d, last: &Pose2d) -> Self {
        Self {
            translation: (last.translation - initial.translation).rotate_by(-initial.rotation),
            rotation: last.rotation - initial.rotation,
        }
    }
    pub fn x(&self) -> f64 {
        self.translation.x
    }
    pub fn y(&self) -> f64 {
        self.translation.y
    }
    pub fn translation(&self) -> Translation2d {
        self.translation
    }
    pub fn rotation(&self) -> Rotation2d {
        self.rotation
    }
    pub fn inverse(&self) -> Transform2d {
        Transform2d {
            translation: (-self.translation).rotate_by(-self.rotation),
            rotation: -self.rotation,
        }
    }
}

impl Add for Transform2d {
    type Output = Transform2d;
    fn add(self, o: Transform2d) -> Transform2d {
        let p = Pose2d::default().transform_by(&self).transform_by(&o);
        Transform2d::between(&Pose2d::default(), &p)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose2d {
    pub translation: Translation2d,
    pub rotation: Rotation2d,
}

impl Pose2d {
    pub fn new(translation: Translation2d, rotation: Rotation2d) -> Self {
        Self {
            translation,
            rotation,
        }
    }
    pub fn from_xyr(x: f64, y: f64, rotation: Rotation2d) -> Self {
        Self {
            translation: Translation2d::new(x, y),
            rotation,
        }
    }
    /// Pose2d(x, y, radians).
    pub fn from_xy_rad(x: f64, y: f64, radians: f64) -> Self {
        Self::from_xyr(x, y, Rotation2d::from_radians(radians))
    }
    pub fn x(&self) -> f64 {
        self.translation.x
    }
    pub fn y(&self) -> f64 {
        self.translation.y
    }
    pub fn translation(&self) -> Translation2d {
        self.translation
    }
    pub fn rotation(&self) -> Rotation2d {
        self.rotation
    }
    pub fn transform_by(&self, other: &Transform2d) -> Pose2d {
        Pose2d {
            translation: self.translation + other.translation.rotate_by(self.rotation),
            rotation: other.rotation + self.rotation,
        }
    }
    pub fn relative_to(&self, other: &Pose2d) -> Pose2d {
        let t = Transform2d::between(other, self);
        Pose2d {
            translation: t.translation,
            rotation: t.rotation,
        }
    }
    pub fn rotate_by(&self, other: Rotation2d) -> Pose2d {
        Pose2d {
            translation: self.translation.rotate_by(other),
            rotation: self.rotation.rotate_by(other),
        }
    }
    pub fn exp(&self, twist: &Twist2d) -> Pose2d {
        let (dx, dy, dtheta) = (twist.dx, twist.dy, twist.dtheta);
        let sin_theta = dtheta.sin();
        let cos_theta = dtheta.cos();
        let (s, c) = if dtheta.abs() < 1e-9 {
            (1.0 - 1.0 / 6.0 * dtheta * dtheta, 0.5 * dtheta)
        } else {
            (sin_theta / dtheta, (1.0 - cos_theta) / dtheta)
        };
        let transform = Transform2d {
            translation: Translation2d::new(dx * s - dy * c, dx * c + dy * s),
            rotation: Rotation2d::from_xy(cos_theta, sin_theta),
        };
        self.transform_by(&transform)
    }
    pub fn log(&self, end: &Pose2d) -> Twist2d {
        let transform = end.relative_to(self);
        let dtheta = transform.rotation.radians();
        let half_dtheta = dtheta / 2.0;
        let cos_minus_one = transform.rotation.cos() - 1.0;
        let half_theta_by_tan_of_half_dtheta = if cos_minus_one.abs() < 1e-9 {
            1.0 - 1.0 / 12.0 * dtheta * dtheta
        } else {
            -(half_dtheta * transform.rotation.sin()) / cos_minus_one
        };
        let translation_part = transform.translation.rotate_by(Rotation2d::from_xy(
            half_theta_by_tan_of_half_dtheta,
            -half_dtheta,
        )) * half_theta_by_tan_of_half_dtheta.hypot(half_dtheta);
        Twist2d {
            dx: translation_part.x,
            dy: translation_part.y,
            dtheta,
        }
    }
    /// Pose2d interpolation along the twist (what WPILib's TimeInterpolatableBuffer<Pose2d> uses).
    pub fn interpolate(&self, end: &Pose2d, t: f64) -> Pose2d {
        if t < 0.0 {
            *self
        } else if t >= 1.0 {
            *end
        } else {
            let twist = self.log(end);
            self.exp(&(twist * t))
        }
    }
}

impl Add<Transform2d> for Pose2d {
    type Output = Pose2d;
    fn add(self, t: Transform2d) -> Pose2d {
        self.transform_by(&t)
    }
}
impl Sub for Pose2d {
    type Output = Transform2d;
    fn sub(self, o: Pose2d) -> Transform2d {
        let p = self.relative_to(&o);
        Transform2d {
            translation: p.translation,
            rotation: p.rotation,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn rotation_from_radians_keeps_value_and_sum_wraps() {
        let r = Rotation2d::from_radians(3.5 * PI);
        assert!((r.radians() - 3.5 * PI).abs() < 1e-12);
        let s = Rotation2d::from_degrees(170.0) + Rotation2d::from_degrees(20.0);
        assert!((s.degrees() + 170.0).abs() < 1e-9);
    }

    #[test]
    fn exp_log_round_trip() {
        let a = Pose2d::from_xy_rad(1.0, 2.0, 0.3);
        let b = Pose2d::from_xy_rad(2.5, -1.0, -1.2);
        let twist = a.log(&b);
        let c = a.exp(&twist);
        assert!((c.x() - b.x()).abs() < 1e-9 && (c.y() - b.y()).abs() < 1e-9);
        assert_eq!(c.rotation, b.rotation);
    }

    #[test]
    fn transform_between_and_back() {
        let a = Pose2d::from_xy_rad(1.0, 2.0, 0.3);
        let b = Pose2d::from_xy_rad(-2.0, 0.5, 2.0);
        let t = b - a;
        let c = a + t;
        assert!((c.x() - b.x()).abs() < 1e-12 && (c.y() - b.y()).abs() < 1e-12);
    }
}
