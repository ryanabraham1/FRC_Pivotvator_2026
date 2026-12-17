//! frc::ChassisSpeeds, SwerveModuleState/Position and SwerveDriveKinematics.

use crate::geometry::{Pose2d, Rotation2d, Translation2d, Twist2d};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ChassisSpeeds {
    pub vx: f64,
    pub vy: f64,
    pub omega: f64,
}

impl ChassisSpeeds {
    pub const fn new(vx: f64, vy: f64, omega: f64) -> Self {
        Self { vx, vy, omega }
    }
    /// ChassisSpeeds::FromRobotRelativeSpeeds: robot-relative to field-relative.
    pub fn from_robot_relative(s: ChassisSpeeds, robot_angle: Rotation2d) -> ChassisSpeeds {
        let r = Translation2d::new(s.vx, s.vy).rotate_by(robot_angle);
        ChassisSpeeds::new(r.x, r.y, s.omega)
    }
    /// ChassisSpeeds::FromFieldRelativeSpeeds: field-relative to robot-relative.
    pub fn from_field_relative(s: ChassisSpeeds, robot_angle: Rotation2d) -> ChassisSpeeds {
        let r = Translation2d::new(s.vx, s.vy).rotate_by(-robot_angle);
        ChassisSpeeds::new(r.x, r.y, s.omega)
    }
    /// ChassisSpeeds::Discretize.
    pub fn discretize(s: ChassisSpeeds, dt: f64) -> ChassisSpeeds {
        let desired = Pose2d::from_xy_rad(s.vx * dt, s.vy * dt, s.omega * dt);
        let twist = Pose2d::default().log(&desired);
        ChassisSpeeds::new(twist.dx / dt, twist.dy / dt, twist.dtheta / dt)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SwerveModuleState {
    pub speed: f64,
    pub angle: Rotation2d,
}

impl SwerveModuleState {
    /// SwerveModuleState::Optimize (2025+, in place).
    pub fn optimize(&mut self, current_angle: Rotation2d) {
        let delta = self.angle - current_angle;
        if delta.degrees().abs() > 90.0 {
            self.speed = -self.speed;
            self.angle = self.angle + Rotation2d::from_degrees(180.0);
        }
    }
    /// SwerveModuleState::CosineScale.
    pub fn cosine_scale(&mut self, current_angle: Rotation2d) {
        self.speed *= (self.angle - current_angle).cos();
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SwerveModulePosition {
    pub distance: f64,
    pub angle: Rotation2d,
}

/// frc::SwerveDriveKinematics<4>.
#[derive(Clone, Debug)]
pub struct SwerveDriveKinematics {
    modules: Vec<Translation2d>,
    headings: Vec<Rotation2d>,
    center: Translation2d,
    /// Inverse kinematics rows for the current centre of rotation: [1, 0, -y], [0, 1, x].
    inverse: Vec<[f64; 3]>,
    /// (A^T A)^-1 A^T for the module locations about the robot centre (forward kinematics).
    forward: Vec<[f64; 3]>,
}

impl SwerveDriveKinematics {
    pub fn new(modules: &[Translation2d]) -> Self {
        let inverse = Self::inverse_rows(modules, Translation2d::default());
        let forward = Self::pseudo_inverse(&inverse);
        Self {
            modules: modules.to_vec(),
            headings: vec![Rotation2d::default(); modules.len()],
            center: Translation2d::default(),
            inverse,
            forward,
        }
    }

    pub fn modules(&self) -> &[Translation2d] {
        &self.modules
    }

    fn inverse_rows(modules: &[Translation2d], center: Translation2d) -> Vec<[f64; 3]> {
        let mut rows = Vec::with_capacity(modules.len() * 2);
        for m in modules {
            rows.push([1.0, 0.0, -m.y + center.y]);
            rows.push([0.0, 1.0, m.x - center.x]);
        }
        rows
    }

    /// Least-squares solve matrix (A^T A)^-1 A^T, stored as its transpose rows (one per A row).
    fn pseudo_inverse(a: &[[f64; 3]]) -> Vec<[f64; 3]> {
        let mut ata = [[0.0; 3]; 3];
        for row in a {
            for i in 0..3 {
                for j in 0..3 {
                    ata[i][j] += row[i] * row[j];
                }
            }
        }
        let inv = invert3(&ata);
        a.iter()
            .map(|row| {
                let mut out = [0.0; 3];
                for (i, o) in out.iter_mut().enumerate() {
                    *o = inv[i][0] * row[0] + inv[i][1] * row[1] + inv[i][2] * row[2];
                }
                out
            })
            .collect()
    }

    /// Solves A x = b in the least-squares sense with the forward matrix.
    fn solve(&self, b: &[f64]) -> [f64; 3] {
        let mut x = [0.0; 3];
        for (row, bi) in self.forward.iter().zip(b) {
            for i in 0..3 {
                x[i] += row[i] * bi;
            }
        }
        x
    }

    /// ToSwerveModuleStates (centre of rotation at the robot's centre unless given).
    pub fn to_swerve_module_states(
        &mut self,
        speeds: ChassisSpeeds,
        center_of_rotation: Translation2d,
    ) -> Vec<SwerveModuleState> {
        if speeds.vx == 0.0 && speeds.vy == 0.0 && speeds.omega == 0.0 {
            return self
                .headings
                .iter()
                .map(|&angle| SwerveModuleState { speed: 0.0, angle })
                .collect();
        }
        if center_of_rotation != self.center {
            self.inverse = Self::inverse_rows(&self.modules, center_of_rotation);
            self.center = center_of_rotation;
        }
        let mut out = Vec::with_capacity(self.modules.len());
        for i in 0..self.modules.len() {
            let rx = self.inverse[2 * i];
            let ry = self.inverse[2 * i + 1];
            let x = rx[0] * speeds.vx + rx[1] * speeds.vy + rx[2] * speeds.omega;
            let y = ry[0] * speeds.vx + ry[1] * speeds.vy + ry[2] * speeds.omega;
            let speed = x.hypot(y);
            let angle = if speed > 1e-6 {
                Rotation2d::from_xy(x, y)
            } else {
                self.headings[i]
            };
            self.headings[i] = angle;
            out.push(SwerveModuleState { speed, angle });
        }
        out
    }

    pub fn to_chassis_speeds(&self, states: &[SwerveModuleState]) -> ChassisSpeeds {
        let mut b = Vec::with_capacity(states.len() * 2);
        for s in states {
            b.push(s.speed * s.angle.cos());
            b.push(s.speed * s.angle.sin());
        }
        let x = self.solve(&b);
        ChassisSpeeds::new(x[0], x[1], x[2])
    }

    /// ToTwist2d(start, end): the robot's motion between two sets of module positions.
    pub fn to_twist2d(
        &self,
        start: &[SwerveModulePosition],
        end: &[SwerveModulePosition],
    ) -> Twist2d {
        let mut b = Vec::with_capacity(end.len() * 2);
        for (s, e) in start.iter().zip(end) {
            let d = e.distance - s.distance;
            b.push(d * e.angle.cos());
            b.push(d * e.angle.sin());
        }
        let x = self.solve(&b);
        Twist2d {
            dx: x[0],
            dy: x[1],
            dtheta: x[2],
        }
    }

    /// DesaturateWheelSpeeds(states, attainableMaxSpeed).
    pub fn desaturate_wheel_speeds(states: &mut [SwerveModuleState], max_speed: f64) {
        let real_max = states.iter().map(|s| s.speed.abs()).fold(0.0, f64::max);
        if real_max > max_speed {
            for s in states.iter_mut() {
                s.speed = s.speed / real_max * max_speed;
            }
        }
    }
}

fn invert3(m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let inv_det = 1.0 / det;
    let mut r = [[0.0; 3]; 3];
    r[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det;
    r[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det;
    r[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det;
    r[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det;
    r[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det;
    r[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det;
    r[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det;
    r[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det;
    r[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det;
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> SwerveDriveKinematics {
        SwerveDriveKinematics::new(&[
            Translation2d::new(0.3, 0.3),
            Translation2d::new(0.3, -0.3),
            Translation2d::new(-0.3, 0.3),
            Translation2d::new(-0.3, -0.3),
        ])
    }

    #[test]
    fn inverse_then_forward() {
        let mut k = square();
        let s = ChassisSpeeds::new(1.0, -0.5, 2.0);
        let states = k.to_swerve_module_states(s, Translation2d::default());
        let back = k.to_chassis_speeds(&states);
        assert!((back.vx - 1.0).abs() < 1e-9);
        assert!((back.vy + 0.5).abs() < 1e-9);
        assert!((back.omega - 2.0).abs() < 1e-9);
    }
}
