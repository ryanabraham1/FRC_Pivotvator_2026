//! WPILib struct serialization (`wpi::Struct<T>`): fixed-size little-endian packing with a schema
//! string, for the geometry and kinematics types the robot logs. Type strings and schemas are
//! exactly WPILib's, so AdvantageScope decodes them.

use wpimath::{
    ChassisSpeeds, Pose2d, Pose3d, Quaternion, Rotation2d, Rotation3d, SwerveModulePosition,
    SwerveModuleState, Transform2d, Transform3d, Translation2d, Translation3d, Twist2d,
};

/// A type with a WPILib struct serialization.
pub trait WpiStruct: Sized {
    /// The struct name, e.g. "Pose2d" (the type string is "struct:Pose2d").
    const TYPE_NAME: &'static str;
    /// The schema, e.g. "Translation2d translation;Rotation2d rotation".
    const SCHEMA: &'static str;
    /// Packed size in bytes.
    const SIZE: usize;

    /// Appends exactly [`WpiStruct::SIZE`] bytes.
    fn pack(&self, out: &mut Vec<u8>);

    /// Reads a value from the first [`WpiStruct::SIZE`] bytes of `data`.
    fn unpack(data: &[u8]) -> Self;

    /// Calls `f(type_string, schema)` for each struct type this one contains (and, recursively,
    /// the types those contain), as `Struct<T>::ForEachNested`.
    fn for_each_nested(_f: &mut dyn FnMut(&str, &str)) {}

    /// "struct:<Name>".
    fn type_string() -> String {
        format!("struct:{}", Self::TYPE_NAME)
    }
}

/// Calls `f` for every schema `T` needs: the nested types first, then `T` itself
/// (`wpi::ForEachStructSchema`).
pub fn for_each_struct_schema<T: WpiStruct>(f: &mut dyn FnMut(&str, &str)) {
    T::for_each_nested(f);
    f(&T::type_string(), T::SCHEMA);
}

/// Packs a slice back to back (a "struct:Name[]" value).
pub fn pack_array<T: WpiStruct>(values: &[T], out: &mut Vec<u8>) {
    for v in values {
        v.pack(out);
    }
}

/// Unpacks a "struct:Name[]" value (trailing partial bytes are ignored).
// `T::SIZE` is an associated const, which `as_chunks` can't take as its const parameter.
#[allow(clippy::chunks_exact_to_as_chunks)]
pub fn unpack_array<T: WpiStruct>(data: &[u8]) -> Vec<T> {
    data.chunks_exact(T::SIZE).map(T::unpack).collect()
}

fn f64_at(data: &[u8], index: usize) -> f64 {
    let start = index * 8;
    f64::from_le_bytes(data[start..start + 8].try_into().expect("8 bytes"))
}

fn put(out: &mut Vec<u8>, v: f64) {
    out.extend_from_slice(&v.to_le_bytes());
}

impl WpiStruct for Translation2d {
    const TYPE_NAME: &'static str = "Translation2d";
    const SCHEMA: &'static str = "double x;double y";
    const SIZE: usize = 16;
    fn pack(&self, out: &mut Vec<u8>) {
        put(out, self.x);
        put(out, self.y);
    }
    fn unpack(data: &[u8]) -> Self {
        Translation2d::new(f64_at(data, 0), f64_at(data, 1))
    }
}

impl WpiStruct for Rotation2d {
    const TYPE_NAME: &'static str = "Rotation2d";
    const SCHEMA: &'static str = "double value";
    const SIZE: usize = 8;
    fn pack(&self, out: &mut Vec<u8>) {
        put(out, self.radians());
    }
    fn unpack(data: &[u8]) -> Self {
        Rotation2d::from_radians(f64_at(data, 0))
    }
}

impl WpiStruct for Pose2d {
    const TYPE_NAME: &'static str = "Pose2d";
    const SCHEMA: &'static str = "Translation2d translation;Rotation2d rotation";
    const SIZE: usize = 24;
    fn pack(&self, out: &mut Vec<u8>) {
        self.translation.pack(out);
        self.rotation.pack(out);
    }
    fn unpack(data: &[u8]) -> Self {
        Pose2d::new(Translation2d::unpack(data), Rotation2d::unpack(&data[16..]))
    }
    fn for_each_nested(f: &mut dyn FnMut(&str, &str)) {
        for_each_struct_schema::<Translation2d>(f);
        for_each_struct_schema::<Rotation2d>(f);
    }
}

impl WpiStruct for Transform2d {
    const TYPE_NAME: &'static str = "Transform2d";
    const SCHEMA: &'static str = "Translation2d translation;Rotation2d rotation";
    const SIZE: usize = 24;
    fn pack(&self, out: &mut Vec<u8>) {
        self.translation.pack(out);
        self.rotation.pack(out);
    }
    fn unpack(data: &[u8]) -> Self {
        Transform2d::new(Translation2d::unpack(data), Rotation2d::unpack(&data[16..]))
    }
    fn for_each_nested(f: &mut dyn FnMut(&str, &str)) {
        for_each_struct_schema::<Translation2d>(f);
        for_each_struct_schema::<Rotation2d>(f);
    }
}

impl WpiStruct for Twist2d {
    const TYPE_NAME: &'static str = "Twist2d";
    const SCHEMA: &'static str = "double dx;double dy;double dtheta";
    const SIZE: usize = 24;
    fn pack(&self, out: &mut Vec<u8>) {
        put(out, self.dx);
        put(out, self.dy);
        put(out, self.dtheta);
    }
    fn unpack(data: &[u8]) -> Self {
        Twist2d {
            dx: f64_at(data, 0),
            dy: f64_at(data, 1),
            dtheta: f64_at(data, 2),
        }
    }
}

impl WpiStruct for ChassisSpeeds {
    const TYPE_NAME: &'static str = "ChassisSpeeds";
    const SCHEMA: &'static str = "double vx;double vy;double omega";
    const SIZE: usize = 24;
    fn pack(&self, out: &mut Vec<u8>) {
        put(out, self.vx);
        put(out, self.vy);
        put(out, self.omega);
    }
    fn unpack(data: &[u8]) -> Self {
        ChassisSpeeds::new(f64_at(data, 0), f64_at(data, 1), f64_at(data, 2))
    }
}

impl WpiStruct for SwerveModuleState {
    const TYPE_NAME: &'static str = "SwerveModuleState";
    const SCHEMA: &'static str = "double speed;Rotation2d angle";
    const SIZE: usize = 16;
    fn pack(&self, out: &mut Vec<u8>) {
        put(out, self.speed);
        self.angle.pack(out);
    }
    fn unpack(data: &[u8]) -> Self {
        SwerveModuleState {
            speed: f64_at(data, 0),
            angle: Rotation2d::unpack(&data[8..]),
        }
    }
    fn for_each_nested(f: &mut dyn FnMut(&str, &str)) {
        for_each_struct_schema::<Rotation2d>(f);
    }
}

impl WpiStruct for SwerveModulePosition {
    const TYPE_NAME: &'static str = "SwerveModulePosition";
    const SCHEMA: &'static str = "double distance;Rotation2d angle";
    const SIZE: usize = 16;
    fn pack(&self, out: &mut Vec<u8>) {
        put(out, self.distance);
        self.angle.pack(out);
    }
    fn unpack(data: &[u8]) -> Self {
        SwerveModulePosition {
            distance: f64_at(data, 0),
            angle: Rotation2d::unpack(&data[8..]),
        }
    }
    fn for_each_nested(f: &mut dyn FnMut(&str, &str)) {
        for_each_struct_schema::<Rotation2d>(f);
    }
}

impl WpiStruct for Translation3d {
    const TYPE_NAME: &'static str = "Translation3d";
    const SCHEMA: &'static str = "double x;double y;double z";
    const SIZE: usize = 24;
    fn pack(&self, out: &mut Vec<u8>) {
        put(out, self.x);
        put(out, self.y);
        put(out, self.z);
    }
    fn unpack(data: &[u8]) -> Self {
        Translation3d::new(f64_at(data, 0), f64_at(data, 1), f64_at(data, 2))
    }
}

impl WpiStruct for Quaternion {
    const TYPE_NAME: &'static str = "Quaternion";
    const SCHEMA: &'static str = "double w;double x;double y;double z";
    const SIZE: usize = 32;
    fn pack(&self, out: &mut Vec<u8>) {
        put(out, self.w);
        put(out, self.x);
        put(out, self.y);
        put(out, self.z);
    }
    fn unpack(data: &[u8]) -> Self {
        Quaternion::new(
            f64_at(data, 0),
            f64_at(data, 1),
            f64_at(data, 2),
            f64_at(data, 3),
        )
    }
}

impl WpiStruct for Rotation3d {
    const TYPE_NAME: &'static str = "Rotation3d";
    const SCHEMA: &'static str = "Quaternion q";
    const SIZE: usize = 32;
    fn pack(&self, out: &mut Vec<u8>) {
        self.quaternion().pack(out);
    }
    fn unpack(data: &[u8]) -> Self {
        Rotation3d::from_quaternion(Quaternion::unpack(data))
    }
    fn for_each_nested(f: &mut dyn FnMut(&str, &str)) {
        for_each_struct_schema::<Quaternion>(f);
    }
}

impl WpiStruct for Pose3d {
    const TYPE_NAME: &'static str = "Pose3d";
    const SCHEMA: &'static str = "Translation3d translation;Rotation3d rotation";
    const SIZE: usize = 56;
    fn pack(&self, out: &mut Vec<u8>) {
        self.translation.pack(out);
        self.rotation.pack(out);
    }
    fn unpack(data: &[u8]) -> Self {
        Pose3d::new(Translation3d::unpack(data), Rotation3d::unpack(&data[24..]))
    }
    fn for_each_nested(f: &mut dyn FnMut(&str, &str)) {
        for_each_struct_schema::<Translation3d>(f);
        for_each_struct_schema::<Rotation3d>(f);
    }
}

impl WpiStruct for Transform3d {
    const TYPE_NAME: &'static str = "Transform3d";
    const SCHEMA: &'static str = "Translation3d translation;Rotation3d rotation";
    const SIZE: usize = 56;
    fn pack(&self, out: &mut Vec<u8>) {
        self.translation.pack(out);
        self.rotation.pack(out);
    }
    fn unpack(data: &[u8]) -> Self {
        Transform3d::new(Translation3d::unpack(data), Rotation3d::unpack(&data[24..]))
    }
    fn for_each_nested(f: &mut dyn FnMut(&str, &str)) {
        for_each_struct_schema::<Translation3d>(f);
        for_each_struct_schema::<Rotation3d>(f);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pose2d_schemas_come_nested_first() {
        let mut seen = Vec::new();
        for_each_struct_schema::<Pose2d>(&mut |t, s| seen.push((t.to_string(), s.to_string())));
        assert_eq!(
            seen,
            vec![
                ("struct:Translation2d".into(), "double x;double y".into()),
                ("struct:Rotation2d".into(), "double value".into()),
                (
                    "struct:Pose2d".into(),
                    "Translation2d translation;Rotation2d rotation".into()
                ),
            ]
        );
    }

    #[test]
    fn pose3d_round_trips() {
        let p = Pose3d::new(
            Translation3d::new(1.0, -2.0, 0.5),
            Rotation3d::new(0.1, -0.2, 2.0),
        );
        let mut buf = Vec::new();
        p.pack(&mut buf);
        assert_eq!(buf.len(), Pose3d::SIZE);
        let q = Pose3d::unpack(&buf);
        assert_eq!(q.translation, p.translation);
        let (a, b) = (p.rotation.quaternion(), q.rotation.quaternion());
        assert!((a.w - b.w).abs() < 1e-15 && (a.z - b.z).abs() < 1e-15);
    }

    #[test]
    fn rotation2d_keeps_its_unwrapped_value() {
        let mut buf = Vec::new();
        Rotation2d::from_radians(7.0).pack(&mut buf);
        assert_eq!(Rotation2d::unpack(&buf).radians(), 7.0);
    }
}
