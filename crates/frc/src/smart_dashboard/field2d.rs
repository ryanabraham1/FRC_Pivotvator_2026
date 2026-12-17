//! `frc::Field2d` and `frc::FieldObject2d`: robot and object poses on a 2D field view.
//!
//! Each object is a `double[]` topic named after it under the Field2d's table: `[x, y, degrees]`
//! per pose. The robot is the object "Robot" (at the origin until set).

use std::cell::RefCell;
use std::rc::Rc;

use wpimath::Pose2d;

use super::{Sendable, SendableBuilder};
use crate::nt::{DoubleArrayPublisher, NetworkTable};

struct ObjectState {
    name: String,
    poses: Vec<Pose2d>,
    entry: Option<DoubleArrayPublisher>,
}

impl ObjectState {
    /// `FieldObject2d::UpdateEntry`.
    fn update_entry(&mut self, set_default: bool) {
        let Some(entry) = &self.entry else {
            return;
        };
        // (WPILib sends 85+ poses as a raw array; robot code never sends that many.)
        let mut arr = Vec::with_capacity(self.poses.len() * 3);
        for pose in &self.poses {
            let translation = pose.translation();
            arr.push(translation.x);
            arr.push(translation.y);
            arr.push(pose.rotation().degrees());
        }
        if set_default {
            entry.set_default(arr);
        } else {
            entry.set(arr);
        }
    }
}

/// `frc::FieldObject2d`: one named object (a pose or several) on a [`Field2d`]. A cheap handle:
/// clones share the object.
#[derive(Clone)]
pub struct FieldObject2d {
    state: Rc<RefCell<ObjectState>>,
}

impl std::fmt::Debug for FieldObject2d {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = self.state.borrow();
        f.debug_struct("FieldObject2d")
            .field("name", &s.name)
            .field("poses", &s.poses)
            .finish()
    }
}

impl FieldObject2d {
    fn new(name: &str) -> Self {
        FieldObject2d {
            state: Rc::new(RefCell::new(ObjectState {
                name: name.to_string(),
                poses: Vec::new(),
                entry: None,
            })),
        }
    }
    /// The object's name.
    pub fn get_name(&self) -> String {
        self.state.borrow().name.clone()
    }
    /// `SetPose`.
    pub fn set_pose(&self, pose: Pose2d) {
        self.set_poses(&[pose]);
    }
    /// `SetPose(x, y, rotation)`.
    pub fn set_pose_xyr(&self, x: f64, y: f64, rotation: wpimath::Rotation2d) {
        self.set_pose(Pose2d::from_xyr(x, y, rotation));
    }
    /// `GetPose`: the first pose (the origin if none).
    pub fn get_pose(&self) -> Pose2d {
        self.state
            .borrow()
            .poses
            .first()
            .copied()
            .unwrap_or_default()
    }
    /// `SetPoses`.
    pub fn set_poses(&self, poses: &[Pose2d]) {
        let mut s = self.state.borrow_mut();
        s.poses = poses.to_vec();
        s.update_entry(false);
    }
    /// `GetPoses`.
    pub fn get_poses(&self) -> Vec<Pose2d> {
        self.state.borrow().poses.clone()
    }
}

struct FieldState {
    objects: Vec<FieldObject2d>,
    table: Option<NetworkTable>,
}

/// `frc::Field2d`. A cheap handle: clones share the field (and its dashboard table).
#[derive(Clone)]
pub struct Field2d {
    state: Rc<RefCell<FieldState>>,
}

impl Default for Field2d {
    fn default() -> Self {
        Self::new()
    }
}

impl std::fmt::Debug for Field2d {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Field2d")
            .field("objects", &self.state.borrow().objects)
            .finish()
    }
}

impl Field2d {
    /// A field with the robot at the origin.
    pub fn new() -> Self {
        let robot = FieldObject2d::new("Robot");
        robot.set_pose(Pose2d::default());
        Field2d {
            state: Rc::new(RefCell::new(FieldState {
                objects: vec![robot],
                table: None,
            })),
        }
    }
    /// `SetRobotPose`.
    pub fn set_robot_pose(&self, pose: Pose2d) {
        self.get_robot_object().set_pose(pose);
    }
    /// `SetRobotPose(x, y, rotation)`.
    pub fn set_robot_pose_xyr(&self, x: f64, y: f64, rotation: wpimath::Rotation2d) {
        self.get_robot_object().set_pose_xyr(x, y, rotation);
    }
    /// `GetRobotPose`.
    pub fn get_robot_pose(&self) -> Pose2d {
        self.get_robot_object().get_pose()
    }
    /// `GetObject(name)`: the object named `name`, created on first use.
    pub fn get_object(&self, name: &str) -> FieldObject2d {
        let mut s = self.state.borrow_mut();
        if let Some(o) = s.objects.iter().find(|o| o.state.borrow().name == name) {
            return o.clone();
        }
        let obj = FieldObject2d::new(name);
        if let Some(table) = &s.table {
            obj.state.borrow_mut().entry = Some(table.get_double_array_topic(name).publish());
        }
        s.objects.push(obj.clone());
        obj
    }
    /// `GetRobotObject`.
    pub fn get_robot_object(&self) -> FieldObject2d {
        self.state.borrow().objects[0].clone()
    }
}

impl Sendable for Field2d {
    fn init_sendable(&self, builder: &mut SendableBuilder) {
        builder.set_smart_dashboard_type("Field2d");
        let mut s = self.state.borrow_mut();
        let table = builder.get_table().clone();
        for obj in &s.objects {
            let mut o = obj.state.borrow_mut();
            o.entry = Some(table.get_double_array_topic(&o.name).publish());
            o.update_entry(true);
        }
        s.table = Some(table);
    }

    fn sendable_id(&self) -> Option<usize> {
        Some(Rc::as_ptr(&self.state) as usize)
    }
}
