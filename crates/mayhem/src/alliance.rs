//! Alliance/side variants of an exported blue-origin routine (`mayhem/alliance.hpp`).

use crate::auto_runner::{AutoNode, RoutineInfo, RoutineView};
use crate::pose_controller::{wrap, Goal, MarkerKind, MarkerTrigger, PathMarker, Pose};
use std::borrow::Cow;

/// None: unchanged. Flip: rotate the field 180 degrees about its center (opposite
/// alliance on a rotationally symmetric field; flip_pose). Mirror: reflect across the
/// long centerline y = width/2 (left/right variant; mirror_pose). MirrorLength: reflect
/// across the midfield line x = length/2 (opposite alliance on a mirror-symmetric field).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FieldTransform {
    #[default]
    None,
    Flip,
    Mirror,
    MirrorLength,
}

pub fn transform_heading(heading: f64, t: FieldTransform) -> f64 {
    const PI: f64 = std::f64::consts::PI;
    match t {
        FieldTransform::Flip => wrap(heading + PI),
        FieldTransform::Mirror => wrap(-heading),
        FieldTransform::MirrorLength => wrap(PI - heading),
        FieldTransform::None => heading,
    }
}

/// C++ `TransformPoint(double& x, double& y, ...)`.
pub fn transform_point(
    x: &mut f64,
    y: &mut f64,
    t: FieldTransform,
    field_length: f64,
    field_width: f64,
) {
    if t == FieldTransform::Flip || t == FieldTransform::MirrorLength {
        *x = field_length - *x;
    }
    if t == FieldTransform::Flip || t == FieldTransform::Mirror {
        *y = field_width - *y;
    }
}

pub fn transform_pose(
    mut pose: Pose,
    t: FieldTransform,
    field_length: f64,
    field_width: f64,
) -> Pose {
    transform_point(&mut pose.x, &mut pose.y, t, field_length, field_width);
    pose.heading = transform_heading(pose.heading, t);
    pose
}

/// Every field-frame quantity of a goal: pose, PointAt aim point. Marker headings are
/// stored separately (see AllianceRoutine); the markers are left untouched.
pub fn transform_goal(
    mut goal: Goal,
    t: FieldTransform,
    field_length: f64,
    field_width: f64,
) -> Goal {
    goal.pose = transform_pose(goal.pose, t, field_length, field_width);
    transform_point(
        &mut goal.aim_x,
        &mut goal.aim_y,
        t,
        field_length,
        field_width,
    );
    goal
}

/// C++ `TransformMarker(marker, t)`: rotation-marker headings only.
pub fn transform_marker(mut marker: PathMarker, t: FieldTransform) -> PathMarker {
    if marker.kind == MarkerKind::Rotation {
        marker.heading = transform_heading(marker.heading, t);
    }
    marker
}

/// C++ `TransformMarker(marker, t, length, width)`: also moves the field point of a
/// PointDistance event marker.
pub fn transform_marker_on_field(
    marker: PathMarker,
    t: FieldTransform,
    field_length: f64,
    field_width: f64,
) -> PathMarker {
    let mut marker = transform_marker(marker, t);
    if marker.trigger == MarkerTrigger::PointDistance {
        transform_point(&mut marker.x, &mut marker.y, t, field_length, field_width);
    }
    marker
}

/// Owns transformed copies of a routine's nodes and path markers and exposes them as a
/// RoutineView. Construct once at startup (allocates); call apply() when the alliance
/// is known (e.g. autonomousInit), then start the runner. apply() reuses its storage and
/// always re-derives from the blue source, so repeated calls do not accumulate. Fields
/// covered: goal pose x/y/heading, aim_x/aim_y, rotation-marker headings, event-marker field
/// points, start pose, preview.
/// Transitions, guards, actions, event markers, tolerances and limits are unchanged.
/// Never transform measured odometry; it is already in the blue-origin field frame.
pub struct AllianceRoutine<'a> {
    blue: RoutineView<'a>,
    start: Pose,
    length: f64,
    width: f64,
    transform: FieldTransform,
    nodes: Vec<AutoNode>,
    preview_source: Option<&'a [Pose]>,
    preview: Vec<Pose>,
}

impl<'a> AllianceRoutine<'a> {
    /// C++ `AllianceRoutine(RoutineView blue, length, width, transform, blueStart)`.
    pub fn new(
        blue: RoutineView<'a>,
        field_length: f64,
        field_width: f64,
        transform: FieldTransform,
        blue_start: Pose,
    ) -> Self {
        let nodes = blue.nodes.to_vec();
        let mut routine = AllianceRoutine {
            blue,
            start: blue_start,
            length: field_length,
            width: field_width,
            transform: FieldTransform::None,
            nodes,
            preview_source: None,
            preview: Vec::new(),
        };
        routine.apply(transform);
        routine
    }
    /// C++ `AllianceRoutine(const RoutineInfo& blue, length, width, transform)`.
    pub fn from_info(
        blue: &RoutineInfo<'a>,
        field_length: f64,
        field_width: f64,
        transform: FieldTransform,
    ) -> Self {
        let mut routine = Self::new(
            blue.routine.clone(),
            field_length,
            field_width,
            FieldTransform::None,
            blue.start_pose,
        );
        if !blue.preview.is_empty() {
            routine.preview_source = Some(blue.preview);
            routine.preview = blue.preview.to_vec();
        }
        routine.apply(transform);
        routine
    }

    /// Returns false (and applies None) for a mirror/flip without finite positive field size.
    pub fn apply(&mut self, transform: FieldTransform) -> bool {
        let sized = self.length.is_finite()
            && self.width.is_finite()
            && self.length > 0.0
            && self.width > 0.0;
        let ok = transform == FieldTransform::None || sized;
        let transform = if ok { transform } else { FieldTransform::None };
        self.transform = transform;
        let (length, width) = (self.length, self.width);
        for (node, source) in self.nodes.iter_mut().zip(self.blue.nodes.iter()) {
            // Reuse this node's marker storage (no allocation after the first apply).
            let mut markers = match std::mem::take(&mut node.goal.markers) {
                Cow::Owned(v) => v,
                Cow::Borrowed(_) => Vec::new(),
            };
            *node = AutoNode {
                goal: transform_goal(
                    Goal {
                        markers: Cow::Borrowed(&[]),
                        ..source.goal.clone()
                    },
                    transform,
                    length,
                    width,
                ),
                ..source.clone()
            };
            if !source.goal.markers.is_empty() {
                markers.clear();
                markers.extend(
                    source
                        .goal
                        .markers
                        .iter()
                        .map(|m| transform_marker_on_field(*m, transform, length, width)),
                );
                node.goal.markers = Cow::Owned(markers);
            }
        }
        if let Some(source) = self.preview_source {
            for (p, s) in self.preview.iter_mut().zip(source.iter()) {
                *p = transform_pose(*s, transform, length, width);
            }
        }
        ok
    }
    pub fn transform(&self) -> FieldTransform {
        self.transform
    }
    /// The transformed routine, borrowing this object's nodes.
    pub fn view(&self) -> RoutineView<'_> {
        RoutineView {
            id: self.blue.id,
            initial: self.blue.initial,
            nodes: Cow::Borrowed(&self.nodes),
            transitions: self.blue.transitions,
            signals: self.blue.signals,
        }
    }
    /// Rust addition: the transformed routine owning a copy of the nodes, for a runner that
    /// outlives this borrow (AutoRunner::set_routine). Allocates.
    pub fn owned_view(&self) -> RoutineView<'a> {
        RoutineView {
            id: self.blue.id,
            initial: self.blue.initial,
            nodes: Cow::Owned(self.nodes.clone()),
            transitions: self.blue.transitions,
            signals: self.blue.signals,
        }
    }
    /// The routine's start pose (when constructed from RoutineInfo or given one), transformed.
    pub fn start_pose(&self) -> Pose {
        self.resolve(self.start)
    }
    /// Transform any other blue-origin pose (preview points, targets) the same way.
    pub fn resolve(&self, blue: Pose) -> Pose {
        transform_pose(blue, self.transform, self.length, self.width)
    }
    /// The exported path preview (RoutineInfo::preview: the poses the editor's path-only
    /// playback drives through, about every 0.1 m), transformed. Empty for a RoutineView
    /// without one.
    pub fn preview(&self) -> &[Pose] {
        &self.preview
    }
    pub fn blue(&self) -> &RoutineView<'a> {
        &self.blue
    }
}

/// A routine's exported path preview for one alliance/side, e.g. to draw the selected auto on a
/// Field2d while disabled. Allocates; empty when the header has no preview.
pub fn preview_path(
    routine: &RoutineInfo,
    transform: FieldTransform,
    field_length: f64,
    field_width: f64,
) -> Vec<Pose> {
    routine
        .preview
        .iter()
        .map(|p| transform_pose(*p, transform, field_length, field_width))
        .collect()
}
