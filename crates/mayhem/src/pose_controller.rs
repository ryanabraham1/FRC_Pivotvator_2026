//! Path follower and single-pose controller (`mayhem/pose_controller.hpp`).
//!
//! Portions ported from BLine-Lib (https://github.com/edanliahovetsky/BLine-Lib):
//!
//! BSD 3-Clause License
//!
//! Copyright (c) 2025, Edan Liahovetsky
//! Copyright (c) 2025, Rebel Robotics (FRC 2638)
//!
//! Redistribution and use in source and binary forms, with or without
//! modification, are permitted provided that the following conditions are met:
//!
//! 1. Redistributions of source code must retain the above copyright notice, this
//!    list of conditions and the following disclaimer.
//!
//! 2. Redistributions in binary form must reproduce the above copyright notice,
//!    this list of conditions and the following disclaimer in the documentation
//!    and/or other materials provided with the distribution.
//!
//! 3. Neither the name of the copyright holder nor the names of its
//!    contributors may be used to endorse or promote products derived from
//!    this software without specific prior written permission.
//!
//! THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
//! AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//! IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
//! DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
//! FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
//! DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
//! SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
//! CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
//! OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
//! OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

use std::borrow::Cow;

/// C++ `std::min(a, b)`: `(b < a) ? b : a` (differs from `f64::min` on NaN).
#[inline]
pub(crate) fn cmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
/// C++ `std::max(a, b)`: `(a < b) ? b : a` (differs from `f64::max` on NaN).
#[inline]
pub(crate) fn cmax(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}
/// C++ `std::clamp(v, lo, hi)`: `v < lo ? lo : hi < v ? hi : v` (never panics).
#[inline]
pub(crate) fn cclamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if hi < v {
        hi
    } else {
        v
    }
}

/// All values use meters, radians, seconds; velocities are field-relative.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub heading: f64,
}

/// Field-relative velocity (m/s, rad/s).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Velocity {
    pub vx: f64,
    pub vy: f64,
    pub omega: f64,
}

/// Limits and gains of the path follower.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Constraints {
    // BLine-Lib defaults: 4.5 m/s, 12 m/s^2, 720 deg/s, 1500 deg/s^2; README gains 5 / 3.
    pub max_velocity: f64,
    pub max_acceleration: f64,
    pub max_angular_velocity: f64,
    pub max_angular_acceleration: f64,
    pub translation_kp: f64,
    pub rotation_kp: f64,
    // Default intermediate handoff radius, cross-track gain, and speed floor (0 = off).
    pub handoff_radius: f64,
    pub cross_track_kp: f64,
    pub min_velocity: f64,
    /// Slow down before a slower step ahead (speed <= sqrt(cap^2 + 2 a d), d = distance to
    /// its handoff point) instead of after its handoff. Needs per-anchor caps; off = BLine.
    pub anticipate_speed_caps: bool,
    /// Braking profile for the end of a path (0 = off, the BLine P law alone): while the path
    /// ends ahead, speed <= sqrt(2 * stop_deceleration * room), room = remaining distance less
    /// (stop_lag + dt) * the measured speed toward the target. Set stop_deceleration to what the
    /// robot can really brake at (at most max_acceleration) and stop_lag to the drivetrain's
    /// velocity-loop lag in seconds. AutoRunner::set_stop_deceleration supplies a live limit.
    pub stop_deceleration: f64,
    pub stop_lag: f64,
}

impl Constraints {
    /// The C++ member initializers.
    pub const DEFAULT: Constraints = Constraints {
        max_velocity: 4.5,
        max_acceleration: 12.0,
        max_angular_velocity: 12.566370614359172,
        max_angular_acceleration: 26.17993877991494, // C++ 26.179938779914941 (same f64)
        translation_kp: 5.0,
        rotation_kp: 3.0,
        handoff_radius: 0.45,
        cross_track_kp: 2.0,
        min_velocity: 0.0,
        anticipate_speed_caps: false,
        stop_deceleration: 0.0,
        stop_lag: 0.0,
    };
}
impl Default for Constraints {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// How the follower steers the heading toward a goal.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum HeadingMode {
    #[default]
    Fixed,
    PointAt,
    Motion,
    Free,
}

/// A rotation target or an event trigger on a path.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MarkerKind {
    Rotation,
    #[default]
    Event,
}

/// When an event marker fires: at projected progress t (default), within `distance` of its
/// step's goal (GoalDistance), or within `distance` of the field point (x, y) (PointDistance).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MarkerTrigger {
    #[default]
    Progress,
    GoalDistance,
    PointDistance,
}

/// Rotation target or event trigger on the segment leading into its anchor,
/// placed by projected progress t in [0, 1]. Progress event markers fire in list order (one
/// waits for those before it); an event marker with a distance trigger fires on its own, by
/// distance instead of t (first 64 markers of a step). `hold` (AutoRunner): the
/// bound action is begun at the marker and ticked every loop until it succeeds or the step
/// exits (a `during` action started at the marker), instead of only running its `begin`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathMarker {
    pub kind: MarkerKind,
    pub t: f64,
    pub heading: f64,
    pub key: &'static str,
    pub profiled: bool,
    pub trigger: MarkerTrigger,
    pub distance: f64,
    pub x: f64,
    pub y: f64,
    pub hold: bool,
}

impl PathMarker {
    /// The C++ member initializers.
    pub const DEFAULT: PathMarker = PathMarker {
        kind: MarkerKind::Event,
        t: 0.5,
        heading: 0.0,
        key: "",
        profiled: true,
        trigger: MarkerTrigger::Progress,
        distance: 0.0,
        x: 0.0,
        y: 0.0,
        hold: false,
    };
}
impl Default for PathMarker {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Whether an event marker's trigger is met at `progress` along its segment, `goal_distance`
/// from its step's goal, with the robot at (`x`, `y`).
pub fn marker_passed(m: &PathMarker, progress: f64, goal_distance: f64, x: f64, y: f64) -> bool {
    if m.trigger == MarkerTrigger::GoalDistance {
        return goal_distance <= m.distance;
    }
    if m.trigger == MarkerTrigger::PointDistance {
        return (m.x - x).hypot(m.y - y) <= m.distance;
    }
    m.t <= progress
}

/// A pose to drive to (or through), its tolerances, heading mode and path markers.
#[derive(Clone, Debug, PartialEq)]
pub struct Goal {
    pub pose: Pose,
    pub translation_tolerance: f64,
    pub rotation_tolerance: f64,
    pub velocity_tolerance: f64,
    pub settle_time: f64,
    pub handoff_radius: f64,
    pub heading_mode: HeadingMode,
    pub aim_x: f64,
    pub aim_y: f64,
    pub stop: bool,
    pub projected_handoff: bool,
    pub profiled: bool,
    /// C++ `markers`/`markerCount`. Borrowed for generated data; AllianceRoutine owns
    /// transformed copies.
    pub markers: Cow<'static, [PathMarker]>,
    /// Radians added to the Motion or PointAt heading (pi: face backward while moving).
    pub heading_offset: f64,
}

impl Goal {
    /// The C++ member initializers.
    pub const DEFAULT: Goal = Goal {
        pose: Pose {
            x: 0.0,
            y: 0.0,
            heading: 0.0,
        },
        translation_tolerance: 0.03,
        rotation_tolerance: 0.03490658503988659,
        velocity_tolerance: 0.15,
        settle_time: 0.0,
        handoff_radius: 0.0,
        heading_mode: HeadingMode::Fixed,
        aim_x: 0.0,
        aim_y: 0.0,
        stop: false,
        projected_handoff: false,
        profiled: true,
        markers: Cow::Borrowed(&[]),
        heading_offset: 0.0,
    };
    /// C++ `Goal{{x, y, heading}}`: the defaults at `pose`.
    pub fn at(pose: Pose) -> Goal {
        Goal {
            pose,
            ..Goal::DEFAULT
        }
    }
}
impl Default for Goal {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// The follower's memory between ticks of one path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlState {
    pub previous: Velocity,
    pub settled: f64,
    pub sx: f64,
    pub sy: f64,
    pub rot_heading: f64,
    pub rot_remaining: f64,
    pub events: usize,
    pub started: bool,
    pub accepted_remaining: f64,
    /// Distance-triggered event markers of the active anchor already fired (bit i = marker i).
    pub distance_fired: u64,
}
impl Default for ControlState {
    fn default() -> Self {
        ControlState {
            previous: Velocity::default(),
            settled: 0.0,
            sx: 0.0,
            sy: 0.0,
            rot_heading: 0.0,
            rot_remaining: f64::NAN,
            events: 0,
            started: false,
            accepted_remaining: f64::INFINITY,
            distance_fired: 0,
        }
    }
}

/// One follower tick's output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlResult {
    pub command: Velocity,
    pub reached: bool,
    pub valid: bool,
    pub handoff: bool,
    /// Markers [events_begin, events_end) of the active anchor were passed this tick: its
    /// progress-triggered event markers fired (other markers in the range did not).
    pub events_begin: usize,
    pub events_end: usize,
    pub progress: f64,
    pub remaining: f64,
    /// Distance to the active anchor, and |heading error| against the heading the
    /// follower is steering to this tick (PointAt, Motion, markers included).
    pub translation_error: f64,
    pub rotation_error: f64,
    /// Distance-triggered event markers of the active anchor that fired this tick (bit i =
    /// marker i).
    pub distance_events: u64,
}
impl Default for ControlResult {
    fn default() -> Self {
        ControlResult {
            command: Velocity::default(),
            reached: false,
            valid: true,
            handoff: false,
            events_begin: 0,
            events_end: 0,
            progress: 0.0,
            remaining: 0.0,
            translation_error: 0.0,
            rotation_error: 0.0,
            distance_events: 0,
        }
    }
}

/// The angle in (-pi, pi]: `atan2(sin a, cos a)`.
pub fn wrap(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

/// Path follower ported from BLine-Lib's FollowPath, RotationProgress and ChassisRateLimiter
/// (BSD 3-Clause, Copyright (c) 2025 Edan Liahovetsky and Rebel Robotics (FRC 2638); see
/// THIRD_PARTY_NOTICES.md). Mirrors follow() in app/src/suite/core/runtime.ts.
/// anchors[0] is the active translation target; `final_` means anchors[count-1] ends the
/// path. No scheduler, vendor, network, file IO, allocation, or agent dependency.
/// A dt above max_dt() (a loop overrun) is integrated as max_dt() instead of failing.
#[derive(Clone, Debug)]
pub struct PathFollower {
    state: ControlState,
    max_dt: f64,
}

impl Default for PathFollower {
    fn default() -> Self {
        PathFollower {
            state: ControlState::default(),
            max_dt: Self::DEFAULT_MAX_DT,
        }
    }
}

impl PathFollower {
    pub const DEFAULT_MAX_DT: f64 = 0.1;
    /// Below this distance to the target, Motion heading follows the segment direction.
    pub const MOTION_MIN_DISTANCE: f64 = 0.1;

    pub fn new() -> Self {
        Self::default()
    }
    /// Ignored unless finite and positive.
    pub fn set_max_dt(&mut self, max_dt: f64) {
        if max_dt.is_finite() && max_dt > 0.0 {
            self.max_dt = max_dt;
        }
    }
    pub fn max_dt(&self) -> f64 {
        self.max_dt
    }
    pub fn reset(&mut self, pose: Pose, measured: Velocity) {
        self.state = ControlState {
            previous: measured,
            settled: 0.0,
            sx: pose.x,
            sy: pose.y,
            rot_heading: pose.heading,
            rot_remaining: f64::NAN,
            events: 0,
            started: true,
            accepted_remaining: f64::INFINITY,
            distance_fired: 0,
        };
    }

    /// `caps` (optional, one per anchor): max velocity of the step owning each anchor; used
    /// only with c.anticipate_speed_caps.
    #[allow(clippy::too_many_arguments)]
    pub fn calculate(
        &mut self,
        pose: Pose,
        measured: Velocity,
        anchors: &[&Goal],
        final_: bool,
        c: &Constraints,
        dt: f64,
        caps: Option<&[f64]>,
    ) -> ControlResult {
        let count = anchors.len();
        if count == 0 {
            return self.invalid();
        }
        if !self.state.started {
            self.reset(pose, self.state.previous);
        }
        let t_goal: &Goal = anchors[0];
        let s = &self.state;
        let nums = [
            pose.x,
            pose.y,
            pose.heading,
            measured.vx,
            measured.vy,
            measured.omega,
            s.previous.vx,
            s.previous.vy,
            s.previous.omega,
            s.settled,
            s.sx,
            s.sy,
            dt,
            c.max_velocity,
            c.max_acceleration,
            c.max_angular_velocity,
            c.max_angular_acceleration,
            c.translation_kp,
            c.rotation_kp,
            c.handoff_radius,
            c.cross_track_kp,
            c.min_velocity,
            c.stop_deceleration,
            c.stop_lag,
        ];
        if nums.iter().any(|v| !v.is_finite()) {
            return self.invalid();
        }
        if dt <= 0.0
            || c.max_velocity <= 0.0
            || c.max_acceleration <= 0.0
            || c.max_angular_velocity <= 0.0
            || c.max_angular_acceleration <= 0.0
            || c.translation_kp <= 0.0
            || c.rotation_kp <= 0.0
            || c.handoff_radius <= 0.0
            || c.cross_track_kp <= 0.0
            || c.min_velocity < 0.0
            || c.stop_deceleration < 0.0
            || c.stop_lag < 0.0
        {
            return self.invalid();
        }
        let dt = cmin(dt, self.max_dt);
        for g in anchors {
            let gv = [
                g.pose.x,
                g.pose.y,
                g.pose.heading,
                g.translation_tolerance,
                g.rotation_tolerance,
                g.velocity_tolerance,
                g.settle_time,
                g.handoff_radius,
                g.heading_offset,
            ];
            if gv.iter().any(|v| !v.is_finite()) {
                return self.invalid();
            }
            if g.translation_tolerance <= 0.0
                || g.rotation_tolerance <= 0.0
                || g.velocity_tolerance <= 0.0
                || g.settle_time < 0.0
                || g.handoff_radius < 0.0
                || (g.heading_mode == HeadingMode::PointAt
                    && (!g.aim_x.is_finite() || !g.aim_y.is_finite()))
            {
                return self.invalid();
            }
            for (m, mk) in g.markers.iter().enumerate() {
                if !mk.t.is_finite()
                    || (mk.kind == MarkerKind::Rotation && !mk.heading.is_finite())
                    || (mk.trigger != MarkerTrigger::Progress
                        && !(m < 64
                            && mk.distance.is_finite()
                            && mk.distance >= 0.0
                            && mk.x.is_finite()
                            && mk.y.is_finite()))
                {
                    return self.invalid();
                }
            }
        }
        let t_markers: &[PathMarker] = &t_goal.markers;
        let (sx, sy) = (self.state.sx, self.state.sy);
        let seg_x = t_goal.pose.x - sx;
        let seg_y = t_goal.pose.y - sy;
        let l = seg_x.hypot(seg_y);
        let ux = if l > 1e-9 { seg_x / l } else { 0.0 };
        let uy = if l > 1e-9 { seg_y / l } else { 0.0 };
        let rx = pose.x - sx;
        let ry = pose.y - sy;
        let progress = if l > 1e-9 {
            cclamp((rx * ux + ry * uy) / l, 0.0, 1.0)
        } else {
            1.0
        };
        let cross_track = if l > 1e-9 { ux * ry - uy * rx } else { 0.0 };
        let dx = t_goal.pose.x - pose.x;
        let dy = t_goal.pose.y - pose.y;
        let distance = dx.hypot(dy);
        let mut tail = 0.0;
        for i in 1..count {
            tail += (anchors[i].pose.x - anchors[i - 1].pose.x)
                .hypot(anchors[i].pose.y - anchors[i - 1].pose.y);
        }
        let is_final = final_ && count == 1;
        let remaining = if final_ {
            distance + tail
        } else {
            f64::INFINITY
        };
        let along = (1.0 - progress) * l + tail;
        let radius = if t_goal.handoff_radius > 0.0 {
            t_goal.handoff_radius
        } else {
            c.handoff_radius
        };
        let handoff = !is_final
            && (l <= 1e-9
                || distance <= radius
                || (t_goal.projected_handoff
                    && l > 1e-9
                    && progress >= cclamp(1.0 - radius / l, 0.0, 1.0)));
        let mut out = ControlResult {
            progress,
            remaining,
            events_begin: self.state.events,
            ..ControlResult::default()
        };
        let mut events = self.state.events;
        while events < t_markers.len() {
            let mk = &t_markers[events];
            if mk.kind == MarkerKind::Event
                && !handoff
                && mk.trigger == MarkerTrigger::Progress
                && mk.t > progress
            {
                break;
            }
            events += 1;
        }
        out.events_end = events;
        let mut distance_fired = self.state.distance_fired;
        for (m, mk) in t_markers.iter().enumerate().take(64) {
            let bit = 1u64 << m;
            if mk.kind != MarkerKind::Event
                || mk.trigger == MarkerTrigger::Progress
                || (distance_fired & bit) != 0
            {
                continue;
            }
            if handoff || marker_passed(mk, progress, distance, pose.x, pose.y) {
                distance_fired |= bit;
                out.distance_events |= bit;
            }
        }
        let progress_along = cmin(along, self.state.accepted_remaining);
        let mut from_heading = self.state.rot_heading;
        let mut from_remaining = if self.state.rot_remaining.is_finite() {
            self.state.rot_remaining
        } else {
            along
        };
        for mk in t_markers {
            if mk.kind == MarkerKind::Rotation && mk.t <= progress {
                from_heading = mk.heading;
                from_remaining = (1.0 - mk.t) * l + tail;
            }
        }
        let mut have_next = false;
        let mut next_heading = 0.0;
        let mut next_remaining = 0.0;
        let mut next_profiled = true;
        {
            let mut seg_start_x = sx;
            let mut seg_start_y = sy;
            let mut after = tail + l;
            let mut i = 0;
            while i < count && !have_next {
                let g: &Goal = anchors[i];
                let len = if i == 0 {
                    l
                } else {
                    (g.pose.x - seg_start_x).hypot(g.pose.y - seg_start_y)
                };
                after -= len;
                for mk in g.markers.iter() {
                    if mk.kind == MarkerKind::Rotation && (i > 0 || mk.t > progress) {
                        have_next = true;
                        next_heading = mk.heading;
                        next_remaining = (1.0 - mk.t) * len + after;
                        next_profiled = mk.profiled;
                        break;
                    }
                }
                if !have_next && g.heading_mode == HeadingMode::Fixed {
                    have_next = true;
                    next_heading = g.pose.heading;
                    next_remaining = after;
                    next_profiled = g.profiled;
                }
                // A Motion step ahead: face its direction of travel by the handoff into its
                // segment (the previous anchor's handoff circle), so the heading never steps at
                // the handoff.
                if !have_next && i > 0 && g.heading_mode == HeadingMode::Motion && len > 1e-9 {
                    let before: &Goal = anchors[i - 1];
                    have_next = true;
                    next_heading =
                        (g.pose.y - seg_start_y).atan2(g.pose.x - seg_start_x) + g.heading_offset;
                    next_remaining = after
                        + len
                        + if before.handoff_radius > 0.0 {
                            before.handoff_radius
                        } else {
                            c.handoff_radius
                        };
                    next_profiled = true;
                }
                seg_start_x = g.pose.x;
                seg_start_y = g.pose.y;
                i += 1;
            }
        }
        let mut desired_heading = from_heading;
        let mut rotation_targeted = have_next;
        for mk in t_markers {
            rotation_targeted |= mk.kind == MarkerKind::Rotation;
        }
        if have_next {
            if !next_profiled {
                desired_heading = next_heading;
            } else {
                let span = from_remaining - next_remaining;
                let f = if span > 1e-9 {
                    cclamp((from_remaining - progress_along) / span, 0.0, 1.0)
                } else {
                    1.0
                };
                desired_heading = from_heading + wrap(next_heading - from_heading) * f;
            }
        }
        let interpolated = desired_heading;
        if t_goal.heading_mode == HeadingMode::PointAt {
            desired_heading =
                (t_goal.aim_y - pose.y).atan2(t_goal.aim_x - pose.x) + t_goal.heading_offset;
        } else if t_goal.heading_mode == HeadingMode::Motion {
            // Toward the target; near it, along the segment (stable at the end of a path).
            let mut motion = interpolated;
            if distance > cmax(t_goal.translation_tolerance, Self::MOTION_MIN_DISTANCE) {
                motion = dy.atan2(dx);
            } else if l > 1e-9 {
                motion = seg_y.atan2(seg_x);
            }
            desired_heading = motion + t_goal.heading_offset;
        }
        if is_final
            && t_goal.heading_mode == HeadingMode::Fixed
            && distance <= t_goal.translation_tolerance
        {
            desired_heading = t_goal.pose.heading;
        }
        let angle = wrap(desired_heading - pose.heading);
        out.translation_error = distance;
        out.rotation_error = angle.abs();
        let in_pose = is_final
            && distance <= t_goal.translation_tolerance
            && ((t_goal.heading_mode == HeadingMode::Free && !rotation_targeted)
                || angle.abs() <= t_goal.rotation_tolerance);
        let slow = measured.vx.hypot(measured.vy) <= t_goal.velocity_tolerance
            && measured.omega.abs() <= t_goal.velocity_tolerance;
        let settled = if in_pose && (t_goal.settle_time <= 0.0 || slow) {
            self.state.settled + dt
        } else {
            0.0
        };
        if in_pose && (t_goal.settle_time <= 0.0 || settled >= t_goal.settle_time) {
            self.state.previous = Velocity::default();
            self.state.settled = settled;
            self.state.events = events;
            self.state.distance_fired = distance_fired;
            out.reached = true;
            return out;
        }
        // Translation: P on remaining distance clamped to max velocity, optional floor,
        // aimed at the target, plus cross-track correction along the segment's right normal.
        let mut speed = cmin(c.translation_kp * remaining, c.max_velocity);
        if c.anticipate_speed_caps {
            if let Some(caps) = caps {
                // Distance to the slower step's handoff point, less one step of travel (the rate
                // limiter applies a speed change one tick after it is requested).
                let mut d = distance - radius - speed * dt;
                for i in 1..count {
                    if caps[i].is_finite() && caps[i] < speed {
                        speed = cmin(
                            speed,
                            (caps[i] * caps[i] + 2.0 * c.max_acceleration * cmax(0.0, d)).sqrt(),
                        );
                    }
                    d += (anchors[i].pose.x - anchors[i - 1].pose.x)
                        .hypot(anchors[i].pose.y - anchors[i - 1].pose.y);
                }
            }
        }
        if c.stop_deceleration > 0.0 && remaining.is_finite() {
            // Braking profile: never faster than the robot can stop from in the room left. The
            // room is measured from where the robot will be once this command takes effect.
            let closing = if distance > 1e-9 {
                cmax(0.0, (measured.vx * dx + measured.vy * dy) / distance)
            } else {
                0.0
            };
            let room = cmax(0.0, remaining - closing * (c.stop_lag + dt));
            speed = cmin(speed, (2.0 * c.stop_deceleration * room).sqrt());
        }
        if c.min_velocity > 0.0 && remaining > t_goal.translation_tolerance {
            speed = cmax(speed, cmin(c.min_velocity, c.max_velocity));
        }
        let mut vx = if distance > 1e-9 {
            speed * dx / distance
        } else {
            0.0
        };
        let mut vy = if distance > 1e-9 {
            speed * dy / distance
        } else {
            0.0
        };
        if l > 1e-9 {
            vx += c.cross_track_kp * cross_track * uy;
            vy -= c.cross_track_kp * cross_track * ux;
        }
        // Rotation: P on heading error clamped to max angular velocity.
        let mut omega = cclamp(
            c.rotation_kp * angle,
            -c.max_angular_velocity,
            c.max_angular_velocity,
        );
        // Rate limiting: cap speed, then limit the change of each command by the accelerations.
        let mag = vx.hypot(vy);
        if mag > c.max_velocity {
            vx *= c.max_velocity / mag;
            vy *= c.max_velocity / mag;
        }
        let p = self.state.previous;
        let change = (vx - p.vx).hypot(vy - p.vy);
        let max_change = c.max_acceleration * dt;
        if change > max_change {
            vx = p.vx + (vx - p.vx) * max_change / change;
            vy = p.vy + (vy - p.vy) * max_change / change;
        }
        omega = p.omega
            + cclamp(
                omega - p.omega,
                -c.max_angular_acceleration * dt,
                c.max_angular_acceleration * dt,
            );
        if !vx.is_finite() || !vy.is_finite() || !omega.is_finite() {
            return self.invalid();
        }
        self.state.previous = Velocity { vx, vy, omega };
        if handoff {
            // Continue from the heading requested now (Motion/PointAt included), so it never
            // jumps.
            self.state.rot_heading = desired_heading;
            self.state.rot_remaining = tail;
            self.state.sx = t_goal.pose.x;
            self.state.sy = t_goal.pose.y;
            self.state.events = 0;
            self.state.distance_fired = 0;
            self.state.settled = 0.0;
            self.state.accepted_remaining = cmin(progress_along, tail);
        } else {
            if !self.state.rot_remaining.is_finite() {
                self.state.rot_remaining = along;
            }
            self.state.events = events;
            self.state.distance_fired = distance_fired;
            self.state.settled = settled;
            self.state.accepted_remaining = progress_along;
        }
        out.command = self.state.previous;
        out.reached = handoff;
        out.handoff = handoff;
        out
    }

    /// Start a new path from the live pose on the next calculate call.
    pub fn restart(&mut self, measured: Velocity) {
        self.state = ControlState::default();
        self.state.previous = measured;
    }
    pub fn state(&self) -> &ControlState {
        &self.state
    }

    fn invalid(&mut self) -> ControlResult {
        self.state = ControlState::default();
        ControlResult {
            valid: false,
            ..ControlResult::default()
        }
    }
}

/// Single-pose convenience wrapper: drive to one goal (a one-anchor path). A goal
/// with a handoff radius passes through instead of stopping.
#[derive(Clone, Debug)]
pub struct PoseController {
    follower: PathFollower,
    previous: Velocity,
    fresh: bool,
}

impl Default for PoseController {
    fn default() -> Self {
        PoseController {
            follower: PathFollower::default(),
            previous: Velocity::default(),
            fresh: true,
        }
    }
}

impl PoseController {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn reset(&mut self, measured: Velocity) {
        self.follower.restart(Velocity::default());
        self.previous = measured;
        self.fresh = true;
    }
    /// Longest dt integrated per call; a longer loop is clamped (see PathFollower).
    pub fn set_max_dt(&mut self, max_dt: f64) {
        self.follower.set_max_dt(max_dt);
    }
    pub fn calculate(
        &mut self,
        pose: Pose,
        measured: Velocity,
        goal: &Goal,
        c: &Constraints,
        dt: f64,
    ) -> ControlResult {
        if self.fresh {
            self.follower.reset(pose, self.previous);
            self.fresh = false;
        }
        let r = self.follower.calculate(
            pose,
            measured,
            &[goal],
            #[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN radius stops (C++ `!(r > 0)`)
            !(goal.handoff_radius > 0.0),
            c,
            dt,
            None,
        );
        if !r.valid || r.reached {
            self.fresh = true;
            self.previous = r.command;
        }
        r
    }
}
