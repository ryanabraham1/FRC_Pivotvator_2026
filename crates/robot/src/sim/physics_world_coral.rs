//! `sim/PhysicsWorldCoral.cpp`: coral and this robot. Every coral is a rigid cylinder (the game's
//! CylinderPieces, `mayhem_game::games::reefscape2025`): it rests on the carpet lying or standing,
//! is pushed, rolled and tipped over by the bumpers, the elevator and the end effector, and stopped
//! by the reef's pipes and base. The end effector's wheels take a coral only when it reaches one of
//! the coral path's openings lined up with it (and the wheels pull that way); inside, the wheels
//! carry it along the path (`PhysicsWorld::step_coral`). One that a free branch's tip goes into,
//! lined up, slides down that pipe until it rests on it (the game).

use mayhem_game::cylinder_pieces::ColliderShape as CollShape;
use mayhem_game::games::reefscape2025 as rs;
use mayhem_game::{CylinderParams, CylinderPose, CylinderState, MechanismCollider};
use mayhem_sim::{cpp, vec, Vec2, Vec3};

use super::{Held, HeldPiece, PhysicsWorld, ARM_CONTACT_SLOP_M};
use crate::sim::phoenix_bridge::from_phoenix_canrange;
use crate::sim::sim_constants as sc;
use crate::subsystems::arm::arm_kinematics as arm;
use crate::subsystems::endeffector::end_effector_constants as end_effector;

const PI: f64 = std::f64::consts::PI;
const LENGTH: f64 = rs::coral::LENGTH_M;
const RADIUS: f64 = rs::coral::RADIUS_M;
const _: () = assert!(arm::CORAL_LENGTH_M == rs::coral::LENGTH_M);

/// The robot's held coral.
const ROBOT_OWNER: i32 = rs::Game::ROBOT_OWNER;
/// The chassis and bumpers, as the coral sees them (the raised arm is its own colliders).
const ROBOT_BODY_TOP_M: f64 = 0.25;
/// Lined up with the path within 30 deg. Not a fit: the gripped part must also lie inside the
/// stacks (LEAD_IN_PLAY_M), and the colliders keep anything steeper from getting its end that far
/// in. The wheels pull the end in and the coral pivots into line (off a station's lip, it rests
/// about 21 deg off the path against the end effector).
fn intake_align_cos() -> f64 {
    (30.0 * PI / 180.0).cos()
}
/// The wheel stacks either side of the coral path (CAD: 4 in wheels, inner edges +-0.044 m).
const STACK_INNER_M: f64 = 0.060;
const STACK_OUTER_M: f64 = 0.150;
/// Each opening of the coral path: the first 5 cm in are open (no collider). The wheels grip a
/// coral once its end is 3 cm in, and lead it in while the part between them is inside the stacks'
/// inner edges: there a stack pushes it toward the axis as the spinning wheels pull it in; further
/// out it meets a stack's face and is turned away.
const LEAD_IN_M: f64 = 0.05;
const GRIP_DEPTH_M: f64 = 0.03;
const LEAD_IN_PLAY_M: f64 = STACK_INNER_M;
/// What the arm can push a coral with before it gives (the wrist and pivot back-drive or hit their
/// current limits), and the drivetrain with its bumpers (traction: about 1.2 x the robot's
/// weight). A coral pinched against the carpet or a wall is squeezed or slips past, never thrown.
/// ESTIMATES: measure the wrist's push at the end effector.
const ARM_MAX_FORCE_N: f64 = 200.0;
const BUMPER_MAX_FORCE_N: f64 = 650.0;

fn pose_along(c: &Vec3, d: &Vec3) -> CylinderPose {
    rs::coral_pose_along(c, d)
}

/// A convex polygon clipped to the half-plane k*p[axis] >= k*limit.
fn clip(poly: &[Vec2], axis: usize, limit: f64, k: f64) -> Vec<Vec2> {
    let mut out = Vec::new();
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let da = k * (a[axis] - limit);
        let db = k * (b[axis] - limit);
        if da >= 0.0 {
            out.push(a);
        }
        if (da >= 0.0) != (db >= 0.0) {
            let t = da / (da - db);
            out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
        }
    }
    out
}

fn ee_hull() -> Vec<Vec2> {
    arm::END_EFFECTOR_HULL
        .iter()
        .map(|p| [p[0], p[1]])
        .collect()
}

impl PhysicsWorld {
    /// The coral solver's parameters: this robot's chassis box and the push its bumpers give.
    pub(super) fn coral_params() -> CylinderParams {
        CylinderParams {
            robot_box_top_m: ROBOT_BODY_TOP_M,
            robot_max_force: BUMPER_MAX_FORCE_N,
            ..CylinderParams::default()
        }
    }

    pub(super) fn setup_coral(&mut self) {
        self.coral_robot = self.game.coral_mut().add_robot(Some(self.swerve.clone()));
        let range = from_phoenix_canrange(&end_effector::coral_range_configs());
        self.open_range.borrow_mut().configure(&range);
        let range = from_phoenix_canrange(&end_effector::coral_range_configs());
        self.far_range.borrow_mut().configure(&range);

        // The arm: the elevator stages (0.07-0.21 m below the elevator line, on the wrist side;
        // CAD), the end effector's body (its CAD outline short of the coral path), and the wheel
        // stacks either side of the path (open at each end for the lead-in). Placed in the world
        // each step (update_coral_colliders); what they push on comes back onto the chassis (so a
        // coral squeezed between the arm and the robot's own frame pushes both ways and cancels
        // out).
        let coral_robot = self.coral_robot;
        let pieces = self.game.coral_mut();
        let mut on_robot = |name: &str, outline: Vec<Vec2>, width: f64, y: f64| {
            let c = MechanismCollider {
                name: name.to_string(),
                robot: coral_robot,
                robot_frame: false,
                outline,
                width,
                position: [0.0, y, 0.0],
                friction: 0.5,
                max_force: ARM_MAX_FORCE_N,
                ..MechanismCollider::default()
            };
            pieces.add_collider(c)
        };
        self.coral_colliders.elevator = on_robot(
            "elevator",
            vec![[0.0, -0.07], [1.0, -0.07], [1.0, -0.21], [0.0, -0.21]],
            0.30,
            0.0,
        );
        // Both openings are left open for the lead-in (a coral comes in up to LEAD_IN_PLAY_M off
        // the path's axis and the compliant wheels centre it); the rest of the outline pushes.
        let hull = clip(
            &clip(&ee_hull(), 1, LEAD_IN_M, 1.0),
            1,
            LENGTH - LEAD_IN_M,
            -1.0,
        );
        let channel_lo = arm::CORAL_CENTER_ALONG_M - RADIUS - 0.003;
        self.coral_colliders.ee_body =
            on_robot("end effector", clip(&hull, 0, channel_lo, -1.0), 0.30, 0.0);
        let stack = &hull;
        let stack_width = STACK_OUTER_M - STACK_INNER_M;
        let stack_y = (STACK_OUTER_M + STACK_INNER_M) / 2.0;
        self.coral_colliders.ee_left =
            on_robot("coral wheels (left)", stack.clone(), stack_width, stack_y);
        self.coral_colliders.ee_right =
            on_robot("coral wheels (right)", stack.clone(), stack_width, -stack_y);
        self.coral_colliders.stack_y = stack_y;
        {
            let held = MechanismCollider {
                name: "held coral".to_string(),
                shape: CollShape::Capsule,
                robot: coral_robot,
                robot_frame: false,
                radius: RADIUS,
                max_force: ARM_MAX_FORCE_N,
                enabled: false,
                ..MechanismCollider::default()
            };
            self.coral_colliders.held = self.game.coral_mut().add_collider(held);
        }
        // Then the game's: the reef's pipes, the coral's field, the staged coral and the
        // processors.
        self.game.place_field_pieces();
    }

    /// Puts a coral in the end effector (the match preload).
    pub fn preload_coral(&mut self) {
        if self.held_coral_piece >= 0 {
            return;
        }
        self.coral = HeldPiece::new(Held::Seated, 0.0);
        let center = self.held_coral_center();
        let direction = self.coral_direction_world();
        self.held_coral_piece = self.game.coral_mut().spawn(
            &pose_along(&center, &direction),
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        );
        self.game
            .coral_mut()
            .hold(self.held_coral_piece, ROBOT_OWNER);
    }

    /// Places a loose coral on the carpet (tests). (C++ default: `yaw = 0`.)
    pub fn place_coral(&mut self, x: f64, y: f64, yaw: f64) {
        self.game.coral_mut().spawn_lying(x, y, yaw);
    }

    /// Takes the staged coral nearest (x, y) off the field with its algae (another robot took it).
    pub fn remove_staged_coral(&mut self, x: f64, y: f64) {
        self.game.remove_staged_coral(x, y);
    }

    fn update_coral_colliders(&mut self, dt: f64) {
        let a = self.arm_true();
        let wrist = arm::wrist(&a);
        let b = arm::end_effector_angle(&a);
        let prev = self.frame_prev;
        let pivot_rate = if prev.valid {
            (a.pivot - prev.pivot) / dt
        } else {
            0.0
        };
        let ee_rate = if prev.valid {
            (b - prev.ee_angle) / dt
        } else {
            0.0
        };
        let wrist_velocity: Vec3 = if prev.valid {
            [
                (wrist.x - prev.wrist.x) / dt,
                0.0,
                (wrist.z - prev.wrist.z) / dt,
            ]
        } else {
            [0.0, 0.0, 0.0]
        };
        // Placed from the robot's frame (x forward, y left, z up from the floor), turning about
        // its y axis by minus the angle above horizontal.
        let swerve = self.swerve.borrow();
        let place =
            |c: &mut MechanismCollider, position: Vec3, angle: f64, velocity: Vec3, rate: f64| {
                c.set_from_robot_frame(
                    &swerve,
                    position,
                    vec::from_euler(0.0, -angle, 0.0),
                    velocity,
                    [0.0, -rate, 0.0],
                );
            };
        let colliders = self.coral_colliders;
        let pieces = self.game.coral_mut();
        {
            let c = pieces.collider(colliders.elevator);
            // The stages end at the carriage, around the wrist axis (the end effector is past it).
            let length = arm::WRIST_ALONG_M + a.extension;
            c.outline = vec![[0.0, -0.07], [length, -0.07], [length, -0.21], [0.0, -0.21]];
            place(
                c,
                [arm::PIVOT_X, 0.0, arm::PIVOT_Z],
                a.pivot,
                [0.0, 0.0, 0.0],
                pivot_rate,
            );
        }
        place(
            pieces.collider(colliders.ee_body),
            [wrist.x, 0.0, wrist.z],
            b,
            wrist_velocity,
            ee_rate,
        );
        place(
            pieces.collider(colliders.ee_left),
            [wrist.x, colliders.stack_y, wrist.z],
            b,
            wrist_velocity,
            ee_rate,
        );
        place(
            pieces.collider(colliders.ee_right),
            [wrist.x, -colliders.stack_y, wrist.z],
            b,
            wrist_velocity,
            ee_rate,
        );
        {
            // The held coral, along the path (end-effector frame: x along, z up): from -s to
            // L - s.
            let c = pieces.collider(colliders.held);
            c.enabled = self.coral.state != Held::None;
            place(c, [wrist.x, 0.0, wrist.z], b, wrist_velocity, ee_rate);
            c.a = [arm::CORAL_CENTER_ALONG_M, 0.0, -self.coral.s + RADIUS];
            c.b = [
                arm::CORAL_CENTER_ALONG_M,
                0.0,
                LENGTH - self.coral.s - RADIUS,
            ];
        }
        drop(swerve);
        let center = self.held_coral_center();
        self.held_coral_velocity = if prev.valid {
            vec::scale(vec::sub(center, prev.held_center), 1.0 / dt)
        } else {
            [0.0, 0.0, 0.0]
        };
        self.frame_prev = super::FramePrev {
            pivot: a.pivot,
            ee_angle: b,
            wrist,
            held_center: center,
            valid: true,
        };
    }

    /// A loose coral reaching an opening of the coral path, lined up, while the wheels pull that
    /// way.
    fn try_intake_coral(&mut self, volts: f64) -> bool {
        if volts.abs() < 1.0 {
            return false;
        }
        let a = self.arm_true();
        // The coral path: from the open end (up = 0) to the far end (up = L), between the wheel
        // stacks.
        let up = vec::scale(self.coral_direction_world(), -1.0);
        let open_end = self.ee_to_world(&a, &[arm::CORAL_CENTER_ALONG_M, 0.0, 0.0]);
        let count = self.game.coral().pieces().len();
        for i in 0..count {
            let p = &self.game.coral().pieces()[i];
            if p.state == CylinderState::Held || p.state == CylinderState::Removed {
                continue;
            }
            let axis = p.axis();
            if vec::dot(axis, up).abs() < intake_align_cos() {
                continue;
            }
            // Where it lies along the path: in through an opening at least as far as the wheels
            // grip.
            let rel = vec::sub(p.position, open_end);
            let centre_up = vec::dot(rel, up);
            let lo = centre_up - LENGTH / 2.0;
            let hi = centre_up + LENGTH / 2.0;
            let in_ = cpp::max(lo, 0.0);
            let deepest = cpp::min(hi, LENGTH);
            if deepest - in_ < GRIP_DEPTH_M {
                continue;
            }
            // The wheels lead in only the part between them: it must be near the path's axis where
            // it enters and as deep as it goes (what sticks out of the opening can swing wider).
            let cosine = vec::dot(axis, up);
            let mut on_axis = true;
            for along in [in_, deepest] {
                let e = vec::add(rel, vec::scale(axis, (along - centre_up) / cosine));
                on_axis &= vec::norm(vec::sub(e, vec::scale(up, along))) <= LEAD_IN_PLAY_M;
            }
            if !on_axis {
                continue;
            }
            // Sticking out of an end, the wheels must pull it in that way (in through the open
            // end: positive; the far end: negative).
            if (lo < -0.005 && volts < 0.0) || (hi > LENGTH + 0.005 && volts > 0.0) {
                continue;
            }
            // The wheels have it: coral path coordinate s (centred 0, toward the open end
            // positive).
            self.game.coral_mut().hold(i as i32, ROBOT_OWNER);
            self.held_coral_piece = i as i32;
            self.coral = HeldPiece::new(Held::Entering, LENGTH / 2.0 - centre_up);
            self.metrics.intaked += 1;
            // Taken standing off its spot: the algae on it falls off.
            self.game.on_coral_picked_up(i as i32);
            return true;
        }
        false
    }

    fn step_station(&mut self, dt: f64, volts: f64) {
        // The human player drops a coral down the chute once the end effector's opening is at its
        // opening (anywhere along the station's face), pulling in; it slides down the chute's
        // floor, over the lip and falls into the end effector (or wherever it goes).
        let a = self.arm_true();
        let tip = self.arm_point_world(arm::coral_tip(&a));
        let red = Self::we_are_red();
        let at = self
            .game
            .near_chute(&tip, sc::coral::STATION_CAPTURE_M, red);
        // The human player drops it once the robot has all but stopped there, pulling in (the
        // delay is their reaction and the coral's slide down the chute).
        let rv = self.swerve.borrow().field_velocity();
        let still = rv.vx.hypot(rv.vy) < 0.20 && rv.omega.abs() < 0.3;
        if !self.game.station_ready(
            dt,
            at >= 0 && volts > 0.0 && self.coral.state == Held::None,
            still,
            sc::coral::STATION_LOAD_SECONDS * self.perturbation.station_delay_scale,
        ) {
            return;
        }
        // Down the chute (the field's slope), in line with the rollers: the human player drops it
        // where along the opening the robot waits.
        self.game.drop_from_chute(at, red, &tip);
    }

    fn held_coral_post_overlap(&self, state: &arm::ArmState, offset: f64) -> f64 {
        if !self.field_enabled() {
            return 0.0;
        }
        let center = self.ee_to_world(
            state,
            &[
                arm::CORAL_CENTER_ALONG_M,
                arm::CORAL_CENTER_UP_M - offset,
                0.0,
            ],
        );
        let end = self.ee_to_world(
            state,
            &[
                arm::CORAL_CENTER_ALONG_M,
                arm::CORAL_CENTER_UP_M - offset + 1.0,
                0.0,
            ],
        );
        self.game
            .coral_post_overlap(&center, &vec::sub(end, center))
    }

    pub(super) fn step_coral(&mut self, dt: f64) {
        self.update_coral_colliders(dt);
        let volts = self.motors.leader_voltage(super::Mechanism::CoralRollers);
        // Positive roller speed pulls the coral in (toward seated).
        let surface = self.coral_roller.velocity() * end_effector::CORAL_WHEEL_RADIUS_M;
        if self.coral.state == Held::None {
            self.coral_in_post = false;
            if self.field_enabled() {
                self.step_station(dt, volts);
            }
            self.try_intake_coral(volts);
        } else {
            // The wheels carry it along the path (s: from centred, toward the open end). Nothing
            // stops it inside: it leaves through whichever end the wheels drive it to.
            let mut ds = -surface * dt;
            let state = self.arm_true();
            let blocked = ds != 0.0
                && self.held_coral_post_overlap(&state, self.coral.s + ds)
                    > cpp::max(
                        ARM_CONTACT_SLOP_M,
                        self.held_coral_post_overlap(&state, self.coral.s),
                    );
            if blocked {
                if !self.coral_in_post {
                    self.metrics.arm_reef_hits += 1;
                    self.score
                        .borrow_mut()
                        .hits
                        .push("held coral blocked by L4 post".to_string());
                }
                ds = 0.0;
            }
            self.coral_in_post = blocked;
            self.coral.s += ds;
            self.coral.state = if ds.abs() < 1e-7 {
                Held::Seated
            } else if (self.coral.s > 0.0) == (ds > 0.0) {
                Held::Leaving
            } else {
                Held::Entering
            };
            let out = self.coral_direction_world();
            let travel = if self.coral.s > 0.0 {
                out
            } else {
                vec::scale(out, -1.0)
            };
            let center = self.held_coral_center();
            self.game
                .coral_mut()
                .set_held_pose(self.held_coral_piece, &pose_along(&center, &out));
            // Pushed out over a pipe (either end), lined up: the pipe goes into the coral and the
            // wheels push it onto the branch.
            if self.coral.state == Held::Leaving
                && self.game.try_branch(
                    self.held_coral_piece,
                    &center,
                    &travel,
                    &vec::add(self.held_coral_velocity, vec::scale(travel, surface.abs())),
                )
            {
                self.coral = HeldPiece::default();
                self.held_coral_piece = -1;
                self.metrics.shots_fired += 1;
            } else if self.coral.state == Held::Leaving && self.coral.s.abs() >= LENGTH - LEAD_IN_M
            {
                // past the last wheels
                self.release_coral(if self.coral.s > 0.0 { 1 } else { -1 });
            }
        }
        self.game.step_loose_coral();
        self.game.step_coral_on_branches(dt);
    }

    /// Out of the wheels through the open end (+1) or the far end (-1).
    fn release_coral(&mut self, side: i32) {
        // Out of the wheels: it carries on along its axis at the wheels' surface speed, plus the
        // end effector's own motion (robot and arm).
        let out = self.coral_direction_world();
        let d = vec::scale(out, side as f64);
        let speed = self.coral_roller.velocity().abs() * end_effector::CORAL_WHEEL_RADIUS_M;
        let v = vec::add(self.held_coral_velocity, vec::scale(d, speed));
        let center = self.held_coral_center();
        self.game.coral_mut().release(
            self.held_coral_piece,
            &pose_along(&center, &out),
            v,
            [0.0, 0.0, 0.0],
        );
        self.game.track_shot(self.held_coral_piece);
        self.held_coral_piece = -1;
        self.coral = HeldPiece::default();
        self.metrics.shots_fired += 1;
    }
}
