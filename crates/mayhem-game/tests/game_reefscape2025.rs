//! The 2025 REEFSCAPE game (mayhem_game::games::reefscape2025): the field and its pieces, a coral
//! sliding down a branch and counting at rest (and not past a face's algae), a coral settling in a
//! trough, algae in the net and the processor, leave, and the human player's chute. (Port of
//! game_reefscape2025_test.cpp, same numbers.)

use std::cell::RefCell;
use std::rc::Rc;

use mayhem_game::cylinder_pieces::{CylinderParams, CylinderState};
use mayhem_game::games::reefscape2025::*;
use mayhem_sim::{vec, Vec3};

const DT: f64 = 0.001;

/// One second of the game with nothing else on the field (coral first, then algae).
fn run(game: &mut Game, seconds: f64) {
    let steps = (seconds / DT + 0.5) as i32;
    for _ in 0..steps {
        game.step_loose_coral();
        game.step_coral_on_branches(DT);
        game.step_coral_physics(DT);
        game.step_algae_and_net(DT);
        let mut m = game.match_();
        m.time += DT;
        game.set_match(m);
    }
}

fn new_game() -> (Rc<RefCell<Score>>, Game) {
    let score = Rc::new(RefCell::new(Score::default()));
    let game = Game::new(true, &CylinderParams::default(), Rc::clone(&score));
    (score, game)
}

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} vs {b}");
}

#[test]
fn field_and_pieces() {
    let (_score, mut game) = new_game();
    game.place_field_pieces();
    assert_eq!(starting_algae().len(), 18, "12 reef algae and 6 staged");
    assert_eq!(game.reef_and_staged_algae().len(), 18, "fixed algae");
    assert_eq!(game.coral().pieces().len(), 6, "six staged coral");
    for p in game.coral().pieces() {
        assert!(p.state == CylinderState::Standing, "staged coral stands");
    }
    // Red is blue rotated about the field centre.
    let blue = branch_tip(false, 0, true, 4);
    let red = branch_tip(true, 0, true, 4);
    near(blue.x + red.x, FIELD_LENGTH, 1e-12, "branch x");
    near(blue.y + red.y, FIELD_WIDTH, 1e-12, "branch y");
    // Reef algae: high on AB, low on CD.
    near(
        game.reef_and_staged_algae()[0].z,
        reef::HIGH_ALGAE_HEIGHT,
        1e-12,
        "AB algae high",
    );
    near(
        game.reef_and_staged_algae()[1].z,
        reef::LOW_ALGAE_HEIGHT,
        1e-12,
        "CD algae low",
    );
}

/// A coral lined up over a free L4 post, let go: onto the post, down it, counted at rest.
#[test]
fn coral_on_l4_post() {
    let (score, mut game) = new_game();
    game.place_field_pieces();
    game.set_match(Match {
        time: 0.0,
        autonomous: true,
        red: false,
    });
    let face = 3; // GH: low algae (on L2), so L4 is free
    let post = &reef::BRANCH_PIPES[reef::L4_POST];
    let tip = pipe_point(false, face, 1.0, post.r1, post.z1);
    // Centred a little above the tip, axis vertical.
    let c: Vec3 = [tip[0], tip[1], tip[2] + coral::LENGTH_M / 2.0 - 0.005];
    let piece = game
        .coral_mut()
        .spawn(&coral_pose_along(&c, &[0.0, 0.0, 1.0]), [0.0; 3], [0.0; 3]);
    assert!(
        game.try_branch(piece, &c, &[0.0, 0.0, -1.0], &[0.0, 0.0, -0.5]),
        "the post goes into the bore"
    );
    assert!(game.branch_scored(false, face, true, 4), "GH left L4 taken");
    run(&mut game, 1.0);
    {
        let s = score.borrow();
        assert_eq!(s.coral_scored[3], 1, "L4 counted");
        assert!(
            s.points == points::CORAL_AUTO[3] && s.auto_points == points::CORAL_AUTO[3],
            "7 auto points: {}",
            s.points
        );
    }
    // Sideways (not lined up) it does not go on.
    let c2 = pipe_point(false, face, -1.0, post.r1, post.z1);
    let other =
        game.coral_mut()
            .spawn(&coral_pose_along(&c2, &[1.0, 0.0, 0.0]), [0.0; 3], [0.0; 3]);
    assert!(
        !game.try_branch(other, &c2, &[1.0, 0.0, 0.0], &[0.0, 0.0, 0.0]),
        "a sideways coral does not go on"
    );
}

/// The face's algae rests on its level's branches: a coral cannot go on there until it is off.
#[test]
fn algae_blocks_its_level() {
    let (score, mut game) = new_game();
    game.place_field_pieces();
    let face = 0; // AB: high algae, on the L3 branches
    let l3 = &reef::BRANCH_PIPES[2];
    let base = pipe_point(false, face, 1.0, l3.r0, l3.z0);
    let tip = pipe_point(false, face, 1.0, l3.r1, l3.z1);
    let up = Game::normalized(&vec::sub(tip, base));
    let c = vec::add(tip, vec::scale(up, coral::LENGTH_M / 2.0 - 0.005));
    let piece = game
        .coral_mut()
        .spawn(&coral_pose_along(&c, &up), [0.0; 3], [0.0; 3]);
    assert!(
        !game.try_branch(piece, &c, &vec::scale(up, -1.0), &[0.0, 0.0, 0.0]),
        "blocked by the AB algae"
    );
    assert_eq!(score.borrow().coral_blocked_by_algae, 1, "counted once");
    game.release_fixed_algae(0, &[0.5, 0.0, 0.0]);
    assert!(!game.reef_algae_present(false, face), "AB algae off");
    assert!(
        game.try_branch(piece, &c, &vec::scale(up, -1.0), &[0.0, 0.0, 0.0]),
        "then it goes on"
    );
}

/// An algae dropped onto the blue half of the net (red's net) counts for red only.
#[test]
fn algae_in_the_net() {
    let (score, mut game) = new_game();
    game.place_field_pieces();
    game.set_match(Match {
        time: 0.0,
        autonomous: false,
        red: true,
    });
    let y = FIELD_WIDTH - (barge::BLUE_NET_MIN_Y + barge::BLUE_NET_MAX_Y) / 2.0; // red's side
    game.algae_mut().launch(
        [barge::NET_X, y, barge::RIM_HEIGHT + 0.4],
        [0.0; 3],
        [0.0; 3],
        -1,
    );
    run(&mut game, 1.5);
    {
        let s = score.borrow();
        assert!(
            s.algae_net == 1 && s.points == points::NET,
            "net counted for red: {} ({} pts)",
            s.algae_net,
            s.points
        );
    }
    let (blue, mut other) = new_game();
    other.place_field_pieces();
    other.set_match(Match {
        time: 0.0,
        autonomous: false,
        red: false,
    });
    other.algae_mut().launch(
        [barge::NET_X, y, barge::RIM_HEIGHT + 0.4],
        [0.0; 3],
        [0.0; 3],
        -1,
    );
    run(&mut other, 1.5);
    let b = blue.borrow();
    assert!(
        b.algae_net == 0 && b.points == 0,
        "not blue's: {}",
        b.algae_net
    );
}

/// An algae rolled into the processor opening counts; one against the wall beside it does not.
#[test]
fn algae_in_the_processor() {
    let (score, mut game) = new_game();
    game.place_field_pieces();
    game.set_match(Match {
        time: 0.0,
        autonomous: false,
        red: false,
    });
    let z = (processor::OPENING_BOTTOM + processor::OPENING_TOP) / 2.0;
    game.algae_mut()
        .launch([processor::BLUE_X, 0.6, z], [0.0, -3.0, 0.9], [0.0; 3], -1);
    run(&mut game, 1.0);
    {
        let s = score.borrow();
        assert!(
            s.algae_processor == 1 && s.points == points::PROCESSOR,
            "processor {} ({} pts)",
            s.algae_processor,
            s.points
        );
    }
    let (wall, mut beside) = new_game();
    beside.place_field_pieces();
    beside.algae_mut().launch(
        [processor::BLUE_X + 1.0, 0.6, z],
        [0.0, -3.0, 0.9],
        [0.0; 3],
        -1,
    );
    run(&mut beside, 1.0);
    assert_eq!(wall.borrow().algae_processor, 0, "beside the opening");
}

/// Leave: bumpers fully past the starting line at the end of AUTO, once.
#[test]
fn leave() {
    let (score, mut game) = new_game();
    game.assess_leave(STARTING_LINE_X - 0.40, 0.84, false);
    assert!(!score.borrow().left, "bumpers still on the line");
    game.assess_leave(STARTING_LINE_X - 0.43, 0.84, false);
    assert!(
        score.borrow().left && score.borrow().points == points::LEAVE,
        "left: {}",
        score.borrow().points
    );
    game.assess_leave(FIELD_LENGTH - STARTING_LINE_X + 0.43, 0.84, true);
    assert_eq!(score.borrow().points, points::LEAVE, "only once");
}

/// The human player: one coral per visit, after the delay, only while the robot is still there.
#[test]
fn human_player() {
    let (_score, mut game) = new_game();
    let exits = chute_exits(false);
    assert_eq!(
        game.near_chute(&[exits[0].x, exits[0].y, exits[0].z], 0.3, false),
        0,
        "at the left chute"
    );
    assert_eq!(
        game.near_chute(&[3.0, 3.0, 1.0], 0.3, false),
        -1,
        "nowhere near"
    );
    let mut drops = 0;
    for k in 0..1000 {
        drops += game.station_ready(DT, true, k > 100, 0.35) as i32;
    }
    assert_eq!(drops, 1, "one coral per visit");
    for _ in 0..10 {
        game.station_ready(DT, false, false, 0.35);
    }
    for _ in 0..340 {
        drops += game.station_ready(DT, true, true, 0.35) as i32;
    }
    assert_eq!(drops, 1, "not before the delay");
    drops += if game.station_ready(DT, true, true, 0.35) {
        1
    } else {
        0
    };
    for _ in 0..20 {
        drops += game.station_ready(DT, true, true, 0.35) as i32;
    }
    assert_eq!(drops, 2, "a second visit, a second coral");
}
