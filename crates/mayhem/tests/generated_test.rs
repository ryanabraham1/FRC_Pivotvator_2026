//! Port of Mayhem's lib-cpp/tests/generated_test.cpp over `common` (a hand translation of
//! examples/suite/competition.hpp into the shape the Rust exporter emits).

mod common;

use common as gen;
use mayhem::*;
use std::cell::Cell;

#[test]
#[allow(clippy::needless_range_loop)] // index loop as in the C++
fn generated_header() {
    // Routines: chooser label, graph and start pose, iterable and searchable.
    assert_eq!(gen::ROUTINES.len(), 1);
    assert!(
        gen::ROUTINES[0].name == "Collect & score" && gen::ROUTINES[0].name == gen::routine_0::NAME
    );
    assert!(
        gen::ROUTINES[0].routine.id == "collect-score"
            && gen::ROUTINES[0].start_pose.x == gen::routine_0::START_POSE.x
    );
    assert!(std::ptr::eq(
        find_routine(&gen::ROUTINES, "Collect & score").unwrap(),
        &gen::ROUTINES[0]
    ));
    assert!(std::ptr::eq(
        find_routine(&gen::ROUTINES, "collect-score").unwrap(),
        &gen::ROUTINES[0]
    ));
    assert!(find_routine(&gen::ROUTINES, "missing").is_none());
    // Autonomous manifest: canonical JSON (sorted keys) with qualified transition IDs.
    let autonomous = gen::autonomous::MANIFEST.text();
    assert!(autonomous.starts_with("{\"format\":\"mayhem-machine\",\"id\":\"Autonomous\""));
    assert!(autonomous.contains("\"collect-score/"));
    // Machines: the Intake graph runs through StateMachine via its module.
    assert_eq!(gen::MACHINES.len(), 1);
    assert!(gen::MACHINES[0].id == "Intake" && gen::intake::MACHINE.id == "Intake");
    let requested = Cell::new(false);
    let has_piece = Cell::new(false);
    let mut intake = StateMachine::from_callback(gen::intake::MACHINE, |key: &str| match key {
        "intake.requested" => SignalValue::Bool(requested.get()),
        "intake.hasPiece" => SignalValue::Bool(has_piece.get()),
        _ => SignalValue::None, // intake.release unknown: fails closed
    });
    assert!(intake.valid() && intake.state() == "Idle");
    assert!(!intake.tick(0.02));
    requested.set(true);
    assert!(intake.tick(0.02) && intake.state() == "Acquiring");
    has_piece.set(true);
    assert!(intake.tick(0.02) && intake.state() == "Holding");
    for _ in 0..10 {
        assert!(!intake.tick(0.02));
    }
    // The typed API over the same graph: State enum, Inputs struct, typed guards.
    let mut typed = gen::intake::Machine::new();
    use gen::intake::State;
    let _: bool = typed.inputs().intake_requested;
    assert!(typed.is(State::Idle) && gen::intake::Machine::name(State::Holding) == "Holding");
    typed.inputs_mut().intake_requested = true;
    assert!(typed.settle(0.02) == 1 && typed.current() == State::Acquiring);
    typed.inputs_mut().intake_has_piece = true;
    assert!(typed.settle(0.02) == 1 && typed.is(State::Holding));
    assert_eq!(
        typed.untyped().signal("intake.hasPiece"),
        SignalValue::Bool(true)
    );
    // Declared inputs are exported for logging.
    assert_eq!(gen::intake::INPUTS.len(), 3);
    let m = &gen::intake::MACHINE;
    assert!(
        m.inputs.len() == 3
            && m.inputs[0].key == "intake.requested"
            && m.inputs[0].input_type == InputType::Boolean
            && !m.inputs[0].event
    );
    let text = m.manifest.text();
    assert!(
        text.starts_with("{\"format\":\"mayhem-machine\",\"id\":\"Intake\"") && text.ends_with('}')
    );
    // Field size feeds AllianceRoutine.
    let mut red = AllianceRoutine::from_info(
        &gen::ROUTINES[0],
        gen::FIELD_LENGTH,
        gen::FIELD_WIDTH,
        FieldTransform::Flip,
    );
    assert!(
        (red.start_pose().x - (gen::FIELD_LENGTH - gen::routine_0::START_POSE.x)).abs() < 1e-12
    );
    // Path preview: the editor's path-only playback from the start pose, transformed per alliance.
    let info = &gen::ROUTINES[0];
    let n = info.preview.len();
    assert!(
        n > 20 && info.preview[0].x == info.start_pose.x && info.preview[0].y == info.start_pose.y
    );
    assert!(
        (info.preview[n - 1].x - 3.2).abs() < 1e-9 && (info.preview[n - 1].y - 5.6).abs() < 1e-9
    );
    // Not straight lines between steps: the return leg bends into the lane.
    let curved = info
        .preview
        .iter()
        .any(|p| p.y > 2.45 && p.y < 3.5 && p.x < 3.3);
    assert!(curved);
    assert_eq!(red.preview().len(), n);
    let flipped = preview_path(
        info,
        FieldTransform::Flip,
        gen::FIELD_LENGTH,
        gen::FIELD_WIDTH,
    );
    for i in 0..n {
        assert!(
            (red.preview()[i].x - (gen::FIELD_LENGTH - info.preview[i].x)).abs() < 1e-12
                && flipped[i].x == red.preview()[i].x
        );
        assert!(
            wrap(red.preview()[i].heading - info.preview[i].heading - std::f64::consts::PI).abs()
                < 1e-12
        );
    }
    red.apply(FieldTransform::None);
    assert!(red.preview()[5].x == info.preview[5].x);
    assert_eq!(
        preview_path(
            info,
            FieldTransform::None,
            gen::FIELD_LENGTH,
            gen::FIELD_WIDTH
        )
        .len(),
        n
    );
    // Routine guard signals, for AutoRunner::bind_signal / unbound.
    assert!(info.routine.signals.len() == 3 && info.routine.signals[0] == "pieceDetected");
}
